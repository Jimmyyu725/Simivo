//! A complete planet for hosts that do not run a Bevy app of their own.
//!
//! [`PlanetRuntime`] keeps a private app around [`PlanetLodPlugin`]. Selecting, loading and meshing the ground are the
//! plugin's work; this module starts it, feeds it and takes it down. There is no window, renderer or graphics device.

use crate::{Globe, LodStats, Node, PlanetLodPlugin, PlanetTile, PlanetView, Relief, Skin, Stone, ThreadPool};
use bevy_app::{App, TaskPoolPlugin};
use bevy_asset::{AssetPlugin, Assets};
use bevy_math::{DVec3, Vec3};
use bevy_mesh::{Indices, Mesh, Mesh3d, MeshPlugin, VertexAttributeValues};
use simivo_camera::View;
use simivo_planet::chunk::{QUADS, VERTS};
use std::any::Any;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};
use std::{fmt, thread};

/// What fills the ground below height zero.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PlanetSea {
    /// Nothing. Valleys may be deeper than zero.
    #[default]
    None,
    /// Water. Ground too deep to be seen through it is not built. Drawing the water is up to the host.
    Water,
    /// Ice or lava: the tiles themselves are level at height zero wherever the ground is deeper.
    Solid,
}

/// The threads that evaluate the surface.
#[derive(Clone, Debug)]
pub enum PlanetWorkers {
    /// This many threads, at least one, which end with the runtime.
    Threads(usize),
    /// A pool of the host, which outlives the runtime.
    Shared(Arc<ThreadPool>),
}

impl Default for PlanetWorkers {
    /// The cores which the calling thread leaves free, up to four. One update takes in the work of four jobs at most.
    fn default() -> Self {
        Self::Threads(thread::available_parallelism().map_or(1, |cores| cores.get() - 1).clamp(1, 4))
    }
}

/// What a [`PlanetRuntime`] has to know besides the surface. Start from [`PlanetConfig::new`]:
///
/// ```
/// # use simivo_bevy::{PlanetConfig, PlanetSea};
/// let config = PlanetConfig { sea: PlanetSea::Water, finest_level: 12, ..PlanetConfig::new(600_000.0, -3_000.0) };
/// ```
#[derive(Clone, Debug)]
pub struct PlanetConfig {
    /// Metres from the centre to height zero.
    pub radius: f64,
    /// Height of the lowest ground, metres. The highest is [`Relief::highest`].
    pub lowest: f64,
    pub sea: PlanetSea,
    /// Level at which subdivision ends, 1 to 24. Tiles of each level are half as wide as those before.
    pub finest_level: u8,
    /// Islets which a coarse mesh of a planet with water would miss: a direction and a radius in radians.
    pub landmarks: Vec<(DVec3, f64)>,
    pub workers: PlanetWorkers,
}

impl PlanetConfig {
    /// A planet without a sea, subdivided until its triangles are about a metre wide.
    pub fn new(radius: f64, lowest: f64) -> Self {
        Self {
            radius,
            lowest,
            sea: PlanetSea::None,
            finest_level: Globe::finest_for(radius),
            landmarks: Vec::new(),
            workers: PlanetWorkers::default(),
        }
    }

    fn globe(&self, highest: f64) -> Result<Globe, PlanetError> {
        let (radius, lowest, finest) = (self.radius, self.lowest, self.finest_level);
        if !(radius.is_finite() && radius > 0.0) {
            return Err(PlanetError::Radius(radius));
        }
        if !(lowest > -radius && lowest <= highest && highest.is_finite()) {
            return Err(PlanetError::Heights { lowest, highest });
        }
        if !(1..=24).contains(&finest) {
            return Err(PlanetError::FinestLevel(finest));
        }
        let usable = |&(at, angle): &(DVec3, f64)| at.try_normalize().is_some() && angle.is_finite() && angle >= 0.0;
        if let Some(index) = self.landmarks.iter().position(|place| !usable(place)) {
            return Err(PlanetError::Landmark(index));
        }
        Ok(Globe {
            radius,
            lowest,
            highest,
            finest,
            solid_sea: self.sea == PlanetSea::Solid,
            water: self.sea == PlanetSea::Water,
            places: self.landmarks.clone(),
            has_ground: true,
        })
    }
}

/// The camera of one update, in the planet's own axes: metres from its centre, +Z towards the north pole.
///
/// A [`View`] becomes a frame with its origin in the eye and no motion.
#[derive(Clone, Copy, Debug)]
pub struct PlanetFrame {
    pub view: View,
    /// [`TerrainTile::offset`] is relative to this. Keep it near the camera.
    pub origin: DVec3,
    /// The way the camera will go in the next moment, metres. The ground there is loaded early.
    pub ahead: DVec3,
}

impl From<View> for PlanetFrame {
    fn from(view: View) -> Self {
        Self { view, origin: view.eye, ahead: DVec3::ZERO }
    }
}

impl From<&View> for PlanetFrame {
    fn from(view: &View) -> Self {
        (*view).into()
    }
}

/// Tangent of half the widest view. The plugin keeps the angle, and close to 180 degrees an `f32` cannot tell wider
/// views apart.
const WIDEST: f32 = 1e4;

impl PlanetFrame {
    /// The plugin takes a camera that it cannot use for a pause. A host should hear about it instead.
    fn check(&self) -> Result<PlanetView, PlanetError> {
        let View { eye, right, up, forward, tan, size, .. } = self.view;
        let unit = |axis: Vec3| (axis.length_squared() - 1.0).abs() < 1e-3;
        let fault = if size.min_element() == 0 {
            "the picture has no pixels"
        } else if !(eye.is_finite() && self.origin.is_finite() && self.ahead.is_finite()) {
            "a position is not finite"
        } else if !(eye.length_squared().is_finite() && (eye + self.ahead).length_squared().is_finite()) {
            "the camera distance is not representable"
        } else if !(eye - self.origin).as_vec3().is_finite() {
            "the rebased camera is not representable"
        } else if !(unit(right) && unit(up) && unit(forward) && right.cross(up).dot(forward) < -0.999) {
            "right, up and backward are not a right-handed set of unit vectors"
        } else if !(tan.is_finite() && tan.min_element() > 0.0 && tan.max_element() < WIDEST) {
            "the field of view is not between 0 and 180 degrees"
        } else if eye.length_squared() == 0.0 {
            "the camera is in the middle of the planet"
        } else {
            let mut view = PlanetView::from_view(&self.view, self.origin, self.ahead);
            // Only the aspect ratio depends on the width. Take it from the tangents: pixels need not be square.
            view.viewport[0] = (tan.x / tan.y * size.y as f32).round().max(1.0) as u32;
            if view.eye().is_some() {
                return Ok(view);
            }
            "the terrain plugin rejects it"
        };
        Err(PlanetError::Frame(fault))
    }
}

/// How far loading has come.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PlanetStats {
    /// Whether the last update found everything that its camera asked for. A pause ends this.
    pub settled: bool,
    pub visible_tiles: usize,
    /// Finest level in sight, 0 if there is no ground in sight.
    pub finest_level: u8,
    /// Tiles in memory, visible or not.
    pub cached_tiles: usize,
    /// Tiles that came from the workers in the last update.
    pub loaded_tiles: usize,
}

/// A visible piece of ground, borrowed from the runtime. Lengths are in metres along the planet's axes.
#[derive(Clone, Copy)]
pub struct TerrainTile<'a> {
    /// Names the tile: as long as the runtime lives, the same node has the same mesh.
    pub node: Node,
    /// From the middle of the planet.
    pub centre: DVec3,
    /// `centre` relative to [`PlanetFrame::origin`].
    pub offset: Vec3,
    /// Relative to `centre`. After the ground comes a skirt, which hangs below its edges and hides the cracks between
    /// tiles of different levels.
    pub positions: &'a [[f32; 3]],
    pub normals: &'a [[f32; 3]],
    /// Linear RGB and an alpha of 1.
    pub colours: &'a [[f32; 4]],
    /// Triangles, counter-clockwise from outside. Those of the skirt come last.
    pub indices: &'a [u16],
}

impl<'a> TerrainTile<'a> {
    /// The tile without its skirt. Use this to measure, to collide and to export.
    pub fn ground(&self) -> Self {
        Self {
            positions: &self.positions[..VERTS],
            normals: &self.normals[..VERTS],
            colours: &self.colours[..VERTS],
            indices: &self.indices[..6 * QUADS * QUADS],
            ..*self
        }
    }

    fn new(tile: &PlanetTile, mesh: &'a Mesh, origin: DVec3) -> Self {
        let (
            Some(VertexAttributeValues::Float32x3(positions)),
            Some(VertexAttributeValues::Float32x3(normals)),
            Some(VertexAttributeValues::Float32x4(colours)),
            Some(Indices::U16(indices)),
        ) = (
            mesh.attribute(Mesh::ATTRIBUTE_POSITION),
            mesh.attribute(Mesh::ATTRIBUTE_NORMAL),
            mesh.attribute(Mesh::ATTRIBUTE_COLOR),
            mesh.indices(),
        )
        else {
            unreachable!("the plugin gives all tiles this layout");
        };
        let offset = (tile.centre - origin).as_vec3();
        Self { node: tile.node, centre: tile.centre, offset, positions, normals, colours, indices }
    }
}

/// Why a [`PlanetRuntime`] was not made or did not do what it was asked.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum PlanetError {
    /// The radius is not a positive number.
    Radius(f64),
    /// The limits of the ground are not finite, the wrong way round, or as deep as the centre.
    Heights { lowest: f64, highest: f64 },
    /// The finest level is not from 1 to 24.
    FinestLevel(u8),
    /// The landmark with this index has no direction or no proper angle.
    Landmark(usize),
    /// The threads could not be started.
    Workers(String),
    /// The camera cannot be used. The runtime is as it was before the update.
    Frame(&'static str),
    /// The [`Relief`] panicked or returned a height that is not finite. Nothing more is loaded, and the visible tiles may
    /// be wrong, until [`clear`](PlanetRuntime::clear).
    Relief(String),
    /// A paused runtime never settles.
    Paused,
    /// The ground was not complete in time. Loading can go on.
    Timeout(PlanetStats),
}

impl fmt::Display for PlanetError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Radius(radius) => write!(f, "planet radius must be positive and finite, not {radius} m"),
            Self::Heights { lowest, highest } => {
                write!(f, "ground from {lowest} m to {highest} m is not a finite range above the planet's centre")
            }
            Self::FinestLevel(level) => write!(f, "finest terrain level must be from 1 to 24, not {level}"),
            Self::Landmark(index) => write!(f, "landmark {index} needs a direction and a finite angle of 0 or more"),
            Self::Workers(why) => write!(f, "terrain workers did not start: {why}"),
            Self::Frame(why) => write!(f, "unusable camera: {why}"),
            Self::Relief(why) => write!(f, "surface evaluation failed: {why}"),
            Self::Paused => write!(f, "the planet is paused and cannot settle"),
            Self::Timeout(stats) => write!(f, "terrain did not settle in time: {stats:?}"),
        }
    }
}

impl std::error::Error for PlanetError {}

/// Stands between the workers and the host's surface. A panic on a worker would otherwise end the process, and heights
/// that are not finite can make the scheduler refine the whole planet without ever settling.
struct Guard {
    relief: Arc<dyn Relief>,
    /// Queued jobs must end quickly: their results are no longer wanted.
    closed: AtomicBool,
    fault: OnceLock<String>,
}

impl Guard {
    fn new(relief: Arc<dyn Relief>) -> Arc<Self> {
        Arc::new(Self { relief, closed: AtomicBool::new(false), fault: OnceLock::new() })
    }

    fn close(&self) {
        self.closed.store(true, Ordering::Release);
    }

    fn fail(&self, why: String) {
        // Recorded first: whoever receives ground from a closed surface must be able to see the reason.
        let _ = self.fault.set(why);
        self.close();
    }

    fn check(&self) -> Result<(), PlanetError> {
        self.fault.get().map_or(Ok(()), |why| Err(PlanetError::Relief(why.clone())))
    }

    fn ask<T: Default>(&self, question: impl FnOnce(&dyn Relief) -> T) -> T {
        if self.closed.load(Ordering::Acquire) {
            return T::default();
        }
        catch_unwind(AssertUnwindSafe(|| question(&*self.relief))).unwrap_or_else(|panic| {
            self.fail(message(&*panic));
            T::default()
        })
    }
}

fn message(panic: &(dyn Any + Send)) -> String {
    let text = panic.downcast_ref::<&str>().copied().or_else(|| panic.downcast_ref::<String>().map(String::as_str));
    text.unwrap_or("panic without a message").to_owned()
}

impl Relief for Guard {
    fn height(&self, world: usize, dir: DVec3, step: f64) -> f64 {
        let height = self.ask(|relief| relief.height(world, dir, step));
        if height.is_finite() {
            return height;
        }
        let (north, east) = simivo_planet::lat_lon(dir);
        self.fail(format!("height is {height} at {north:.4} degrees north, {east:.4} degrees east"));
        0.0
    }

    fn skin(&self, world: usize, dir: DVec3, height: f64, slope: f32, step: f64) -> Skin {
        self.ask(|relief| relief.skin(world, dir, height, slope, step))
    }

    fn highest(&self, world: usize) -> f64 {
        self.ask(|relief| relief.highest(world))
    }

    fn litter(&self, world: usize, dir: DVec3, reach: f64, least: f64) -> Vec<Stone> {
        self.ask(|relief| relief.litter(world, dir, reach, least))
    }
}

/// One planet, streamed around one camera, without a window.
///
/// Create, update and drop it on the same thread. The surface is evaluated on the workers, always as world 0.
///
/// ```
/// use simivo_bevy::math::{DVec3, Vec3};
/// use simivo_bevy::{PlanetConfig, PlanetRuntime, Relief, Skin, Stone};
/// use simivo_camera::{Camera, View};
/// use std::{sync::Arc, time::Duration};
///
/// struct Smooth;
/// impl Relief for Smooth {
///     fn height(&self, _: usize, _: DVec3, _: f64) -> f64 {
///         0.0
///     }
///     fn skin(&self, _: usize, _: DVec3, _: f64, _: f32, _: f64) -> Skin {
///         Skin::default()
///     }
///     fn highest(&self, _: usize) -> f64 {
///         0.0
///     }
///     fn litter(&self, _: usize, _: DVec3, _: f64, _: f64) -> Vec<Stone> {
///         Vec::new()
///     }
/// }
///
/// let mut planet = PlanetRuntime::new(PlanetConfig::new(10_000.0, 0.0), Arc::new(Smooth))?;
/// let camera = Camera { pos: DVec3::X * 30_000.0, forward: Vec3::NEG_X, up: Vec3::Z, fov: 1.0, near: 0.1 };
/// let stats = planet.settle(View::new(&camera, [1280, 720], 0.0), Duration::from_secs(30))?;
/// assert!(stats.visible_tiles > 0);
/// assert_eq!(planet.tiles().len(), stats.visible_tiles);
/// # Ok::<(), simivo_bevy::PlanetError>(())
/// ```
///
/// The plugin's state belongs to the thread that made it, so the runtime is not `Send`:
///
/// ```compile_fail,E0277
/// fn elsewhere<T: Send>() {}
/// elsewhere::<simivo_bevy::PlanetRuntime>();
/// ```
pub struct PlanetRuntime {
    app: App,
    globe: Globe,
    guard: Arc<Guard>,
    workers: Arc<ThreadPool>,
    origin: DVec3,
    stats: PlanetStats,
    paused: bool,
}

impl PlanetRuntime {
    /// Checks the configuration and starts the workers. Nothing is loaded before the first update.
    pub fn new(config: PlanetConfig, relief: Arc<dyn Relief>) -> Result<Self, PlanetError> {
        let guard = Guard::new(relief);
        let highest = guard.highest(0);
        guard.check()?;
        let globe = config.globe(highest)?;
        let workers = match config.workers {
            PlanetWorkers::Shared(pool) => pool,
            PlanetWorkers::Threads(0) => return Err(PlanetError::Workers("at least one thread is needed".into())),
            PlanetWorkers::Threads(count) => {
                let pool = rayon::ThreadPoolBuilder::new()
                    .num_threads(count)
                    .thread_name(|i| format!("simivo-planet-{i}"))
                    .build()
                    .map_err(|why| PlanetError::Workers(why.to_string()))?;
                Arc::new(pool)
            }
        };
        let app = start(&globe, &guard, &workers);
        Ok(Self { app, globe, guard, workers, origin: DVec3::ZERO, stats: PlanetStats::default(), paused: false })
    }

    /// Takes in finished ground, chooses what is visible and orders what is missing. Call it once for each picture; it
    /// does not wait for the workers. A paused runtime only notes the new origin.
    pub fn update(&mut self, frame: impl Into<PlanetFrame>) -> Result<PlanetStats, PlanetError> {
        let frame = frame.into();
        self.guard.check()?;
        if self.paused {
            if !frame.origin.is_finite() {
                return Err(PlanetError::Frame("the origin is not finite"));
            }
            self.origin = frame.origin;
            return Ok(self.stats);
        }
        let view = frame.check()?;
        self.origin = frame.origin;
        self.app.insert_resource(view);
        self.app.update();
        // What has just arrived may already be the result of a fault.
        let fault = self.guard.check();
        let lod = self.app.world().resource::<LodStats>();
        self.stats = PlanetStats {
            settled: lod.settled && fault.is_ok(),
            visible_tiles: lod.visible,
            finest_level: lod.max_level,
            cached_tiles: lod.cached_meshes,
            loaded_tiles: 4 * lod.families_uploaded,
        };
        fault.map(|()| self.stats)
    }

    /// Updates with the same frame until all of its ground is there. This blocks: it is for tools, tests and loading
    /// screens.
    pub fn settle(&mut self, frame: impl Into<PlanetFrame>, timeout: Duration) -> Result<PlanetStats, PlanetError> {
        if self.paused {
            return Err(PlanetError::Paused);
        }
        let frame = frame.into();
        let start = Instant::now();
        loop {
            let stats = self.update(frame)?;
            if stats.settled {
                return Ok(stats);
            }
            if start.elapsed() >= timeout {
                return Err(PlanetError::Timeout(stats));
            }
            // After a full load more may be waiting already.
            if stats.loaded_tiles == 0 {
                thread::sleep(Duration::from_millis(1));
            }
        }
    }

    /// As of the last update.
    pub fn stats(&self) -> PlanetStats {
        self.stats
    }

    /// The visible ground in the order of its nodes, whatever order it was loaded in.
    pub fn tiles(&self) -> Vec<TerrainTile<'_>> {
        let world = self.app.world();
        // The first update registers the components.
        let Some(mut query) = world.try_query::<(&PlanetTile, &Mesh3d)>() else { return Vec::new() };
        let meshes = world.resource::<Assets<Mesh>>();
        let mut tiles: Vec<_> = query
            .iter(world)
            .map(|(tile, mesh)| {
                let mesh = meshes.get(&mesh.0).expect("a visible tile holds on to its mesh");
                TerrainTile::new(tile, mesh, self.origin)
            })
            .collect();
        tiles.sort_unstable_by_key(|tile| tile.node);
        tiles
    }

    /// Keeps the visible tiles as they are and orders nothing more. Updates still move them with the origin.
    ///
    /// Use it while a window is minimized: [`View::new`] makes a single pixel of an empty picture, for which the coarsest
    /// ground would do.
    pub fn pause(&mut self) {
        self.paused = true;
        self.stats = PlanetStats { settled: false, loaded_tiles: 0, ..self.stats };
    }

    pub fn resume(&mut self) {
        self.paused = false;
    }

    pub fn is_paused(&self) -> bool {
        self.paused
    }

    /// Releases all ground, visible and cached, drops unfinished work and forgets a failure of the surface. The next
    /// update begins anew with the same configuration, surface and workers. A pause stays in force.
    pub fn clear(&mut self) {
        self.guard.close();
        self.guard = Guard::new(self.guard.relief.clone());
        self.app = start(&self.globe, &self.guard, &self.workers);
        self.stats = PlanetStats::default();
    }
}

impl Drop for PlanetRuntime {
    /// Does not wait. Jobs that are still queued end without asking the surface again.
    fn drop(&mut self) {
        self.guard.close();
    }
}

impl fmt::Debug for PlanetRuntime {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PlanetRuntime")
            .field("globe", &self.globe)
            .field("stats", &self.stats)
            .field("paused", &self.paused)
            .finish_non_exhaustive()
    }
}

fn start(globe: &Globe, guard: &Arc<Guard>, workers: &Arc<ThreadPool>) -> App {
    let mut app = App::new();
    app.add_plugins((
        TaskPoolPlugin::default(),
        // Meshes only ever come from the workers. Whatever features the host has chosen, no directory is watched.
        AssetPlugin { watch_for_changes_override: Some(false), ..Default::default() },
        MeshPlugin,
        PlanetLodPlugin { globe: globe.clone(), relief: guard.clone(), workers: workers.clone() },
    ));
    app.finish();
    app.cleanup();
    app
}
