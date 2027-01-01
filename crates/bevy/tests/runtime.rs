//! The windowless runtime shows the plugin's ground, refuses what it cannot use, and cleans up after itself.

use bevy_asset::Assets;
use bevy_math::{DVec3, UVec2, Vec2, Vec3};
use bevy_mesh::{Indices, Mesh, Mesh3d, VertexAttributeValues};
use bevy_transform::components::Transform;
use simivo_bevy::*;
use simivo_camera::{Camera, View};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering::SeqCst};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

#[path = "../examples/support/mod.rs"]
mod support;
use support::{RADIUS, Surface};

const LONG: Duration = Duration::from_secs(30);

/// Ground without features: the height of a direction, and what [`Relief::highest`] claims.
struct Ground<F>(F, f64);

impl<F: Fn(DVec3) -> f64 + Send + Sync + 'static> Relief for Ground<F> {
    fn height(&self, world: usize, dir: DVec3, _: f64) -> f64 {
        assert_eq!(world, 0);
        (self.0)(dir)
    }
    fn skin(&self, _: usize, _: DVec3, _: f64, _: f32, _: f64) -> Skin {
        Skin::default()
    }
    fn highest(&self, _: usize) -> f64 {
        self.1
    }
    fn litter(&self, _: usize, _: DVec3, _: f64, _: f64) -> Vec<Stone> {
        Vec::new()
    }
}

/// Looks straight down from this many radii.
fn above(distance: f64, size: [u32; 2]) -> View {
    let up = DVec3::new(0.8, 0.5, 0.3).normalize();
    let camera = Camera { pos: up * distance * RADIUS, forward: -up.as_vec3(), up: Vec3::Z, fov: 1.0, near: 0.1 };
    View::new(&camera, size, 0.0)
}

fn far() -> View {
    above(16.0, [1280, 720])
}

fn near() -> View {
    above(1.1, [1280, 720])
}

fn config() -> PlanetConfig {
    PlanetConfig { finest_level: 5, workers: PlanetWorkers::Threads(2), ..PlanetConfig::new(RADIUS, -100.0) }
}

fn planet(relief: impl Relief) -> PlanetRuntime {
    PlanetRuntime::new(config(), Arc::new(relief)).unwrap()
}

fn nodes(planet: &PlanetRuntime) -> Vec<Node> {
    planet.tiles().iter().map(|tile| tile.node).collect()
}

#[test]
fn the_ground_is_exactly_that_of_the_plugin() {
    let mut app = support::setup();
    let mut planet = planet(Surface);
    assert_eq!(planet.stats(), PlanetStats::default());
    assert!(planet.tiles().is_empty());
    for view in [far(), above(3.0, [1280, 720]), near(), far()] {
        let origin = view.eye.round() + DVec3::new(900.0, -40.0, 7.0);
        let frame = PlanetFrame { view, origin, ahead: DVec3::Z * 500.0 };
        let stats = planet.settle(frame, LONG).unwrap();

        app.insert_resource(PlanetView::from_view(&view, origin, frame.ahead));
        let start = Instant::now();
        loop {
            app.update();
            let lod = app.world().resource::<LodStats>();
            if lod.settled {
                assert_eq!(stats.visible_tiles, lod.visible);
                assert_eq!(stats.finest_level, lod.max_level);
                assert_eq!(stats.cached_tiles, lod.cached_meshes);
                break;
            }
            assert!(start.elapsed() < LONG, "{lod:?}");
            std::thread::sleep(Duration::from_millis(1));
        }

        let world = app.world_mut();
        let mut query = world.query::<(&PlanetTile, &Mesh3d, &Transform)>();
        let meshes = world.resource::<Assets<Mesh>>();
        let mut expected: BTreeMap<_, _> =
            query.iter(world).map(|(tile, mesh, at)| (tile.node, (tile, mesh, at))).collect();
        let tiles = planet.tiles();
        assert!(stats.visible_tiles > 0);
        assert_eq!(tiles.len(), stats.visible_tiles);
        assert!(tiles.is_sorted_by_key(|tile| tile.node));
        for tile in tiles {
            let (component, mesh, at) = expected.remove(&tile.node).expect("each tile once");
            assert_eq!(tile.centre, component.centre);
            assert_eq!(tile.offset, at.translation);
            let mesh = meshes.get(&mesh.0).unwrap();
            let same = |id, ours: &[[f32; 3]]| mesh.attribute(id).unwrap().as_float3().unwrap() == ours;
            assert!(same(Mesh::ATTRIBUTE_POSITION, tile.positions));
            assert!(same(Mesh::ATTRIBUTE_NORMAL, tile.normals));
            let colours = mesh.attribute(Mesh::ATTRIBUTE_COLOR);
            assert!(matches!(colours, Some(VertexAttributeValues::Float32x4(all)) if all == tile.colours));
            assert!(matches!(mesh.indices(), Some(Indices::U16(all)) if all == tile.indices));
        }
        assert!(expected.is_empty());
    }
}

#[test]
fn without_its_skirt_a_tile_is_the_surface_itself() {
    let mut planet = planet(Surface);
    planet.settle(near(), LONG).unwrap();
    for tile in planet.tiles() {
        let ground = tile.ground();
        let at = |i: u16| tile.centre + Vec3::from(ground.positions[usize::from(i)]).as_dvec3();
        for i in 0..ground.positions.len() as u16 {
            let (dir, radius) = at(i).normalize_and_length();
            assert!((radius - RADIUS - Surface.height(0, dir, 0.0)).abs() < 0.01);
        }
        for corners in ground.indices.chunks(3) {
            let [a, b, c] = [0, 1, 2].map(|k| at(corners[k]));
            assert!((b - a).cross(c - a).dot(a) > 0.0);
        }
        assert!(ground.positions.len() < tile.positions.len() && ground.indices.len() < tile.indices.len());
        assert_eq!((ground.normals.len(), ground.colours.len()), (ground.positions.len(), ground.positions.len()));
    }
}

#[test]
fn a_configuration_that_describes_no_planet_is_refused() {
    let refused = |config| PlanetRuntime::new(config, Arc::new(Surface)).unwrap_err();
    for radius in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(refused(PlanetConfig::new(radius, -100.0)), PlanetError::Radius(_)), "{radius}");
    }
    for lowest in [-RADIUS, 100.5, f64::NAN, f64::NEG_INFINITY] {
        assert!(matches!(refused(PlanetConfig::new(RADIUS, lowest)), PlanetError::Heights { .. }), "{lowest}");
    }
    for highest in [f64::NAN, f64::INFINITY] {
        let error = PlanetRuntime::new(config(), Arc::new(Ground(|_| 0.0, highest))).unwrap_err();
        assert!(matches!(error, PlanetError::Heights { .. }), "{highest}");
    }
    for finest_level in [0, 25] {
        assert_eq!(refused(PlanetConfig { finest_level, ..config() }), PlanetError::FinestLevel(finest_level));
    }
    for bad in [(DVec3::ZERO, 0.1), (DVec3::NAN, 0.1), (DVec3::X, -0.1), (DVec3::X, f64::NAN)] {
        let landmarks = vec![(DVec3::Y, 0.0), bad];
        assert_eq!(refused(PlanetConfig { landmarks, ..config() }), PlanetError::Landmark(1), "{bad:?}");
    }
    let workers = PlanetWorkers::Threads(0);
    assert!(matches!(refused(PlanetConfig { workers, ..config() }), PlanetError::Workers(_)));
}

#[test]
fn a_sea_covers_or_hides_the_ground_below_it() {
    let below = far().eye.normalize();
    let heights = |sea, landmarks| -> Vec<f64> {
        let config = PlanetConfig { lowest: -3000.0, sea, landmarks, ..config() };
        let mut planet = PlanetRuntime::new(config, Arc::new(Ground(|_| -3000.0, 0.0))).unwrap();
        planet.settle(far(), LONG).unwrap();
        planet.tiles().iter().map(|tile| (tile.centre.length() - RADIUS).round()).collect()
    };
    let all_at = |heights: &[f64], height: f64| !heights.is_empty() && heights.iter().all(|h| *h == height);
    let dry = heights(PlanetSea::None, vec![]);
    assert!(all_at(&dry, -3000.0));
    assert!(all_at(&heights(PlanetSea::Solid, vec![]), 0.0));
    assert!(heights(PlanetSea::Water, vec![]).is_empty());
    let islet = heights(PlanetSea::Water, vec![(below, 0.05)]);
    assert!(all_at(&islet, -3000.0) && islet.len() < dry.len());
}

#[test]
fn an_unusable_camera_is_an_error_and_changes_nothing() {
    let mut planet = planet(Surface);
    let stats = planet.settle(far(), LONG).unwrap();
    let shown = nodes(&planet);
    type Spoil = fn(&mut PlanetFrame);
    let faults: [(&str, Spoil); 16] = [
        ("no rows", |f| f.view.size.y = 0),
        ("no columns", |f| f.view.size.x = 0),
        ("eye", |f| f.view.eye.x = f64::NAN),
        ("centre of the planet", |f| f.view.eye = DVec3::ZERO),
        ("origin", |f| f.origin.y = f64::INFINITY),
        ("motion", |f| f.ahead.z = f64::NAN),
        ("huge eye", |f| f.view.eye.x = f64::MAX),
        ("huge motion", |f| f.ahead.y = f64::MAX),
        ("huge origin", |f| f.origin.z = f64::MAX),
        ("mirrored", |f| f.view.right = -f.view.right),
        ("long axis", |f| f.view.up *= 2.0),
        ("skew", |f| f.view.up = (f.view.up + f.view.right).normalize()),
        ("no axis", |f| f.view.forward = Vec3::NAN),
        ("no field of view", |f| f.view.tan.x = 0.0),
        ("half a turn", |f| f.view.tan = Vec2::splat(1e9)),
        ("undefined field of view", |f| f.view.tan.y = f32::NAN),
    ];
    for (name, spoil) in faults {
        let mut frame = PlanetFrame::from(near());
        spoil(&mut frame);
        assert!(matches!(planet.update(frame), Err(PlanetError::Frame(_))), "{name}");
        assert_eq!(planet.stats(), stats, "{name}");
        assert_eq!(nodes(&planet), shown, "{name}");
    }
    assert_eq!(planet.update(far()).unwrap(), PlanetStats { loaded_tiles: 0, ..stats });
}

#[test]
fn pixels_need_not_be_square() {
    let wide = above(1.1, [2560, 720]);
    let squeezed = View { size: UVec2::new(1280, 720), ..wide };
    let [narrow, wide, squeezed] = [&near(), &wide, &squeezed].map(|view| {
        let mut planet = planet(Surface);
        planet.settle(view, LONG).unwrap();
        nodes(&planet)
    });
    assert!(narrow.len() < wide.len());
    assert_eq!(wide, squeezed);
}

#[test]
fn a_pause_orders_nothing_and_follows_the_origin() {
    let asked = Arc::new(AtomicUsize::new(0));
    let count = asked.clone();
    let counted = move |_| {
        count.fetch_add(1, SeqCst);
        0.0
    };
    let mut planet = planet(Ground(counted, 100.0));
    let before = planet.settle(far(), LONG).unwrap();
    let (shown, work) = (nodes(&planet), asked.load(SeqCst));

    planet.pause();
    assert!(planet.is_paused());
    let mut frame = PlanetFrame { origin: DVec3::new(1e4, 2e4, -3e4), ..near().into() };
    // A minimized window has nothing to say about the picture.
    frame.view.size = UVec2::ZERO;
    for _ in 0..20 {
        let held = PlanetStats { settled: false, loaded_tiles: 0, ..before };
        assert_eq!(planet.update(frame).unwrap(), held);
    }
    assert_eq!(asked.load(SeqCst), work);
    assert_eq!(nodes(&planet), shown);
    assert!(planet.tiles().iter().all(|tile| tile.offset == (tile.centre - frame.origin).as_vec3()));
    assert_eq!(planet.settle(near(), LONG), Err(PlanetError::Paused));
    frame.origin.x = f64::NAN;
    assert!(matches!(planet.update(frame), Err(PlanetError::Frame(_))));

    planet.resume();
    assert!(!planet.stats().settled, "nothing is known about the new camera yet");
    let after = planet.settle(near(), LONG).unwrap();
    assert!(after.finest_level > before.finest_level);
    assert!(asked.load(SeqCst) > work);
}

#[test]
fn clearing_releases_the_ground_and_a_new_start_finds_the_same() {
    let mut planet = planet(Surface);
    let before = planet.settle(near(), LONG).unwrap();
    let shown = nodes(&planet);
    planet.clear();
    assert_eq!(planet.stats(), PlanetStats::default());
    assert!(planet.tiles().is_empty());
    // Once more while the workers are busy: what they still deliver belongs to nobody.
    planet.update(near()).unwrap();
    planet.pause();
    planet.clear();
    assert_eq!(planet.stats(), PlanetStats::default());
    assert!(planet.is_paused());
    planet.resume();
    let after = planet.settle(near(), LONG).unwrap();
    assert_eq!(after.visible_tiles, before.visible_tiles);
    assert_eq!(after.finest_level, before.finest_level);
    assert_eq!(after.cached_tiles, before.cached_tiles);
    assert_eq!(nodes(&planet), shown);
}

#[test]
fn dropping_a_busy_runtime_lets_go_of_the_surface_and_spares_a_shared_pool() {
    let asked = Arc::new(AtomicUsize::new(0));
    let count = asked.clone();
    // All six faces would take a quarter of a minute.
    let slow = move |_| {
        count.fetch_add(1, SeqCst);
        std::thread::sleep(Duration::from_millis(2));
        0.0
    };
    let relief = Arc::new(Ground(slow, 100.0));
    let pool = Arc::new(rayon::ThreadPoolBuilder::new().num_threads(2).build().unwrap());
    let config = PlanetConfig { workers: PlanetWorkers::Shared(pool.clone()), ..config() };
    let mut planet = PlanetRuntime::new(config, relief.clone()).unwrap();
    planet.update(near()).unwrap();
    let waiting = Instant::now();
    while asked.load(SeqCst) == 0 {
        assert!(waiting.elapsed() < LONG, "terrain workers never started");
        std::thread::yield_now();
    }
    drop(planet);
    let asked_before = asked.load(SeqCst);
    let start = Instant::now();
    while Arc::strong_count(&relief) > 1 {
        assert!(start.elapsed() < LONG);
        std::thread::sleep(Duration::from_millis(1));
    }
    assert!(asked.load(SeqCst) <= asked_before + 2, "one question for each thread can be on its way");
    assert_eq!(Arc::strong_count(&pool), 1);
    assert_eq!(pool.install(rayon::current_num_threads), 2);
}

#[test]
fn a_surface_that_fails_is_reported_and_may_try_again() {
    let pool = Arc::new(rayon::ThreadPoolBuilder::new().num_threads(2).build().unwrap());
    type Height = fn() -> f64;
    let failures: [(Height, &str); 2] = [(|| panic!("no data here"), "no data here"), (|| f64::NAN, "NaN at")];
    for (fail, why) in failures {
        // On a pool without a panic handler the process would end here.
        for workers in [PlanetWorkers::Threads(2), PlanetWorkers::Shared(pool.clone())] {
            let broken = Arc::new(AtomicBool::new(true));
            let state = broken.clone();
            let relief = Ground(move |_| if state.load(SeqCst) { fail() } else { 0.0 }, 100.0);
            let mut planet = PlanetRuntime::new(PlanetConfig { workers, ..config() }, Arc::new(relief)).unwrap();
            let error = planet.settle(near(), LONG).unwrap_err();
            assert!(matches!(&error, PlanetError::Relief(text) if text.contains(why)), "{error}");
            let held = planet.stats();
            assert!(!held.settled);
            // What the other jobs deliver now is worthless and stays out, pause or no pause.
            for i in 0..20 {
                if i == 10 {
                    planet.pause();
                }
                std::thread::sleep(Duration::from_millis(1));
                assert_eq!(planet.update(near()).as_ref(), Err(&error));
            }
            assert_eq!(planet.stats().cached_tiles, held.cached_tiles);
            planet.resume();
            broken.store(false, SeqCst);
            planet.clear();
            assert!(planet.settle(near(), LONG).unwrap().visible_tiles > 0);
        }
    }
}

#[test]
fn settling_gives_up_in_time_and_can_go_on() {
    let gate = Arc::new((Mutex::new(false), Condvar::new()));
    let workers = gate.clone();
    let wait = move |_| {
        let _open = workers.1.wait_while(workers.0.lock().unwrap(), |open| !*open).unwrap();
        0.0
    };
    let mut planet = planet(Ground(wait, 100.0));
    let late = planet.settle(far(), Duration::from_millis(20));
    assert_eq!(late, Err(PlanetError::Timeout(PlanetStats::default())));
    *gate.0.lock().unwrap() = true;
    gate.1.notify_all();
    assert!(planet.settle(far(), LONG).unwrap().settled);
}

#[test]
fn planets_in_one_process_do_not_mix() {
    let mut small = planet(Surface);
    let mut large = PlanetRuntime::new(PlanetConfig { radius: 2.0 * RADIUS, ..config() }, Arc::new(Surface)).unwrap();
    small.update(far()).unwrap();
    large.update(far()).unwrap();
    small.settle(far(), LONG).unwrap();
    large.settle(far(), LONG).unwrap();
    let on = |planet: &PlanetRuntime, radius: f64| {
        let tiles = planet.tiles();
        !tiles.is_empty() && tiles.iter().all(|tile| (tile.centre.length() - radius).abs() <= 100.0)
    };
    assert!(on(&small, RADIUS) && on(&large, 2.0 * RADIUS));
    drop(small);
    let stats = large.settle(above(2.2, [1280, 720]), LONG).unwrap();
    assert!(stats.finest_level > 1 && on(&large, 2.0 * RADIUS));
}
