//! A planet without a window, a graphics device or a line of ECS code.
//!
//! The camera drops from orbit to the hills, and every stop waits for its ground. Then the tile below is measured, a
//! pause holds the picture, and everything is released.

use simivo_bevy::math::{DVec3, Vec3};
use simivo_bevy::{PlanetConfig, PlanetError, PlanetFrame, PlanetRuntime, Relief, Skin, Stone};
use simivo_camera::{Camera, View};
use std::{f64::consts::TAU, sync::Arc, time::Duration};

const RADIUS: f64 = 300_000.0;
/// The direction of the place that the camera drops to.
const SITE: DVec3 = DVec3::new(0.6, 0.0, 0.8);
const PATIENCE: Duration = Duration::from_secs(60);

/// Waves along the three axes: their lengths and heights in metres.
struct Hills([(f64, f64); 3]);

impl Relief for Hills {
    fn height(&self, _world: usize, dir: DVec3, step: f64) -> f64 {
        let wave = |&(length, high): &(f64, f64)| {
            let turn = dir * (TAU * RADIUS / length);
            // Points that are `step` apart cannot show much shorter waves.
            if length < 4.0 * step { 0.0 } else { high * turn.x.cos() * turn.y.cos() * turn.z.cos() }
        };
        self.0.iter().map(wave).sum()
    }

    fn skin(&self, _world: usize, _dir: DVec3, _height: f64, slope: f32, _step: f64) -> Skin {
        let colour = if slope > 20.0 { [0.35, 0.32, 0.30] } else { [0.20, 0.35, 0.12] };
        Skin { colour, ..Default::default() }
    }

    fn highest(&self, _world: usize) -> f64 {
        self.0.iter().map(|(_, high)| high).sum()
    }

    fn litter(&self, _world: usize, _dir: DVec3, _reach: f64, _least: f64) -> Vec<Stone> {
        Vec::new()
    }
}

fn down_from(altitude: f64) -> View {
    let camera = Camera { pos: SITE * (RADIUS + altitude), forward: -SITE.as_vec3(), up: Vec3::Y, fov: 1.0, near: 0.1 };
    View::new(&camera, [1280, 720], 0.0)
}

fn main() -> Result<(), PlanetError> {
    let hills = Arc::new(Hills([(90_000.0, 1_500.0), (15_000.0, 400.0), (2_500.0, 80.0)]));
    let config = PlanetConfig { finest_level: 10, ..PlanetConfig::new(RADIUS, -hills.highest(0)) };
    let mut planet = PlanetRuntime::new(config, hills.clone())?;

    for altitude in [1_000_000.0, 100_000.0, 10_000.0, 3_000.0] {
        // A falling camera: what it will see half a kilometre further down is loaded as well.
        let frame = PlanetFrame { ahead: SITE * -500.0, ..down_from(altitude).into() };
        let stats = planet.settle(frame, PATIENCE)?;
        println!(
            "{:>4} km: {:>3} tiles in sight, finest level {:>2}, {:>4} in memory",
            altitude / 1000.0,
            stats.visible_tiles,
            stats.finest_level,
            stats.cached_tiles
        );
    }

    let tiles = planet.tiles();
    let below = tiles.iter().find(|tile| tile.node.holds(SITE)).expect("ground below the camera");
    let points = below.ground().positions.iter().map(|at| below.centre + Vec3::from(*at).as_dvec3());
    let nearest = points.max_by(|a, b| a.normalize().dot(SITE).total_cmp(&b.normalize().dot(SITE))).unwrap();
    let (mesh, formula) = (nearest.length() - RADIUS, hills.height(0, nearest.normalize(), 0.0));
    println!("ground below: {mesh:.2} m in the mesh, {formula:.2} m by the formula");
    assert!((mesh - formula).abs() < 0.1);

    let shown = tiles.len();
    planet.pause();
    assert_eq!(planet.update(down_from(1_000_000.0))?.visible_tiles, shown);
    planet.resume();
    planet.clear();
    assert!(planet.tiles().is_empty());
    println!("paused with {shown} tiles, then released them");
    Ok(())
}

#[test]
fn the_descent_ends_on_the_ground() {
    main().unwrap();
}
