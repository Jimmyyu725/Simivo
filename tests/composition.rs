//! Exercise the host-facing path even when every backend is disabled.
use simivo::prelude::*;
use std::time::Duration;

#[test]
fn replay_and_split_frames_produce_the_same_camera_relative_orbit() {
    // At this distance, converting the absolute positions to f32 would erase the orbit.
    let origin = DVec3::splat(1.0e12);
    let view = CameraRig::from_axes(origin, DVec3::X, DVec3::Z).unwrap().frame([1280, 720], 0.0).unwrap();
    let orbit = Orbit::from_state(1.0e7, DVec3::X * 1000.0, DVec3::Y * 100.0, 0.0).unwrap();
    let quarter = Duration::from_secs_f64(orbit.period().unwrap() / 4.0);
    let schedule = || {
        let mut sim = Schedule::new(quarter, 4).unwrap();
        sim.add_module(move |points: &mut Vec<Vec3>, tick: Tick| {
            let t = tick.step.as_secs_f64() * tick.index as f64;
            points.push(view.relative(origin + orbit.position(t).unwrap()));
        });
        sim
    };

    let mut frames = schedule();
    let mut visible = Vec::new();
    let half = quarter / 2;
    frames.advance(&mut visible, quarter + half).unwrap();
    frames.advance(&mut visible, quarter * 3 - half).unwrap();
    let mut replay = Vec::new();
    schedule().run_ticks(&mut replay, 4).unwrap();

    assert_eq!(visible.len(), 4);
    assert_eq!(visible, replay);
    for (position, axis) in visible.iter().zip([Vec3::Y, Vec3::NEG_X, Vec3::NEG_Y, Vec3::X]) {
        assert!(position.distance(axis * 1000.0) < 0.001);
    }
}

#[cfg(feature = "bevy")]
mod streaming {
    use super::*;
    use std::sync::Arc;

    struct Surface {
        highest: fn() -> f64,
    }

    impl Relief for Surface {
        fn height(&self, _: usize, _: DVec3, _: f64) -> f64 {
            0.0
        }
        fn skin(&self, _: usize, _: DVec3, _: f64, _: f32, _: f64) -> Skin {
            Skin::default()
        }
        fn highest(&self, _: usize) -> f64 {
            (self.highest)()
        }
        fn litter(&self, _: usize, _: DVec3, _: f64, _: f64) -> Vec<Stone> {
            Vec::new()
        }
    }

    #[test]
    fn surface_setup_failures_are_reported_before_starting_workers() {
        let surface = Surface { highest: || panic!("no surface metadata") };
        let error = PlanetRuntime::new(PlanetConfig::new(10_000.0, 0.0), Arc::new(surface)).unwrap_err();
        assert_eq!(error, PlanetError::Relief("no surface metadata".into()));
    }

    #[test]
    fn the_planet_uses_the_native_cameras_origin_after_simulation() {
        let orbit = Orbit::circular(1.0e7, 30_000.0, 0.0, 0.0).unwrap();
        let mut pose = orbit.state(0.0).unwrap();
        let mut sim = Schedule::new(Duration::from_secs(1), 4).unwrap();
        sim.add_module(move |pose: &mut OrbitState, tick: Tick| {
            *pose = orbit.state(tick.index as f64 * tick.step.as_secs_f64()).unwrap();
        });
        sim.run_ticks(&mut pose, 2).unwrap();

        let origin = pose.position + DVec3::Z * 300.0;
        let camera = CameraRig::nadir(&pose, DVec3::ZERO)
            .unwrap()
            .with_floating_origin(origin)
            .unwrap()
            .frame([640, 360], pose.time)
            .unwrap();
        let frame = PlanetFrame::from(&camera);
        assert_eq!(frame.origin, origin);
        assert_eq!(frame.ahead, DVec3::ZERO);
        let surface = Surface { highest: || 0.0 };
        let mut planet = PlanetRuntime::new(PlanetConfig::new(10_000.0, 0.0), Arc::new(surface)).unwrap();
        let stats = planet.settle(camera, Duration::from_secs(30)).unwrap();
        assert!(stats.settled && stats.visible_tiles > 0);
        let tiles = planet.tiles();
        assert_eq!(tiles.len(), stats.visible_tiles);
        for tile in tiles {
            assert_eq!(tile.offset, camera.rebase(tile.centre));
            assert!(!tile.ground().indices.is_empty());
        }
        planet.clear();
        assert!(planet.tiles().is_empty());
        assert_eq!(sim.completed_ticks(), 2);
    }
}
