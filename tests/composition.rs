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
