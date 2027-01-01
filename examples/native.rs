//! End-to-end native Simivo workflow using only the `simivo` crate (no Bevy or direct `glam`).
//!
//! Demonstrates:
//! - Planning a direct Lambert lunar transfer and verifying the impulsive departure burn.
//! - Detecting sphere-of-influence entry (`first_entry`) and encounter geometry (`find_encounter`).
//! - Solving a hyperbolic escape trajectory and verifying its asymptotic excess speed.
//! - Tracking the transfer with a validated double-precision large-world camera, screen projection,
//!   picking ray round-trip, and solar-system-scale floating-origin rebasing.

use simivo::prelude::*;

fn run_mission() {
    // Synthetic two-body planetary system (circular speed 2,600 m/s at 900 km).
    let planet_mu = 6.084e12;
    let planet_radius = 600_000.0;
    let moon_radius = 150_000.0;
    let moon_mu = 9.0e10;
    let moon_soi = 2.64e6;

    // 1. Construct parking orbit and moon orbit with validated high-level constructors.
    let parking = Orbit::circular(planet_mu, 900_000.0, 0.0, 0.0).expect("valid parking orbit");
    let moon = Orbit::circular(planet_mu, 1.44e7, 2.5, 0.0).expect("valid moon orbit");

    // 2. Plan a direct Lambert transfer departing at t = 0 s and arriving at t = 32,000 s.
    let t_depart = 0.0;
    let t_arrive = 32_000.0;
    let transfer = parking.transfer_to(&moon, t_depart, t_arrive, DVec3::Z).expect("direct lunar transfer");
    let dep_dv = transfer.departure_delta_v.expect("departure delta-v");
    let total_dv = transfer.total_delta_v().expect("total delta-v");

    // Apply the computed burn via Maneuver and verify the post-burn orbit hits the moon's position.
    let flown = parking.apply_maneuver(t_depart, Maneuver::inertial(dep_dv)).expect("post-burn orbit");
    let arrival_ship = flown.state(t_arrive).expect("arrival ship state");
    let arrival_moon = moon.state(t_arrive).expect("arrival moon state");
    let arrival_error_m = arrival_ship.distance_to(&arrival_moon);
    assert!(arrival_error_m < 1.0, "expected < 1 m arrival miss, got {arrival_error_m:.3} m");

    // 3. Detect SOI entry using both the adaptive no-miss entry solver and encounter refinement.
    let entry = flown.first_entry(&moon, moon_soi, t_depart, 60_000.0).expect("SOI entry search");
    let Entry::At(t_entry) = entry else {
        panic!("expected SOI entry, got {entry:?}");
    };
    let encounter = flown.find_encounter(&moon, moon_mu, moon_soi, t_depart, 60_000.0, 120).expect("encounter search");
    assert!(encounter.hits());
    let entry_sep = flown.state(t_entry).unwrap().distance_to(&moon.state(t_entry).unwrap());
    assert!((entry_sep - moon_soi).abs() < 1.0);

    // 4. Solve a hyperbolic escape trajectory from the parking orbit.
    let escape_excess = dvec3(300.0, 700.0, 50.0);
    let escape = parking.escape(t_depart, escape_excess).expect("hyperbolic escape");
    assert!(!escape.orbit.is_closed());
    let far_speed = escape.orbit.state(1.0e9).unwrap().speed();
    assert!((far_speed - escape_excess.length()).abs() / escape_excess.length() < 1e-2);

    // 5. Observe the spacecraft and moon along the transfer with a validated large-world camera.
    let viewport = [1280, 720];
    let sample_times = [0.0, t_entry * 0.5, t_entry, t_arrive - 600.0];
    println!(
        "Transfer: depart_dv={:.1} m/s  total_dv={:.1} m/s  SOI_entry={:.1} s  arrival_miss={:.4} m  escape_e={:.3}",
        transfer.departure_burn_speed().unwrap(),
        total_dv,
        t_entry,
        arrival_error_m,
        escape.eccentricity,
    );

    for t in sample_times {
        let ship = flown.state(t).expect("ship state");
        let target_moon = moon.state(t).expect("moon state");

        // Chase camera 15 m outward and 60 m behind the spacecraft in its own (R, N, P) frame.
        let origin = FloatingOrigin::snapped(ship.position, 1024.0).expect("snapped origin");
        let chase = CameraRig::chasing(&ship, dvec3(15.0, 0.0, -60.0))
            .expect("chase rig")
            .with_vertical_fov_deg(55.0)
            .expect("valid fov")
            .with_origin(origin)
            .frame(viewport, t)
            .expect("chase frame");

        let ship_proj = chase.project_state(&ship).expect("spacecraft in front of chase camera");
        assert!(ship_proj.in_viewport);
        let pick_ray = chase.ray(ship_proj.screen).expect("valid picking ray");
        let (along, miss_m) = pick_ray.closest_approach_to(ship.position).expect("ray approach");
        assert!(along > 0.0 && miss_m < 1e-3, "picking miss {miss_m} m");

        // Nadir camera from the spacecraft looking toward the central planet.
        let nadir = CameraRig::nadir(&ship, DVec3::ZERO).expect("nadir rig").frame(viewport, t).expect("nadir frame");
        let planet_visible = nadir.sees_sphere(DVec3::ZERO, planet_radius as f32);
        let planet_share = nadir.sphere_height_share(DVec3::ZERO, planet_radius as f32);
        assert!(planet_visible && planet_share > 0.0);

        // Tracking camera from the spacecraft looking toward the destination moon.
        let tracker = CameraRig::tracking(&ship, target_moon.position, DVec3::Z)
            .expect("tracking rig")
            .frame(viewport, t)
            .expect("tracking frame");
        let moon_proj = tracker.project_state(&target_moon).expect("moon in front of tracker");
        let moon_px = tracker.pixel_span(2.0 * moon_radius, moon_proj.depth).expect("angular size in pixels");
        assert!(moon_proj.in_viewport && moon_px > 0.0);

        println!(
            "t={t:7.1} s  r={:7.1} km  ship_px=({:6.1},{:5.1})  planet_h={:.3}  moon_dist={:7.1} km  moon_diam={:5.1} px",
            ship.radius() * 1e-3,
            ship_proj.screen.x,
            ship_proj.screen.y,
            planet_share,
            moon_proj.depth * 1e-3,
            moon_px,
        );
    }

    // 6. Verify solar-system-scale floating-origin precision (100 million km from world origin).
    let deep_space = dvec3(1.0e11, -3.5e10, 4.2e9);
    let beacon = deep_space + dvec3(0.0, 42.0, 1.5);
    let deep_origin = FloatingOrigin::new(deep_space).expect("deep origin");
    let deep_frame = CameraRig::look_at(deep_space, beacon, DVec3::Z)
        .expect("deep space rig")
        .with_origin(deep_origin)
        .frame(viewport, 1234.5)
        .expect("deep space frame");
    let local_beacon = deep_frame.rebase(beacon);
    let reconstructed = deep_origin.to_world(local_beacon);
    assert!((reconstructed - beacon).length() < 1e-5);
    let beacon_proj = deep_frame.project(beacon).expect("beacon projected");
    let beacon_ray = deep_frame.ray(beacon_proj.screen).expect("beacon ray");
    let (_, deep_miss) = beacon_ray.closest_approach_to(beacon).expect("deep ray approach");
    assert!(deep_miss < 1e-4, "expected sub-millimetre deep-space ray accuracy, got {deep_miss} m");
    println!("Deep-space check at {:.2e} m: rebased={local_beacon:?}  ray_miss={deep_miss:.2e} m", deep_space.length(),);
}

fn main() {
    run_mission();
}

#[test]
fn native_mission_example_succeeds() {
    run_mission();
}
