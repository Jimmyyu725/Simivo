//! Integration tests for the unified Simivo native API (`prelude`, `math`, `orbit`, `camera`).
//!
//! These tests intentionally import ONLY from `simivo` (never `glam` or `bevy`) to verify that a
//! single-dependency consumer can construct orbits, solve transfers and encounters, position
//! large-world cameras, project/unproject coordinates, and handle invalid or extreme inputs cleanly.

use simivo::camera::{
    Camera, CameraError, DEFAULT_NEAR, DEFAULT_VERTICAL_FOV, MAX_ORBIT_ELEVATION, MAX_VERTICAL_FOV, MIN_NEAR,
    MIN_VERTICAL_FOV, view::CLOCK_WRAP,
};
use simivo::math::{self, DAffine3, DMat3, DQuat, DVec2, DVec3, FloatingOrigin, Mat4, Quat, Vec3, dvec3, vec2};
use simivo::orbit::{
    self, BurnAxes, Conic, Elements, Entry, EscapeTrajectory, Maneuver, Orbit, OrbitError, OrbitState, Transfer,
    circular_speed, eccentric_anomaly, escape_velocity, find_encounter, first_entry, golden_min, hyperbolic_anomaly,
    lambert, nelder_mead, newton, unit,
};
use simivo::planet;
use simivo::prelude::*;
use std::f64::consts::{FRAC_PI_2, PI};

// Synthetic central gravitational parameter (circular speed 2,600 m/s at 900 km).
const MU: f64 = 6.084e12;

// ============================================================================
// Backward compatibility & prelude surface
// ============================================================================

#[test]
fn legacy_module_paths_and_prelude_remain_compatible() {
    // Low-level simivo::orbit exports still work unchanged.
    assert!((eccentric_anomaly(1.25, 0.0) - 1.25).abs() < 1e-12);
    assert!(hyperbolic_anomaly(1.0, 1.5).is_finite());
    assert!((circular_speed(MU, 9.0e5) - 2600.0).abs() < 1e-9);
    assert_eq!(unit(DVec3::ZERO), DVec3::ZERO);
    assert!((golden_min(|x| (x - 3.0).powi(2), 0.0, 5.0, 1e-7) - 3.0).abs() < 1e-6);
    let (root, _) = newton(|u| Some(vec![u[0] - 2.0]), &[0.0], &[1e-5], 1e-9, 10).unwrap();
    assert!((root[0] - 2.0).abs() < 1e-7);
    let (min_pt, _) = nelder_mead(|u| (u[0] - 1.0).powi(2), &[0.0], &[0.5], 80);
    assert!((min_pt[0] - 1.0).abs() < 1e-3);

    // Low-level simivo::camera exports still work unchanged.
    assert_eq!(CLOCK_WRAP, 4096.0);
    let raw_cam = Camera { pos: dvec3(1000.0, 0.0, 0.0), forward: Vec3::NEG_X, up: Vec3::Z, fov: 1.0, near: 0.1 };
    let view = View::new(&raw_cam, [640, 480], 10.0);
    let lens = Lens { camera: raw_cam, size: vec2(640.0, 480.0) };
    assert!(lens.project(DVec3::ZERO).is_some());
    assert_eq!(view.size, UVec2::new(640, 480));

    // Low-level simivo::planet exports still work unchanged.
    let dir = planet::direction(30.0, 60.0);
    let (lat, lon) = planet::lat_lon(dir);
    assert!((lat - 30.0).abs() < 1e-9 && (lon - 60.0).abs() < 1e-9);
    let globe = Globe { radius: 600_000.0, finest: Globe::finest_for(600_000.0), ..Default::default() };
    assert!(globe.finest >= 1);

    // Low-level orbit functions remain reachable via simivo::orbit.
    let r1 = dvec3(9.0e5, 0.0, 0.0);
    let r2 = dvec3(0.0, 1.5e6, 0.0);
    let (v1, _) = lambert(MU, r1, r2, 3_000.0, DVec3::Z).unwrap();
    let ship = Conic::from_state(MU, r1, v1, 0.0).unwrap();
    let moon = Conic::from_state(MU, dvec3(1.44e7, 0.0, 0.0), dvec3(0.0, 650.0, 0.0), 0.0).unwrap();
    let _ = find_encounter(&ship, &moon, 9.0e10, 2.64e6, 0.0, 3_000.0, 10);
    let _ = first_entry(&ship, &moon, 2.64e6, 0.0, 3_000.0);
    assert!(escape_velocity(MU, r1, dvec3(0.0, 500.0, 0.0)).is_some());
    let _ = BurnAxes::at(r1, v1);
    let _ = Elements { sma: 1e6, ecc: 0.1, inc_deg: 0.0, lan_deg: 0.0, argpe_deg: 0.0, mean: 0.0, epoch: 0.0 };

    // Extra math types exposed by simivo::math work without direct glam dependency.
    let _ = (DAffine3::IDENTITY, DMat3::IDENTITY, DQuat::IDENTITY, DVec2::ONE, Mat4::IDENTITY, Quat::IDENTITY);
    let _ = orbit::circular_speed(MU, 9.0e5);
}

// ============================================================================
// simivo::math and FloatingOrigin precision & boundaries
// ============================================================================

#[test]
fn floating_origin_preserves_precision_at_interplanetary_distances() {
    let origin_pos = dvec3(1.5e11, -7.2e10, 2.1e9);
    let offset = dvec3(12.345, -67.89, 0.125);
    let world_pt = origin_pos + offset;

    // Naive f32 loses thousands of metres at 1.5e11 m.
    let naive_err = (world_pt.as_vec3().as_dvec3() - origin_pos.as_vec3().as_dvec3() - offset).length();
    assert!(naive_err > 10.0, "expected large naive f32 cancellation, got {naive_err}");

    // FloatingOrigin rebasing preserves sub-millimetre fidelity.
    let origin = FloatingOrigin::new(origin_pos).unwrap();
    let local = origin.rebase(world_pt);
    assert!((local.as_dvec3() - offset).length() < 1e-4);
    assert!((origin.to_world(local) - world_pt).length() < 1e-4);
    assert_eq!(math::rebase(world_pt, origin_pos), local);
    assert!((origin.rebase_dvec3(world_pt) - offset).length() < 1e-5);
    assert!((origin.distance_to(world_pt) - offset.length()).abs() < 1e-5);
}

#[test]
fn floating_origin_snapping_hysteresis_and_invalid_inputs() {
    assert!(FloatingOrigin::new(dvec3(f64::NAN, 0.0, 0.0)).is_none());
    assert!(FloatingOrigin::new(dvec3(0.0, f64::INFINITY, 0.0)).is_none());
    assert!(FloatingOrigin::snapped(DVec3::ZERO, 0.0).is_none());
    assert!(FloatingOrigin::snapped(DVec3::ZERO, -10.0).is_none());
    assert!(FloatingOrigin::snapped(DVec3::ZERO, f64::NAN).is_none());
    assert!(FloatingOrigin::snapped(dvec3(1e308, 0.0, 0.0), 1e-10).is_none());

    let mut origin = FloatingOrigin::snapped(dvec3(1050.0, -2030.0, 499.0), 1024.0).unwrap();
    assert_eq!(origin.position(), dvec3(1024.0, -2048.0, 0.0));

    // Within threshold: no recenter.
    assert!(!origin.needs_recenter(origin.position() + dvec3(100.0, 0.0, 0.0), 500.0));
    assert!(!origin.recenter_if_needed(origin.position() + dvec3(100.0, 0.0, 0.0), 500.0));

    // Invalid focus or threshold never mutates origin.
    assert!(!origin.recenter_if_needed(dvec3(f64::NAN, 0.0, 0.0), 10.0));
    assert!(!origin.recenter_if_needed(dvec3(9999.0, 0.0, 0.0), -1.0));
    assert!(!origin.recenter_if_needed(dvec3(9999.0, 0.0, 0.0), f64::INFINITY));
    assert_eq!(origin.position(), dvec3(1024.0, -2048.0, 0.0));

    // Beyond threshold: snaps cleanly.
    assert!(origin.recenter_snapped_if_needed(dvec3(4100.0, -2000.0, 0.0), 500.0, 1024.0));
    assert_eq!(origin.position(), dvec3(4096.0, -2048.0, 0.0));

    // Exact recenter beyond threshold.
    let target = dvec3(6000.0, -2048.0, 12.0);
    assert!(origin.recenter_if_needed(target, 500.0));
    assert_eq!(origin.position(), target);
}

// ============================================================================
// Orbit construction, propagation, maneuvers, transfers, escapes & encounters
// ============================================================================

#[test]
fn orbit_constructors_round_trip_and_conservation() {
    // Circular inclined orbit.
    let circ = Orbit::circular(MU, 9.0e5, 35.0, 10.0).unwrap();
    assert!(circ.is_closed());
    assert!((circ.periapsis() - 9.0e5).abs() < 1e-4);
    assert!((circ.apoapsis().unwrap() - 9.0e5).abs() < 1e-4);
    assert!((circ.inclination_deg() - 35.0).abs() < 1e-9);
    let period = circ.period().unwrap();
    let s0 = circ.state(10.0).unwrap();
    let s_later = circ.state(10.0 + period * 1.0e5).unwrap();
    assert!((s_later.position - s0.position).length() < 1.0);
    assert!((s_later.specific_energy(MU).unwrap() - circ.specific_energy()).abs() < 1e-3);

    // Elliptic orbit from apsides.
    let ell = Orbit::from_apsides(MU, 8.0e5, 2.4e6, 90.0, 0.0).unwrap();
    assert!((ell.periapsis() - 8.0e5).abs() < 1e-3);
    assert!((ell.apoapsis().unwrap() - 2.4e6).abs() < 1e-3);
    assert!((ell.inclination_deg() - 90.0).abs() < 1e-9);

    // Round-trip through Elements and Conic.
    let from_el = Orbit::from_elements(MU, &ell.elements()).unwrap();
    let from_conic = Orbit::try_from(*ell.conic()).unwrap();
    for t in [0.0, 500.0, 2500.0] {
        assert!((ell.position(t).unwrap() - from_el.position(t).unwrap()).length() < 1e-3);
        assert!((ell.position(t).unwrap() - from_conic.position(t).unwrap()).length() < 1e-9);
    }

    // Near-parabolic bound ellipse and exact parabolic escape.
    let v_parabolic = (2.0 * MU / 9.0e5).sqrt();
    let parabola = Orbit::from_state(MU, dvec3(9.0e5, 0.0, 0.0), dvec3(0.0, v_parabolic, 0.0), 0.0).unwrap();
    assert!(!parabola.is_closed());
    assert!(parabola.apoapsis().is_none());
    assert!(parabola.period().is_none());
    assert!(parabola.specific_energy().abs() < 1e-3);
    assert!(parabola.state(1.0e8).unwrap().radius() > 9.0e5);

    // True anomaly & radius crossing queries.
    let r_mid = 1.6e6;
    let t_up = ell.time_rising_through(r_mid, 0.0).unwrap().unwrap();
    let t_dn = ell.time_falling_through(r_mid, 0.0).unwrap().unwrap();
    assert!(t_up < t_dn);
    assert!((ell.position(t_up).unwrap().length() - r_mid).abs() < 1e-3);
    assert!(ell.state(t_up).unwrap().radial_speed() > 0.0);
    assert!(ell.state(t_dn).unwrap().radial_speed() < 0.0);
    let t_apo = ell.time_of_apoapsis(0.0).unwrap().unwrap();
    assert!((ell.position(t_apo).unwrap().length() - ell.apoapsis().unwrap()).abs() < 1e-3);
    let nu = ell.true_anomaly(t_up).unwrap();
    assert!((ell.position_at_true_anomaly(nu).unwrap() - ell.position(t_up).unwrap()).length() < 1e-3);
    let t_back = ell.time_at_true_anomaly(nu, 0.0).unwrap().unwrap();
    assert!((t_back - t_up).abs() < 1e-6);

    // Sampling preserves exact endpoints and handles degenerate start == end.
    let samples = ell.sample_interval(100.0, 500.0, 9).unwrap();
    assert_eq!(samples.len(), 9);
    assert_eq!(samples.first().unwrap().time, 100.0);
    assert_eq!(samples.last().unwrap().time, 500.0);
    assert!(samples.windows(2).all(|w| w[1].time > w[0].time));
    let flat = ell.sample_interval(42.0, 42.0, 3).unwrap();
    assert!(flat.iter().all(|s| s.time == 42.0));
}

#[test]
fn maneuvers_hohmann_transfers_escapes_and_encounters() {
    // Classic Hohmann transfer via two prograde maneuvers.
    let r1 = 9.0e5;
    let r2 = 2.7e6;
    let low = Orbit::circular(MU, r1, 0.0, 0.0).unwrap();
    let v_circ1 = circular_speed(MU, r1);
    let v_trans_peri = (MU * (2.0 / r1 - 2.0 / (r1 + r2))).sqrt();
    let transfer_orbit = low.apply_maneuver(0.0, Maneuver::prograde(v_trans_peri - v_circ1)).unwrap();
    assert!((transfer_orbit.periapsis() - r1).abs() < 1e-3);
    assert!((transfer_orbit.apoapsis().unwrap() - r2).abs() < 1e-2);

    let t_apo = transfer_orbit.time_of_apoapsis(0.0).unwrap().unwrap();
    let v_trans_apo = transfer_orbit.velocity(t_apo).unwrap().length();
    let v_circ2 = circular_speed(MU, r2);
    let high = transfer_orbit.apply_maneuver(t_apo, Maneuver::prograde(v_circ2 - v_trans_apo)).unwrap();
    assert!(high.eccentricity() < 1e-7);
    assert!((high.periapsis() - r2).abs() < 1.0);

    // Normal maneuver tilts inclination while preserving position at burn epoch.
    let tilted = low.apply_maneuver(100.0, Maneuver::normal(500.0)).unwrap();
    assert!(tilted.inclination_deg() > 5.0);
    assert!((tilted.position(100.0).unwrap() - low.position(100.0).unwrap()).length() < 1e-5);

    // Direct Lambert transfer and encounter detection against a moon.
    let moon = Orbit::circular(MU, 1.44e7, 0.0, 0.0).unwrap();
    let transfer = Transfer::between_orbits(&low, &moon, 0.0, 32_000.0, DVec3::Z).unwrap();
    assert!(transfer.time_of_flight() == 32_000.0);
    assert!(transfer.total_delta_v().unwrap() > 0.0);
    assert!((transfer.orbit.position(32_000.0).unwrap() - moon.position(32_000.0).unwrap()).length() < 1.0);

    let soi = 2.64e6;
    let Entry::At(t_entry) = transfer.orbit.first_entry(&moon, soi, 0.0, 60_000.0).unwrap() else {
        panic!("expected SOI entry");
    };
    let enc = transfer.orbit.find_encounter(&moon, 9.0e10, soi, 0.0, 60_000.0, 120).unwrap();
    assert!(enc.hits());
    assert!((enc.t_enter.unwrap() - t_entry).abs() < 1.0);

    // Hyperbolic escape trajectory matches requested asymptotic velocity and energy.
    let excess = dvec3(300.0, 700.0, 50.0);
    let esc = EscapeTrajectory::from_orbit(&low, 0.0, excess).unwrap();
    assert!(esc.eccentricity > 1.0 && !esc.orbit.is_closed());
    assert!(esc.burn_speed().unwrap() > 0.0);
    assert!((esc.orbit.specific_energy() - 0.5 * excess.length_squared()).abs() < 1e-2);
}

#[test]
fn orbit_rejects_invalid_and_extreme_inputs() {
    // Gravity, position, velocity, time validation.
    assert_eq!(
        Orbit::from_state(0.0, dvec3(1e6, 0.0, 0.0), dvec3(0.0, 2000.0, 0.0), 0.0),
        Err(OrbitError::InvalidGravity(0.0))
    );
    assert_eq!(
        Orbit::from_state(-MU, dvec3(1e6, 0.0, 0.0), dvec3(0.0, 2000.0, 0.0), 0.0),
        Err(OrbitError::InvalidGravity(-MU))
    );
    assert!(matches!(
        Orbit::from_state(f64::NAN, dvec3(1e6, 0.0, 0.0), DVec3::Y, 0.0),
        Err(OrbitError::InvalidGravity(_))
    ));
    assert_eq!(Orbit::from_state(MU, DVec3::ZERO, dvec3(0.0, 2000.0, 0.0), 0.0), Err(OrbitError::InvalidPosition));
    assert_eq!(Orbit::from_state(MU, dvec3(f64::INFINITY, 0.0, 0.0), DVec3::Y, 0.0), Err(OrbitError::InvalidPosition));
    assert_eq!(Orbit::from_state(MU, dvec3(1e200, 1e200, 0.0), DVec3::Y, 0.0), Err(OrbitError::InvalidPosition));
    assert_eq!(
        Orbit::from_state(MU, dvec3(1e6, 0.0, 0.0), dvec3(f64::NAN, 0.0, 0.0), 0.0),
        Err(OrbitError::InvalidVelocity)
    );
    assert_eq!(
        Orbit::from_state(MU, dvec3(1e6, 0.0, 0.0), dvec3(1e200, 0.0, 0.0), 0.0),
        Err(OrbitError::InvalidVelocity)
    );
    assert!(matches!(Orbit::from_state(MU, dvec3(1e6, 0.0, 0.0), DVec3::Y, f64::NAN), Err(OrbitError::InvalidTime(_))));

    // Elements validation: negative ecc, exact parabola ecc==1, zero sma, sign mismatch, bad inc, NaN.
    let good = Elements { sma: 1e6, ecc: 0.2, inc_deg: 10.0, lan_deg: 0.0, argpe_deg: 0.0, mean: 0.0, epoch: 0.0 };
    assert!(Orbit::from_elements(MU, &good).is_ok());
    assert_eq!(Orbit::from_elements(MU, &Elements { ecc: -0.1, ..good }), Err(OrbitError::InvalidElements));
    assert_eq!(Orbit::from_elements(MU, &Elements { ecc: 1.0, ..good }), Err(OrbitError::InvalidElements));
    assert_eq!(Orbit::from_elements(MU, &Elements { sma: 0.0, ..good }), Err(OrbitError::InvalidElements));
    assert_eq!(Orbit::from_elements(MU, &Elements { sma: -1e6, ecc: 0.2, ..good }), Err(OrbitError::InvalidElements));
    assert_eq!(Orbit::from_elements(MU, &Elements { sma: 1e6, ecc: 1.5, ..good }), Err(OrbitError::InvalidElements));
    assert_eq!(
        Orbit::from_elements(MU, &Elements { inc_deg: -1.0, ..good }),
        Err(OrbitError::InvalidInclination(-1.0))
    );
    assert_eq!(
        Orbit::from_elements(MU, &Elements { inc_deg: 181.0, ..good }),
        Err(OrbitError::InvalidInclination(181.0))
    );
    assert_eq!(Orbit::from_elements(MU, &Elements { mean: f64::NAN, ..good }), Err(OrbitError::InvalidElements));
    assert_eq!(Orbit::from_elements(MU, &Elements { sma: 1e308, ..good }), Err(OrbitError::InvalidElements));

    // Apsides & circular validation.
    assert!(matches!(Orbit::from_apsides(MU, 2e6, 1e6, 0.0, 0.0), Err(OrbitError::InvalidApsides { .. })));
    assert!(matches!(Orbit::from_apsides(MU, 0.0, 1e6, 0.0, 0.0), Err(OrbitError::InvalidApsides { .. })));
    assert!(matches!(Orbit::circular(MU, -100.0, 0.0, 0.0), Err(OrbitError::InvalidRadius(_))));

    // Query boundary checks.
    let hyp = Orbit::from_state(MU, dvec3(9.0e5, 0.0, 0.0), dvec3(0.0, 4500.0, 0.0), 0.0).unwrap();
    assert!(!hyp.is_closed());
    assert!(matches!(hyp.state(f64::NAN), Err(OrbitError::InvalidTime(_))));
    assert_eq!(hyp.state(1.0e300), Err(OrbitError::DegenerateState));
    assert!(matches!(hyp.position_at_true_anomaly(PI), Err(OrbitError::UnreachableTrueAnomaly(_))));
    assert!(matches!(hyp.position_at_true_anomaly(f64::NAN), Err(OrbitError::UnreachableTrueAnomaly(_))));
    assert!(matches!(hyp.time_rising_through(-10.0, 0.0), Err(OrbitError::InvalidRadius(_))));
    assert_eq!(hyp.time_rising_through(100.0, 0.0).unwrap(), None);
    assert_eq!(hyp.sample_interval(10.0, 5.0, 5), Err(OrbitError::InvalidTimeRange { start: 10.0, end: 5.0 }));
    assert_eq!(hyp.sample_interval(0.0, 10.0, 1), Err(OrbitError::InvalidSampleCount(1)));

    // Mismatched gravity, invalid encounter/transfer/escape inputs.
    let other_body = Orbit::circular(MU * 2.0, 9.0e5, 0.0, 0.0).unwrap();
    assert!(matches!(hyp.transfer_to(&other_body, 0.0, 1000.0, DVec3::Z), Err(OrbitError::MismatchedGravity { .. })));
    assert!(matches!(hyp.first_entry(&other_body, 1e5, 0.0, 1000.0), Err(OrbitError::MismatchedGravity { .. })));
    assert!(matches!(
        hyp.find_encounter(&other_body, 1e9, 1e5, 0.0, 1000.0, 20),
        Err(OrbitError::MismatchedGravity { .. })
    ));

    let same_body = Orbit::circular(MU, 2.0e6, 0.0, 0.0).unwrap();
    assert!(matches!(hyp.first_entry(&same_body, 0.0, 0.0, 1000.0), Err(OrbitError::InvalidRadius(_))));
    assert!(matches!(hyp.first_entry(&same_body, 1e5, 100.0, 100.0), Err(OrbitError::InvalidTimeRange { .. })));
    assert!(matches!(hyp.find_encounter(&same_body, 1e9, 1e5, 0.0, 1000.0, 1), Err(OrbitError::InvalidSampleCount(1))));
    assert_eq!(
        Transfer::direct(MU, dvec3(1e6, 0.0, 0.0), dvec3(1e6, 0.0, 0.0), 100.0, 0.0, DVec3::Z),
        Err(OrbitError::NoTransferSolution)
    );
    assert_eq!(
        Transfer::direct(MU, dvec3(1e6, 0.0, 0.0), dvec3(0.0, 1e6, 0.0), 0.0, 0.0, DVec3::Z),
        Err(OrbitError::InvalidDuration(0.0))
    );
    assert_eq!(
        EscapeTrajectory::from_position(MU, dvec3(1e6, 0.0, 0.0), dvec3(500.0, 0.0, 0.0), 0.0),
        Err(OrbitError::NoEscapeSolution)
    );
    assert_eq!(
        EscapeTrajectory::from_position(MU, dvec3(1e6, 0.0, 0.0), DVec3::ZERO, 0.0),
        Err(OrbitError::InvalidDirection)
    );

    // Degenerate Conic rejected by TryFrom.
    let mut bad_conic = *same_body.conic();
    bad_conic.q = bad_conic.p;
    assert_eq!(Orbit::try_from(bad_conic), Err(OrbitError::DegenerateState));

    // OrbitState validation.
    assert_eq!(OrbitState::new(0.0, DVec3::ZERO, DVec3::Y), Err(OrbitError::InvalidPosition));
}

// ============================================================================
// CameraRig, CameraFrame, projection/ray precision & boundaries
// ============================================================================

#[test]
fn camera_frame_projection_clip_ray_and_large_world_precision() {
    let eye = dvec3(1.0e11, -3.0e10, 5.0);
    let target = eye + dvec3(15.0, 50.0, -10.0);
    let rig =
        CameraRig::look_at(eye, target, DVec3::Z).unwrap().with_vertical_fov(0.9).unwrap().with_near(0.1).unwrap();
    assert_eq!(rig.vertical_fov(), 0.9);
    assert_eq!(rig.near(), 0.1);

    let frame = rig.frame([1512, 950], CLOCK_WRAP + 12.5).unwrap();
    assert!((frame.clock() - 12.5).abs() < 1e-5);
    assert!((frame.aspect_ratio() - 1512.0 / 950.0).abs() < 1e-6);

    // Check agreement between CameraFrame::project, View::clip, and WorldRay round-trip.
    let sample = eye + dvec3(18.0, 62.0, -6.0);
    let proj = frame.project(sample).expect("sample in front of camera");
    assert!(proj.in_viewport);

    let clip = frame.clip_from_eye() * frame.relative(sample).extend(1.0);
    let clip_ndc = vec2(clip.x / clip.w, clip.y / clip.w);
    assert!((proj.ndc - clip_ndc).length() < 1e-4, "ndc {:?} vs {:?}", proj.ndc, clip_ndc);
    assert!((proj.clip_depth - clip.z / clip.w).abs() < 1e-6);

    let ray = frame.ray(proj.screen).unwrap();
    let (along, miss) = ray.closest_approach_to(sample).unwrap();
    assert!(along > 0.0 && miss < 1e-3, "ray missed sample by {miss} m");
    let on_ray = ray.point_at(along).unwrap();
    assert!((on_ray - sample).length() < 1e-3);

    // Sphere visibility, area and resolution helpers operate consistently in world DVec3.
    let sphere_center = eye + frame.forward().as_dvec3() * 100.0;
    assert!(frame.sees_sphere(sphere_center, 5.0));
    assert!(!frame.sees_sphere(eye - frame.forward().as_dvec3() * 100.0, 5.0));
    let area = frame.sphere_screen_area(sphere_center, 5.0).unwrap();
    assert!(area[0] > 0.0 && area[2] < 1.0 && area[1] > 0.0 && area[3] < 1.0);
    assert!(frame.sphere_height_share(sphere_center, 5.0) > 0.0);

    let mpp = frame.metres_per_pixel(100.0).unwrap();
    let px = frame.pixel_span(10.0, 100.0).unwrap();
    assert!((px * mpp - 10.0).abs() < 1e-4);

    // Planet terrain Eye bridge preserves rotated world axes.
    let rot = DQuat::from_rotation_z(0.5);
    let planet_eye = frame.to_planet_eye(0, DVec3::ZERO, rot, dvec3(1.0, 2.0, 3.0)).unwrap();
    assert_eq!(planet_eye.world, 0);
    assert!((planet_eye.at - rot.inverse() * eye).length() < 1e-3);
}

#[test]
fn camera_orbiting_nadir_polar_pass_and_chase_modes() {
    // Spherical orbiting camera around a distant target.
    let focus = dvec3(5.0e9, -2.0e9, 1.0e8);
    let orb_cam = CameraRig::orbiting(focus, 250.0, 0.7, 0.4).unwrap();
    assert!(((orb_cam.eye() - focus).length() - 250.0).abs() < 1e-6);
    let frame = orb_cam.frame([800, 600], 0.0).unwrap();
    let center = frame.project(focus).unwrap();
    assert!((center.screen - vec2(400.0, 300.0)).length() < 1e-2);
    assert!((center.depth - 250.0).abs() < 1e-4);

    // Polar orbit passing directly over the North Pole: nadir must not fail from Z collinearity.
    let polar_state = OrbitState::new(0.0, dvec3(0.0, 0.0, 9.0e5), dvec3(0.0, 2600.0, 0.0)).unwrap();
    let nadir = CameraRig::nadir(&polar_state, DVec3::ZERO).unwrap();
    assert!((nadir.forward() - Vec3::NEG_Z).length() < 1e-5);
    assert!((nadir.up() - Vec3::Y).length() < 1e-5);

    // Chase camera directly above along +radial (collinear with radial up hint): falls back to normal.
    let chase_radial = CameraRig::chasing(&polar_state, dvec3(50.0, 0.0, 0.0)).unwrap();
    assert!((chase_radial.eye() - dvec3(0.0, 0.0, 9.0e5 + 50.0)).length() < 1e-6);
    assert!(chase_radial.frame([640, 480], 0.0).unwrap().project_state(&polar_state).unwrap().in_viewport);

    // Upgrading raw Camera to CameraRig preserves defaults and parameters.
    let upgraded = CameraRig::from_camera(&nadir.raw_camera()).unwrap();
    assert_eq!(upgraded.vertical_fov(), DEFAULT_VERTICAL_FOV);
    assert_eq!(upgraded.near(), DEFAULT_NEAR);
}

#[test]
fn camera_rejects_invalid_inputs_and_edge_cases() {
    // Positions & axes.
    assert_eq!(CameraRig::look_at(dvec3(f64::NAN, 0.0, 0.0), DVec3::X, DVec3::Z), Err(CameraError::InvalidPosition));
    assert_eq!(CameraRig::look_at(DVec3::X, DVec3::X, DVec3::Z), Err(CameraError::CoincidentTarget));
    assert_eq!(CameraRig::from_axes(DVec3::ZERO, DVec3::ZERO, DVec3::Z), Err(CameraError::InvalidDirection));
    assert_eq!(CameraRig::from_axes(DVec3::ZERO, DVec3::Z, DVec3::Z), Err(CameraError::CollinearAxes));
    assert_eq!(CameraRig::from_axes(DVec3::ZERO, DVec3::Z, -DVec3::Z), Err(CameraError::CollinearAxes));

    // Orbiting bounds.
    assert!(matches!(CameraRig::orbiting(DVec3::ZERO, 0.0, 0.0, 0.0), Err(CameraError::InvalidDistance(_))));
    assert!(matches!(CameraRig::orbiting(DVec3::ZERO, -5.0, 0.0, 0.0), Err(CameraError::InvalidDistance(_))));
    assert!(matches!(CameraRig::orbiting(DVec3::ZERO, 10.0, f64::NAN, 0.0), Err(CameraError::InvalidAngle(_))));
    assert!(matches!(CameraRig::orbiting(DVec3::ZERO, 10.0, 0.0, FRAC_PI_2), Err(CameraError::InvalidAngle(_))));
    assert!(CameraRig::orbiting(DVec3::ZERO, 10.0, 0.0, MAX_ORBIT_ELEVATION).is_ok());

    // FOV, near, viewport, clock, origin bounds.
    let base = CameraRig::look_at(dvec3(0.0, -10.0, 0.0), DVec3::ZERO, DVec3::Z).unwrap();
    assert!(matches!(base.with_vertical_fov(0.0), Err(CameraError::InvalidFov(_))));
    assert!(matches!(base.with_vertical_fov(MIN_VERTICAL_FOV * 0.5), Err(CameraError::InvalidFov(_))));
    assert!(matches!(base.with_vertical_fov(MAX_VERTICAL_FOV + 0.1), Err(CameraError::InvalidFov(_))));
    assert!(matches!(base.with_vertical_fov(f32::NAN), Err(CameraError::InvalidFov(_))));
    assert!(matches!(base.with_vertical_fov_deg(180.0), Err(CameraError::InvalidFov(_))));
    assert!(matches!(base.with_near(0.0), Err(CameraError::InvalidNear(_))));
    assert!(matches!(base.with_near(MIN_NEAR * 0.5), Err(CameraError::InvalidNear(_))));
    assert!(matches!(base.with_near(f32::INFINITY), Err(CameraError::InvalidNear(_))));
    assert_eq!(base.with_floating_origin(dvec3(f64::NAN, 0.0, 0.0)), Err(CameraError::InvalidOrigin));
    assert_eq!(base.frame([0, 720], 0.0).err(), Some(CameraError::InvalidViewport([0, 720])));
    assert_eq!(base.frame([1280, 0], 0.0).err(), Some(CameraError::InvalidViewport([1280, 0])));
    assert!(matches!(base.frame([1280, 720], f64::NAN), Err(CameraError::InvalidClock(_))));

    // Frame query boundaries.
    let frame = base.frame([1280, 720], 0.0).unwrap();
    assert!(frame.project(dvec3(f64::NAN, 0.0, 0.0)).is_none());
    assert!(frame.project(dvec3(0.0, -20.0, 0.0)).is_none()); // Behind camera
    assert!(frame.project(dvec3(0.0, -10.0 + f64::from(DEFAULT_NEAR), 0.0)).is_none()); // On near plane
    assert!(matches!(frame.ray(vec2(f32::NAN, 0.0)), Err(CameraError::InvalidPixel(_))));
    assert!(!frame.sees_sphere(DVec3::ZERO, -1.0));
    assert!(frame.sphere_screen_area(DVec3::ZERO, f32::NAN).is_none());
    assert_eq!(frame.sphere_height_share(DVec3::ZERO, -1.0), 0.0);
    assert!(matches!(frame.metres_per_pixel(-1.0), Err(CameraError::InvalidDistance(_))));
    assert!(matches!(frame.pixel_span(-1.0, 10.0), Err(CameraError::InvalidDistance(_))));
    assert!(matches!(frame.pixel_span(1.0, 0.0), Err(CameraError::InvalidDistance(_))));
    assert!(matches!(
        frame.to_planet_eye(0, DVec3::ZERO, DQuat::from_xyzw(2.0, 0.0, 0.0, 0.0), DVec3::ZERO),
        Err(CameraError::InvalidRotation)
    ));
    assert!(matches!(
        frame.to_planet_eye(0, DVec3::ZERO, DQuat::IDENTITY, dvec3(f64::NAN, 0.0, 0.0)),
        Err(CameraError::InvalidOffset)
    ));

    // Zero velocity state cannot form a chase frame; zero offset rejected.
    let still = OrbitState::new(0.0, dvec3(1e6, 0.0, 0.0), DVec3::ZERO).unwrap();
    assert_eq!(CameraRig::chasing(&still, dvec3(10.0, 0.0, 0.0)), Err(CameraError::InvalidDirection));
    let moving = OrbitState::new(0.0, dvec3(1e6, 0.0, 0.0), dvec3(0.0, 2000.0, 0.0)).unwrap();
    assert_eq!(CameraRig::chasing(&moving, DVec3::ZERO), Err(CameraError::InvalidOffset));
}

#[cfg(feature = "bevy")]
#[test]
fn camera_frame_bridges_to_bevy_planet_view() {
    let orbit = Orbit::from_apsides(1.0e10, 660_000.0, 9_600_000.0, 0.0, 0.0).unwrap();
    let state = orbit.state(0.0).unwrap();
    let origin = FloatingOrigin::snapped(state.position, 1024.0).unwrap();
    let frame = CameraRig::nadir(&state, DVec3::ZERO)
        .unwrap()
        .with_vertical_fov(1.0)
        .unwrap()
        .with_origin(origin)
        .frame([1280, 720], state.time)
        .unwrap();

    let ahead = orbit.position(0.1).unwrap() - state.position;
    let planet_view = frame.to_planet_view(ahead).unwrap();
    assert_eq!(planet_view.at, state.position);
    assert_eq!(planet_view.origin, origin.position());
    assert_eq!(planet_view.viewport, [1280, 720]);
    assert!((planet_view.rotation * Vec3::NEG_Z).dot(frame.forward()) > 0.99999);
    assert!((planet_view.rotation * Vec3::Y).dot(frame.up()) > 0.99999);
    assert_eq!(planet_view.camera_transform().translation, frame.camera_in_origin_frame());

    assert_eq!(frame.to_planet_view(dvec3(f64::NAN, 0.0, 0.0)).err(), Some(CameraError::InvalidOffset));
}

#[test]
fn unrepresentable_sample_buffers_and_time_spans_return_errors() {
    let orbit = Orbit::circular(MU, 900_000.0, 0.0, 0.0).unwrap();
    assert_eq!(orbit.sample_interval(0.0, 1.0, usize::MAX), Err(OrbitError::InvalidSampleCount(usize::MAX)));
    assert_eq!(
        orbit.find_encounter(&orbit, MU, 1.0, 0.0, 1.0, usize::MAX),
        Err(OrbitError::InvalidSampleCount(usize::MAX))
    );
    assert!(matches!(orbit.first_entry(&orbit, 1.0, -f64::MAX, f64::MAX), Err(OrbitError::InvalidTimeRange { .. })));
    assert!(matches!(
        orbit.find_encounter(&orbit, MU, 1.0, 0.0, f64::MAX, 4),
        Err(OrbitError::InvalidTimeRange { .. })
    ));
}
