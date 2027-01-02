//! Round 8 black-box and adversarial verification suite for `simivo-physics` 2D rigid-body
//! dynamics, contact manifolds, collision/sensor events, sleep/wake lifecycle, deterministic
//! trace formatting, and atomic versioned snapshots.
//!
//! Uses only the public `simivo_physics` API (`RIGID_BODY_API_VERSION == 1`) plus `serde_json`
//! for snapshot JSON round-trip checks, with zero game-specific rules or internal access.

#![forbid(unsafe_code)]

use simivo_physics::{
    API_VERSION, BodyHandle, BodyId, BodyType, ColliderKind, CollisionEvent, CollisionEventKind, CollisionFilter,
    CombineRule, ContactManifold, DEFAULT_CELL_SIZE, DEFAULT_FIXED_DT, InitialOverlapPolicy, LayerMask, MassProperties,
    Material, PHYSICS_SNAPSHOT_VERSION, PhysicsError, PhysicsSnapshot, PhysicsWorld, Pose2, QueryFilter,
    RIGID_BODY_API_VERSION, Ray, RigidBody, RigidBodyDesc, Rot2, SensorEvent, SensorEventKind, Shape,
    SnapshotErrorKind, SolverConfig, StepReport, Vec2, contact_manifold,
};
use std::f64::consts::{FRAC_PI_4, PI};

const EPS: f64 = 1e-9;

fn assert_approx(actual: f64, expected: f64, tol: f64, label: &str) {
    assert!(actual.is_finite(), "{label}: expected finite value near {expected}, got {actual}");
    assert!(
        (actual - expected).abs() <= tol,
        "{label}: expected {expected} +/- {tol}, got {actual} (diff = {})",
        (actual - expected).abs()
    );
}

fn assert_vec2_approx(actual: Vec2, expected: Vec2, tol: f64, label: &str) {
    assert!(actual.is_finite(), "{label}: expected finite Vec2 near {expected:?}, got {actual:?}");
    let dist = actual.distance(expected);
    assert!(dist <= tol, "{label}: expected {expected:?} +/- {tol}, got {actual:?} (dist = {dist})");
}

fn assert_unit_normal(normal: Vec2, label: &str) {
    assert!(normal.is_finite(), "{label}: normal must be finite, got {normal:?}");
    let len = normal.length();
    assert!((len - 1.0).abs() <= 1e-6, "{label}: normal must be unit length, got {normal:?} (len = {len})");
}

fn assert_no_neg_zero(value: f64, label: &str) {
    assert!(value.is_finite(), "{label}: expected finite value, got {value}");
    assert!(
        !(value == 0.0 && value.is_sign_negative()),
        "{label}: expected canonical +0.0, got -0.0 (bits = {:#x})",
        value.to_bits()
    );
}

fn assert_send_sync<T: Send + Sync>() {}

#[derive(Clone, Debug, PartialEq, Eq)]
struct BodyBits {
    id: BodyId,
    px: u64,
    py: u64,
    cos: u64,
    sin: u64,
    vx: u64,
    vy: u64,
    ang_vel: u64,
    fx: u64,
    fy: u64,
    torque: u64,
    sleeping: bool,
    sleep_timer: u64,
}

#[derive(Clone, Debug)]
struct StepRecord {
    tick: u64,
    digest: u64,
    trace: String,
    report: StepReport,
    bodies: Vec<BodyBits>,
}

fn capture_body_bits(world: &PhysicsWorld) -> Vec<BodyBits> {
    world
        .bodies()
        .map(|b| BodyBits {
            id: b.id,
            px: b.pose.translation.x.to_bits(),
            py: b.pose.translation.y.to_bits(),
            cos: b.pose.rotation.cos().to_bits(),
            sin: b.pose.rotation.sin().to_bits(),
            vx: b.linear_velocity.x.to_bits(),
            vy: b.linear_velocity.y.to_bits(),
            ang_vel: b.angular_velocity.to_bits(),
            fx: b.force.x.to_bits(),
            fy: b.force.y.to_bits(),
            torque: b.torque.to_bits(),
            sleeping: b.sleeping,
            sleep_timer: b.sleep_timer.to_bits(),
        })
        .collect()
}

fn capture_step_record(world: &PhysicsWorld, report: StepReport) -> StepRecord {
    StepRecord {
        tick: world.tick(),
        digest: world.digest(),
        trace: world.format_trace_rows(),
        report,
        bodies: capture_body_bits(world),
    }
}

fn assert_step_records_bitwise_eq(actual: &StepRecord, expected: &StepRecord, label: &str) {
    assert_eq!(actual.tick, expected.tick, "{label}: tick mismatch");
    assert_eq!(actual.digest, expected.digest, "{label}: digest mismatch at tick {}", expected.tick);
    assert_eq!(actual.trace, expected.trace, "{label}: CSV trace mismatch at tick {}", expected.tick);
    assert_eq!(actual.bodies, expected.bodies, "{label}: body bitwise state mismatch at tick {}", expected.tick);
    assert_eq!(actual.report.tick, expected.report.tick, "{label}: report.tick mismatch at tick {}", expected.tick);
    assert_eq!(
        actual.report.active_contacts, expected.report.active_contacts,
        "{label}: active_contacts mismatch at tick {}",
        expected.tick
    );
    assert_eq!(
        actual.report.active_sensors, expected.report.active_sensors,
        "{label}: active_sensors mismatch at tick {}",
        expected.tick
    );
    assert_eq!(
        actual.report.sensor_events, expected.report.sensor_events,
        "{label}: sensor_events mismatch at tick {}",
        expected.tick
    );
    assert_eq!(
        actual.report.collision_events.len(),
        expected.report.collision_events.len(),
        "{label}: collision_events count mismatch at tick {}",
        expected.tick
    );
    for (idx, (a, e)) in actual.report.collision_events.iter().zip(expected.report.collision_events.iter()).enumerate()
    {
        assert_eq!(a.kind, e.kind, "{label}: collision_events[{idx}].kind mismatch at tick {}", expected.tick);
        assert_eq!(a.a, e.a, "{label}: collision_events[{idx}].a mismatch at tick {}", expected.tick);
        assert_eq!(a.b, e.b, "{label}: collision_events[{idx}].b mismatch at tick {}", expected.tick);
        assert_eq!(a.user_data_a, e.user_data_a, "{label}: user_data_a mismatch at tick {}", expected.tick);
        assert_eq!(a.user_data_b, e.user_data_b, "{label}: user_data_b mismatch at tick {}", expected.tick);
        assert_eq!(a.normal.x.to_bits(), e.normal.x.to_bits(), "{label}: normal.x bits mismatch");
        assert_eq!(a.normal.y.to_bits(), e.normal.y.to_bits(), "{label}: normal.y bits mismatch");
        assert_eq!(a.point.x.to_bits(), e.point.x.to_bits(), "{label}: point.x bits mismatch");
        assert_eq!(a.point.y.to_bits(), e.point.y.to_bits(), "{label}: point.y bits mismatch");
        assert_eq!(a.max_depth.to_bits(), e.max_depth.to_bits(), "{label}: max_depth bits mismatch");
        assert_eq!(
            a.total_normal_impulse.to_bits(),
            e.total_normal_impulse.to_bits(),
            "{label}: total_normal_impulse bits mismatch"
        );
        assert_eq!(
            a.total_tangent_impulse.to_bits(),
            e.total_tangent_impulse.to_bits(),
            "{label}: total_tangent_impulse bits mismatch"
        );
    }
}

fn assert_all_bodies_finite(world: &PhysicsWorld, label: &str) {
    for b in world.bodies() {
        assert!(b.pose.translation.is_finite(), "{label}: body {:?} non-finite translation", b.id);
        assert!(b.pose.rotation.is_valid(), "{label}: body {:?} invalid rotation", b.id);
        assert!(b.linear_velocity.is_finite(), "{label}: body {:?} non-finite linear_velocity", b.id);
        assert!(b.angular_velocity.is_finite(), "{label}: body {:?} non-finite angular_velocity", b.id);
        assert!(b.force.is_finite(), "{label}: body {:?} non-finite force", b.id);
        assert!(b.torque.is_finite(), "{label}: body {:?} non-finite torque", b.id);
        assert!(b.sleep_timer.is_finite() && b.sleep_timer >= 0.0, "{label}: body {:?} invalid sleep_timer", b.id);
    }
}

fn digest_token_matches(token: &str, expected: u64) -> bool {
    let trimmed = token.trim();
    if let Some(hex) = trimmed.strip_prefix("0x").or_else(|| trimmed.strip_prefix("0X")) {
        return u64::from_str_radix(hex, 16) == Ok(expected);
    }
    if trimmed.parse::<u64>() == Ok(expected) {
        return true;
    }
    trimmed.len() == 16
        && trimmed.bytes().all(|b| b.is_ascii_hexdigit())
        && u64::from_str_radix(trimmed, 16) == Ok(expected)
}

fn parse_bool_token(token: &str) -> Option<bool> {
    match token.trim() {
        "true" | "1" => Some(true),
        "false" | "0" => Some(false),
        _ => None,
    }
}

fn assert_valid_trace_csv(world: &PhysicsWorld, label: &str) {
    let raw = world.format_trace_rows();
    let lines: Vec<&str> = raw.lines().filter(|line| !line.trim().is_empty()).collect();
    let expected_bodies: Vec<&RigidBody> = world.bodies().collect();
    assert_eq!(lines.len(), expected_bodies.len(), "{label}: trace row count must equal body count");

    let expected_digest = world.digest();
    let mut prev_id: Option<BodyId> = None;

    for (row_idx, (line, body)) in lines.iter().zip(expected_bodies.iter()).enumerate() {
        let cols: Vec<&str> = line.split(',').collect();
        assert_eq!(cols.len(), 11, "{label}: row {row_idx} must have exactly 11 CSV columns, got: {line}");

        let step: u64 = cols[0].trim().parse().expect("step column must parse as u64");
        assert_eq!(step, world.tick(), "{label}: row {row_idx} step column mismatch");

        let body_id_raw: u64 = cols[1].trim().parse().expect("body_id column must parse as u64");
        let body_id = BodyId::new(body_id_raw);
        assert_eq!(body_id, body.id, "{label}: row {row_idx} body_id must match ascending BodyId order");
        if let Some(prev) = prev_id {
            assert!(body_id > prev, "{label}: trace body_id must be strictly ascending");
        }
        prev_id = Some(body_id);

        let expected_floats = [
            ("px", body.pose.translation.x),
            ("py", body.pose.translation.y),
            ("rot", body.pose.rotation.angle_radians()),
            ("vx", body.linear_velocity.x),
            ("vy", body.linear_velocity.y),
            ("ang_vel", body.angular_velocity),
        ];
        for (offset, (col_name, expected_val)) in expected_floats.iter().enumerate() {
            let token = cols[2 + offset].trim();
            assert!(
                !token.eq_ignore_ascii_case("nan") && !token.to_ascii_lowercase().contains("inf"),
                "{label}: row {row_idx} {col_name} must be finite, got '{token}'"
            );
            let parsed: f64 = token.parse().unwrap_or_else(|_| panic!("{label}: invalid float in {col_name}: {token}"));
            assert!(parsed.is_finite(), "{label}: row {row_idx} {col_name} parsed non-finite");
            assert_no_neg_zero(parsed, &format!("{label} row {row_idx} {col_name}"));
            if parsed == 0.0 {
                assert!(
                    !token.starts_with('-'),
                    "{label}: row {row_idx} {col_name} emitted negative zero text '{token}'"
                );
            }
            assert_approx(parsed, *expected_val, 1e-6, &format!("{label} row {row_idx} {col_name}"));
        }

        let sleeping = parse_bool_token(cols[8])
            .unwrap_or_else(|| panic!("{label}: row {row_idx} invalid sleeping bool '{}'", cols[8]));
        assert_eq!(sleeping, body.sleeping, "{label}: row {row_idx} sleeping mismatch");

        let contacts: usize = cols[9].trim().parse().expect("contacts column must parse as usize");
        assert_eq!(contacts, world.active_contact_count(body.id), "{label}: row {row_idx} contacts mismatch");

        let digest_token = cols[10].trim();
        assert!(
            digest_token_matches(digest_token, expected_digest),
            "{label}: row {row_idx} digest token '{digest_token}' does not match expected {expected_digest} ({expected_digest:#018x})"
        );
    }
}

fn roundtrip_snapshot_json(snapshot: &PhysicsSnapshot) -> PhysicsSnapshot {
    snapshot.validate().expect("snapshot must validate before JSON round-trip");
    let json = serde_json::to_string(snapshot).expect("PhysicsSnapshot must serialize to JSON");
    let decoded: PhysicsSnapshot = serde_json::from_str(&json).expect("PhysicsSnapshot must deserialize from JSON");
    assert_eq!(decoded, *snapshot, "JSON round-trip must preserve PhysicsSnapshot exactly");
    decoded.validate().expect("decoded PhysicsSnapshot must validate");
    decoded
}

fn body_kinetic_energy(body: &RigidBody) -> f64 {
    0.5 * body.mass.mass * body.linear_velocity.length_squared()
        + 0.5 * body.mass.inertia * body.angular_velocity * body.angular_velocity
}

// ---------------------------------------------------------------------------
// Section 1: API Versions, Body Types, Mass/Inertia Validation & Negative Cases
// ---------------------------------------------------------------------------

#[test]
fn r8_api_versions_defaults_and_send_sync() {
    assert_eq!(API_VERSION, 1);
    assert_eq!(RIGID_BODY_API_VERSION, 1);
    assert_eq!(PHYSICS_SNAPSHOT_VERSION, 1);
    assert_eq!(DEFAULT_FIXED_DT.to_bits(), 0.02_f64.to_bits());
    assert_eq!(DEFAULT_CELL_SIZE.to_bits(), 16.0_f64.to_bits());

    assert_send_sync::<PhysicsWorld>();
    assert_send_sync::<PhysicsSnapshot>();
    assert_send_sync::<RigidBody>();
    assert_send_sync::<RigidBodyDesc>();
    assert_send_sync::<Material>();
    assert_send_sync::<MassProperties>();
    assert_send_sync::<SolverConfig>();
    assert_send_sync::<ContactManifold>();
    assert_send_sync::<StepReport>();
    assert_send_sync::<CollisionEvent>();
    assert_send_sync::<SensorEvent>();
    assert_send_sync::<BodyHandle>();
    assert_send_sync::<BodyId>();

    let packed = BodyId::from_parts(7, 42);
    assert_eq!(packed.generation(), 7);
    assert_eq!(packed.index(), 42);
    assert_eq!(BodyId::from_collider_id(packed.to_collider_id()), packed);

    let world = PhysicsWorld::default();
    assert_eq!(world.world_generation(), 1);
    assert_eq!(world.tick(), 0);
    assert_eq!(world.gravity(), Vec2::ZERO);
    assert_eq!(world.cell_size().to_bits(), DEFAULT_CELL_SIZE.to_bits());
    assert_eq!(world.solver_config(), SolverConfig::default());
    assert!(world.is_empty());
    assert_eq!(world.len(), 0);
    assert_eq!(world.format_trace_rows(), "");
}

#[test]
fn mass_properties_analytical_and_invalid_negative_cases() {
    let circle = Shape::circle(2.0).unwrap();
    let circle_mp = MassProperties::from_shape(circle, 3.0, false).expect("circle mass");
    let expected_circle_mass = 3.0 * PI * 4.0;
    let expected_circle_inertia = 0.5 * expected_circle_mass * 4.0;
    assert_approx(circle_mp.mass, expected_circle_mass, 1e-6, "circle mass");
    assert_approx(circle_mp.inv_mass, 1.0 / expected_circle_mass, 1e-9, "circle inv_mass");
    assert_approx(circle_mp.inertia, expected_circle_inertia, 1e-6, "circle inertia");
    assert_approx(circle_mp.inv_inertia, 1.0 / expected_circle_inertia, 1e-9, "circle inv_inertia");
    assert!(!circle_mp.lock_rotation);
    circle_mp.validate_for(BodyType::Dynamic).expect("circle mass valid for dynamic");

    let rect = Shape::box_half_extents(Vec2::new(1.5, 0.5)).unwrap();
    let box_mp = MassProperties::from_shape(rect, 2.0, false).expect("box mass");
    // Width = 3.0, height = 1.0 => area = 3.0, mass = 6.0, I = m*(w^2+h^2)/12 = 6*(9+1)/12 = 5.0
    assert_approx(box_mp.mass, 6.0, 1e-9, "box mass");
    assert_approx(box_mp.inertia, 5.0, 1e-9, "box inertia");

    let locked_mp = MassProperties::from_shape(rect, 2.0, true).expect("locked box mass");
    assert!(locked_mp.lock_rotation);
    assert_eq!(locked_mp.inv_inertia.to_bits(), 0.0_f64.to_bits());
    locked_mp.validate_for(BodyType::Dynamic).expect("locked mass valid for dynamic");

    let capsule = Shape::capsule(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0), 0.5).unwrap();
    let cap_mp = MassProperties::from_shape(capsule, 1.5, false).expect("capsule mass");
    assert!(cap_mp.mass > 0.0 && cap_mp.inertia > 0.0);
    assert_approx(cap_mp.inv_mass, 1.0 / cap_mp.mass, 1e-9, "capsule inv_mass");
    assert_approx(cap_mp.inv_inertia, 1.0 / cap_mp.inertia, 1e-9, "capsule inv_inertia");

    // Thin segment has zero area: auto-density fails, explicit mass succeeds.
    let seg = Shape::segment(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0)).unwrap();
    assert_eq!(MassProperties::from_shape(seg, 1.0, false), Err(PhysicsError::InvalidMass));
    let seg_mp = MassProperties::from_mass_and_shape(seg, 4.0, false).expect("segment explicit mass");
    assert_approx(seg_mp.mass, 4.0, 1e-9, "segment mass");
    assert!(seg_mp.inertia > 0.0 && seg_mp.inv_inertia > 0.0);

    // Custom locked mass allows zero inertia.
    let custom_locked = MassProperties::custom(5.0, 0.0, true).expect("custom locked rotation mass");
    assert_approx(custom_locked.mass, 5.0, 1e-9, "custom locked mass");
    assert_eq!(custom_locked.inv_inertia.to_bits(), 0.0_f64.to_bits());

    // Negative / zero / non-finite mass & inertia rejection.
    for bad in [0.0, -0.0, -1.0, -1e6] {
        assert_eq!(MassProperties::from_shape(circle, bad, false), Err(PhysicsError::InvalidMass));
        assert_eq!(MassProperties::from_mass_and_shape(circle, bad, false), Err(PhysicsError::InvalidMass));
        assert_eq!(MassProperties::custom(bad, 1.0, false), Err(PhysicsError::InvalidMass));
        assert_eq!(MassProperties::custom(1.0, bad, false), Err(PhysicsError::InvalidMass));
    }
    for non_finite in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(
            MassProperties::from_shape(circle, non_finite, false),
            Err(PhysicsError::NonFiniteValue | PhysicsError::InvalidMass)
        ));
        assert!(matches!(
            MassProperties::from_mass_and_shape(circle, non_finite, false),
            Err(PhysicsError::NonFiniteValue | PhysicsError::InvalidMass)
        ));
        assert!(matches!(
            MassProperties::custom(non_finite, 1.0, false),
            Err(PhysicsError::NonFiniteValue | PhysicsError::InvalidMass)
        ));
        assert!(matches!(
            MassProperties::custom(1.0, non_finite, false),
            Err(PhysicsError::NonFiniteValue | PhysicsError::InvalidMass)
        ));
    }

    // BodyType validation consistency.
    assert_eq!(MassProperties::ZERO.validate_for(BodyType::Dynamic), Err(PhysicsError::InvalidMass));
    assert_eq!(MassProperties::ZERO.validate_for(BodyType::Static), Ok(()));
    assert_eq!(MassProperties::ZERO.validate_for(BodyType::Kinematic), Ok(()));

    let mismatched_inv =
        MassProperties { mass: 2.0, inv_mass: 0.9, inertia: 1.0, inv_inertia: 1.0, lock_rotation: false };
    assert_eq!(mismatched_inv.validate_for(BodyType::Dynamic), Err(PhysicsError::InvalidMass));
}

#[test]
fn material_combine_rules_and_invalid_negative_cases() {
    // CombineRule precedence: Max > Multiply > Min > Average, strictly commutative.
    let rules = [CombineRule::Average, CombineRule::Min, CombineRule::Multiply, CombineRule::Max];
    for &a in &rules {
        for &b in &rules {
            assert_eq!(CombineRule::resolve(a, b), CombineRule::resolve(b, a));
        }
    }
    assert_eq!(CombineRule::resolve(CombineRule::Average, CombineRule::Max), CombineRule::Max);
    assert_eq!(CombineRule::resolve(CombineRule::Min, CombineRule::Multiply), CombineRule::Multiply);
    assert_eq!(CombineRule::resolve(CombineRule::Average, CombineRule::Min), CombineRule::Min);

    let m_a = Material::new(0.2, 0.4, 1.0)
        .unwrap()
        .with_static_friction(0.6)
        .unwrap()
        .with_combine_rules(CombineRule::Max, CombineRule::Multiply);
    let m_b = Material::new(0.8, 0.5, 2.0)
        .unwrap()
        .with_static_friction(0.9)
        .unwrap()
        .with_combine_rules(CombineRule::Average, CombineRule::Min);

    assert_approx(Material::combine_friction(m_a, m_b), 0.8, EPS, "combine friction Max");
    assert_approx(Material::combine_friction(m_b, m_a), 0.8, EPS, "combine friction commutative");
    assert_approx(Material::combine_static_friction(m_a, m_b), 0.9, EPS, "combine static friction Max");
    assert_approx(Material::combine_restitution(m_a, m_b), 0.2, EPS, "combine restitution Multiply");
    assert_approx(Material::combine_restitution(m_b, m_a), 0.2, EPS, "combine restitution commutative");

    // Boundary valid values.
    assert!(Material::new(0.0, 0.0, 0.0).is_ok());
    assert!(Material::new(2.5, 1.0, 10.0).is_ok());

    // Invalid ranges -> InvalidMaterial.
    assert_eq!(Material::new(-0.01, 0.0, 1.0), Err(PhysicsError::InvalidMaterial));
    assert_eq!(Material::new(0.5, -0.01, 1.0), Err(PhysicsError::InvalidMaterial));
    assert_eq!(Material::new(0.5, 1.01, 1.0), Err(PhysicsError::InvalidMaterial));
    assert_eq!(Material::new(0.5, 0.0, -0.5), Err(PhysicsError::InvalidMaterial));
    assert_eq!(Material::new(0.6, 0.0, 1.0).unwrap().with_static_friction(0.4), Err(PhysicsError::InvalidMaterial));

    // Non-finite -> NonFiniteValue.
    for nf in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(Material::new(nf, 0.0, 1.0), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Material::new(0.5, nf, 1.0), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Material::new(0.5, 0.0, nf), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Material::new(0.5, 0.0, 1.0).unwrap().with_static_friction(nf), Err(PhysicsError::NonFiniteValue));
    }
}

#[test]
fn invalid_world_solver_and_mutator_inputs_zero_mutation() {
    // World constructor validation.
    for nf in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(PhysicsWorld::with_gravity(Vec2::new(nf, 0.0)).unwrap_err(), PhysicsError::NonFiniteValue);
        assert_eq!(PhysicsWorld::with_gravity(Vec2::new(0.0, nf)).unwrap_err(), PhysicsError::NonFiniteValue);
        assert_eq!(
            PhysicsWorld::new(Vec2::ZERO, nf, SolverConfig::default()).unwrap_err(),
            PhysicsError::InvalidCellSize
        );
    }
    assert_eq!(PhysicsWorld::new(Vec2::ZERO, 0.0, SolverConfig::default()).unwrap_err(), PhysicsError::InvalidCellSize);
    assert_eq!(
        PhysicsWorld::new(Vec2::ZERO, -4.0, SolverConfig::default()).unwrap_err(),
        PhysicsError::InvalidCellSize
    );

    // Invalid SolverConfig variants.
    let bad_configs = [
        SolverConfig { velocity_iterations: 0, ..SolverConfig::default() },
        SolverConfig { position_iterations: 0, ..SolverConfig::default() },
        SolverConfig { slop: -0.001, ..SolverConfig::default() },
        SolverConfig { baumgarte: 0.0, ..SolverConfig::default() },
        SolverConfig { baumgarte: -0.2, ..SolverConfig::default() },
        SolverConfig { baumgarte: 1.01, ..SolverConfig::default() },
        SolverConfig { restitution_threshold: -0.1, ..SolverConfig::default() },
        SolverConfig { max_linear_speed: 0.0, ..SolverConfig::default() },
        SolverConfig { max_linear_speed: -10.0, ..SolverConfig::default() },
        SolverConfig { max_angular_speed: 0.0, ..SolverConfig::default() },
        SolverConfig { max_angular_speed: -1.0, ..SolverConfig::default() },
        SolverConfig { sleep_linear_threshold: -0.01, ..SolverConfig::default() },
        SolverConfig { sleep_angular_threshold: -0.01, ..SolverConfig::default() },
        SolverConfig { sleep_time_threshold: 0.0, ..SolverConfig::default() },
        SolverConfig { sleep_time_threshold: -0.5, ..SolverConfig::default() },
    ];
    for cfg in bad_configs {
        assert_eq!(cfg.validate(), Err(PhysicsError::InvalidSolverConfig));
        assert_eq!(
            PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, cfg).unwrap_err(),
            PhysicsError::InvalidSolverConfig
        );
    }
    let nan_configs = [
        SolverConfig { slop: f64::NAN, ..SolverConfig::default() },
        SolverConfig { baumgarte: f64::INFINITY, ..SolverConfig::default() },
        SolverConfig { restitution_threshold: f64::NAN, ..SolverConfig::default() },
        SolverConfig { max_linear_speed: f64::INFINITY, ..SolverConfig::default() },
        SolverConfig { max_angular_speed: f64::NAN, ..SolverConfig::default() },
        SolverConfig { sleep_linear_threshold: f64::NAN, ..SolverConfig::default() },
        SolverConfig { sleep_angular_threshold: f64::INFINITY, ..SolverConfig::default() },
        SolverConfig { sleep_time_threshold: f64::NAN, ..SolverConfig::default() },
    ];
    for cfg in nan_configs {
        assert_eq!(cfg.validate(), Err(PhysicsError::NonFiniteValue));
    }

    // Build a valid live world and snapshot its digest before running negative mutations.
    let mut world = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).expect("valid world");
    let floor_h = world
        .spawn_body(RigidBodyDesc::static_body(
            Shape::box_half_extents(Vec2::new(10.0, 0.5)).unwrap(),
            Pose2::from_xy(0.0, -0.5),
        ))
        .expect("spawn floor");
    let box_h = world
        .spawn_body(RigidBodyDesc::dynamic(
            Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(),
            Pose2::from_xy(0.0, 1.0),
        ))
        .expect("spawn dynamic box");
    let kin_h = world
        .spawn_body(RigidBodyDesc::kinematic(Shape::circle(0.5).unwrap(), Pose2::from_xy(3.0, 1.0)))
        .expect("spawn kinematic body");
    world.step_fixed().expect("initial step");

    let baseline_digest = world.digest();
    let baseline_tick = world.tick();
    let baseline_len = world.len();
    let baseline_trace = world.format_trace_rows();

    let assert_unchanged = |w: &PhysicsWorld, ctx: &str| {
        assert_eq!(w.digest(), baseline_digest, "{ctx}: digest changed after rejected operation");
        assert_eq!(w.tick(), baseline_tick, "{ctx}: tick changed after rejected operation");
        assert_eq!(w.len(), baseline_len, "{ctx}: body count changed after rejected operation");
        assert_eq!(w.format_trace_rows(), baseline_trace, "{ctx}: trace changed after rejected operation");
    };

    // World setter rejections.
    assert_eq!(world.set_gravity(Vec2::new(f64::NAN, -9.81)), Err(PhysicsError::NonFiniteValue));
    assert_eq!(world.set_gravity(Vec2::new(0.0, f64::INFINITY)), Err(PhysicsError::NonFiniteValue));
    assert_eq!(
        world.set_solver_config(SolverConfig { velocity_iterations: 0, ..SolverConfig::default() }),
        Err(PhysicsError::InvalidSolverConfig)
    );
    assert_unchanged(&world, "world setters");

    // Invalid step timesteps.
    assert_eq!(world.step(0.0), Err(PhysicsError::InvalidTimestep));
    assert_eq!(world.step(-0.02), Err(PhysicsError::InvalidTimestep));
    for nf in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(matches!(world.step(nf), Err(PhysicsError::InvalidTimestep | PhysicsError::NonFiniteValue)));
    }
    assert_unchanged(&world, "invalid step dt");

    // Invalid RigidBodyDesc spawns.
    let valid_circle = Shape::circle(0.5).unwrap();
    let zero_density_mat = Material::new(0.5, 0.0, 0.0).unwrap();
    let bad_mat = Material { restitution: 1.5, ..Material::DEFAULT };

    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(valid_circle, Pose2::from_xy(f64::NAN, 0.0))),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(valid_circle, Pose2::from_xy(0.0, f64::INFINITY))),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(
        world.spawn_body(
            RigidBodyDesc::dynamic(valid_circle, Pose2::IDENTITY).with_velocity(Vec2::new(f64::NAN, 0.0), 0.0)
        ),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(
        world
            .spawn_body(RigidBodyDesc::dynamic(valid_circle, Pose2::IDENTITY).with_velocity(Vec2::ZERO, f64::INFINITY)),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(valid_circle, Pose2::IDENTITY).with_damping(-0.1, 0.0)),
        Err(PhysicsError::InvalidDamping)
    );
    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(valid_circle, Pose2::IDENTITY).with_damping(0.0, -0.5)),
        Err(PhysicsError::InvalidDamping)
    );
    assert!(matches!(
        world.spawn_body(RigidBodyDesc::dynamic(valid_circle, Pose2::IDENTITY).with_damping(f64::NAN, 0.0)),
        Err(PhysicsError::NonFiniteValue | PhysicsError::InvalidDamping)
    ));
    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(valid_circle, Pose2::IDENTITY).with_gravity_scale(f64::NAN)),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(Shape::Circle { radius: 0.0 }, Pose2::IDENTITY)),
        Err(PhysicsError::InvalidRadius)
    );
    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(Shape::Box { half_extents: Vec2::new(-1.0, 0.5) }, Pose2::IDENTITY)),
        Err(PhysicsError::InvalidHalfExtents)
    );
    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(Shape::Segment { a: Vec2::ZERO, b: Vec2::ZERO }, Pose2::IDENTITY)),
        Err(PhysicsError::DegenerateSegment)
    );
    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(valid_circle, Pose2::IDENTITY).with_material(bad_mat)),
        Err(PhysicsError::InvalidMaterial)
    );
    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(valid_circle, Pose2::IDENTITY).with_material(zero_density_mat)),
        Err(PhysicsError::InvalidMass)
    );
    assert_eq!(
        world.spawn_body(RigidBodyDesc::dynamic(
            Shape::segment(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0)).unwrap(),
            Pose2::IDENTITY
        )),
        Err(PhysicsError::InvalidMass)
    );
    assert_eq!(
        world.spawn_body(
            RigidBodyDesc::dynamic(valid_circle, Pose2::IDENTITY).with_mass_properties(MassProperties::ZERO)
        ),
        Err(PhysicsError::InvalidMass)
    );
    assert_unchanged(&world, "invalid spawns");

    // Non-finite mutator inputs on live dynamic, static, and kinematic bodies.
    for nf in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(world.set_pose(box_h.id, Pose2::from_xy(nf, 0.0)), Err(PhysicsError::NonFiniteValue));
        assert_eq!(world.set_linear_velocity(box_h.id, Vec2::new(nf, 0.0)), Err(PhysicsError::NonFiniteValue));
        assert_eq!(world.set_angular_velocity(box_h.id, nf), Err(PhysicsError::NonFiniteValue));
        assert_eq!(world.apply_force(box_h.id, Vec2::new(0.0, nf)), Err(PhysicsError::NonFiniteValue));
        assert_eq!(
            world.apply_force_at_point(box_h.id, Vec2::new(1.0, 0.0), Vec2::new(nf, 0.0)),
            Err(PhysicsError::NonFiniteValue)
        );
        assert_eq!(world.apply_torque(box_h.id, nf), Err(PhysicsError::NonFiniteValue));
        assert_eq!(world.apply_impulse(box_h.id, Vec2::new(nf, 0.0)), Err(PhysicsError::NonFiniteValue));
        assert_eq!(
            world.apply_impulse_at_point(box_h.id, Vec2::new(1.0, 0.0), Vec2::new(0.0, nf)),
            Err(PhysicsError::NonFiniteValue)
        );
        assert_eq!(world.apply_impulse(floor_h.id, Vec2::new(nf, 0.0)), Err(PhysicsError::NonFiniteValue));
        assert_eq!(
            world.set_kinematic_target(kin_h.id, Pose2::from_xy(nf, 1.0), DEFAULT_FIXED_DT),
            Err(PhysicsError::NonFiniteValue)
        );
        assert!(matches!(
            world.set_kinematic_target(kin_h.id, Pose2::from_xy(4.0, 1.0), nf),
            Err(PhysicsError::InvalidTimestep | PhysicsError::NonFiniteValue)
        ));
    }
    assert_eq!(world.set_kinematic_target(kin_h.id, Pose2::from_xy(4.0, 1.0), 0.0), Err(PhysicsError::InvalidTimestep));
    assert_eq!(
        world.set_kinematic_target(kin_h.id, Pose2::from_xy(4.0, 1.0), -0.02),
        Err(PhysicsError::InvalidTimestep)
    );
    assert_unchanged(&world, "non-finite mutators");
}

#[test]
fn unknown_and_duplicate_body_id_errors_no_mutation() {
    let mut world = PhysicsWorld::default();
    let id1 = BodyId::new(100);
    let unknown = BodyId::new(999_999);
    let circle = Shape::circle(0.5).unwrap();

    world.insert_body(id1, RigidBodyDesc::dynamic(circle, Pose2::from_xy(1.0, 2.0))).expect("insert body 100");
    let baseline_digest = world.digest();

    assert_eq!(
        world.insert_body(id1, RigidBodyDesc::dynamic(circle, Pose2::from_xy(5.0, 6.0))),
        Err(PhysicsError::DuplicateBody { id: id1 })
    );
    assert_eq!(world.set_pose(unknown, Pose2::IDENTITY), Err(PhysicsError::UnknownBody { id: unknown }));
    assert_eq!(world.set_linear_velocity(unknown, Vec2::X), Err(PhysicsError::UnknownBody { id: unknown }));
    assert_eq!(world.set_angular_velocity(unknown, 1.0), Err(PhysicsError::UnknownBody { id: unknown }));
    assert_eq!(
        world.set_kinematic_target(unknown, Pose2::IDENTITY, DEFAULT_FIXED_DT),
        Err(PhysicsError::UnknownBody { id: unknown })
    );
    assert_eq!(world.set_filter(unknown, CollisionFilter::NONE), Err(PhysicsError::UnknownBody { id: unknown }));
    assert_eq!(world.set_enabled(unknown, false), Err(PhysicsError::UnknownBody { id: unknown }));
    assert_eq!(world.wake_body(unknown), Err(PhysicsError::UnknownBody { id: unknown }));
    assert_eq!(world.set_sleeping(unknown, true), Err(PhysicsError::UnknownBody { id: unknown }));
    assert_eq!(world.apply_force(unknown, Vec2::X), Err(PhysicsError::UnknownBody { id: unknown }));
    assert_eq!(
        world.apply_force_at_point(unknown, Vec2::X, Vec2::ZERO),
        Err(PhysicsError::UnknownBody { id: unknown })
    );
    assert_eq!(world.apply_torque(unknown, 1.0), Err(PhysicsError::UnknownBody { id: unknown }));
    assert_eq!(world.apply_impulse(unknown, Vec2::X), Err(PhysicsError::UnknownBody { id: unknown }));
    assert_eq!(
        world.apply_impulse_at_point(unknown, Vec2::X, Vec2::ZERO),
        Err(PhysicsError::UnknownBody { id: unknown })
    );
    assert_eq!(world.remove_body(unknown), None);

    assert_eq!(world.digest(), baseline_digest, "duplicate/unknown errors must not mutate world");
    assert_eq!(world.len(), 1);
}

#[test]
fn body_types_static_kinematic_dynamic_and_query_sync() {
    // Part A: Static wall remains immovable under high-speed impact and direct force/impulse calls.
    let mut world = PhysicsWorld::default();
    let wall_pose = Pose2::from_xy(5.0, 0.0);
    let wall_h = world
        .spawn_body(
            RigidBodyDesc::static_body(Shape::box_half_extents(Vec2::new(0.5, 4.0)).unwrap(), wall_pose)
                .with_material(Material::new(0.0, 0.8, 1.0).unwrap()),
        )
        .expect("spawn wall");
    let striker_h = world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::circle(0.5).unwrap(), Pose2::from_xy(2.0, 0.0))
                .with_velocity(Vec2::new(10.0, 0.0), 0.0)
                .with_material(Material::new(0.0, 0.8, 1.0).unwrap())
                .with_can_sleep(false),
        )
        .expect("spawn striker");

    // Finite forces/impulses on static body are safe no-ops.
    world.apply_force(wall_h.id, Vec2::new(500.0, -500.0)).expect("static force no-op");
    world.apply_impulse(wall_h.id, Vec2::new(100.0, 0.0)).expect("static impulse no-op");
    world.apply_torque(wall_h.id, 50.0).expect("static torque no-op");

    for _ in 0..40 {
        world.step_fixed().expect("step");
        let wall = world.body(wall_h.id).unwrap();
        assert_eq!(wall.pose, wall_pose, "static wall pose must never change");
        assert_eq!(wall.linear_velocity, Vec2::ZERO, "static wall linear_velocity must remain zero");
        assert_eq!(wall.angular_velocity.to_bits(), 0.0_f64.to_bits(), "static wall angular_velocity must remain zero");

        let striker = world.body(striker_h.id).unwrap();
        assert!(striker.pose.translation.x < 4.55, "striker must not tunnel through static wall");
    }
    assert!(world.body(striker_h.id).unwrap().linear_velocity.x < -1.0, "striker must bounce back from static wall");

    // Part B: Kinematic pusher moves along commanded velocity and pushes dynamic crate without recoil.
    let mut kin_world = PhysicsWorld::default();
    let pusher_h = kin_world
        .spawn_body(
            RigidBodyDesc::kinematic(Shape::box_half_extents(Vec2::new(0.5, 1.0)).unwrap(), Pose2::from_xy(0.0, 0.0))
                .with_velocity(Vec2::new(4.0, 0.0), 0.0)
                .with_material(Material::new(0.0, 0.0, 1.0).unwrap()),
        )
        .expect("spawn pusher");
    let crate_h = kin_world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), Pose2::from_xy(1.5, 0.0))
                .with_material(Material::new(0.0, 0.0, 1.0).unwrap())
                .with_can_sleep(false),
        )
        .expect("spawn dynamic crate");

    for step_idx in 1_u32..=50 {
        kin_world.step_fixed().expect("kinematic step");
        let pusher = kin_world.body(pusher_h.id).unwrap();
        assert_approx(pusher.pose.translation.x, 4.0 * f64::from(step_idx) * DEFAULT_FIXED_DT, 1e-9, "kinematic x");
        assert_approx(pusher.pose.translation.y, 0.0, 1e-9, "kinematic y");
        assert_vec2_approx(pusher.linear_velocity, Vec2::new(4.0, 0.0), 1e-9, "kinematic velocity unchanged");
    }
    let pushed = kin_world.body(crate_h.id).unwrap();
    assert!(pushed.pose.translation.x > 4.5, "dynamic crate must be pushed ahead of kinematic body");
    assert!(pushed.linear_velocity.x >= 3.5, "dynamic crate must acquire pushing velocity");

    // Verify set_kinematic_target drives a kinematic body accurately over dt.
    let target = Pose2::from_xy_radians(4.5, 0.5, 0.1).unwrap();
    kin_world.set_kinematic_target(pusher_h.id, target, DEFAULT_FIXED_DT).expect("set_kinematic_target");
    kin_world.step_fixed().expect("step after kinematic target");
    let after_target = kin_world.body(pusher_h.id).unwrap();
    assert_vec2_approx(after_target.pose.translation, target.translation, 1e-6, "kinematic target translation");
    assert_approx(
        after_target.pose.rotation.angle_radians(),
        target.rotation.angle_radians(),
        1e-6,
        "kinematic target rotation",
    );

    // Part C: Dynamic gravity, one-step force clearing, torque, rotation lock & spatial query sync.
    let mut dyn_world = PhysicsWorld::with_gravity(Vec2::new(0.0, -10.0)).expect("gravity world");
    let free_h = dyn_world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), Pose2::from_xy(0.0, 10.0))
                .with_mass_properties(MassProperties::custom(2.0, 1.0, false).unwrap())
                .with_can_sleep(false),
        )
        .expect("spawn free body");
    let locked_h = dyn_world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), Pose2::from_xy(5.0, 10.0))
                .with_mass_properties(MassProperties::custom(2.0, 0.0, true).unwrap())
                .with_gravity_scale(0.0)
                .with_can_sleep(false),
        )
        .expect("spawn locked body");

    // Apply force + torque for step 1 only; force must NOT carry over to step 2.
    dyn_world.apply_force(free_h.id, Vec2::new(20.0, 0.0)).expect("apply force");
    dyn_world.apply_torque(free_h.id, 5.0).expect("apply torque");
    dyn_world.apply_torque(locked_h.id, 50.0).expect("apply torque on locked body");
    dyn_world
        .apply_impulse_at_point(locked_h.id, Vec2::new(0.0, 4.0), Vec2::new(5.4, 10.0))
        .expect("off-center impulse on locked body");

    dyn_world.step_fixed().expect("step 1");
    let vx_after_1 = dyn_world.body(free_h.id).unwrap().linear_velocity.x;
    let w_after_1 = dyn_world.body(free_h.id).unwrap().angular_velocity;
    assert_approx(vx_after_1, 0.2, 1e-6, "step 1 force delta vx = (20/2)*0.02");
    assert_approx(w_after_1, 0.1, 1e-6, "step 1 torque delta omega = (5/1)*0.02");
    assert_eq!(dyn_world.body(free_h.id).unwrap().force, Vec2::ZERO, "force must clear after step");
    assert_eq!(dyn_world.body(free_h.id).unwrap().torque.to_bits(), 0.0_f64.to_bits(), "torque must clear after step");

    dyn_world.step_fixed().expect("step 2");
    let b_free = dyn_world.body(free_h.id).unwrap();
    assert_approx(b_free.linear_velocity.x, vx_after_1, 1e-9, "step 2 horizontal velocity constant after force clears");
    assert_approx(b_free.linear_velocity.y, -0.4, 1e-6, "gravity acceleration over 2 steps");
    assert!(b_free.pose.rotation.angle_radians() > 0.0, "positive torque rotates CCW");

    let b_locked = dyn_world.body(locked_h.id).unwrap();
    assert_eq!(b_locked.angular_velocity.to_bits(), 0.0_f64.to_bits(), "lock_rotation forbids angular velocity");
    assert!(b_locked.pose.rotation.is_identity(), "lock_rotation keeps identity orientation");
    assert!(b_locked.linear_velocity.y > 0.5, "locked body still receives linear part of off-center impulse");

    // Spatial queries stay synchronized with updated rigid body poses.
    let free_pos = dyn_world.body(free_h.id).unwrap().pose.translation;
    let hits = dyn_world.query_point(free_pos, QueryFilter::ALL).expect("query_point");
    assert!(
        hits.iter().any(|h| h.collider == free_h.id.to_collider_id()),
        "query_point at updated dynamic body center must hit body"
    );
    let ray = Ray::new(Vec2::new(free_pos.x - 3.0, free_pos.y), Vec2::X).unwrap();
    let ray_hit = dyn_world
        .raycast_first(ray, 5.0, QueryFilter::solids(LayerMask::ALL), InitialOverlapPolicy::ReportAtZero)
        .expect("raycast")
        .expect("ray must hit moved body");
    assert_eq!(ray_hit.collider, free_h.id.to_collider_id());
}

// ---------------------------------------------------------------------------
// Section 2: Contact Manifolds, Restitution, Friction, Angular Impulse & Stacking
// ---------------------------------------------------------------------------

#[test]
fn contact_manifold_shapes_and_canonical_ordering() {
    let unit_box = Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap();

    // Disjoint shapes produce None.
    assert!(contact_manifold(unit_box, Pose2::from_xy(0.0, 0.0), unit_box, Pose2::from_xy(2.0, 0.0)).is_none());

    // Stacked flat Box-Box overlap yields a 2-point stable face manifold with ascending feature_id.
    let m_box = contact_manifold(unit_box, Pose2::from_xy(0.0, 0.95), unit_box, Pose2::from_xy(0.0, 0.0))
        .expect("overlapping stacked boxes must produce manifold");
    assert_unit_normal(m_box.normal, "box-box manifold normal");
    assert!(m_box.normal.y > 0.99, "normal must point from B (bottom) toward A (top), got {:?}", m_box.normal);
    assert_eq!(m_box.point_count, 2, "flat box-box face contact must emit 2 manifold points");
    let pts = m_box.as_slice();
    assert_eq!(pts.len(), 2);
    assert!(pts[0].feature_id <= pts[1].feature_id, "manifold points must be sorted by ascending feature_id");
    for p in pts {
        assert!(p.point.is_finite());
        assert_approx(p.depth, 0.05, 1e-6, "box-box penetration depth");
    }
    assert_approx(m_box.max_depth(), 0.05, 1e-6, "box-box max_depth");
    assert!(m_box.representative_point().is_finite());

    // Concentric Circle-Circle uses canonical Vec2::X fallback normal.
    let c = Shape::circle(0.5).unwrap();
    let m_concentric = contact_manifold(c, Pose2::IDENTITY, c, Pose2::IDENTITY).expect("concentric circles");
    assert_vec2_approx(m_concentric.normal, Vec2::X, 1e-9, "concentric canonical normal Vec2::X");
    assert_approx(m_concentric.max_depth(), 1.0, 1e-9, "concentric depth = r_a + r_b");

    // Mixed pairs: Circle-Box, Box-Segment, Box-Capsule, Capsule-Capsule.
    let seg = Shape::segment(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0)).unwrap();
    let cap = Shape::capsule(Vec2::new(-0.5, 0.0), Vec2::new(0.5, 0.0), 0.25).unwrap();
    for (name, a, pa, b, pb) in [
        ("circle-box", c, Pose2::from_xy(0.0, 0.9), unit_box, Pose2::IDENTITY),
        ("box-segment", unit_box, Pose2::from_xy(0.0, 0.4), seg, Pose2::IDENTITY),
        ("box-capsule", unit_box, Pose2::from_xy(0.0, 0.7), cap, Pose2::IDENTITY),
        ("capsule-capsule", cap, Pose2::from_xy(0.0, 0.45), cap, Pose2::IDENTITY),
    ] {
        let m = contact_manifold(a, pa, b, pb).unwrap_or_else(|| panic!("{name} must overlap"));
        assert_unit_normal(m.normal, name);
        assert!((1..=2).contains(&m.point_count), "{name}: point_count in 1..=2");
        assert!(m.max_depth() >= 0.0 && m.max_depth().is_finite(), "{name}: finite non-negative depth");
    }
}

#[test]
fn head_on_elastic_collision_conserves_momentum_and_energy() {
    let solver = SolverConfig { restitution_threshold: 0.5, ..SolverConfig::default() };
    let elastic = Material::new(0.0, 1.0, 1.0).unwrap();
    let circle = Shape::circle(0.5).unwrap();

    // Case 1: Newton's cradle (equal mass, A moves at +6.0 into stationary B).
    let mut world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, solver).expect("elastic world");
    let a = world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-1.2, 0.0))
                .with_velocity(Vec2::new(6.0, 0.0), 0.0)
                .with_material(elastic)
                .with_damping(0.0, 0.0)
                .with_can_sleep(false),
        )
        .expect("spawn A");
    let b = world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(1.2, 0.0))
                .with_velocity(Vec2::ZERO, 0.0)
                .with_material(elastic)
                .with_damping(0.0, 0.0)
                .with_can_sleep(false),
        )
        .expect("spawn B");

    let mass = world.body(a.id).unwrap().mass.mass;
    let p0 = mass * 6.0;
    let ke0 = body_kinetic_energy(world.body(a.id).unwrap()) + body_kinetic_energy(world.body(b.id).unwrap());

    let mut collided = false;
    for _ in 0..45 {
        let rep = world.step_fixed().expect("step elastic");
        assert_all_bodies_finite(&world, "elastic cradle");
        if !rep.collision_events.is_empty() {
            collided = true;
        }
    }
    assert!(collided, "head-on circles must collide");

    let ba = world.body(a.id).unwrap();
    let bb = world.body(b.id).unwrap();
    let p_final = mass * (ba.linear_velocity.x + bb.linear_velocity.x);
    let ke_final = body_kinetic_energy(ba) + body_kinetic_energy(bb);

    assert_approx(ba.linear_velocity.x, 0.0, 1e-3, "elastic cradle A stops after velocity swap");
    assert_approx(bb.linear_velocity.x, 6.0, 1e-3, "elastic cradle B acquires A velocity");
    assert_approx(ba.linear_velocity.y, 0.0, 1e-9, "elastic cradle zero lateral drift A");
    assert_approx(bb.linear_velocity.y, 0.0, 1e-9, "elastic cradle zero lateral drift B");
    assert_approx(p_final, p0, 1e-6, "elastic linear momentum conserved");
    assert!(
        (ke_final - ke0).abs() / ke0 <= 1e-4,
        "elastic kinetic energy must be conserved within 1e-4 rel: ke0={ke0}, ke_final={ke_final}"
    );

    // Case 2: Symmetric opposing impact (+5.0 vs -5.0) -> velocities invert (-5.0 vs +5.0).
    let mut sym_world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, solver).expect("sym elastic world");
    let sa = sym_world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-1.2, 0.0))
                .with_velocity(Vec2::new(5.0, 0.0), 0.0)
                .with_material(elastic)
                .with_can_sleep(false),
        )
        .unwrap();
    let sb = sym_world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(1.2, 0.0))
                .with_velocity(Vec2::new(-5.0, 0.0), 0.0)
                .with_material(elastic)
                .with_can_sleep(false),
        )
        .unwrap();

    for _ in 0..30 {
        sym_world.step_fixed().expect("step symmetric elastic");
    }
    assert_approx(sym_world.body(sa.id).unwrap().linear_velocity.x, -5.0, 1e-3, "symmetric elastic A rebound");
    assert_approx(sym_world.body(sb.id).unwrap().linear_velocity.x, 5.0, 1e-3, "symmetric elastic B rebound");
}

#[test]
fn inelastic_collision_zero_bounce_and_restitution_progression() {
    let circle = Shape::circle(0.5).unwrap();
    let inelastic = Material::new(0.0, 0.0, 1.0).unwrap();

    // Part A: Head-on completely inelastic collision -> bodies match velocity with zero separation bounce.
    let mut world = PhysicsWorld::default();
    let a = world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-1.2, 0.0))
                .with_velocity(Vec2::new(6.0, 0.0), 0.0)
                .with_material(inelastic)
                .with_can_sleep(false),
        )
        .unwrap();
    let b = world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(1.2, 0.0))
                .with_velocity(Vec2::ZERO, 0.0)
                .with_material(inelastic)
                .with_can_sleep(false),
        )
        .unwrap();

    let mass = world.body(a.id).unwrap().mass.mass;
    let p0 = mass * 6.0;
    let ke0 = body_kinetic_energy(world.body(a.id).unwrap());

    for _ in 0..40 {
        world.step_fixed().expect("inelastic step");
    }
    let ba = world.body(a.id).unwrap();
    let bb = world.body(b.id).unwrap();
    let sep_vel = (bb.linear_velocity.x - ba.linear_velocity.x).abs();
    let p_final = mass * (ba.linear_velocity.x + bb.linear_velocity.x);
    let ke_final = body_kinetic_energy(ba) + body_kinetic_energy(bb);

    assert!(sep_vel <= 1e-3, "completely inelastic collision must have zero bounce separation, got {sep_vel}");
    assert_approx(ba.linear_velocity.x, 3.0, 1e-3, "inelastic merged velocity A");
    assert_approx(bb.linear_velocity.x, 3.0, 1e-3, "inelastic merged velocity B");
    assert_approx(p_final, p0, 1e-5, "inelastic momentum conserved");
    assert!(ke_final <= ke0 * 0.55, "inelastic collision must dissipate ~50% KE: ke0={ke0}, ke_final={ke_final}");

    // Part B: Drop tests onto static floor across restitution {0.0, 0.5, 1.0}.
    let measure_rebound_peak = |restitution: f64| -> (f64, f64) {
        let mat = Material::new(0.0, restitution, 1.0).unwrap();
        let mut w = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).unwrap();
        w.spawn_body(
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(10.0, 0.5)).unwrap(),
                Pose2::from_xy(0.0, -0.5),
            )
            .with_material(mat),
        )
        .unwrap();
        let ball = w
            .spawn_body(
                RigidBodyDesc::dynamic(Shape::circle(0.5).unwrap(), Pose2::from_xy(0.0, 4.0))
                    .with_material(mat)
                    .with_can_sleep(false),
            )
            .unwrap();

        let mut hit_floor = false;
        let mut peak_y_after_hit = 0.0_f64;
        let mut max_vy_after_hit = 0.0_f64;
        for _ in 0..120 {
            let rep = w.step_fixed().expect("drop step");
            let b = w.body(ball.id).unwrap();
            if !rep.collision_events.is_empty() {
                hit_floor = true;
            }
            if hit_floor {
                peak_y_after_hit = peak_y_after_hit.max(b.pose.translation.y);
                max_vy_after_hit = max_vy_after_hit.max(b.linear_velocity.y);
            }
        }
        assert!(hit_floor, "ball must strike floor for restitution={restitution}");
        (peak_y_after_hit, max_vy_after_hit)
    };

    let (peak_0, vy_0) = measure_rebound_peak(0.0);
    let (peak_half, _vy_half) = measure_rebound_peak(0.5);
    let (peak_1, _vy_1) = measure_rebound_peak(1.0);

    assert!(vy_0 <= 0.1, "restitution=0.0 must not bounce upward, got max vy={vy_0}");
    assert!(peak_0 <= 0.6, "restitution=0.0 must stay on floor, got peak_y={peak_0}");
    assert!(
        peak_0 < peak_half && peak_half < peak_1,
        "rebound heights must strictly increase with restitution: e=0 ({peak_0}), e=0.5 ({peak_half}), e=1.0 ({peak_1})"
    );
    assert!(peak_1 > 2.5, "restitution=1.0 must rebound high from y=4.0, got peak_y={peak_1}");
}

#[test]
fn static_and_dynamic_friction_horizontal_and_inclined_ramp() {
    // Part A: Horizontal push below vs above static friction threshold, then kinetic deceleration to rest.
    let mut world = PhysicsWorld::with_gravity(Vec2::new(0.0, -10.0)).expect("friction world");
    let mat = Material::new(0.3, 0.0, 1.0).unwrap().with_static_friction(0.8).unwrap();
    world
        .spawn_body(
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(30.0, 0.5)).unwrap(),
                Pose2::from_xy(0.0, -0.5),
            )
            .with_material(mat),
        )
        .unwrap();
    let block = world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), Pose2::from_xy(0.0, 0.5))
                .with_mass_properties(MassProperties::custom(1.0, 0.0, true).unwrap())
                .with_material(mat)
                .with_can_sleep(false),
        )
        .unwrap();

    // Establish resting normal contact (N = m*g = 10.0, static threshold = mu_s*N = 8.0).
    for _ in 0..10 {
        world.step_fixed().unwrap();
    }
    let x_settled = world.body(block.id).unwrap().pose.translation.x;

    // Sub-threshold horizontal force (4.0 < 8.0): block remains stationary.
    for _ in 0..40 {
        world.apply_force(block.id, Vec2::new(4.0, 0.0)).unwrap();
        world.step_fixed().unwrap();
    }
    let after_sub = world.body(block.id).unwrap();
    assert!(
        (after_sub.pose.translation.x - x_settled).abs() < 0.05,
        "force below static friction threshold must not slide block: dx={}",
        after_sub.pose.translation.x - x_settled
    );
    assert!(after_sub.linear_velocity.x.abs() < 0.05, "velocity must stay ~0 below static friction");

    // Super-threshold horizontal force (14.0 > 8.0): block breaks free and slides forward.
    for _ in 0..30 {
        world.apply_force(block.id, Vec2::new(14.0, 0.0)).unwrap();
        world.step_fixed().unwrap();
    }
    let after_push = world.body(block.id).unwrap();
    assert!(
        after_push.pose.translation.x - x_settled > 1.0,
        "force above static friction must slide block forward: dx={}",
        after_push.pose.translation.x - x_settled
    );
    assert!(after_push.linear_velocity.x > 2.0, "block must accelerate once static friction breaks");

    // Release external force and verify kinetic friction decelerates sliding block cleanly to rest.
    world.set_linear_velocity(block.id, Vec2::new(3.0, 0.0)).unwrap();
    let x_before_coast = world.body(block.id).unwrap().pose.translation.x;
    for _ in 0..100 {
        world.step_fixed().unwrap();
    }
    let after_coast = world.body(block.id).unwrap();
    let coast_dist = after_coast.pose.translation.x - x_before_coast;
    assert!(coast_dist > 0.2 && coast_dist < 4.0, "kinetic friction coast distance out of bounds: {coast_dist}");
    assert!(
        after_coast.linear_velocity.x.abs() < 0.05,
        "kinetic friction must bring sliding block to rest, got vx={}",
        after_coast.linear_velocity.x
    );

    // Part B: Inclined ramp (theta = 0.35 rad, tan(theta) ~= 0.365): high friction sticks, low slides.
    let theta = 0.35_f64;
    let ramp_rot = Rot2::from_radians(-theta).unwrap();
    let ramp_normal = Vec2::new(theta.sin(), theta.cos());
    let down_slope = Vec2::new(theta.cos(), -theta.sin());
    let box_start = -down_slope * 4.0 + ramp_normal * 1.0;

    let run_ramp = |friction: f64, static_friction: f64| -> (f64, f64) {
        let ramp_mat = Material::new(friction, 0.0, 1.0).unwrap().with_static_friction(static_friction).unwrap();
        let mut rw = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).unwrap();
        rw.spawn_body(
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(12.0, 0.5)).unwrap(),
                Pose2::new(Vec2::ZERO, ramp_rot),
            )
            .with_material(ramp_mat),
        )
        .unwrap();
        let slider = rw
            .spawn_body(
                RigidBodyDesc::dynamic(
                    Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(),
                    Pose2::new(box_start, ramp_rot),
                )
                .with_material(ramp_mat)
                .with_can_sleep(false),
            )
            .unwrap();

        for _ in 0..80 {
            rw.step_fixed().unwrap();
            assert_all_bodies_finite(&rw, "inclined ramp");
        }
        let b = rw.body(slider.id).unwrap();
        let disp = (b.pose.translation - box_start).dot(down_slope);
        let speed = b.linear_velocity.dot(down_slope);
        (disp, speed)
    };

    let (high_disp, high_speed) = run_ramp(0.85, 0.95);
    let (low_disp, low_speed) = run_ramp(0.05, 0.05);

    assert!(high_disp.abs() < 0.15, "high-friction block on ramp must hold position, got disp={high_disp}");
    assert!(high_speed.abs() < 0.2, "high-friction block speed must remain near zero, got speed={high_speed}");
    assert!(low_disp > 1.5, "low-friction block must slide down ramp, got disp={low_disp}");
    assert!(low_speed > 1.5, "low-friction block must accelerate down ramp, got speed={low_speed}");
}

#[test]
fn off_center_impact_and_torque_rotation_integration() {
    let plank_shape = Shape::box_half_extents(Vec2::new(2.0, 0.4)).unwrap();

    // Case A: Explicit off-center impulse produces CCW angular velocity & rotation integration.
    let mut world = PhysicsWorld::default();
    let plank = world.spawn_body(RigidBodyDesc::dynamic(plank_shape, Pose2::IDENTITY).with_can_sleep(false)).unwrap();
    world.apply_impulse_at_point(plank.id, Vec2::new(0.0, 4.0), Vec2::new(1.8, 0.0)).unwrap();
    let before_step = world.body(plank.id).unwrap();
    assert!(before_step.linear_velocity.y > 0.0, "off-center upward impulse adds +Y linear velocity");
    assert!(before_step.angular_velocity > 0.0, "impulse at +X tip adds positive CCW angular velocity");

    for _ in 0..20 {
        world.step_fixed().unwrap();
    }
    let after_step = world.body(plank.id).unwrap();
    assert!(after_step.pose.rotation.angle_radians() > 0.1, "plank must integrate CCW rotation");

    // Case B: Symmetric physical off-center collisions induce opposite-sign angular velocities.
    let run_off_center_strike = |strike_x: f64| -> (f64, f64) {
        let mut sw = PhysicsWorld::default();
        let mat = Material::new(0.1, 0.8, 1.0).unwrap();
        let target = sw
            .spawn_body(RigidBodyDesc::dynamic(plank_shape, Pose2::IDENTITY).with_material(mat).with_can_sleep(false))
            .unwrap();
        let proj_shape = Shape::circle(0.3).unwrap();
        sw.spawn_body(
            RigidBodyDesc::dynamic(proj_shape, Pose2::from_xy(strike_x, -1.2))
                .with_mass_properties(MassProperties::from_mass_and_shape(proj_shape, 2.0, false).unwrap())
                .with_velocity(Vec2::new(0.0, 10.0), 0.0)
                .with_material(mat)
                .with_can_sleep(false),
        )
        .unwrap();

        for _ in 0..25 {
            sw.step_fixed().unwrap();
            assert_all_bodies_finite(&sw, "off-center strike");
        }
        let b = sw.body(target.id).unwrap();
        (b.angular_velocity, b.pose.rotation.angle_radians())
    };

    let (w_right, angle_right) = run_off_center_strike(1.5);
    let (w_left, angle_left) = run_off_center_strike(-1.5);

    assert!(w_right > 0.2, "striking right side from below must induce positive CCW omega, got {w_right}");
    assert!(angle_right > 0.05, "striking right side must rotate CCW, got {angle_right}");
    assert!(w_left < -0.2, "striking left side from below must induce negative CW omega, got {w_left}");
    assert!(angle_left < -0.05, "striking left side must rotate CW, got {angle_left}");
    assert_approx(w_right, -w_left, 1e-4, "symmetric off-center strikes must produce mirrored angular velocities");
}

#[test]
fn multi_box_vertical_stack_stability_250_steps() {
    let mut world = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).unwrap();
    let mat = Material::new(0.6, 0.0, 1.0).unwrap();

    world
        .spawn_body(
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(20.0, 0.5)).unwrap(),
                Pose2::from_xy(0.0, -0.5),
            )
            .with_material(mat),
        )
        .unwrap();

    let box_shape = Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap();
    let mut crates = Vec::new();
    for level in 0_u32..4 {
        let y = 0.5 + f64::from(level);
        let h = world
            .spawn_body(RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(0.0, y)).with_material(mat))
            .expect("spawn stacked crate");
        crates.push(h);
    }

    for step in 1..=250 {
        world.step_fixed().expect("stack step");
        assert_all_bodies_finite(&world, &format!("stack step {step}"));
        for (idx, h) in crates.iter().enumerate() {
            let b = world.body(h.id).unwrap();
            assert!(
                b.pose.translation.y >= 0.4,
                "step {step}: crate {idx} tunneled into floor at y={}",
                b.pose.translation.y
            );
            assert!(
                b.pose.translation.y < 5.0 && b.pose.translation.x.abs() < 1.0,
                "step {step}: crate {idx} escaped stack bounds at {:?}",
                b.pose.translation
            );
            assert!(
                b.linear_velocity.length() < 10.0,
                "step {step}: crate {idx} velocity exploded to {}",
                b.linear_velocity.length()
            );
        }
    }

    let mut prev_y = -0.5_f64;
    for (idx, h) in crates.iter().enumerate() {
        let b = world.body(h.id).unwrap();
        let expected_y = 0.5 + idx as f64;
        assert!(b.pose.translation.y > prev_y + 0.8, "crate {idx} collapsed into support below");
        assert_approx(b.pose.translation.y, expected_y, 0.15, &format!("crate {idx} final height"));
        assert!(b.pose.translation.x.abs() < 0.25, "crate {idx} drifted laterally: x={}", b.pose.translation.x);
        assert!(
            b.pose.rotation.angle_radians().abs() < 0.25,
            "crate {idx} tilted excessively: rot={}",
            b.pose.rotation.angle_radians()
        );
        assert!(b.linear_velocity.length() < 0.1, "crate {idx} failed to settle: v={:?}", b.linear_velocity);
        prev_y = b.pose.translation.y;
    }
}

// ---------------------------------------------------------------------------
// Section 3: Sleep & Wake Lifecycle
// ---------------------------------------------------------------------------

#[test]
fn sleep_transition_and_sleep_disable_guards() {
    let mut world = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).unwrap();
    let mat = Material::new(0.6, 0.0, 1.0).unwrap();
    world
        .spawn_body(
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(20.0, 0.5)).unwrap(),
                Pose2::from_xy(0.0, -0.5),
            )
            .with_material(mat),
        )
        .unwrap();

    let box_shape = Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap();
    let sleeper = world
        .spawn_body(
            RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(0.0, 0.55)).with_material(mat).with_can_sleep(true),
        )
        .unwrap();
    let insomniac = world
        .spawn_body(
            RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(3.0, 0.55)).with_material(mat).with_can_sleep(false),
        )
        .unwrap();

    let mut slept_at_tick: Option<u64> = None;
    for _ in 0..200 {
        world.step_fixed().unwrap();
        assert!(!world.body(insomniac.id).unwrap().sleeping, "can_sleep=false body must never enter sleep");
        if slept_at_tick.is_none() && world.body(sleeper.id).unwrap().sleeping {
            slept_at_tick = Some(world.tick());
        }
    }
    assert!(slept_at_tick.is_some(), "can_sleep=true resting body must transition to sleeping within 200 steps");
    let sleeping_body = world.body(sleeper.id).unwrap();
    assert!(sleeping_body.sleeping);
    assert_eq!(sleeping_body.linear_velocity, Vec2::ZERO);
    assert_eq!(sleeping_body.angular_velocity.to_bits(), 0.0_f64.to_bits());

    // Global SolverConfig::allow_sleep = false prevents sleeping even when body.can_sleep = true.
    let no_sleep_cfg = SolverConfig { allow_sleep: false, ..SolverConfig::default() };
    let mut awake_world = PhysicsWorld::new(Vec2::new(0.0, -9.81), DEFAULT_CELL_SIZE, no_sleep_cfg).unwrap();
    awake_world
        .spawn_body(
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(10.0, 0.5)).unwrap(),
                Pose2::from_xy(0.0, -0.5),
            )
            .with_material(mat),
        )
        .unwrap();
    let b = awake_world
        .spawn_body(RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(0.0, 0.5)).with_material(mat).with_can_sleep(true))
        .unwrap();
    for _ in 0..150 {
        awake_world.step_fixed().unwrap();
        assert!(!awake_world.body(b.id).unwrap().sleeping, "allow_sleep=false must keep bodies awake");
    }
}

#[test]
fn wake_triggers_impulse_force_explicit_floor_removal_and_projectile() {
    let make_sleeping_scene = || -> (PhysicsWorld, BodyHandle, BodyHandle) {
        let mut w = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).unwrap();
        let mat = Material::new(0.5, 0.0, 1.0).unwrap();
        let floor = w
            .spawn_body(
                RigidBodyDesc::static_body(
                    Shape::box_half_extents(Vec2::new(20.0, 0.5)).unwrap(),
                    Pose2::from_xy(0.0, -0.5),
                )
                .with_material(mat),
            )
            .unwrap();
        let crate_h = w
            .spawn_body(
                RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), Pose2::from_xy(0.0, 0.5))
                    .with_material(mat)
                    .with_can_sleep(true),
            )
            .unwrap();
        for _ in 0..200 {
            w.step_fixed().unwrap();
            if w.body(crate_h.id).unwrap().sleeping {
                break;
            }
        }
        assert!(w.body(crate_h.id).unwrap().sleeping, "fixture crate must reach sleep state");
        (w, floor, crate_h)
    };

    // Trigger 1: External impulse wakes sleeping body and moves it.
    {
        let (mut w, _, crate_h) = make_sleeping_scene();
        let x0 = w.body(crate_h.id).unwrap().pose.translation.x;
        w.apply_impulse(crate_h.id, Vec2::new(4.0, 0.0)).unwrap();
        assert!(!w.body(crate_h.id).unwrap().sleeping, "apply_impulse must immediately wake sleeping body");
        for _ in 0..15 {
            w.step_fixed().unwrap();
        }
        assert!(w.body(crate_h.id).unwrap().pose.translation.x > x0 + 0.2, "impulse must displace woken body");
    }

    // Trigger 2: External force wakes sleeping body and moves it.
    {
        let (mut w, _, crate_h) = make_sleeping_scene();
        let x0 = w.body(crate_h.id).unwrap().pose.translation.x;
        w.apply_force(crate_h.id, Vec2::new(40.0, 0.0)).unwrap();
        assert!(!w.body(crate_h.id).unwrap().sleeping, "apply_force must immediately wake sleeping body");
        for _ in 0..15 {
            w.apply_force(crate_h.id, Vec2::new(40.0, 0.0)).unwrap();
            w.step_fixed().unwrap();
        }
        assert!(w.body(crate_h.id).unwrap().pose.translation.x > x0 + 0.2, "force must displace woken body");
    }

    // Trigger 3: Explicit wake_body / wake_body_handle and set_sleeping.
    {
        let (mut w, _, crate_h) = make_sleeping_scene();
        w.wake_body_handle(crate_h).unwrap();
        assert!(!w.body(crate_h.id).unwrap().sleeping, "wake_body_handle must wake body");
        assert_eq!(w.body(crate_h.id).unwrap().sleep_timer.to_bits(), 0.0_f64.to_bits());
        w.set_sleeping_handle(crate_h, true).unwrap();
        assert!(w.body(crate_h.id).unwrap().sleeping, "set_sleeping(true) must sleep body");
        w.wake_body(crate_h.id).unwrap();
        assert!(!w.body(crate_h.id).unwrap().sleeping, "wake_body must wake body");
    }

    // Trigger 4: Removing supporting static floor wakes sleeping body and lets it fall under gravity.
    {
        let (mut w, floor, crate_h) = make_sleeping_scene();
        let y0 = w.body(crate_h.id).unwrap().pose.translation.y;
        w.despawn_body(floor).expect("despawn floor");
        for _ in 0..35 {
            w.step_fixed().unwrap();
        }
        let b = w.body(crate_h.id).unwrap();
        assert!(!b.sleeping, "removing supporting floor must wake sleeping body");
        assert!(
            b.pose.translation.y < y0 - 0.8,
            "unsupported body must fall under gravity, y={}",
            b.pose.translation.y
        );
        assert!(b.linear_velocity.y < -2.0, "falling body must gain downward velocity, vy={}", b.linear_velocity.y);
    }

    // Trigger 5: Incoming projectile impact wakes sleeping body and transfers momentum.
    {
        let (mut w, _, crate_h) = make_sleeping_scene();
        let x0 = w.body(crate_h.id).unwrap().pose.translation.x;
        let proj = Shape::circle(0.35).unwrap();
        w.spawn_body(
            RigidBodyDesc::dynamic(proj, Pose2::from_xy(-2.2, 0.5))
                .with_mass_properties(MassProperties::from_mass_and_shape(proj, 2.0, false).unwrap())
                .with_velocity(Vec2::new(10.0, 0.0), 0.0)
                .with_gravity_scale(0.0)
                .with_material(Material::new(0.1, 0.5, 1.0).unwrap()),
        )
        .unwrap();

        let mut woke_by_impact = false;
        for _ in 0..35 {
            w.step_fixed().unwrap();
            if !w.body(crate_h.id).unwrap().sleeping {
                woke_by_impact = true;
            }
        }
        let b = w.body(crate_h.id).unwrap();
        assert!(woke_by_impact, "projectile impact must wake sleeping body");
        assert!(b.pose.translation.x > x0 + 0.3, "projectile impact must push woken body, x={}", b.pose.translation.x);
    }
}

// ---------------------------------------------------------------------------
// Section 4: Collision Layers, Canonical Events & Generational Handles
// ---------------------------------------------------------------------------

#[test]
fn collision_layers_disable_response_and_events() {
    let l0 = LayerMask::bit(0).unwrap();
    let l1 = LayerMask::bit(1).unwrap();
    let l2 = LayerMask::bit(2).unwrap();
    let circle = Shape::circle(0.5).unwrap();

    // Non-interacting layers pass through each other with zero velocity change and zero events.
    let mut world = PhysicsWorld::default();
    let a = world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-1.5, 0.0))
                .with_velocity(Vec2::new(6.0, 0.0), 0.0)
                .with_filter(CollisionFilter::new(l0, l0))
                .with_can_sleep(false),
        )
        .unwrap();
    let b = world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(1.5, 0.0))
                .with_velocity(Vec2::new(-6.0, 0.0), 0.0)
                .with_filter(CollisionFilter::new(l1, l1))
                .with_can_sleep(false),
        )
        .unwrap();
    // Asymmetric mask (membership L0, mask L1) vs (membership L1, mask L2) must also NOT collide.
    let c = world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-1.5, 4.0))
                .with_velocity(Vec2::new(6.0, 0.0), 0.0)
                .with_filter(CollisionFilter::new(l0, l1))
                .with_can_sleep(false),
        )
        .unwrap();
    let d = world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(1.5, 4.0))
                .with_velocity(Vec2::new(-6.0, 0.0), 0.0)
                .with_filter(CollisionFilter::new(l1, l2))
                .with_can_sleep(false),
        )
        .unwrap();
    // Disabled collider in the path of A must also produce zero collision response or events.
    let disabled = world
        .spawn_body(
            RigidBodyDesc::static_body(Shape::box_half_extents(Vec2::new(0.5, 2.0)).unwrap(), Pose2::from_xy(0.0, 0.0))
                .with_filter(CollisionFilter::ALL)
                .with_enabled(false),
        )
        .unwrap();
    assert!(!world.body(disabled.id).unwrap().enabled);

    for _ in 0..30 {
        let rep = world.step_fixed().unwrap();
        assert!(rep.collision_events.is_empty(), "non-interacting/disabled bodies must emit zero CollisionEvents");
        assert_eq!(rep.active_contacts, 0);
    }

    assert_approx(world.body(a.id).unwrap().linear_velocity.x, 6.0, 1e-9, "A velocity unchanged");
    assert_approx(world.body(b.id).unwrap().linear_velocity.x, -6.0, 1e-9, "B velocity unchanged");
    assert!(world.body(a.id).unwrap().pose.translation.x > world.body(b.id).unwrap().pose.translation.x);
    assert_approx(world.body(c.id).unwrap().linear_velocity.x, 6.0, 1e-9, "asymmetric C velocity unchanged");
    assert_approx(world.body(d.id).unwrap().linear_velocity.x, -6.0, 1e-9, "asymmetric D velocity unchanged");
    assert!(world.body(c.id).unwrap().pose.translation.x > world.body(d.id).unwrap().pose.translation.x);

    // Re-enabling layer interaction via set_filter restores collision response and events.
    world.set_pose(a.id, Pose2::from_xy(-1.2, 0.0)).unwrap();
    world.set_pose(b.id, Pose2::from_xy(1.2, 0.0)).unwrap();
    world.set_filter(a.id, CollisionFilter::new(l0, l0 | l1)).unwrap();
    world.set_filter(b.id, CollisionFilter::new(l1, l0 | l1)).unwrap();

    let mut saw_collision = false;
    for _ in 0..25 {
        let rep = world.step_fixed().unwrap();
        if !rep.collision_events.is_empty() {
            saw_collision = true;
            break;
        }
    }
    assert!(saw_collision, "updating filter via set_filter must enable collision events");
}

#[test]
fn collision_and_sensor_event_lifecycle_and_canonical_ordering() {
    // Part A: Solid collision Started -> Persisted -> Ended lifecycle.
    let mut solid_world = PhysicsWorld::with_gravity(Vec2::new(0.0, -10.0)).unwrap();
    let floor_id = BodyId::new(20);
    let box_id = BodyId::new(10); // Deliberately box_id < floor_id to verify canonical (a < b) ordering.
    solid_world
        .insert_body(
            floor_id,
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(10.0, 0.5)).unwrap(),
                Pose2::from_xy(0.0, -0.5),
            )
            .with_material(Material::new(0.5, 0.0, 1.0).unwrap())
            .with_user_data(200),
        )
        .unwrap();
    solid_world
        .insert_body(
            box_id,
            RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), Pose2::from_xy(0.0, 0.58))
                .with_material(Material::new(0.5, 0.0, 1.0).unwrap())
                .with_can_sleep(false)
                .with_user_data(100),
        )
        .unwrap();

    let mut solid_kinds = Vec::new();
    for _ in 0..15 {
        let rep = solid_world.step_fixed().unwrap();
        for ev in &rep.collision_events {
            assert_eq!(ev.a, box_id, "canonical CollisionEvent.a must be min(id_a, id_b)");
            assert_eq!(ev.b, floor_id, "canonical CollisionEvent.b must be max(id_a, id_b)");
            assert!(ev.a < ev.b);
            assert_eq!(ev.user_data_a, 100);
            assert_eq!(ev.user_data_b, 200);
            assert_unit_normal(ev.normal, "active collision event normal");
            assert!(ev.point.is_finite());
            assert!(ev.max_depth >= 0.0 && ev.max_depth.is_finite());
            assert!(ev.total_normal_impulse >= 0.0 && ev.total_normal_impulse.is_finite());
            assert!(ev.total_tangent_impulse >= 0.0 && ev.total_tangent_impulse.is_finite());
            solid_kinds.push(ev.kind);
        }
    }
    assert!(solid_kinds.len() >= 3, "expected Started followed by Persisted events, got {solid_kinds:?}");
    assert_eq!(solid_kinds[0], CollisionEventKind::Started);
    assert!(solid_kinds[1..].iter().all(|&k| k == CollisionEventKind::Persisted));
    assert_eq!(solid_world.active_contact_count(box_id), 1);

    // Launch box upward so contact ends cleanly with canonical zeroed Ended event.
    solid_world.apply_impulse(box_id, Vec2::new(0.0, 18.0)).unwrap();
    let mut ended_count = 0_usize;
    for _ in 0..15 {
        let rep = solid_world.step_fixed().unwrap();
        for ev in &rep.collision_events {
            if ev.kind == CollisionEventKind::Ended {
                ended_count += 1;
                assert_eq!(ev.a, box_id);
                assert_eq!(ev.b, floor_id);
                assert_eq!(ev.normal, Vec2::ZERO);
                assert_eq!(ev.point, Vec2::ZERO);
                assert_eq!(ev.max_depth.to_bits(), 0.0_f64.to_bits());
                assert_eq!(ev.total_normal_impulse.to_bits(), 0.0_f64.to_bits());
                assert_eq!(ev.total_tangent_impulse.to_bits(), 0.0_f64.to_bits());
            }
        }
    }
    assert_eq!(ended_count, 1, "separating pair must emit exactly one Ended event");
    assert_eq!(solid_world.active_contact_count(box_id), 0);

    // Part B: Sensor lifecycle Entered -> Persisted -> Exited with zero physical impulse.
    let mut sensor_world = PhysicsWorld::default();
    let sensor_id = BodyId::new(50);
    let mover_id = BodyId::new(12);
    sensor_world
        .insert_body(
            sensor_id,
            RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap(), Pose2::from_xy(3.0, 0.0))
                .with_user_data(777),
        )
        .unwrap();
    sensor_world
        .insert_body(
            mover_id,
            RigidBodyDesc::dynamic(Shape::circle(0.4).unwrap(), Pose2::from_xy(0.0, 0.0))
                .with_velocity(Vec2::new(5.0, 0.0), 0.0)
                .with_can_sleep(false)
                .with_user_data(888),
        )
        .unwrap();

    assert_eq!(sensor_world.body(sensor_id).unwrap().kind, ColliderKind::Sensor);
    assert_eq!(sensor_world.body(mover_id).unwrap().kind, ColliderKind::Solid);

    let mut sensor_kinds = Vec::new();
    for _ in 0..60 {
        let rep = sensor_world.step_fixed().unwrap();
        assert!(rep.collision_events.is_empty(), "sensor overlap must never emit solid CollisionEvents");
        for ev in &rep.sensor_events {
            assert_eq!(ev.sensor, sensor_id);
            assert_eq!(ev.other, mover_id);
            assert_eq!(ev.sensor_user_data, 777);
            assert_eq!(ev.other_user_data, 888);
            sensor_kinds.push(ev.kind);
        }
    }
    assert!(sensor_kinds.len() >= 3, "expected Entered, Persisted..., Exited, got {sensor_kinds:?}");
    assert_eq!(sensor_kinds.first().copied(), Some(SensorEventKind::Entered));
    assert_eq!(sensor_kinds.last().copied(), Some(SensorEventKind::Exited));
    assert!(sensor_kinds[1..sensor_kinds.len() - 1].iter().all(|&k| k == SensorEventKind::Persisted));
    assert_vec2_approx(
        sensor_world.body(mover_id).unwrap().linear_velocity,
        Vec2::new(5.0, 0.0),
        1e-9,
        "sensor must impart zero physical impulse",
    );

    // Part C: Multi-pair simultaneous canonical ordering regardless of insertion order.
    let mut order_world = PhysicsWorld::default();
    let circle = Shape::circle(0.6).unwrap();
    // Insert overlapping solids in scrambled ID order: 40, 10, 30, 20.
    for (id, x) in [(40_u64, 0.3), (10, 0.0), (30, 0.2), (20, 0.1)] {
        order_world
            .insert_body(BodyId::new(id), RigidBodyDesc::dynamic(circle, Pose2::from_xy(x, 0.0)).with_can_sleep(false))
            .unwrap();
    }
    // Insert overlapping sensors in scrambled ID order: 90, 60 overlapping all 4 solids.
    for sid in [90_u64, 60] {
        order_world
            .insert_body(
                BodyId::new(sid),
                RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(2.0, 2.0)).unwrap(), Pose2::IDENTITY),
            )
            .unwrap();
    }
    let rep = order_world.step_fixed().unwrap();
    assert!(rep.collision_events.len() >= 4, "expected multiple simultaneous solid collision events");
    for ev in &rep.collision_events {
        assert!(ev.a < ev.b, "CollisionEvent must satisfy a < b");
    }
    for pair in rep.collision_events.windows(2) {
        assert!(
            (pair[0].a, pair[0].b) < (pair[1].a, pair[1].b),
            "CollisionEvents must be strictly sorted ascending by (a, b)"
        );
    }
    assert_eq!(
        rep.sensor_events.len(),
        10,
        "2 overlapping sensors x 4 solids + 2 symmetric sensor-vs-sensor events = 10 simultaneous sensor events"
    );
    assert!(
        rep.sensor_events.iter().any(|ev| ev.sensor == BodyId::new(60) && ev.other == BodyId::new(90))
            && rep.sensor_events.iter().any(|ev| ev.sensor == BodyId::new(90) && ev.other == BodyId::new(60)),
        "overlapping sensors 60 and 90 must emit symmetric SensorEvents"
    );
    for pair in rep.sensor_events.windows(2) {
        assert!(
            (pair[0].sensor, pair[0].other) < (pair[1].sensor, pair[1].other),
            "SensorEvents must be strictly sorted ascending by (sensor, other)"
        );
    }
}

#[test]
fn generational_body_handle_stale_rejection_slot_reuse_and_reset() {
    let mut world = PhysicsWorld::default();
    let circle = Shape::circle(0.5).unwrap();

    let h_a =
        world.spawn_body(RigidBodyDesc::dynamic(circle, Pose2::from_xy(1.0, 1.0)).with_user_data(11)).expect("spawn A");
    let h_b =
        world.spawn_body(RigidBodyDesc::dynamic(circle, Pose2::from_xy(5.0, 1.0)).with_user_data(22)).expect("spawn B");

    assert!(world.is_handle_valid(h_a));
    assert_eq!(world.handle_for(h_a.id), Some(h_a));

    let removed = world.despawn_body(h_a).expect("despawn A");
    assert_eq!(removed.user_data, 11);
    assert!(!world.is_handle_valid(h_a));
    assert_eq!(world.handle_for(h_a.id), None);

    // Respawn reuses A's slot with strictly incremented generation.
    let h_c = world
        .spawn_body(
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-3.0, 2.0))
                .with_velocity(Vec2::new(1.5, -0.5), 0.25)
                .with_user_data(33),
        )
        .expect("respawn C");
    assert_eq!(h_c.id.index(), h_a.id.index(), "despawned slot must be reused deterministically");
    assert!(h_c.id.generation() > h_a.id.generation(), "reused slot must bump generation");
    assert_ne!(h_c, h_a);
    assert!(world.is_handle_valid(h_c));

    let digest_before = world.digest();
    let c_before = *world.body_handle(h_c).expect("live C");

    let assert_all_handle_ops_stale = |w: &mut PhysicsWorld, stale: BodyHandle| {
        let expected_err = PhysicsError::StaleBodyHandle { handle: stale };
        assert_eq!(w.body_handle(stale), Err(expected_err));
        assert_eq!(w.despawn_body(stale), Err(expected_err));
        assert_eq!(w.set_pose_handle(stale, Pose2::from_xy(99.0, 99.0)), Err(expected_err));
        assert_eq!(w.set_linear_velocity_handle(stale, Vec2::new(50.0, 0.0)), Err(expected_err));
        assert_eq!(w.set_angular_velocity_handle(stale, 10.0), Err(expected_err));
        assert_eq!(w.set_kinematic_target_handle(stale, Pose2::IDENTITY, DEFAULT_FIXED_DT), Err(expected_err));
        assert_eq!(w.set_filter_handle(stale, CollisionFilter::NONE), Err(expected_err));
        assert_eq!(w.set_enabled_handle(stale, false), Err(expected_err));
        assert_eq!(w.wake_body_handle(stale), Err(expected_err));
        assert_eq!(w.set_sleeping_handle(stale, true), Err(expected_err));
        assert_eq!(w.apply_force_handle(stale, Vec2::new(100.0, 0.0)), Err(expected_err));
        assert_eq!(w.apply_force_at_point_handle(stale, Vec2::X, Vec2::ZERO), Err(expected_err));
        assert_eq!(w.apply_torque_handle(stale, 10.0), Err(expected_err));
        assert_eq!(w.apply_impulse_handle(stale, Vec2::new(100.0, 0.0)), Err(expected_err));
        assert_eq!(w.apply_impulse_at_point_handle(stale, Vec2::X, Vec2::ZERO), Err(expected_err));
    };

    assert_all_handle_ops_stale(&mut world, h_a);
    assert_eq!(world.digest(), digest_before, "stale handle calls must not mutate world");
    assert_eq!(*world.body_handle(h_c).unwrap(), c_before, "stale handle must not touch new occupant C");

    // Reset increments world_generation and invalidates every previously issued handle.
    let new_gen = world.reset().expect("reset");
    assert_eq!(new_gen, 2);
    assert_eq!(world.world_generation(), 2);
    assert_eq!(world.tick(), 0);
    assert!(world.is_empty());

    let h_d = world
        .spawn_body(RigidBodyDesc::dynamic(circle, Pose2::from_xy(0.0, 0.0)).with_user_data(44))
        .expect("spawn D after reset");
    assert_eq!(h_d.world_generation, 2);
    let digest_after_d = world.digest();
    let d_before = *world.body_handle(h_d).unwrap();

    // Reject prior handles and a forged prior-world-generation handle targeting D's exact BodyId.
    let forged = BodyHandle::new(1, h_d.id);
    for stale in [h_a, h_b, h_c, forged] {
        assert!(!world.is_handle_valid(stale));
        assert_all_handle_ops_stale(&mut world, stale);
    }
    assert_eq!(world.digest(), digest_after_d);
    assert_eq!(*world.body_handle(h_d).unwrap(), d_before);
}

// ---------------------------------------------------------------------------
// Section 5: Exact Bitwise Snapshot Restore & Corrupt Snapshot Rejection
// ---------------------------------------------------------------------------

struct RichMixedFixture {
    world: PhysicsWorld,
    pusher_id: BodyId,
    spinner_id: BodyId,
    sleeper_id: BodyId,
}

fn build_rich_mixed_fixture() -> RichMixedFixture {
    let mut world = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).expect("rich world");

    // Exercise slot pool history before spawning live bodies.
    let temp =
        world.spawn_body(RigidBodyDesc::dynamic(Shape::circle(0.2).unwrap(), Pose2::from_xy(99.0, 99.0))).unwrap();
    world.despawn_body(temp).unwrap();

    let floor_mat = Material::new(0.55, 0.1, 1.0).unwrap();
    world
        .spawn_body(
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(20.0, 0.5)).unwrap(),
                Pose2::from_xy(0.0, -0.5),
            )
            .with_material(floor_mat)
            .with_user_data(1),
        )
        .unwrap();
    // Side walls to contain bouncing/tumbling bodies.
    for x in [-10.0, 10.0] {
        world
            .spawn_body(
                RigidBodyDesc::static_body(
                    Shape::box_half_extents(Vec2::new(0.5, 8.0)).unwrap(),
                    Pose2::from_xy(x, 7.0),
                )
                .with_material(floor_mat),
            )
            .unwrap();
    }
    // Tilted static deflector ramp.
    world
        .spawn_body(
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(2.2, 0.25)).unwrap(),
                Pose2::from_xy_radians(-4.0, 3.0, -0.35).unwrap(),
            )
            .with_material(Material::new(0.2, 0.4, 1.0).unwrap()),
        )
        .unwrap();
    // Static sensor zone across floor center.
    world
        .spawn_body(
            RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(3.0, 1.5)).unwrap(), Pose2::from_xy(0.0, 1.5))
                .with_user_data(900),
        )
        .unwrap();

    // Settling sleeper box on far right.
    let sleeper = world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), Pose2::from_xy(6.5, 0.5))
                .with_material(Material::new(0.6, 0.0, 1.0).unwrap())
                .with_can_sleep(true)
                .with_user_data(10),
        )
        .unwrap();

    // Rotating & colliding dynamic boxes and bouncy circles.
    let spinner = world
        .spawn_body(
            RigidBodyDesc::dynamic(
                Shape::box_half_extents(Vec2::new(0.6, 0.35)).unwrap(),
                Pose2::from_xy_radians(-4.5, 5.2, 0.3).unwrap(),
            )
            .with_velocity(Vec2::new(1.5, 0.0), 2.5)
            .with_material(Material::new(0.35, 0.45, 1.0).unwrap())
            .with_user_data(11),
        )
        .unwrap();
    world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::circle(0.45).unwrap(), Pose2::from_xy(-2.5, 4.5))
                .with_velocity(Vec2::new(3.2, 1.0), -1.2)
                .with_material(Material::new(0.2, 0.65, 1.0).unwrap())
                .with_user_data(12),
        )
        .unwrap();
    world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), Pose2::from_xy(0.5, 0.5))
                .with_material(Material::new(0.5, 0.1, 1.0).unwrap())
                .with_user_data(13),
        )
        .unwrap();

    // Oscillating kinematic sweeper.
    let pusher = world
        .spawn_body(
            RigidBodyDesc::kinematic(Shape::box_half_extents(Vec2::new(0.4, 0.6)).unwrap(), Pose2::from_xy(-2.0, 0.7))
                .with_material(Material::new(0.3, 0.2, 1.0).unwrap())
                .with_user_data(14),
        )
        .unwrap();

    RichMixedFixture { world, pusher_id: pusher.id, spinner_id: spinner.id, sleeper_id: sleeper.id }
}

fn drive_rich_mixed_tick(world: &mut PhysicsWorld, pusher_id: BodyId, spinner_id: BodyId, tick_index: u64) {
    let phase = (tick_index % 160) as i64;
    let vx = if phase < 80 { 1.4 } else { -1.4 };
    world.set_linear_velocity(pusher_id, Vec2::new(vx, 0.0)).expect("drive kinematic pusher");
    if tick_index == 200 {
        let strike_pt = world.body(spinner_id).unwrap().pose.translation + Vec2::new(0.3, 0.0);
        world.apply_impulse_at_point(spinner_id, Vec2::new(2.0, 4.0), strike_pt).expect("mid-run impulse");
    }
}

#[test]
fn snapshot_json_roundtrip_mid_sim_ticks_120_and_250_to_500_bitwise_identical() {
    let mut fixture = build_rich_mixed_fixture();
    let mut reference_records = Vec::with_capacity(500);
    let mut snap_120: Option<PhysicsSnapshot> = None;
    let mut snap_250: Option<PhysicsSnapshot> = None;
    let mut saw_sleep_at_120 = false;

    for tick_idx in 1..=500_u64 {
        drive_rich_mixed_tick(&mut fixture.world, fixture.pusher_id, fixture.spinner_id, tick_idx);
        let report = fixture.world.step_fixed().expect("reference step");
        assert_all_bodies_finite(&fixture.world, "reference 500-step run");
        reference_records.push(capture_step_record(&fixture.world, report));

        if tick_idx == 120 {
            saw_sleep_at_120 = fixture.world.body(fixture.sleeper_id).unwrap().sleeping;
            snap_120 = Some(fixture.world.snapshot());
        }
        if tick_idx == 250 {
            snap_250 = Some(fixture.world.snapshot());
        }
    }
    assert!(saw_sleep_at_120, "sleeper box must be asleep at tick 120 to verify sleep state persistence");

    for (snap_tick, raw_snap) in [(120_u64, snap_120.unwrap()), (250_u64, snap_250.unwrap())] {
        assert_eq!(raw_snap.version, PHYSICS_SNAPSHOT_VERSION);
        assert_eq!(raw_snap.tick, snap_tick);
        let decoded = roundtrip_snapshot_json(&raw_snap);

        // Verify both PhysicsWorld::from_snapshot (brand-new world) and PhysicsWorld::restore (over dirty world).
        let mut restored_fresh = PhysicsWorld::from_snapshot(decoded.clone()).expect("from_snapshot");
        let mut restored_over = PhysicsWorld::with_gravity(Vec2::new(3.0, 4.0)).unwrap();
        restored_over
            .spawn_body(RigidBodyDesc::dynamic(Shape::circle(2.0).unwrap(), Pose2::from_xy(100.0, 100.0)))
            .unwrap();
        restored_over.restore(decoded).expect("restore over dirty world");

        let ref_at_snap = &reference_records[(snap_tick - 1) as usize];
        for (mode, world) in [("from_snapshot", &mut restored_fresh), ("restore", &mut restored_over)] {
            assert_eq!(world.tick(), snap_tick);
            assert_eq!(world.digest(), ref_at_snap.digest, "{mode}@{snap_tick}: immediate digest mismatch");
            assert_eq!(world.format_trace_rows(), ref_at_snap.trace, "{mode}@{snap_tick}: immediate trace mismatch");
            assert_eq!(
                capture_body_bits(world),
                ref_at_snap.bodies,
                "{mode}@{snap_tick}: immediate body bits mismatch"
            );

            for tick_idx in (snap_tick + 1)..=500 {
                drive_rich_mixed_tick(world, fixture.pusher_id, fixture.spinner_id, tick_idx);
                let report = world.step_fixed().expect("restored step");
                let rec = capture_step_record(world, report);
                let expected = &reference_records[(tick_idx - 1) as usize];
                assert_step_records_bitwise_eq(&rec, expected, &format!("{mode} resumed from tick {snap_tick}"));
            }
        }
    }
}

#[test]
fn corrupt_snapshot_rejection_and_atomic_no_contamination() {
    // Build a live populated world with active contact, active sensor, and slot reuse history.
    let mut live = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).unwrap();
    let temp =
        live.spawn_body(RigidBodyDesc::dynamic(Shape::circle(0.3).unwrap(), Pose2::from_xy(50.0, 50.0))).unwrap();
    live.despawn_body(temp).unwrap();

    let floor = live
        .spawn_body(
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(10.0, 0.5)).unwrap(),
                Pose2::from_xy(0.0, -0.5),
            )
            .with_user_data(1),
        )
        .unwrap();
    let crate_h = live
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), Pose2::from_xy(0.0, 0.5))
                .with_can_sleep(false)
                .with_user_data(2),
        )
        .unwrap();
    let sensor = live
        .spawn_body(
            RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(2.0, 2.0)).unwrap(), Pose2::from_xy(0.0, 0.5))
                .with_user_data(3),
        )
        .unwrap();
    // Spawn and despawn an extra slot so free_slots is non-empty in the captured snapshot.
    let extra =
        live.spawn_body(RigidBodyDesc::dynamic(Shape::circle(0.25).unwrap(), Pose2::from_xy(-50.0, 50.0))).unwrap();
    live.despawn_body(extra).unwrap();

    for _ in 0..42 {
        live.step_fixed().unwrap();
    }
    assert!(live.active_contact_count(crate_h.id) >= 1, "live world must have active contact");

    let valid_snap = live.snapshot();
    assert!(!valid_snap.active_contacts.is_empty());
    assert!(!valid_snap.active_sensors.is_empty());
    assert!(!valid_snap.free_slots.is_empty());
    assert!(!valid_snap.slot_generations.is_empty());

    let live_digest = live.digest();
    let live_tick = live.tick();
    let live_gen = live.world_generation();
    let live_trace = live.format_trace_rows();
    let live_bodies: Vec<RigidBody> = live.bodies().copied().collect();

    let assert_rejected_cleanly =
        |world: &mut PhysicsWorld, tampered: PhysicsSnapshot, check: fn(PhysicsError) -> bool, label: &str| {
            let Err(err_from) = PhysicsWorld::from_snapshot(tampered.clone()) else {
                panic!("{label}: from_snapshot must reject tampered snapshot");
            };
            assert!(check(err_from), "{label}: unexpected from_snapshot error {err_from:?}");

            let Err(err_restore) = world.restore(tampered) else {
                panic!("{label}: restore must reject tampered snapshot");
            };
            assert!(check(err_restore), "{label}: unexpected restore error {err_restore:?}");

            assert_eq!(world.digest(), live_digest, "{label}: live digest contaminated");
            assert_eq!(world.tick(), live_tick, "{label}: live tick contaminated");
            assert_eq!(world.world_generation(), live_gen, "{label}: live world_generation contaminated");
            assert_eq!(world.format_trace_rows(), live_trace, "{label}: live trace contaminated");
            assert_eq!(world.bodies().copied().collect::<Vec<_>>(), live_bodies, "{label}: live bodies contaminated");
        };

    // 1. Wrong PHYSICS_SNAPSHOT_VERSION.
    {
        let mut s = valid_snap.clone();
        s.version = PHYSICS_SNAPSHOT_VERSION + 1;
        assert_rejected_cleanly(
            &mut live,
            s,
            |e| {
                e == PhysicsError::UnsupportedSnapshotVersion {
                    expected: PHYSICS_SNAPSHOT_VERSION,
                    found: PHYSICS_SNAPSHOT_VERSION + 1,
                }
            },
            "future snapshot version",
        );
        let mut s0 = valid_snap.clone();
        s0.version = 0;
        assert_rejected_cleanly(
            &mut live,
            s0,
            |e| e == PhysicsError::UnsupportedSnapshotVersion { expected: PHYSICS_SNAPSHOT_VERSION, found: 0 },
            "zero snapshot version",
        );
    }

    // 2. Zero world_generation.
    {
        let mut s = valid_snap.clone();
        s.world_generation = 0;
        assert_rejected_cleanly(
            &mut live,
            s,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::ZeroWorldGeneration),
            "zero world_generation",
        );
    }

    // 3. Checksum / digest mismatch (flipped digest and silent tick tamper).
    {
        let mut s = valid_snap.clone();
        s.digest ^= 1;
        assert_rejected_cleanly(
            &mut live,
            s,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::DigestMismatch),
            "flipped digest bit",
        );
        let mut s_tick = valid_snap.clone();
        s_tick.tick += 1;
        assert_rejected_cleanly(
            &mut live,
            s_tick,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::DigestMismatch),
            "tampered tick with stale digest",
        );
    }

    // 4. Non-finite world and body fields.
    {
        let mut s = valid_snap.clone();
        s.gravity.x = f64::NAN;
        assert_rejected_cleanly(
            &mut live,
            s,
            |e| matches!(e, PhysicsError::NonFiniteValue | PhysicsError::InvalidSnapshot(_)),
            "NaN gravity",
        );

        let mut s_cell = valid_snap.clone();
        s_cell.cell_size = f64::INFINITY;
        assert_rejected_cleanly(
            &mut live,
            s_cell,
            |e| {
                matches!(
                    e,
                    PhysicsError::InvalidCellSize | PhysicsError::NonFiniteValue | PhysicsError::InvalidSnapshot(_)
                )
            },
            "Inf cell_size",
        );

        let mut s_solver = valid_snap.clone();
        s_solver.solver.velocity_iterations = 0;
        assert_rejected_cleanly(
            &mut live,
            s_solver,
            |e| matches!(e, PhysicsError::InvalidSolverConfig | PhysicsError::InvalidSnapshot(_)),
            "invalid solver config in snapshot",
        );

        let mut s_pose = valid_snap.clone();
        s_pose.bodies[0].pose.translation.x = f64::NAN;
        assert_rejected_cleanly(
            &mut live,
            s_pose,
            |e| {
                matches!(
                    e,
                    PhysicsError::NonFiniteValue | PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState)
                )
            },
            "NaN body pose",
        );

        let mut s_vel = valid_snap.clone();
        s_vel.bodies[0].linear_velocity.y = f64::NEG_INFINITY;
        assert_rejected_cleanly(
            &mut live,
            s_vel,
            |e| {
                matches!(
                    e,
                    PhysicsError::NonFiniteValue | PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState)
                )
            },
            "Inf body velocity",
        );
    }

    // 5. Invalid shape, material, mass, and sleep_timer inside snapshot body.
    {
        let mut s_shape = valid_snap.clone();
        s_shape.bodies[0].shape = Shape::Circle { radius: -2.0 };
        assert_rejected_cleanly(
            &mut live,
            s_shape,
            |e| {
                matches!(
                    e,
                    PhysicsError::InvalidRadius | PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState)
                )
            },
            "invalid body shape",
        );

        let mut s_mat = valid_snap.clone();
        s_mat.bodies[0].material.restitution = 2.0;
        assert_rejected_cleanly(
            &mut live,
            s_mat,
            |e| {
                matches!(
                    e,
                    PhysicsError::InvalidMaterial | PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState)
                )
            },
            "invalid body material",
        );

        let mut s_mass = valid_snap.clone();
        if let Some(dyn_body) = s_mass.bodies.iter_mut().find(|b| b.body_type == BodyType::Dynamic) {
            dyn_body.mass = MassProperties::ZERO;
        }
        assert_rejected_cleanly(
            &mut live,
            s_mass,
            |e| {
                matches!(
                    e,
                    PhysicsError::InvalidMass | PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState)
                )
            },
            "zero mass on dynamic snapshot body",
        );

        let mut s_sleep = valid_snap.clone();
        s_sleep.bodies[0].sleep_timer = -1.0;
        assert_rejected_cleanly(
            &mut live,
            s_sleep,
            |e| matches!(e, PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState)),
            "negative sleep_timer",
        );
    }

    // 6. Duplicate and unsorted BodyId.
    {
        let mut s_dup = valid_snap.clone();
        let dup_body = s_dup.bodies[0];
        s_dup.bodies.insert(1, dup_body);
        assert_rejected_cleanly(
            &mut live,
            s_dup,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateBodyId),
            "duplicate BodyId",
        );

        let mut s_unsorted = valid_snap.clone();
        s_unsorted.bodies.reverse();
        assert_rejected_cleanly(
            &mut live,
            s_unsorted,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateBodyId),
            "unsorted BodyId",
        );
    }

    // 7. Invalid slot pool (out-of-bounds free slot, duplicate free slot, live slot in free_slots).
    {
        let mut s_oob = valid_snap.clone();
        s_oob.free_slots.push(99_999);
        assert_rejected_cleanly(
            &mut live,
            s_oob,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool),
            "out-of-bounds free slot",
        );

        let mut s_dup_slot = valid_snap.clone();
        let valid_free = s_dup_slot.free_slots[0];
        s_dup_slot.free_slots = vec![valid_free, valid_free];
        assert_rejected_cleanly(
            &mut live,
            s_dup_slot,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool),
            "duplicate free slot",
        );

        let mut s_live_slot = valid_snap.clone();
        s_live_slot.free_slots = vec![floor.id.index()];
        assert_rejected_cleanly(
            &mut live,
            s_live_slot,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool),
            "live slot listed in free_slots",
        );
    }

    // 8. Dangling and unsorted/duplicate active_contacts.
    {
        let mut s_dangling = valid_snap.clone();
        s_dangling.active_contacts = vec![(BodyId::new(u64::MAX - 2), BodyId::new(u64::MAX - 1))];
        assert_rejected_cleanly(
            &mut live,
            s_dangling,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveContact),
            "dangling active contact",
        );

        let mut s_rev = valid_snap.clone();
        let (a, b) = if floor.id < crate_h.id { (floor.id, crate_h.id) } else { (crate_h.id, floor.id) };
        s_rev.active_contacts = vec![(b, a)];
        assert_rejected_cleanly(
            &mut live,
            s_rev,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateActiveContact),
            "reversed active contact pair",
        );

        let mut s_dup_c = valid_snap.clone();
        s_dup_c.active_contacts = vec![(a, b), (a, b)];
        assert_rejected_cleanly(
            &mut live,
            s_dup_c,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateActiveContact),
            "duplicate active contact pair",
        );
    }

    // 9. Dangling and duplicate active_sensors.
    {
        let mut s_dangling = valid_snap.clone();
        s_dangling.active_sensors = vec![(BodyId::new(u64::MAX - 2), BodyId::new(u64::MAX - 1))];
        assert_rejected_cleanly(
            &mut live,
            s_dangling,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveSensor),
            "dangling active sensor",
        );

        let mut s_dup_s = valid_snap.clone();
        s_dup_s.active_sensors = vec![(sensor.id, crate_h.id), (sensor.id, crate_h.id)];
        assert_rejected_cleanly(
            &mut live,
            s_dup_s,
            |e| e == PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateActiveSensor),
            "duplicate active sensor pair",
        );
    }

    // 10. JSON schema / unknown field / truncation rejection (#[serde(deny_unknown_fields)]).
    let valid_json = serde_json::to_string(&valid_snap).expect("serialize valid snapshot");
    let unknown_field_json = format!("{},\"rogue_field\":123}}", &valid_json[..valid_json.len() - 1]);
    assert!(
        serde_json::from_str::<PhysicsSnapshot>(&unknown_field_json).is_err(),
        "unknown JSON field must be rejected by deny_unknown_fields"
    );
    let truncated_json = &valid_json[..valid_json.len() / 2];
    assert!(
        serde_json::from_str::<PhysicsSnapshot>(truncated_json).is_err(),
        "truncated JSON snapshot must fail deserialization"
    );
    let missing_digest_json = valid_json.replace("\"digest\":", "\"missing_digest\":");
    assert!(
        serde_json::from_str::<PhysicsSnapshot>(&missing_digest_json).is_err(),
        "missing required field in JSON snapshot must fail deserialization"
    );

    // Live world remains completely intact after every single adversarial rejection.
    assert_eq!(live.digest(), live_digest);
    assert_eq!(live.tick(), live_tick);
    assert_eq!(live.format_trace_rows(), live_trace);
}

// ---------------------------------------------------------------------------
// Section 6: Trace CSV Format & Pure-Determinism Parity
// ---------------------------------------------------------------------------

#[test]
fn trace_csv_format_no_neg_zero_and_determinism_parity() {
    // Part A: Explicit -0.0 inputs must normalize cleanly with zero '-0.0' in CSV trace output.
    let mut nz_world = PhysicsWorld::with_gravity(Vec2::new(-0.0, -0.0)).unwrap();
    nz_world
        .insert_body(
            BodyId::new(1),
            RigidBodyDesc::dynamic(Shape::circle(0.5).unwrap(), Pose2::from_xy(-0.0, -0.0))
                .with_velocity(Vec2::new(-0.0, -0.0), -0.0)
                .with_can_sleep(false),
        )
        .unwrap();
    assert_valid_trace_csv(&nz_world, "neg-zero initial");
    nz_world.step_fixed().unwrap();
    assert_valid_trace_csv(&nz_world, "neg-zero after step");

    // Part B: Two independently constructed worlds with different insertion/removal histories + clone
    // must produce bit-exact identical digests, traces, and StepReports over 150 steps.
    let build_scene = |scrambled: bool| -> PhysicsWorld {
        let mut w = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).unwrap();
        let mat = Material::new(0.45, 0.35, 1.0).unwrap();

        if scrambled {
            // Insert and remove unrelated host IDs before adding the real bodies.
            for dummy in [900_u64, 901, 902] {
                w.insert_body(
                    BodyId::new(dummy),
                    RigidBodyDesc::dynamic(Shape::circle(0.25).unwrap(), Pose2::from_xy(dummy as f64, 0.0)),
                )
                .unwrap();
            }
            for dummy in [901_u64, 902, 900] {
                assert!(w.remove_body(BodyId::new(dummy)).is_some());
            }
        }

        let entries: [(BodyId, RigidBodyDesc); 5] = [
            (
                BodyId::new(10),
                RigidBodyDesc::static_body(
                    Shape::box_half_extents(Vec2::new(15.0, 0.5)).unwrap(),
                    Pose2::from_xy(0.0, -0.5),
                )
                .with_material(mat),
            ),
            (
                BodyId::new(20),
                RigidBodyDesc::dynamic(
                    Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(),
                    Pose2::from_xy_radians(-1.2, 1.8, FRAC_PI_4).unwrap(),
                )
                .with_velocity(Vec2::new(2.0, 0.0), -1.5)
                .with_material(mat),
            ),
            (
                BodyId::new(30),
                RigidBodyDesc::dynamic(Shape::circle(0.45).unwrap(), Pose2::from_xy(1.1, 2.2))
                    .with_velocity(Vec2::new(-2.4, 0.5), 1.0)
                    .with_material(mat),
            ),
            (
                BodyId::new(40),
                RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), Pose2::from_xy(0.0, 0.5))
                    .with_material(mat),
            ),
            (
                BodyId::new(50),
                RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(2.5, 1.5)).unwrap(), Pose2::from_xy(0.0, 1.0)),
            ),
        ];

        if scrambled {
            for idx in [4, 2, 0, 3, 1] {
                w.insert_body(entries[idx].0, entries[idx].1).unwrap();
            }
        } else {
            for (id, desc) in entries {
                w.insert_body(id, desc).unwrap();
            }
        }
        w
    };

    let mut w_asc = build_scene(false);
    let mut w_scrambled = build_scene(true);
    let mut w_cloned = w_asc.clone();

    assert_eq!(w_asc.digest(), w_scrambled.digest(), "initial digest must be independent of insertion history");
    assert_eq!(w_asc.digest(), w_cloned.digest(), "clone initial digest must match");
    assert_eq!(w_asc.format_trace_rows(), w_scrambled.format_trace_rows());

    for step in 1..=150_u64 {
        let rep_a = w_asc.step_fixed().unwrap();
        let rep_s = w_scrambled.step_fixed().unwrap();
        let rep_c = w_cloned.step_fixed().unwrap();

        let rec_a = capture_step_record(&w_asc, rep_a);
        let rec_s = capture_step_record(&w_scrambled, rep_s);
        let rec_c = capture_step_record(&w_cloned, rep_c);

        assert_step_records_bitwise_eq(&rec_s, &rec_a, "scrambled vs ascending history");
        assert_step_records_bitwise_eq(&rec_c, &rec_a, "cloned vs ascending");

        if step == 1 || step % 25 == 0 {
            assert_valid_trace_csv(&w_asc, &format!("determinism step {step}"));
        }
    }
}

// ---------------------------------------------------------------------------
// Section 7: Dual-Gameplay Black-Box Harnesses Using Exact Same Public API
// ---------------------------------------------------------------------------

struct EvacuationScenario {
    world: PhysicsWorld,
    rescuer_id: BodyId,
    debris_ids: [BodyId; 3],
    exit_sensor_id: BodyId,
    decor_id: BodyId,
}

fn build_evacuation_scenario() -> EvacuationScenario {
    let layer_wall = LayerMask::bit(0).unwrap();
    let layer_rescuer = LayerMask::bit(1).unwrap();
    let layer_debris = LayerMask::bit(2).unwrap();
    let layer_exit = LayerMask::bit(3).unwrap();
    let layer_decor = LayerMask::bit(4).unwrap();

    let mut world = PhysicsWorld::with_gravity(Vec2::ZERO).expect("top-down evacuation world");

    let wall_filter = CollisionFilter::new(layer_wall, layer_rescuer | layer_debris);
    let rescuer_filter = CollisionFilter::new(layer_rescuer, layer_wall | layer_debris);
    let debris_filter = CollisionFilter::new(layer_debris, layer_wall | layer_rescuer | layer_debris | layer_exit);
    let exit_filter = CollisionFilter::new(layer_exit, layer_debris);
    let decor_filter = CollisionFilter::new(layer_decor, layer_decor);

    let wall_mat = Material::new(0.15, 0.05, 1.0).unwrap();
    let debris_mat = Material::new(0.2, 0.05, 1.0).unwrap();
    let rescuer_mat = Material::new(0.2, 0.0, 1.0).unwrap();

    // Corridor boundaries: inner y in [-1.9, +1.9], inner x in [-11.5, +12.0].
    for (id, x, y, hx, hy) in
        [(1_u64, 0.0, 2.4, 14.0, 0.5), (2, 0.0, -2.4, 14.0, 0.5), (3, -12.0, 0.0, 0.5, 2.9), (4, 12.5, 0.0, 0.5, 2.9)]
    {
        world
            .insert_body(
                BodyId::new(id),
                RigidBodyDesc::static_body(Shape::box_half_extents(Vec2::new(hx, hy)).unwrap(), Pose2::from_xy(x, y))
                    .with_material(wall_mat)
                    .with_filter(wall_filter)
                    .with_user_data(id),
            )
            .unwrap();
    }

    // Non-interacting background decor inside the corridor (must produce zero collisions/sensors).
    let decor_id = BodyId::new(5);
    world
        .insert_body(
            decor_id,
            RigidBodyDesc::static_body(Shape::circle(0.5).unwrap(), Pose2::from_xy(4.5, 0.0))
                .with_filter(decor_filter)
                .with_user_data(500),
        )
        .unwrap();

    // Exit bay sensor zone spanning x in [6.7, 10.7], y in [-1.8, +1.8].
    let exit_sensor_id = BodyId::new(6);
    world
        .insert_body(
            exit_sensor_id,
            RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(2.0, 1.8)).unwrap(), Pose2::from_xy(8.7, 0.0))
                .with_filter(exit_filter)
                .with_user_data(600),
        )
        .unwrap();

    // Kinematic rescuer bulldozer blade wide enough to clear the entire corridor.
    let rescuer_id = BodyId::new(10);
    world
        .insert_body(
            rescuer_id,
            RigidBodyDesc::kinematic(Shape::box_half_extents(Vec2::new(0.55, 1.4)).unwrap(), Pose2::from_xy(-1.5, 0.0))
                .with_material(rescuer_mat)
                .with_filter(rescuer_filter)
                .with_user_data(1000),
        )
        .unwrap();

    // 3 dynamic debris blocks obstructing the evacuation corridor.
    let debris_specs = [(20_u64, 1.2, 0.0, 0.05), (21, 2.4, 0.25, -0.1), (22, 3.6, -0.25, 0.08)];
    let mut debris_ids = [BodyId::new(0); 3];
    for (idx, (id, x, y, rot)) in debris_specs.into_iter().enumerate() {
        let bid = BodyId::new(id);
        debris_ids[idx] = bid;
        world
            .insert_body(
                bid,
                RigidBodyDesc::dynamic(
                    Shape::box_half_extents(Vec2::new(0.45, 0.45)).unwrap(),
                    Pose2::from_xy_radians(x, y, rot).unwrap(),
                )
                .with_material(debris_mat)
                .with_damping(1.2, 1.8)
                .with_filter(debris_filter)
                .with_user_data(2000 + id),
            )
            .unwrap();
    }

    EvacuationScenario { world, rescuer_id, debris_ids, exit_sensor_id, decor_id }
}

fn drive_evacuation_rescuer(world: &mut PhysicsWorld, rescuer_id: BodyId, tick_idx: u64) {
    let target_x = if tick_idx <= 230 { -1.5 + (tick_idx as f64) * 0.036 } else { -1.5 + 230.0 * 0.036 };
    let target_y = if tick_idx <= 230 {
        let cycle = (tick_idx % 40) as f64 / 40.0;
        if cycle < 0.5 { -0.1 + 0.4 * cycle } else { 0.1 - 0.4 * (cycle - 0.5) }
    } else {
        0.0
    };
    world
        .set_kinematic_target(rescuer_id, Pose2::from_xy(target_x, target_y), DEFAULT_FIXED_DT)
        .expect("set rescuer kinematic target");
}

#[test]
fn gameplay_harness_a_evacuation_debris_clearing_and_snapshot_parity() {
    let mut scenario = build_evacuation_scenario();
    let mut records = Vec::with_capacity(300);
    let mut snap_120: Option<PhysicsSnapshot> = None;
    let mut cleared_debris = std::collections::BTreeSet::new();
    let mut had_active_push_at_120 = false;

    for tick_idx in 1..=300_u64 {
        drive_evacuation_rescuer(&mut scenario.world, scenario.rescuer_id, tick_idx);
        let report = scenario.world.step_fixed().expect("evacuation step");
        assert_all_bodies_finite(&scenario.world, "evacuation harness");

        // Decor layer must never participate in any collision or sensor event.
        for ev in &report.collision_events {
            assert_ne!(ev.a, scenario.decor_id);
            assert_ne!(ev.b, scenario.decor_id);
        }
        for sev in &report.sensor_events {
            assert_ne!(sev.other, scenario.decor_id);
            if sev.sensor == scenario.exit_sensor_id && sev.kind == SensorEventKind::Entered {
                cleared_debris.insert(sev.other);
            }
        }

        // All debris must remain inside corridor walls without tunneling.
        for &did in &scenario.debris_ids {
            let b = scenario.world.body(did).unwrap();
            assert!(
                b.pose.translation.y.abs() <= 2.05 && (-11.6..=12.1).contains(&b.pose.translation.x),
                "tick {tick_idx}: debris {did:?} tunneled out of corridor at {:?}",
                b.pose.translation
            );
        }

        if tick_idx == 120 {
            had_active_push_at_120 =
                scenario.debris_ids.iter().any(|&id| scenario.world.body(id).unwrap().linear_velocity.x > 0.5);
            snap_120 = Some(scenario.world.snapshot());
            assert_valid_trace_csv(&scenario.world, "evacuation tick 120");
        }

        records.push(capture_step_record(&scenario.world, report));
    }

    assert!(had_active_push_at_120, "evacuation snapshot at tick 120 must capture active debris pushing");
    assert_eq!(
        cleared_debris.len(),
        scenario.debris_ids.len(),
        "all 3 debris blocks must be cleared into exit bay sensor, got {cleared_debris:?}"
    );
    let rescuer_final = scenario.world.body(scenario.rescuer_id).unwrap();
    assert_approx(rescuer_final.pose.translation.x, -1.5 + 230.0 * 0.036, 1e-5, "rescuer final x");

    // Mid-run snapshot at tick 120 -> JSON round-trip -> fresh world -> bit-exact continuation to tick 300.
    let decoded = roundtrip_snapshot_json(&snap_120.unwrap());
    let mut restored = PhysicsWorld::from_snapshot(decoded).expect("restore evacuation world");
    assert_eq!(restored.digest(), records[119].digest);
    assert_eq!(restored.format_trace_rows(), records[119].trace);

    for tick_idx in 121..=300_u64 {
        drive_evacuation_rescuer(&mut restored, scenario.rescuer_id, tick_idx);
        let report = restored.step_fixed().expect("restored evacuation step");
        let rec = capture_step_record(&restored, report);
        assert_step_records_bitwise_eq(&rec, &records[(tick_idx - 1) as usize], "evacuation snapshot parity");
    }
}

struct WarehouseScenario {
    world: PhysicsWorld,
    ramp_crate_id: BodyId,
    ramp_start_x: f64,
    stack_ids: [BodyId; 3],
    projectile_id: BodyId,
    drop_sensor_id: BodyId,
}

fn build_warehouse_scenario() -> WarehouseScenario {
    let mut world = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).expect("warehouse world");
    let floor_mat = Material::new(0.65, 0.0, 1.0).unwrap();
    let crate_mat = Material::new(0.65, 0.05, 1.0).unwrap();
    let ramp_mat = Material::new(0.05, 0.05, 1.0).unwrap();

    // Warehouse floor (top y = 0.0) and right retaining wall (inner x = 19.5).
    world
        .insert_body(
            BodyId::new(1),
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(24.0, 0.5)).unwrap(),
                Pose2::from_xy(0.0, -0.5),
            )
            .with_material(floor_mat),
        )
        .unwrap();
    world
        .insert_body(
            BodyId::new(2),
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(0.5, 5.0)).unwrap(),
                Pose2::from_xy(20.0, 4.5),
            )
            .with_material(floor_mat),
        )
        .unwrap();

    // Left inclined loading ramp (tilted -0.35 rad, low friction) with sliding supply crate.
    let theta = 0.35_f64;
    let ramp_rot = Rot2::from_radians(-theta).unwrap();
    let ramp_center = Vec2::new(-10.0, 2.5);
    let ramp_normal = Vec2::new(theta.sin(), theta.cos());
    let down_slope = Vec2::new(theta.cos(), -theta.sin());
    world
        .insert_body(
            BodyId::new(3),
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(4.0, 0.3)).unwrap(),
                Pose2::new(ramp_center, ramp_rot),
            )
            .with_material(ramp_mat),
        )
        .unwrap();

    let ramp_crate_id = BodyId::new(10);
    let ramp_crate_pos = ramp_center - down_slope * 2.4 + ramp_normal * 0.7;
    world
        .insert_body(
            ramp_crate_id,
            RigidBodyDesc::dynamic(
                Shape::box_half_extents(Vec2::new(0.4, 0.4)).unwrap(),
                Pose2::new(ramp_crate_pos, ramp_rot),
            )
            .with_material(ramp_mat)
            .with_can_sleep(true),
        )
        .unwrap();

    // Vertical stack of 3 warehouse crates at x = 6.0 (y = 0.5, 1.5, 2.5) that settle to sleep.
    let stack_ids = [BodyId::new(20), BodyId::new(21), BodyId::new(22)];
    for (idx, &id) in stack_ids.iter().enumerate() {
        world
            .insert_body(
                id,
                RigidBodyDesc::dynamic(
                    Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(),
                    Pose2::from_xy(6.0, 0.5 + idx as f64),
                )
                .with_material(crate_mat)
                .with_can_sleep(true)
                .with_user_data(200 + idx as u64),
            )
            .unwrap();
    }

    // Drop sensor zone behind the crate stack (x in [6.7, 13.7], y in [0.0, 5.0]).
    let drop_sensor_id = BodyId::new(30);
    world
        .insert_body(
            drop_sensor_id,
            RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(3.5, 2.5)).unwrap(), Pose2::from_xy(10.2, 2.5))
                .with_user_data(300),
        )
        .unwrap();

    WarehouseScenario {
        world,
        ramp_crate_id,
        ramp_start_x: ramp_crate_pos.x,
        stack_ids,
        projectile_id: BodyId::new(40),
        drop_sensor_id,
    }
}

fn drive_warehouse_tick(world: &mut PhysicsWorld, projectile_id: BodyId, tick_idx: u64) {
    if tick_idx == 180 {
        let proj_shape = Shape::circle(0.45).unwrap();
        world
            .insert_body(
                projectile_id,
                RigidBodyDesc::dynamic(proj_shape, Pose2::from_xy(2.8, 2.2))
                    .with_mass_properties(MassProperties::from_mass_and_shape(proj_shape, 5.0, false).unwrap())
                    .with_material(Material::new(0.2, 0.45, 1.0).unwrap())
                    .with_gravity_scale(0.25)
                    .with_can_sleep(true)
                    .with_user_data(400),
            )
            .expect("insert knockdown projectile");
        world.apply_impulse(projectile_id, Vec2::new(75.0, 3.0)).expect("launch knockdown projectile");
    }
}

#[test]
fn gameplay_harness_b_warehouse_stack_ramp_knockdown_and_snapshot_parity() {
    let mut scenario = build_warehouse_scenario();
    let mut records = Vec::with_capacity(500);
    let mut snap_120: Option<PhysicsSnapshot> = None;
    let mut snap_250: Option<PhysicsSnapshot> = None;
    let mut all_stack_slept_before_launch = false;
    let mut woke_after_impact = false;
    let mut saw_knockdown_sensor = false;

    for tick_idx in 1..=500_u64 {
        drive_warehouse_tick(&mut scenario.world, scenario.projectile_id, tick_idx);
        let report = scenario.world.step_fixed().expect("warehouse step");
        assert_all_bodies_finite(&scenario.world, "warehouse harness");

        // No dynamic body may tunnel beneath the warehouse floor.
        for b in scenario.world.bodies() {
            if b.body_type == BodyType::Dynamic {
                assert!(
                    b.pose.translation.y >= -0.05 && b.pose.translation.x <= 19.6,
                    "tick {tick_idx}: body {:?} tunneled out of warehouse at {:?}",
                    b.id,
                    b.pose.translation
                );
            }
        }

        if tick_idx == 179 {
            all_stack_slept_before_launch =
                scenario.stack_ids.iter().all(|&id| scenario.world.body(id).unwrap().sleeping);
        }
        if (181..=230).contains(&tick_idx)
            && scenario.stack_ids.iter().any(|&id| !scenario.world.body(id).unwrap().sleeping)
        {
            woke_after_impact = true;
        }
        for sev in &report.sensor_events {
            if sev.sensor == scenario.drop_sensor_id
                && sev.kind == SensorEventKind::Entered
                && scenario.stack_ids.contains(&sev.other)
            {
                saw_knockdown_sensor = true;
            }
        }

        if tick_idx == 120 {
            snap_120 = Some(scenario.world.snapshot());
            assert_valid_trace_csv(&scenario.world, "warehouse tick 120");
        }
        if tick_idx == 250 {
            snap_250 = Some(scenario.world.snapshot());
            assert_valid_trace_csv(&scenario.world, "warehouse tick 250");
        }

        records.push(capture_step_record(&scenario.world, report));
    }

    assert!(all_stack_slept_before_launch, "stacked crates must settle to sleep before tick 180 launch");
    assert!(woke_after_impact, "projectile strike must wake sleeping crate stack");

    let ramp_final = scenario.world.body(scenario.ramp_crate_id).unwrap();
    assert!(
        ramp_final.pose.translation.x > scenario.ramp_start_x + 3.0,
        "ramp crate must slide down ramp onto floor: start_x={}, final_x={}",
        scenario.ramp_start_x,
        ramp_final.pose.translation.x
    );

    let toppled_any = scenario.stack_ids.iter().any(|&id| {
        let b = scenario.world.body(id).unwrap();
        b.pose.translation.x > 7.0 || b.pose.rotation.angle_radians().abs() > 0.15
    });
    assert!(toppled_any, "projectile must knock down or displace stacked warehouse crates");
    assert!(saw_knockdown_sensor, "knocked-down crate must trigger drop sensor zone");

    // Verify BOTH mid-run snapshots (tick 120 pre-impact & tick 250 mid-knockdown) restore bit-exact to tick 500.
    for (snap_tick, snap) in [(120_u64, snap_120.unwrap()), (250_u64, snap_250.unwrap())] {
        let decoded = roundtrip_snapshot_json(&snap);
        let mut restored = PhysicsWorld::from_snapshot(decoded).expect("restore warehouse snapshot");
        assert_eq!(restored.digest(), records[(snap_tick - 1) as usize].digest);
        assert_eq!(restored.format_trace_rows(), records[(snap_tick - 1) as usize].trace);

        for tick_idx in (snap_tick + 1)..=500_u64 {
            drive_warehouse_tick(&mut restored, scenario.projectile_id, tick_idx);
            let report = restored.step_fixed().expect("restored warehouse step");
            let rec = capture_step_record(&restored, report);
            assert_step_records_bitwise_eq(
                &rec,
                &records[(tick_idx - 1) as usize],
                &format!("warehouse snapshot@{snap_tick} parity"),
            );
        }
    }
}
