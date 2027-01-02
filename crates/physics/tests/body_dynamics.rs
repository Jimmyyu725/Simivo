//! Rigid-body mass properties, materials, forces/impulses, deterministic integration,
//! `Rot2` accuracy, and sleep/wake tests for `simivo-physics`.

use simivo_physics::{
    BodyId, BodyType, CombineRule, DEFAULT_CELL_SIZE, MassProperties, Material, PhysicsError, PhysicsWorld, Pose2,
    RigidBody, RigidBodyDesc, Rot2, Shape, SnapshotErrorKind, SolverConfig, Vec2,
};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_3, FRAC_PI_4, FRAC_PI_6, PI};

// Exact shortest-round-trip IEEE-754 f64 values of cos(100.0) and sin(100.0)
// so tests never call host libm trigonometry.
const COS_100: f64 = 0.862_318_872_287_683_9;
const SIN_100: f64 = -0.506_365_641_109_758_8;

fn assert_canonical_f64(value: f64) {
    assert!(value.is_finite(), "expected finite f64, got {value}");
    if value == 0.0 {
        assert_eq!(value.to_bits(), 0.0_f64.to_bits(), "expected +0.0, found -0.0");
    }
}

fn assert_canonical_vec2(v: Vec2) {
    assert_canonical_f64(v.x);
    assert_canonical_f64(v.y);
}

fn assert_f64_close(actual: f64, expected: f64, tol: f64) {
    let err = (actual - expected).abs();
    assert!(err <= tol, "expected {expected}, got {actual} (err={err}, tol={tol})");
}

fn assert_vec2_close(actual: Vec2, expected: Vec2, tol: f64) {
    let err = actual.distance(expected);
    assert!(err <= tol, "expected {expected:?}, got {actual:?} (err={err}, tol={tol})");
}

fn no_sleep_solver() -> SolverConfig {
    SolverConfig { allow_sleep: false, ..SolverConfig::default() }
}

#[test]
fn mass_properties_circle_and_box_analytical() {
    let radius = 2.5;
    let density = 3.0;
    let circle = Shape::circle(radius).unwrap();
    let mp = MassProperties::from_shape(circle, density, false).unwrap();
    let expected_mass = density * PI * radius * radius;
    let expected_inertia = 0.5 * expected_mass * radius * radius;
    assert_f64_close(mp.mass, expected_mass, 1e-12);
    assert_f64_close(mp.inv_mass, 1.0 / expected_mass, 1e-12);
    assert_f64_close(mp.inertia, expected_inertia, 1e-12);
    assert_f64_close(mp.inv_inertia, 1.0 / expected_inertia, 1e-12);
    assert!(!mp.lock_rotation);
    assert_eq!(mp.validate_for(BodyType::Dynamic), Ok(()));

    let mp_by_mass = MassProperties::from_mass_and_shape(circle, expected_mass, false).unwrap();
    assert_f64_close(mp_by_mass.inertia, mp.inertia, 1e-12);
    assert_f64_close(mp_by_mass.inv_inertia, mp.inv_inertia, 1e-12);

    let mp_locked = MassProperties::from_shape(circle, density, true).unwrap();
    assert_f64_close(mp_locked.mass, expected_mass, 1e-12);
    assert_canonical_f64(mp_locked.inertia);
    assert_canonical_f64(mp_locked.inv_inertia);
    assert_eq!(mp_locked.inertia, 0.0);
    assert_eq!(mp_locked.inv_inertia, 0.0);
    assert!(mp_locked.lock_rotation);
    assert_eq!(mp_locked.validate_for(BodyType::Dynamic), Ok(()));

    let hx = 1.5;
    let hy = 2.0;
    let box_shape = Shape::box_half_extents(Vec2::new(hx, hy)).unwrap();
    let w = 2.0 * hx;
    let h = 2.0 * hy;
    let box_mp = MassProperties::from_shape(box_shape, 2.5, false).unwrap();
    let expected_box_mass = 2.5 * w * h;
    let expected_box_inertia = expected_box_mass * (w * w + h * h) / 12.0;
    assert_f64_close(box_mp.mass, expected_box_mass, 1e-12);
    assert_f64_close(box_mp.inv_mass, 1.0 / expected_box_mass, 1e-12);
    assert_f64_close(box_mp.inertia, expected_box_inertia, 1e-12);
    assert_f64_close(box_mp.inv_inertia, 1.0 / expected_box_inertia, 1e-12);
    assert_eq!(box_mp.validate_for(BodyType::Dynamic), Ok(()));

    let box_by_mass = MassProperties::from_mass_and_shape(box_shape, expected_box_mass, false).unwrap();
    assert_f64_close(box_by_mass.inertia, box_mp.inertia, 1e-12);

    let box_locked = MassProperties::from_mass_and_shape(box_shape, 10.0, true).unwrap();
    assert_eq!(box_locked.inertia, 0.0);
    assert_eq!(box_locked.inv_inertia, 0.0);
    assert!(box_locked.lock_rotation);
    assert_eq!(box_locked.validate_for(BodyType::Dynamic), Ok(()));
}

#[test]
fn mass_properties_capsule_degenerate_centered_offset_and_thin_limit() {
    let radius = 1.5;
    let density = 2.5;

    // Degenerate len == 0 capsule at local origin must match Circle identically.
    let zero_cap = Shape::capsule(Vec2::ZERO, Vec2::ZERO, radius).unwrap();
    let circle = Shape::circle(radius).unwrap();
    let cap_zero_mp = MassProperties::from_shape(zero_cap, density, false).unwrap();
    let circle_mp = MassProperties::from_shape(circle, density, false).unwrap();
    assert_f64_close(cap_zero_mp.mass, circle_mp.mass, 1e-14);
    assert_f64_close(cap_zero_mp.inertia, circle_mp.inertia, 1e-14);

    let cap_zero_mass = MassProperties::from_mass_and_shape(zero_cap, 4.0, false).unwrap();
    let circle_mass = MassProperties::from_mass_and_shape(circle, 4.0, false).unwrap();
    assert_f64_close(cap_zero_mass.inertia, circle_mass.inertia, 1e-14);

    // Offset degenerate capsule obeys parallel-axis theorem I = 0.5*m*r^2 + m*|c|^2.
    let shift = Vec2::new(3.0, -4.0);
    let shifted_zero_cap = Shape::capsule(shift, shift, radius).unwrap();
    let shifted_zero_mp = MassProperties::from_shape(shifted_zero_cap, density, false).unwrap();
    assert_f64_close(shifted_zero_mp.mass, circle_mp.mass, 1e-12);
    assert_f64_close(shifted_zero_mp.inertia, circle_mp.inertia + circle_mp.mass * shift.length_squared(), 1e-12);

    // Centered non-zero capsule: invariant under axis orientation about origin.
    let horiz = Shape::capsule(Vec2::new(-2.5, 0.0), Vec2::new(2.5, 0.0), radius).unwrap();
    let diag = Shape::capsule(Vec2::new(-1.5, -2.0), Vec2::new(1.5, 2.0), radius).unwrap();
    let horiz_mp = MassProperties::from_shape(horiz, density, false).unwrap();
    let diag_mp = MassProperties::from_shape(diag, density, false).unwrap();
    let len = 5.0;
    let m_rect = density * 2.0 * radius * len;
    let m_circle = density * PI * radius * radius;
    let expected_mass = m_rect + m_circle;
    let i_rect = m_rect * (len * len + 4.0 * radius * radius) / 12.0;
    let i_caps = m_circle * (0.5 * radius * radius + 0.25 * len * len + (4.0 * radius * len) / (3.0 * PI));
    let expected_cm_inertia = i_rect + i_caps;
    assert_f64_close(horiz_mp.mass, expected_mass, 1e-12);
    assert_f64_close(horiz_mp.inertia, expected_cm_inertia, 1e-12);
    assert_f64_close(diag_mp.mass, expected_mass, 1e-12);
    assert_f64_close(diag_mp.inertia, expected_cm_inertia, 1e-12);

    // Offset diagonal capsule a=(1, 2), b=(4, 6) (len = 5, center = (2.5, 4.0)):
    // I_origin = I_cm + mass * |center|^2.
    let offset_cap = Shape::capsule(Vec2::new(1.0, 2.0), Vec2::new(4.0, 6.0), radius).unwrap();
    let offset_mp = MassProperties::from_shape(offset_cap, density, false).unwrap();
    let center = Vec2::new(2.5, 4.0);
    let expected_offset_inertia = expected_cm_inertia + expected_mass * center.length_squared();
    assert_f64_close(offset_mp.mass, expected_mass, 1e-12);
    assert_f64_close(offset_mp.inertia, expected_offset_inertia, 1e-12);
    assert_eq!(offset_mp.validate_for(BodyType::Dynamic), Ok(()));

    let offset_by_mass = MassProperties::from_mass_and_shape(offset_cap, offset_mp.mass, false).unwrap();
    assert_f64_close(offset_by_mass.inertia, offset_mp.inertia, 1e-12);

    let offset_locked = MassProperties::from_shape(offset_cap, density, true).unwrap();
    assert_eq!(offset_locked.inertia, 0.0);
    assert_eq!(offset_locked.inv_inertia, 0.0);
    assert!(offset_locked.lock_rotation);

    // Thin-capsule limit approaches thin rod Segment inertia for fixed mass.
    let thin_cap = Shape::capsule(Vec2::new(-3.0, 0.0), Vec2::new(3.0, 0.0), 1e-6).unwrap();
    let seg = Shape::segment(Vec2::new(-3.0, 0.0), Vec2::new(3.0, 0.0)).unwrap();
    let thin_mp = MassProperties::from_mass_and_shape(thin_cap, 4.0, false).unwrap();
    let seg_mp = MassProperties::from_mass_and_shape(seg, 4.0, false).unwrap();
    assert_f64_close(thin_mp.inertia, seg_mp.inertia, 1e-4);
}

#[test]
fn mass_properties_segment_custom_and_validate_for() {
    let centered_seg = Shape::segment(Vec2::new(-3.0, 0.0), Vec2::new(3.0, 0.0)).unwrap();
    assert_eq!(MassProperties::from_shape(centered_seg, 1.0, false), Err(PhysicsError::InvalidMass));
    assert_eq!(MassProperties::from_shape(centered_seg, 1.0, true), Err(PhysicsError::InvalidMass));
    assert_eq!(
        MassProperties::from_shape(Shape::Segment { a: Vec2::ZERO, b: Vec2::ZERO }, 1.0, false),
        Err(PhysicsError::DegenerateSegment)
    );
    assert_eq!(MassProperties::from_shape(centered_seg, f64::NAN, false), Err(PhysicsError::NonFiniteValue));
    assert_eq!(MassProperties::from_shape(centered_seg, 0.0, false), Err(PhysicsError::InvalidMass));
    assert_eq!(MassProperties::from_shape(centered_seg, -1.0, false), Err(PhysicsError::InvalidMass));

    // Centered thin rod: I = m * L^2 / 12.
    let seg_centered_mp = MassProperties::from_mass_and_shape(centered_seg, 3.0, false).unwrap();
    assert_f64_close(seg_centered_mp.mass, 3.0, 1e-15);
    assert_f64_close(seg_centered_mp.inertia, 3.0 * 36.0 / 12.0, 1e-12);
    assert_eq!(seg_centered_mp.validate_for(BodyType::Dynamic), Ok(()));

    // Endpoint-pivoted thin rod from (0, 0) to (6, 0): I = m * L^2 / 3.
    let pivoted_seg = Shape::segment(Vec2::ZERO, Vec2::new(6.0, 0.0)).unwrap();
    let seg_pivoted_mp = MassProperties::from_mass_and_shape(pivoted_seg, 3.0, false).unwrap();
    assert_f64_close(seg_pivoted_mp.inertia, 3.0 * 36.0 / 3.0, 1e-12);

    // Arbitrary offset diagonal segment: I = m * (L^2 / 12 + |c|^2).
    let diag_seg = Shape::segment(Vec2::new(1.0, 2.0), Vec2::new(4.0, 6.0)).unwrap();
    let seg_diag_mp = MassProperties::from_mass_and_shape(diag_seg, 2.0, false).unwrap();
    let center = Vec2::new(2.5, 4.0);
    let expected_diag_i = 2.0 * (25.0 / 12.0 + center.length_squared());
    assert_f64_close(seg_diag_mp.inertia, expected_diag_i, 1e-12);

    let seg_locked = MassProperties::from_mass_and_shape(diag_seg, 2.0, true).unwrap();
    assert_eq!(seg_locked.inertia, 0.0);
    assert_eq!(seg_locked.inv_inertia, 0.0);
    assert!(seg_locked.lock_rotation);
    assert_eq!(seg_locked.validate_for(BodyType::Dynamic), Ok(()));

    // Custom mass properties and validation errors.
    let custom = MassProperties::custom(4.0, 8.0, false).unwrap();
    assert_f64_close(custom.inv_mass, 0.25, 1e-15);
    assert_f64_close(custom.inv_inertia, 0.125, 1e-15);
    assert_eq!(custom.validate_for(BodyType::Dynamic), Ok(()));
    assert_eq!(custom.validate_for(BodyType::Static), Err(PhysicsError::InvalidMass));
    assert_eq!(custom.validate_for(BodyType::Kinematic), Err(PhysicsError::InvalidMass));

    let custom_locked = MassProperties::custom(4.0, 0.0, true).unwrap();
    assert_eq!(custom_locked.inertia, 0.0);
    assert_eq!(custom_locked.inv_inertia, 0.0);
    assert_eq!(custom_locked.validate_for(BodyType::Dynamic), Ok(()));

    assert_eq!(MassProperties::custom(f64::NAN, 1.0, false), Err(PhysicsError::NonFiniteValue));
    assert_eq!(MassProperties::custom(1.0, f64::INFINITY, false), Err(PhysicsError::NonFiniteValue));
    assert_eq!(MassProperties::custom(0.0, 1.0, false), Err(PhysicsError::InvalidMass));
    assert_eq!(MassProperties::custom(-2.0, 1.0, false), Err(PhysicsError::InvalidMass));
    assert_eq!(MassProperties::custom(2.0, 0.0, false), Err(PhysicsError::InvalidMass));
    assert_eq!(MassProperties::custom(2.0, -1.0, false), Err(PhysicsError::InvalidMass));
    assert_eq!(MassProperties::custom(1e-320, 1.0, false), Err(PhysicsError::InvalidMass));

    assert_eq!(MassProperties::ZERO.validate_for(BodyType::Static), Ok(()));
    assert_eq!(MassProperties::ZERO.validate_for(BodyType::Kinematic), Ok(()));
    assert_eq!(MassProperties::ZERO.validate_for(BodyType::Dynamic), Err(PhysicsError::InvalidMass));

    let bad_inv_mass = MassProperties { inv_mass: 0.3, ..custom };
    assert_eq!(bad_inv_mass.validate_for(BodyType::Dynamic), Err(PhysicsError::InvalidMass));

    let bad_inv_inertia = MassProperties { inv_inertia: 0.2, ..custom };
    assert_eq!(bad_inv_inertia.validate_for(BodyType::Dynamic), Err(PhysicsError::InvalidMass));

    let bad_locked = MassProperties { inertia: 1.0, inv_inertia: 1.0, ..custom_locked };
    assert_eq!(bad_locked.validate_for(BodyType::Dynamic), Err(PhysicsError::InvalidMass));

    let nan_mass = MassProperties { mass: f64::NAN, ..MassProperties::ZERO };
    assert_eq!(nan_mass.validate_for(BodyType::Static), Err(PhysicsError::NonFiniteValue));
}

#[test]
fn material_validation_and_combine_rule_precedence() {
    assert_eq!(Material::DEFAULT.validate(), Ok(()));
    assert!(Material::new(0.0, 0.0, 0.0).is_ok());
    assert!(Material::new(0.4, 1.0, 2.5).is_ok());
    assert!(Material::new(0.4, 0.5, 1.0).unwrap().with_static_friction(0.7).is_ok());

    assert_eq!(Material::new(-0.01, 0.5, 1.0), Err(PhysicsError::InvalidMaterial));
    assert_eq!(Material::new(0.5, -0.01, 1.0), Err(PhysicsError::InvalidMaterial));
    assert_eq!(Material::new(0.5, 1.01, 1.0), Err(PhysicsError::InvalidMaterial));
    assert_eq!(Material::new(0.5, 0.5, -0.1), Err(PhysicsError::InvalidMaterial));
    assert_eq!(Material::new(0.6, 0.2, 1.0).unwrap().with_static_friction(0.5), Err(PhysicsError::InvalidMaterial));

    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(Material::new(bad, 0.2, 1.0), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Material::new(0.2, bad, 1.0), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Material::new(0.2, 0.2, bad), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Material::DEFAULT.with_static_friction(bad), Err(PhysicsError::NonFiniteValue));
    }

    // Precedence order: Max > Multiply > Min > Average, strictly commutative for all 16 pairs.
    let ordered = [CombineRule::Average, CombineRule::Min, CombineRule::Multiply, CombineRule::Max];
    for (i, &r1) in ordered.iter().enumerate() {
        for (j, &r2) in ordered.iter().enumerate() {
            let expected = ordered[i.max(j)];
            assert_eq!(CombineRule::resolve(r1, r2), expected);
            assert_eq!(CombineRule::resolve(r2, r1), expected);

            let mat_a =
                Material::new(0.2, 0.3, 1.0).unwrap().with_static_friction(0.5).unwrap().with_combine_rules(r1, r1);
            let mat_b =
                Material::new(0.8, 0.9, 1.0).unwrap().with_static_friction(0.95).unwrap().with_combine_rules(r2, r2);

            let f_ab = Material::combine_friction(mat_a, mat_b);
            let f_ba = Material::combine_friction(mat_b, mat_a);
            assert_f64_close(f_ab, f_ba, 1e-15);

            let sf_ab = Material::combine_static_friction(mat_a, mat_b);
            let sf_ba = Material::combine_static_friction(mat_b, mat_a);
            assert_f64_close(sf_ab, sf_ba, 1e-15);
            assert!(sf_ab >= f_ab);

            let r_ab = Material::combine_restitution(mat_a, mat_b);
            let r_ba = Material::combine_restitution(mat_b, mat_a);
            assert_f64_close(r_ab, r_ba, 1e-15);
        }
    }

    assert_f64_close(CombineRule::Average.combine(0.2, 0.8), 0.5, 1e-15);
    assert_f64_close(CombineRule::Min.combine(0.2, 0.8), 0.2, 1e-15);
    assert_f64_close(CombineRule::Max.combine(0.2, 0.8), 0.8, 1e-15);
    assert_f64_close(CombineRule::Multiply.combine(0.2, 0.8), 0.16, 1e-15);
}

#[test]
fn rigid_body_from_desc_validate_and_canonical_zero() {
    let circle = Shape::circle(1.0).unwrap();

    // Dynamic body with negative zeroes gets canonicalized cleanly.
    let neg_zero_pose = Pose2::from_xy(-0.0, -0.0);
    let mat_zero = Material::new(-0.0, -0.0, 2.0).unwrap();
    let desc = RigidBodyDesc::dynamic(circle, neg_zero_pose)
        .with_velocity(Vec2::new(-0.0, -0.0), -0.0)
        .with_material(mat_zero)
        .with_damping(-0.0, -0.0)
        .with_gravity_scale(-0.0)
        .with_user_data(42);
    let body = RigidBody::from_desc(BodyId::new(7), desc).unwrap();
    assert_eq!(body.validate(), Ok(()));
    assert_canonical_vec2(body.pose.translation);
    assert_canonical_vec2(body.linear_velocity);
    assert_canonical_f64(body.angular_velocity);
    assert_canonical_f64(body.linear_damping);
    assert_canonical_f64(body.angular_damping);
    assert_canonical_f64(body.gravity_scale);
    assert_canonical_f64(body.material.friction);
    assert_canonical_f64(body.material.restitution);

    let collider = body.to_collider();
    assert_eq!(collider.id, body.id.to_collider_id());
    assert_eq!(collider.shape, body.shape);
    assert_eq!(collider.pose, body.pose);
    assert_eq!(collider.user_data, 42);

    // Velocity at point: v + omega x r.
    let moving_desc = RigidBodyDesc::dynamic(circle, Pose2::from_xy(1.0, 2.0)).with_velocity(Vec2::new(3.0, -1.0), 2.0);
    let moving = RigidBody::from_desc(BodyId::new(8), moving_desc).unwrap();
    // r = (4, 6) - (1, 2) = (3, 4); omega x r = (-2*4, 2*3) = (-8, 6).
    assert_vec2_close(moving.velocity_at_point(Vec2::new(4.0, 6.0)), Vec2::new(-5.0, 5.0), 1e-12);

    // Dynamic auto-mass failures vs explicit override.
    let zero_density = Material::new(0.5, 0.0, 0.0).unwrap();
    let zero_density_desc = RigidBodyDesc::dynamic(circle, Pose2::IDENTITY).with_material(zero_density);
    assert_eq!(RigidBody::from_desc(BodyId::new(9), zero_density_desc), Err(PhysicsError::InvalidMass));
    let seg = Shape::segment(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0)).unwrap();
    assert_eq!(
        RigidBody::from_desc(BodyId::new(10), RigidBodyDesc::dynamic(seg, Pose2::IDENTITY)),
        Err(PhysicsError::InvalidMass)
    );
    let seg_mass = MassProperties::from_mass_and_shape(seg, 2.0, false).unwrap();
    let dyn_seg_desc =
        RigidBodyDesc::dynamic(seg, Pose2::IDENTITY).with_material(zero_density).with_mass_properties(seg_mass);
    let dyn_seg = RigidBody::from_desc(BodyId::new(11), dyn_seg_desc).unwrap();
    assert_eq!(dyn_seg.validate(), Ok(()));

    // Static zeroes velocity and disables sleeping; Kinematic preserves finite velocity.
    let static_desc = RigidBodyDesc::static_body(circle, Pose2::from_xy(1.0, 1.0))
        .with_velocity(Vec2::new(5.0, 6.0), 3.0)
        .with_can_sleep(true)
        .with_sleeping(true);
    let static_body = RigidBody::from_desc(BodyId::new(12), static_desc).unwrap();
    assert_eq!(static_body.mass, MassProperties::ZERO);
    assert_eq!(static_body.linear_velocity, Vec2::ZERO);
    assert_eq!(static_body.angular_velocity, 0.0);
    assert!(!static_body.can_sleep);
    assert!(!static_body.sleeping);
    assert_eq!(static_body.validate(), Ok(()));

    let kin_desc = RigidBodyDesc::kinematic(circle, Pose2::IDENTITY).with_velocity(Vec2::new(2.0, -3.0), 1.5);
    let kin_body = RigidBody::from_desc(BodyId::new(13), kin_desc).unwrap();
    assert_eq!(kin_body.mass, MassProperties::ZERO);
    assert_eq!(kin_body.linear_velocity, Vec2::new(2.0, -3.0));
    assert_eq!(kin_body.angular_velocity, 1.5);
    assert!(!kin_body.can_sleep);
    assert!(!kin_body.sleeping);
    assert_eq!(kin_body.validate(), Ok(()));

    // Damping and non-finite validation in from_desc.
    let neg_lin_damp = RigidBodyDesc::dynamic(circle, Pose2::IDENTITY).with_damping(-0.1, 0.0);
    let neg_ang_damp = RigidBodyDesc::dynamic(circle, Pose2::IDENTITY).with_damping(0.0, -1.0);
    let nan_vel = RigidBodyDesc::dynamic(circle, Pose2::IDENTITY).with_velocity(Vec2::new(f64::NAN, 0.0), 0.0);
    assert_eq!(RigidBody::from_desc(BodyId::new(14), neg_lin_damp), Err(PhysicsError::InvalidDamping));
    assert_eq!(RigidBody::from_desc(BodyId::new(15), neg_ang_damp), Err(PhysicsError::InvalidDamping));
    assert_eq!(RigidBody::from_desc(BodyId::new(16), nan_vel), Err(PhysicsError::NonFiniteValue));

    // Mutated invalid body states rejected by validate().
    let mut bad_timer = body;
    bad_timer.sleep_timer = -0.01;
    assert_eq!(bad_timer.validate(), Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState)));

    let mut bad_sleep = static_body;
    bad_sleep.sleeping = true;
    assert_eq!(bad_sleep.validate(), Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState)));

    let no_sleep_desc = RigidBodyDesc::dynamic(circle, Pose2::IDENTITY).with_can_sleep(false);
    let mut bad_dyn_sleep = RigidBody::from_desc(BodyId::new(17), no_sleep_desc).unwrap();
    bad_dyn_sleep.sleeping = true;
    assert_eq!(bad_dyn_sleep.validate(), Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState)));

    let mut bad_force = body;
    bad_force.force = Vec2::new(f64::INFINITY, 0.0);
    assert_eq!(bad_force.validate(), Err(PhysicsError::NonFiniteValue));
}

#[test]
fn force_torque_and_impulse_at_offset_point() {
    let box_shape = Shape::box_half_extents(Vec2::new(1.0, 0.5)).unwrap();
    let custom_mass = MassProperties::custom(2.0, 4.0, false).unwrap();
    let center = Vec2::new(5.0, 3.0);

    // Direct impulse at offset point: exact dv and domega.
    let body_desc =
        RigidBodyDesc::dynamic(box_shape, Pose2::from_translation(center)).with_mass_properties(custom_mass);
    let mut body = RigidBody::from_desc(BodyId::new(1), body_desc).unwrap();
    // r = (7, 3) - (5, 3) = (2, 0), J = (0, 6) => r x J = 12 => dv = (0, 3), domega = 12 / 4 = 3.
    body.apply_impulse_at_point(Vec2::new(0.0, 6.0), Vec2::new(7.0, 3.0)).unwrap();
    assert_vec2_close(body.linear_velocity, Vec2::new(0.0, 3.0), 1e-12);
    assert_f64_close(body.angular_velocity, 3.0, 1e-12);

    body.apply_impulse(Vec2::new(4.0, -6.0)).unwrap();
    assert_vec2_close(body.linear_velocity, Vec2::new(2.0, 0.0), 1e-12);
    assert_canonical_vec2(body.linear_velocity);

    // Non-finite inputs must fail atomically without modifying body state.
    let saved = body;
    assert_eq!(body.apply_force(Vec2::new(f64::NAN, 0.0)), Err(PhysicsError::NonFiniteValue));
    assert_eq!(body.apply_force_at_point(Vec2::X, Vec2::new(f64::INFINITY, 0.0)), Err(PhysicsError::NonFiniteValue));
    assert_eq!(body.apply_torque(f64::NEG_INFINITY), Err(PhysicsError::NonFiniteValue));
    assert_eq!(body.apply_impulse(Vec2::new(0.0, f64::NAN)), Err(PhysicsError::NonFiniteValue));
    assert_eq!(body.apply_impulse_at_point(Vec2::Y, Vec2::new(0.0, f64::NAN)), Err(PhysicsError::NonFiniteValue));
    assert_eq!(body, saved);

    // Rotation-locked body receives linear impulse/force but zero torque and zero domega.
    let locked_mass = MassProperties::custom(2.0, 0.0, true).unwrap();
    let locked_desc =
        RigidBodyDesc::dynamic(box_shape, Pose2::from_translation(center)).with_mass_properties(locked_mass);
    let mut locked = RigidBody::from_desc(BodyId::new(2), locked_desc).unwrap();
    locked.apply_force_at_point(Vec2::new(0.0, 10.0), Vec2::new(8.0, 3.0)).unwrap();
    locked.apply_torque(25.0).unwrap();
    assert_vec2_close(locked.force, Vec2::new(0.0, 10.0), 1e-12);
    assert_eq!(locked.torque, 0.0);
    locked.apply_impulse_at_point(Vec2::new(0.0, 6.0), Vec2::new(8.0, 3.0)).unwrap();
    assert_vec2_close(locked.linear_velocity, Vec2::new(0.0, 3.0), 1e-12);
    assert_eq!(locked.angular_velocity, 0.0);
    locked.clear_forces();
    assert_eq!(locked.force, Vec2::ZERO);

    // Force at offset point integrated in PhysicsWorld induces exact angular & linear acceleration.
    let mut world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, no_sleep_solver()).unwrap();
    let id_force = BodyId::new(10);
    let id_torque = BodyId::new(11);
    let desc_force = RigidBodyDesc::dynamic(box_shape, Pose2::from_translation(center))
        .with_mass_properties(custom_mass)
        .with_can_sleep(false);
    let desc_torque = RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(50.0, 0.0))
        .with_mass_properties(custom_mass)
        .with_can_sleep(false);
    world.insert_body(id_force, desc_force).unwrap();
    world.insert_body(id_torque, desc_torque).unwrap();

    // Force F = (0, 12) at r = (2, 0) => torque = 24, a = (0, 6), alpha = 24 / 4 = 6.
    world.apply_force_at_point(id_force, Vec2::new(0.0, 12.0), Vec2::new(7.0, 3.0)).unwrap();
    world.apply_torque(id_torque, -8.0).unwrap();

    let dt = 0.1;
    world.step(dt).unwrap();

    let bf = world.body(id_force).unwrap();
    assert_vec2_close(bf.linear_velocity, Vec2::new(0.0, 0.6), 1e-12);
    assert_f64_close(bf.angular_velocity, 0.6, 1e-12);
    assert_vec2_close(bf.pose.translation, Vec2::new(5.0, 3.06), 1e-12);
    assert_f64_close(bf.pose.rotation.angle_radians(), 0.06, 1e-12);
    assert_eq!(bf.force, Vec2::ZERO);
    assert_eq!(bf.torque, 0.0);

    let bt = world.body(id_torque).unwrap();
    assert_vec2_close(bt.linear_velocity, Vec2::ZERO, 1e-15);
    assert_f64_close(bt.angular_velocity, -0.2, 1e-12);
    assert_f64_close(bt.pose.rotation.angle_radians(), -0.02, 1e-12);
    assert_eq!(bt.torque, 0.0);
}

#[test]
fn free_fall_under_gravity_and_gravity_scale() {
    let gravity = Vec2::new(0.0, -9.81);
    let mut world = PhysicsWorld::new(gravity, DEFAULT_CELL_SIZE, no_sleep_solver()).unwrap();
    let circle = Shape::circle(0.5).unwrap();

    let id_normal = BodyId::new(1);
    let id_zero = BodyId::new(2);
    let id_heavy = BodyId::new(3);
    let desc_normal = RigidBodyDesc::dynamic(circle, Pose2::from_xy(0.0, 20.0)).with_can_sleep(false);
    let desc_zero =
        RigidBodyDesc::dynamic(circle, Pose2::from_xy(20.0, 20.0)).with_gravity_scale(0.0).with_can_sleep(false);
    let desc_heavy =
        RigidBodyDesc::dynamic(circle, Pose2::from_xy(40.0, 20.0)).with_gravity_scale(2.5).with_can_sleep(false);
    world.insert_body(id_normal, desc_normal).unwrap();
    world.insert_body(id_zero, desc_zero).unwrap();
    world.insert_body(id_heavy, desc_heavy).unwrap();

    let dt = 0.02;
    let steps = 50_u32;
    for _ in 0..steps {
        world.step(dt).unwrap();
    }

    let n = f64::from(steps);
    let expected_vy = gravity.y * n * dt;
    let expected_y = 20.0 + gravity.y * dt * dt * n * (n + 1.0) * 0.5;

    let normal = world.body(id_normal).unwrap();
    assert_vec2_close(normal.linear_velocity, Vec2::new(0.0, expected_vy), 1e-12);
    assert_vec2_close(normal.pose.translation, Vec2::new(0.0, expected_y), 1e-11);
    assert_eq!(normal.angular_velocity, 0.0);
    assert_eq!(normal.pose.rotation, Rot2::IDENTITY);

    let zero = world.body(id_zero).unwrap();
    assert_eq!(zero.linear_velocity, Vec2::ZERO);
    assert_eq!(zero.pose.translation, Vec2::new(20.0, 20.0));

    let heavy = world.body(id_heavy).unwrap();
    let expected_heavy_vy = 2.5 * gravity.y * n * dt;
    let expected_heavy_y = 20.0 + 2.5 * gravity.y * dt * dt * n * (n + 1.0) * 0.5;
    assert_vec2_close(heavy.linear_velocity, Vec2::new(0.0, expected_heavy_vy), 1e-12);
    assert_vec2_close(heavy.pose.translation, Vec2::new(40.0, expected_heavy_y), 1e-11);
}

#[test]
fn damping_convergence_without_overshoot_and_speed_clamping() {
    let circle = Shape::circle(0.5).unwrap();

    // Moderate and extreme stiff damping: rational 1 / (1 + d * dt) never overshoots zero.
    let mut world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, no_sleep_solver()).unwrap();
    let id_mod = BodyId::new(1);
    let id_stiff = BodyId::new(2);
    let desc_mod = RigidBodyDesc::dynamic(circle, Pose2::from_xy(0.0, 0.0))
        .with_velocity(Vec2::new(10.0, -5.0), 4.0)
        .with_damping(2.0, 4.0)
        .with_can_sleep(false);
    let desc_stiff = RigidBodyDesc::dynamic(circle, Pose2::from_xy(100.0, 0.0))
        .with_velocity(Vec2::new(20.0, -15.0), -10.0)
        .with_damping(1000.0, 500.0)
        .with_can_sleep(false);
    world.insert_body(id_mod, desc_mod).unwrap();
    world.insert_body(id_stiff, desc_stiff).unwrap();

    let dt = 0.05;
    let mod_lin_factor = 1.0 / (1.0 + 2.0 * dt);
    let mod_ang_factor = 1.0 / (1.0 + 4.0 * dt);
    let mut expected_vx = 10.0;
    let mut expected_vy = -5.0;
    let mut expected_w = 4.0;
    let mut prev_stiff_vx = 20.0;
    let mut prev_stiff_vy = -15.0;
    let mut prev_stiff_w = -10.0;

    for _ in 0..40 {
        world.step(dt).unwrap();
        expected_vx *= mod_lin_factor;
        expected_vy *= mod_lin_factor;
        expected_w *= mod_ang_factor;

        let bm = world.body(id_mod).unwrap();
        assert_f64_close(bm.linear_velocity.x, expected_vx, 1e-12);
        assert_f64_close(bm.linear_velocity.y, expected_vy, 1e-12);
        assert_f64_close(bm.angular_velocity, expected_w, 1e-12);

        let bs = world.body(id_stiff).unwrap();
        assert!(bs.linear_velocity.x > 0.0 && bs.linear_velocity.x < prev_stiff_vx);
        assert!(bs.linear_velocity.y < 0.0 && bs.linear_velocity.y > prev_stiff_vy);
        assert!(bs.angular_velocity < 0.0 && bs.angular_velocity > prev_stiff_w);
        prev_stiff_vx = bs.linear_velocity.x;
        prev_stiff_vy = bs.linear_velocity.y;
        prev_stiff_w = bs.angular_velocity;
    }
    assert!(world.body(id_stiff).unwrap().linear_velocity.length() < 1e-12);

    // Speed clamping preserves direction for linear velocity and caps both signs of angular speed.
    let clamp_solver = SolverConfig { max_linear_speed: 15.0, max_angular_speed: 4.0, ..no_sleep_solver() };
    let mut clamp_world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, clamp_solver).unwrap();
    let id_pos = BodyId::new(10);
    let id_neg = BodyId::new(11);
    let desc_pos = RigidBodyDesc::dynamic(circle, Pose2::from_xy(0.0, 0.0))
        .with_velocity(Vec2::new(60.0, 80.0), 50.0)
        .with_can_sleep(false);
    let desc_neg = RigidBodyDesc::dynamic(circle, Pose2::from_xy(50.0, 0.0))
        .with_velocity(Vec2::new(-30.0, -40.0), -25.0)
        .with_can_sleep(false);
    clamp_world.insert_body(id_pos, desc_pos).unwrap();
    clamp_world.insert_body(id_neg, desc_neg).unwrap();

    clamp_world.step(0.02).unwrap();

    let bp = clamp_world.body(id_pos).unwrap();
    assert_vec2_close(bp.linear_velocity, Vec2::new(9.0, 12.0), 1e-12);
    assert_f64_close(bp.linear_velocity.length(), 15.0, 1e-12);
    assert_f64_close(bp.angular_velocity, 4.0, 1e-12);

    let bn = clamp_world.body(id_neg).unwrap();
    assert_vec2_close(bn.linear_velocity, Vec2::new(-9.0, -12.0), 1e-12);
    assert_f64_close(bn.angular_velocity, -4.0, 1e-12);
}

#[test]
fn static_kinematic_and_disabled_immutability() {
    let box_shape = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();

    // Direct RigidBody force/impulse immutability and finite validation.
    let stat_desc = RigidBodyDesc::static_body(box_shape, Pose2::from_xy(2.0, 3.0));
    let mut stat = RigidBody::from_desc(BodyId::new(1), stat_desc).unwrap();
    let stat_orig = stat;
    stat.apply_force(Vec2::new(50.0, -20.0)).unwrap();
    stat.apply_force_at_point(Vec2::new(10.0, 20.0), Vec2::new(5.0, 5.0)).unwrap();
    stat.apply_torque(99.0).unwrap();
    stat.apply_impulse(Vec2::new(100.0, 0.0)).unwrap();
    stat.apply_impulse_at_point(Vec2::new(0.0, 100.0), Vec2::new(5.0, 3.0)).unwrap();
    assert_eq!(stat, stat_orig);
    assert_eq!(stat.apply_force(Vec2::new(f64::NAN, 0.0)), Err(PhysicsError::NonFiniteValue));
    assert_eq!(stat.apply_torque(f64::INFINITY), Err(PhysicsError::NonFiniteValue));
    assert_eq!(stat.apply_impulse(Vec2::new(0.0, f64::NEG_INFINITY)), Err(PhysicsError::NonFiniteValue));

    let kin_desc =
        RigidBodyDesc::kinematic(box_shape, Pose2::from_xy(-4.0, 1.0)).with_velocity(Vec2::new(3.0, -2.0), 0.5);
    let mut kin = RigidBody::from_desc(BodyId::new(2), kin_desc).unwrap();
    let kin_orig = kin;
    kin.apply_force(Vec2::new(500.0, 500.0)).unwrap();
    kin.apply_force_at_point(Vec2::new(10.0, 20.0), Vec2::new(0.0, 0.0)).unwrap();
    kin.apply_torque(-50.0).unwrap();
    kin.apply_impulse(Vec2::new(200.0, 0.0)).unwrap();
    kin.apply_impulse_at_point(Vec2::new(0.0, 200.0), Vec2::new(0.0, 0.0)).unwrap();
    assert_eq!(kin, kin_orig);
    assert_eq!(kin.apply_impulse_at_point(Vec2::X, Vec2::new(f64::NAN, 0.0)), Err(PhysicsError::NonFiniteValue));

    let disabled_desc = RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(10.0, 10.0))
        .with_velocity(Vec2::new(1.0, 2.0), 0.5)
        .with_enabled(false);
    let mut disabled = RigidBody::from_desc(BodyId::new(3), disabled_desc).unwrap();
    let dis_orig = disabled;
    disabled.apply_force(Vec2::new(100.0, 0.0)).unwrap();
    disabled.apply_impulse(Vec2::new(100.0, 0.0)).unwrap();
    assert_eq!(disabled, dis_orig);

    // World step immutability under gravity + forces + impulses.
    let mut world = PhysicsWorld::new(Vec2::new(0.0, -9.81), DEFAULT_CELL_SIZE, no_sleep_solver()).unwrap();
    let id_s = BodyId::new(10);
    let id_k = BodyId::new(11);
    let id_d = BodyId::new(12);
    let desc_k = RigidBodyDesc::kinematic(box_shape, Pose2::from_xy(20.0, 0.0))
        .with_velocity(Vec2::new(4.0, -2.0), 1.0)
        .with_damping(10.0, 10.0);
    let desc_d = RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(40.0, 0.0))
        .with_velocity(Vec2::new(5.0, 5.0), 2.0)
        .with_enabled(false);
    world.insert_body(id_s, RigidBodyDesc::static_body(box_shape, Pose2::from_xy(0.0, 0.0))).unwrap();
    world.insert_body(id_k, desc_k).unwrap();
    world.insert_body(id_d, desc_d).unwrap();

    world.apply_force(id_s, Vec2::new(100.0, 100.0)).unwrap();
    world.apply_impulse(id_s, Vec2::new(100.0, 100.0)).unwrap();
    world.apply_force(id_k, Vec2::new(100.0, 100.0)).unwrap();
    world.apply_impulse(id_k, Vec2::new(100.0, 100.0)).unwrap();
    world.apply_force(id_d, Vec2::new(100.0, 100.0)).unwrap();

    let dt = 0.25;
    world.step(dt).unwrap();

    let ws = world.body(id_s).unwrap();
    assert_eq!(ws.pose, Pose2::from_xy(0.0, 0.0));
    assert_eq!(ws.linear_velocity, Vec2::ZERO);
    assert_eq!(ws.angular_velocity, 0.0);

    let wk = world.body(id_k).unwrap();
    assert_eq!(wk.linear_velocity, Vec2::new(4.0, -2.0));
    assert_eq!(wk.angular_velocity, 1.0);
    assert_vec2_close(wk.pose.translation, Vec2::new(21.0, -0.5), 1e-12);
    assert_f64_close(wk.pose.rotation.angle_radians(), 0.25, 1e-12);

    let wd = world.body(id_d).unwrap();
    assert_eq!(wd.pose, Pose2::from_xy(40.0, 0.0));
    assert_eq!(wd.linear_velocity, Vec2::new(5.0, 5.0));
}

#[test]
fn rot2_deterministic_trig_accuracy_and_unit_length() {
    let half_sqrt3 = 3.0_f64.sqrt() * 0.5;
    let wrap_100 = 100.0 - 32.0 * PI;
    let cases: [(f64, f64, f64, f64); 14] = [
        (0.0, 1.0, 0.0, 0.0),
        (FRAC_PI_6, half_sqrt3, 0.5, FRAC_PI_6),
        (-FRAC_PI_6, half_sqrt3, -0.5, -FRAC_PI_6),
        (FRAC_PI_4, FRAC_1_SQRT_2, FRAC_1_SQRT_2, FRAC_PI_4),
        (-FRAC_PI_4, FRAC_1_SQRT_2, -FRAC_1_SQRT_2, -FRAC_PI_4),
        (FRAC_PI_3, 0.5, half_sqrt3, FRAC_PI_3),
        (-FRAC_PI_3, 0.5, -half_sqrt3, -FRAC_PI_3),
        (FRAC_PI_2, 0.0, 1.0, FRAC_PI_2),
        (-FRAC_PI_2, 0.0, -1.0, -FRAC_PI_2),
        (3.0 * FRAC_PI_4, -FRAC_1_SQRT_2, FRAC_1_SQRT_2, 3.0 * FRAC_PI_4),
        (-3.0 * FRAC_PI_4, -FRAC_1_SQRT_2, -FRAC_1_SQRT_2, -3.0 * FRAC_PI_4),
        (PI, -1.0, 0.0, PI),
        (100.0, COS_100, SIN_100, wrap_100),
        (-100.0, COS_100, -SIN_100, -wrap_100),
    ];

    for (angle, exp_cos, exp_sin, exp_wrapped) in cases {
        let rot = Rot2::from_radians(angle).unwrap();
        assert!(rot.is_valid());
        assert_f64_close(rot.cos(), exp_cos, 1e-14);
        assert_f64_close(rot.sin(), exp_sin, 1e-14);
        let norm_sq = rot.cos() * rot.cos() + rot.sin() * rot.sin();
        assert_f64_close(norm_sq, 1.0, 1e-14);
        assert_f64_close(rot.angle_radians(), exp_wrapped, 1e-14);

        let via_delta = Rot2::IDENTITY.rotate_delta(angle).unwrap();
        assert_f64_close(via_delta.cos(), rot.cos(), 1e-14);
        assert_f64_close(via_delta.sin(), rot.sin(), 1e-14);

        let round_trip = rot.rotate_delta(-angle).unwrap();
        assert_f64_close(round_trip.cos(), 1.0, 1e-14);
        assert_f64_close(round_trip.sin(), 0.0, 1e-14);
    }

    // -PI wraps canonically to +PI in (-pi, pi].
    let neg_pi = Rot2::from_radians(-PI).unwrap();
    assert_f64_close(neg_pi.angle_radians(), PI, 1e-14);

    // Repeated incremental rotate_delta stays unit-length without drift.
    let mut acc = Rot2::IDENTITY;
    for _ in 0..1_000 {
        acc = acc.rotate_delta(0.1).unwrap();
        let norm_sq = acc.cos() * acc.cos() + acc.sin() * acc.sin();
        assert_f64_close(norm_sq, 1.0, 1e-14);
    }
    let direct_100 = Rot2::from_radians(100.0).unwrap();
    assert_f64_close(acc.cos(), direct_100.cos(), 1e-11);
    assert_f64_close(acc.sin(), direct_100.sin(), 1e-11);

    assert_eq!(direct_100.rotate_delta(0.0), Ok(direct_100));
    assert_eq!(Rot2::from_radians(f64::NAN), Err(PhysicsError::NonFiniteValue));
    assert_eq!(Rot2::from_radians(f64::INFINITY), Err(PhysicsError::NonFiniteValue));
    assert_eq!(Rot2::IDENTITY.rotate_delta(f64::NAN), Err(PhysicsError::NonFiniteValue));
    assert_eq!(Rot2::IDENTITY.rotate_delta(f64::NEG_INFINITY), Err(PhysicsError::NonFiniteValue));
}

#[test]
fn sleep_and_wake_helpers() {
    let circle = Shape::circle(1.0).unwrap();

    // Starting asleep with can_sleep = true zeroes residual velocity.
    let sleep_desc = RigidBodyDesc::dynamic(circle, Pose2::from_xy(1.0, 2.0))
        .with_velocity(Vec2::new(5.0, -3.0), 2.0)
        .with_sleeping(true);
    let mut body = RigidBody::from_desc(BodyId::new(1), sleep_desc).unwrap();
    assert!(body.sleeping);
    assert!(!body.is_awake_dynamic());
    assert_eq!(body.linear_velocity, Vec2::ZERO);
    assert_eq!(body.angular_velocity, 0.0);

    // Zero forces/impulses/torques do not wake a sleeping body.
    body.sleep_timer = 0.75;
    body.apply_impulse(Vec2::ZERO).unwrap();
    body.apply_impulse_at_point(Vec2::ZERO, Vec2::new(5.0, 5.0)).unwrap();
    body.apply_force(Vec2::ZERO).unwrap();
    body.apply_force_at_point(Vec2::ZERO, Vec2::new(5.0, 5.0)).unwrap();
    body.apply_torque(0.0).unwrap();
    assert!(body.sleeping);
    assert_f64_close(body.sleep_timer, 0.75, 1e-15);

    // Non-zero impulse immediately wakes the body and resets sleep_timer.
    body.apply_impulse(Vec2::new(2.0, 0.0)).unwrap();
    assert!(!body.sleeping);
    assert!(body.is_awake_dynamic());
    assert_eq!(body.sleep_timer, 0.0);
    assert!(body.linear_velocity.x > 0.0);

    // put_to_sleep zeroes velocity, angular velocity, force, and torque.
    body.apply_force(Vec2::new(10.0, 5.0)).unwrap();
    body.apply_torque(3.0).unwrap();
    body.put_to_sleep();
    assert!(body.sleeping);
    assert_eq!(body.linear_velocity, Vec2::ZERO);
    assert_eq!(body.angular_velocity, 0.0);
    assert_eq!(body.force, Vec2::ZERO);
    assert_eq!(body.torque, 0.0);

    // Non-zero force, force_at_point, torque, and impulse_at_point each wake a sleeping body.
    body.apply_force(Vec2::new(0.0, 1.0)).unwrap();
    assert!(!body.sleeping);
    body.put_to_sleep();

    body.apply_force_at_point(Vec2::new(1.0, 0.0), Vec2::new(1.0, 3.0)).unwrap();
    assert!(!body.sleeping);
    body.put_to_sleep();

    body.apply_torque(-2.0).unwrap();
    assert!(!body.sleeping);
    body.put_to_sleep();

    body.apply_impulse_at_point(Vec2::new(0.0, 1.0), Vec2::new(2.0, 2.0)).unwrap();
    assert!(!body.sleeping);
    body.put_to_sleep();

    body.sleep_timer = 1.0;
    body.wake();
    assert!(!body.sleeping);
    assert_eq!(body.sleep_timer, 0.0);

    // can_sleep = false ignores sleeping flag in descriptor and put_to_sleep().
    let no_sleep_desc = RigidBodyDesc::dynamic(circle, Pose2::IDENTITY)
        .with_velocity(Vec2::new(1.0, 0.0), 0.5)
        .with_can_sleep(false)
        .with_sleeping(true);
    let mut no_sleep = RigidBody::from_desc(BodyId::new(2), no_sleep_desc).unwrap();
    assert!(!no_sleep.sleeping);
    no_sleep.put_to_sleep();
    assert!(!no_sleep.sleeping);
    assert_eq!(no_sleep.linear_velocity, Vec2::new(1.0, 0.0));

    // Rotation-locked sleeping body ignores torque (stays asleep) but wakes on linear impulse.
    let locked_desc = RigidBodyDesc::dynamic(circle, Pose2::IDENTITY).with_lock_rotation(true).with_sleeping(true);
    let mut locked_sleep = RigidBody::from_desc(BodyId::new(3), locked_desc).unwrap();
    assert!(locked_sleep.sleeping);
    locked_sleep.apply_torque(10.0).unwrap();
    assert!(locked_sleep.sleeping);
    locked_sleep.apply_impulse(Vec2::new(1.0, 0.0)).unwrap();
    assert!(!locked_sleep.sleeping);
}
