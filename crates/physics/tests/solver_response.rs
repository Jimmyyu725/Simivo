//! Integration tests for deterministic rigid-body contact response, friction, stacking,
//! kinematic pushing, angular impulse transfer, and canonical collision/sensor events.

use simivo_physics::{
    BodyId, CollisionEventKind, CombineRule, DEFAULT_CELL_SIZE, DEFAULT_FIXED_DT, MassProperties, Material,
    PhysicsWorld, Pose2, RigidBodyDesc, SensorEventKind, Shape, SolverConfig, Vec2,
};

fn assert_canonical_f64(value: f64) {
    assert!(value.is_finite(), "expected finite f64, got {value}");
    if value == 0.0 {
        assert_eq!(value.to_bits(), 0.0_f64.to_bits(), "expected +0.0, got -0.0");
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

fn assert_canonical_event_order(report: &simivo_physics::StepReport) {
    for event in &report.collision_events {
        assert!(event.a < event.b, "collision event must satisfy a < b: {event:?}");
        assert_canonical_vec2(event.normal);
        assert_canonical_vec2(event.point);
        assert_canonical_f64(event.max_depth);
        assert_canonical_f64(event.total_normal_impulse);
        assert_canonical_f64(event.total_tangent_impulse);
        if event.kind == CollisionEventKind::Ended {
            assert_eq!(event.normal, Vec2::ZERO);
            assert_eq!(event.point, Vec2::ZERO);
            assert_eq!(event.max_depth, 0.0);
            assert_eq!(event.total_normal_impulse, 0.0);
            assert_eq!(event.total_tangent_impulse, 0.0);
        }
    }
    for pair in report.collision_events.windows(2) {
        let lhs = (pair[0].a, pair[0].b, pair[0].kind);
        let rhs = (pair[1].a, pair[1].b, pair[1].kind);
        assert!(lhs < rhs, "collision events not strictly sorted: {:?} >= {:?}", pair[0], pair[1]);
    }
    for pair in report.sensor_events.windows(2) {
        let lhs = (pair[0].sensor, pair[0].other, pair[0].kind);
        let rhs = (pair[1].sensor, pair[1].other, pair[1].kind);
        assert!(lhs < rhs, "sensor events not strictly sorted: {:?} >= {:?}", pair[0], pair[1]);
    }
}

#[test]
fn elastic_head_on_circle_circle_conserves_momentum_and_energy() {
    let solver = SolverConfig { restitution_threshold: 0.0, allow_sleep: false, ..SolverConfig::default() };
    let mut world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, solver).unwrap();

    let mat = Material::new(0.0, 1.0, 1.0).unwrap();
    let circle = Shape::circle(0.5).unwrap();
    let m_a = 2.0;
    let m_b = 5.0;
    let vx_a0 = 6.0;
    let vx_b0 = -4.0;

    let id_a = BodyId::new(1);
    let id_b = BodyId::new(2);
    world
        .insert_body(
            id_a,
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-0.525, 0.0))
                .with_velocity(Vec2::new(vx_a0, 0.0), 0.0)
                .with_material(mat)
                .with_mass_properties(MassProperties::from_mass_and_shape(circle, m_a, false).unwrap())
                .with_can_sleep(false),
        )
        .unwrap();
    world
        .insert_body(
            id_b,
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(0.525, 0.0))
                .with_velocity(Vec2::new(vx_b0, 0.0), 0.0)
                .with_material(mat)
                .with_mass_properties(MassProperties::from_mass_and_shape(circle, m_b, false).unwrap())
                .with_can_sleep(false),
        )
        .unwrap();

    let p_initial = m_a * vx_a0 + m_b * vx_b0;
    let ke_initial = 0.5 * m_a * vx_a0 * vx_a0 + 0.5 * m_b * vx_b0 * vx_b0;

    let mut total_normal_impulse = 0.0;
    for _ in 0..10 {
        let report = world.step(0.01).unwrap();
        assert_canonical_event_order(&report);
        for event in &report.collision_events {
            total_normal_impulse += event.total_normal_impulse;
        }
    }

    let body_a = world.body(id_a).unwrap();
    let body_b = world.body(id_b).unwrap();
    let expected_va = ((m_a - m_b) * vx_a0 + 2.0 * m_b * vx_b0) / (m_a + m_b);
    let expected_vb = ((m_b - m_a) * vx_b0 + 2.0 * m_a * vx_a0) / (m_a + m_b);
    let expected_impulse = (m_a * (expected_va - vx_a0)).abs();

    assert_vec2_close(body_a.linear_velocity, Vec2::new(expected_va, 0.0), 1e-9);
    assert_vec2_close(body_b.linear_velocity, Vec2::new(expected_vb, 0.0), 1e-9);
    assert_f64_close(body_a.angular_velocity, 0.0, 1e-12);
    assert_f64_close(body_b.angular_velocity, 0.0, 1e-12);

    let p_final = m_a * body_a.linear_velocity.x + m_b * body_b.linear_velocity.x;
    let ke_final =
        0.5 * m_a * body_a.linear_velocity.length_squared() + 0.5 * m_b * body_b.linear_velocity.length_squared();
    assert_f64_close(p_final, p_initial, 1e-9);
    assert_f64_close(ke_final, ke_initial, 1e-9);
    assert_f64_close(total_normal_impulse, expected_impulse, 1e-9);
}

#[test]
fn elastic_head_on_circle_wall_reverses_velocity_and_conserves_energy() {
    let solver = SolverConfig { restitution_threshold: 0.0, allow_sleep: false, ..SolverConfig::default() };
    let mut world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, solver).unwrap();

    let mat = Material::new(0.0, 1.0, 1.0).unwrap();
    let circle = Shape::circle(0.5).unwrap();
    let wall = Shape::box_half_extents(Vec2::new(0.5, 5.0)).unwrap();
    let mass = 3.0;
    let v0 = 8.0;

    let ball_id = BodyId::new(10);
    let wall_id = BodyId::new(20);
    world.insert_body(wall_id, RigidBodyDesc::static_body(wall, Pose2::from_xy(1.0, 0.0)).with_material(mat)).unwrap();
    world
        .insert_body(
            ball_id,
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-0.04, 0.0))
                .with_velocity(Vec2::new(v0, 0.0), 0.0)
                .with_material(mat)
                .with_mass_properties(MassProperties::from_mass_and_shape(circle, mass, false).unwrap())
                .with_can_sleep(false),
        )
        .unwrap();

    let ke_initial = 0.5 * mass * v0 * v0;
    let mut total_normal_impulse = 0.0;
    for _ in 0..10 {
        let report = world.step(0.01).unwrap();
        assert_canonical_event_order(&report);
        for event in &report.collision_events {
            total_normal_impulse += event.total_normal_impulse;
        }
    }

    let ball = world.body(ball_id).unwrap();
    assert_vec2_close(ball.linear_velocity, Vec2::new(-v0, 0.0), 1e-9);
    assert_f64_close(ball.angular_velocity, 0.0, 1e-12);
    let ke_final = 0.5 * mass * ball.linear_velocity.length_squared();
    assert_f64_close(ke_final, ke_initial, 1e-9);
    assert_f64_close(total_normal_impulse, 2.0 * mass * v0, 1e-9);
}

#[test]
fn inelastic_collisions_produce_zero_rebound_and_respect_restitution_threshold() {
    let solver = SolverConfig { restitution_threshold: 0.0, allow_sleep: false, ..SolverConfig::default() };
    let mut world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, solver).unwrap();

    let mat = Material::new(0.0, 0.0, 1.0).unwrap();
    let circle = Shape::circle(0.5).unwrap();
    let wall = Shape::box_half_extents(Vec2::new(0.5, 5.0)).unwrap();

    let wall_id = BodyId::new(1);
    let ball_id = BodyId::new(2);
    world.insert_body(wall_id, RigidBodyDesc::static_body(wall, Pose2::from_xy(1.0, 0.0)).with_material(mat)).unwrap();
    world
        .insert_body(
            ball_id,
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-0.04, 0.0))
                .with_velocity(Vec2::new(10.0, 0.0), 0.0)
                .with_material(mat)
                .with_mass_properties(MassProperties::from_mass_and_shape(circle, 3.0, false).unwrap())
                .with_can_sleep(false),
        )
        .unwrap();

    let mut total_normal_impulse = 0.0;
    for _ in 0..10 {
        let report = world.step(0.01).unwrap();
        assert_canonical_event_order(&report);
        for event in &report.collision_events {
            total_normal_impulse += event.total_normal_impulse;
        }
    }

    let ball = world.body(ball_id).unwrap();
    assert_vec2_close(ball.linear_velocity, Vec2::ZERO, 1e-9);
    assert!(ball.pose.translation.x <= 0.02, "ball tunneled into wall: x={}", ball.pose.translation.x);
    assert_f64_close(total_normal_impulse, 30.0, 1e-6);

    // Two dynamic circles with e = 0.0 stick at their exact momentum-conserving common velocity.
    let mut pair_world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, solver).unwrap();
    let id_a = BodyId::new(10);
    let id_b = BodyId::new(11);
    pair_world
        .insert_body(
            id_a,
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-0.525, 0.0))
                .with_velocity(Vec2::new(9.0, 0.0), 0.0)
                .with_material(mat)
                .with_mass_properties(MassProperties::from_mass_and_shape(circle, 2.0, false).unwrap())
                .with_can_sleep(false),
        )
        .unwrap();
    pair_world
        .insert_body(
            id_b,
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(0.525, 0.0))
                .with_velocity(Vec2::ZERO, 0.0)
                .with_material(mat)
                .with_mass_properties(MassProperties::from_mass_and_shape(circle, 4.0, false).unwrap())
                .with_can_sleep(false),
        )
        .unwrap();

    for _ in 0..10 {
        pair_world.step(0.01).unwrap();
    }
    let body_a = pair_world.body(id_a).unwrap();
    let body_b = pair_world.body(id_b).unwrap();
    assert_vec2_close(body_a.linear_velocity, Vec2::new(3.0, 0.0), 1e-9);
    assert_vec2_close(body_b.linear_velocity, Vec2::new(3.0, 0.0), 1e-9);

    // Restitution threshold suppresses low-speed bounce even when restitution == 1.0.
    let threshold_solver = SolverConfig { restitution_threshold: 1.0, allow_sleep: false, ..SolverConfig::default() };
    let mut thresh_world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, threshold_solver).unwrap();
    let bouncy = Material::new(0.0, 1.0, 1.0).unwrap();
    thresh_world
        .insert_body(BodyId::new(1), RigidBodyDesc::static_body(wall, Pose2::from_xy(1.0, 0.0)).with_material(bouncy))
        .unwrap();
    thresh_world
        .insert_body(
            BodyId::new(2),
            RigidBodyDesc::dynamic(circle, Pose2::from_xy(-0.002, 0.0))
                .with_velocity(Vec2::new(0.5, 0.0), 0.0)
                .with_material(bouncy)
                .with_can_sleep(false),
        )
        .unwrap();
    for _ in 0..10 {
        thresh_world.step(0.01).unwrap();
    }
    assert_vec2_close(thresh_world.body(BodyId::new(2)).unwrap().linear_velocity, Vec2::ZERO, 1e-9);
}

#[test]
fn static_friction_holds_box_on_shallow_incline_while_low_friction_slides() {
    let gravity = Vec2::new(0.0, -9.81);
    let angle = -20.0_f64.to_radians();
    let ramp_shape = Shape::box_half_extents(Vec2::new(12.0, 0.5)).unwrap();
    let box_shape = Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap();
    let ramp_pose = Pose2::from_xy_radians(0.0, 0.0, angle).unwrap();
    let box_start = ramp_pose.transform_point(Vec2::new(0.0, 1.0));
    let box_pose = Pose2::new(box_start, ramp_pose.rotation);
    let downslope = ramp_pose.transform_vector(Vec2::X);

    // tan(20 deg) ~= 0.364: lies strictly between mu_k = 0.20 and mu_s = 0.75.
    let sticky_mat = Material::new(0.20, 0.0, 1.0).unwrap().with_static_friction(0.75).unwrap();
    let mut stuck_world = PhysicsWorld::with_gravity(gravity).unwrap();
    stuck_world
        .insert_body(BodyId::new(1), RigidBodyDesc::static_body(ramp_shape, ramp_pose).with_material(sticky_mat))
        .unwrap();
    stuck_world
        .insert_body(BodyId::new(2), RigidBodyDesc::dynamic(box_shape, box_pose).with_material(sticky_mat))
        .unwrap();

    for _ in 0..100 {
        let report = stuck_world.step_fixed().unwrap();
        assert_canonical_event_order(&report);
    }

    let stuck_box = stuck_world.body(BodyId::new(2)).unwrap();
    let stuck_travel = (stuck_box.pose.translation - box_start).dot(downslope);
    assert!(stuck_travel.abs() < 0.05, "box should stay stuck under static friction, moved {stuck_travel}");
    assert!(stuck_box.linear_velocity.length() < 0.05, "box velocity too high: {:?}", stuck_box.linear_velocity);
    assert!(stuck_box.sleeping, "stuck box on incline should settle to sleep");

    // Same 20-degree incline with mu_s = mu_k = 0.20 (< tan(20 deg)) must slide clearly downslope.
    let slippery_mat = Material::new(0.20, 0.0, 1.0).unwrap();
    let mut slide_world = PhysicsWorld::with_gravity(gravity).unwrap();
    slide_world
        .insert_body(BodyId::new(1), RigidBodyDesc::static_body(ramp_shape, ramp_pose).with_material(slippery_mat))
        .unwrap();
    slide_world
        .insert_body(BodyId::new(2), RigidBodyDesc::dynamic(box_shape, box_pose).with_material(slippery_mat))
        .unwrap();

    for _ in 0..100 {
        slide_world.step_fixed().unwrap();
    }

    let sliding_box = slide_world.body(BodyId::new(2)).unwrap();
    let slide_travel = (sliding_box.pose.translation - box_start).dot(downslope);
    assert!(slide_travel > 2.0, "box with mu_s < tan(slope) should slide downslope, moved {slide_travel}");
    assert!(sliding_box.linear_velocity.dot(downslope) > 2.0);
}

#[test]
fn static_friction_prevents_horizontal_creep_under_sustained_subthreshold_force() {
    let solver = SolverConfig { allow_sleep: false, ..SolverConfig::default() };
    let mat = Material::new(0.4, 0.0, 1.0)
        .unwrap()
        .with_static_friction(0.8)
        .unwrap()
        .with_combine_rules(CombineRule::Average, CombineRule::Average);
    let floor_shape = Shape::box_half_extents(Vec2::new(20.0, 0.5)).unwrap();
    let box_shape = Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap();
    let mass = MassProperties::from_mass_and_shape(box_shape, 1.0, true).unwrap();

    // 1 kg box under g = -10 and mu_s = 0.8 has static friction threshold 8.0 N.
    // Sustained 4.0 N horizontal force across 40 fixed ticks must yield zero horizontal creep.
    let mut stuck = PhysicsWorld::new(Vec2::new(0.0, -10.0), DEFAULT_CELL_SIZE, solver).unwrap();
    stuck
        .insert_body(
            BodyId::new(1),
            RigidBodyDesc::static_body(floor_shape, Pose2::from_xy(0.0, -0.5)).with_material(mat),
        )
        .unwrap();
    stuck
        .insert_body(
            BodyId::new(2),
            RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(0.0, 0.5))
                .with_material(mat)
                .with_mass_properties(mass)
                .with_can_sleep(false),
        )
        .unwrap();

    for _ in 0..40 {
        stuck.apply_force(BodyId::new(2), Vec2::new(4.0, 0.0)).unwrap();
        let report = stuck.step_fixed().unwrap();
        assert_canonical_event_order(&report);
    }
    let stuck_box = stuck.body(BodyId::new(2)).unwrap();
    assert!(
        stuck_box.pose.translation.x.abs() < 1e-12,
        "sub-threshold horizontal force must not creep: dx={}",
        stuck_box.pose.translation.x
    );
    assert_vec2_close(stuck_box.linear_velocity, Vec2::ZERO, 1e-12);

    // Sustained 12.0 N (> 8.0 N threshold) must break static friction and accelerate clearly.
    for _ in 0..40 {
        stuck.apply_force(BodyId::new(2), Vec2::new(12.0, 0.0)).unwrap();
        stuck.step_fixed().unwrap();
    }
    let pushed_box = stuck.body(BodyId::new(2)).unwrap();
    assert!(
        pushed_box.pose.translation.x > 1.5,
        "super-threshold horizontal force must slide clearly: dx={}",
        pushed_box.pose.translation.x
    );
    assert!(pushed_box.linear_velocity.x > 3.0);
}

#[test]
fn kinetic_friction_decelerates_sliding_box_cleanly_to_full_rest() {
    let gravity = Vec2::new(0.0, -9.81);
    let mu_k = 0.3;
    let mu_s = 0.6;
    let v0 = 5.0;

    let mat = Material::new(mu_k, 0.0, 1.0)
        .unwrap()
        .with_static_friction(mu_s)
        .unwrap()
        .with_combine_rules(CombineRule::Average, CombineRule::Average);
    let floor_shape = Shape::box_half_extents(Vec2::new(20.0, 0.5)).unwrap();
    let box_shape = Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap();

    let mut world = PhysicsWorld::with_gravity(gravity).unwrap();
    let floor_desc = RigidBodyDesc::static_body(floor_shape, Pose2::from_xy(0.0, -0.5)).with_material(mat);
    world.insert_body(BodyId::new(1), floor_desc).unwrap();
    world
        .insert_body(
            BodyId::new(2),
            RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(0.0, 0.5))
                .with_velocity(Vec2::new(v0, 0.0), 0.0)
                .with_material(mat),
        )
        .unwrap();

    let mut max_tangent_impulse = 0.0_f64;
    for step in 1..=150 {
        let report = world.step_fixed().unwrap();
        assert_canonical_event_order(&report);
        for event in &report.collision_events {
            max_tangent_impulse = max_tangent_impulse.max(event.total_tangent_impulse);
        }
        if step == 50 {
            let mid = world.body(BodyId::new(2)).unwrap();
            let expected_mid_vx = v0 - mu_k * 9.81 * (50.0 * DEFAULT_FIXED_DT);
            assert_f64_close(mid.linear_velocity.x, expected_mid_vx, 0.12);
        }
    }

    assert!(max_tangent_impulse > 0.0, "expected positive kinetic friction impulse while sliding");
    let final_box = world.body(BodyId::new(2)).unwrap();
    assert_f64_close(final_box.linear_velocity.x, 0.0, 1e-6);
    assert_f64_close(final_box.linear_velocity.y, 0.0, 1e-6);
    assert_f64_close(final_box.angular_velocity, 0.0, 1e-6);
    let expected_stop_dist = (v0 * v0) / (2.0 * mu_k * 9.81);
    assert_f64_close(final_box.pose.translation.x, expected_stop_dist, 0.4);
    assert!(final_box.sleeping, "stopped box should enter sleep cleanly");
}

#[test]
fn five_tier_vertical_box_stack_is_stable_and_enters_sleep() {
    for reverse_ids in [false, true] {
        let mut world = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).unwrap();
        let mat = Material::new(0.5, 0.0, 1.0).unwrap();
        let floor_shape = Shape::box_half_extents(Vec2::new(20.0, 0.5)).unwrap();
        let box_shape = Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap();

        let floor_id = if reverse_ids { BodyId::new(100) } else { BodyId::new(1) };
        let floor_desc = RigidBodyDesc::static_body(floor_shape, Pose2::from_xy(0.0, -0.5)).with_material(mat);
        world.insert_body(floor_id, floor_desc).unwrap();

        let mut box_ids = Vec::with_capacity(5);
        for tier in 0..5_u64 {
            let id = if reverse_ids { BodyId::new(50 - tier) } else { BodyId::new(10 + tier) };
            let y = 0.5 + (tier as f64);
            world
                .insert_body(id, RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(0.0, y)).with_material(mat))
                .unwrap();
            box_ids.push(id);
        }

        for step in 1..=200 {
            let report = world.step_fixed().unwrap();
            assert_canonical_event_order(&report);

            let mut prev_y = -0.5;
            for (tier, &id) in box_ids.iter().enumerate() {
                let body = world.body(id).unwrap();
                let y = body.pose.translation.y;
                if tier == 0 {
                    assert!(
                        y >= 0.45,
                        "bottom box tunneled into floor at step {step} (reverse_ids={reverse_ids}): y={y}"
                    );
                } else {
                    assert!(
                        y > prev_y + 0.85,
                        "tier {tier} collapsed into tier {} at step {step}: y={y}, prev_y={prev_y}",
                        tier - 1
                    );
                }
                prev_y = y;
            }
        }

        for (tier, &id) in box_ids.iter().enumerate() {
            let body = world.body(id).unwrap();
            let nominal_y = 0.5 + (tier as f64);
            assert!(
                (body.pose.translation.y - nominal_y).abs() <= 0.15,
                "tier {tier} height drifted (reverse_ids={reverse_ids}): y={}, nominal={nominal_y}",
                body.pose.translation.y
            );
            assert!(
                body.pose.translation.x.abs() <= 0.05,
                "tier {tier} drifted horizontally: x={}",
                body.pose.translation.x
            );
            assert!(
                body.pose.rotation.angle_radians().abs() <= 0.05,
                "tier {tier} tilted excessively: angle={}",
                body.pose.rotation.angle_radians()
            );
            assert!(body.sleeping, "tier {tier} did not enter sleep (reverse_ids={reverse_ids}): {body:?}");
            assert_eq!(body.linear_velocity, Vec2::ZERO);
            assert_eq!(body.angular_velocity, 0.0);
        }
    }
}

#[test]
fn kinematic_mover_pushes_dynamic_crates_without_being_deflected() {
    let mut world = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).unwrap();
    let floor_mat = Material::new(0.2, 0.0, 1.0).unwrap();
    let crate_mat = Material::new(0.2, 0.0, 1.0).unwrap();

    let floor_shape = Shape::box_half_extents(Vec2::new(30.0, 0.5)).unwrap();
    let box_shape = Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap();

    let floor_id = BodyId::new(1);
    let pusher_id = BodyId::new(2);
    let crate_a_id = BodyId::new(3);
    let crate_b_id = BodyId::new(4);

    let floor_desc = RigidBodyDesc::static_body(floor_shape, Pose2::from_xy(0.0, -0.5)).with_material(floor_mat);
    world.insert_body(floor_id, floor_desc).unwrap();
    world
        .insert_body(pusher_id, RigidBodyDesc::kinematic(box_shape, Pose2::from_xy(-1.5, 0.5)).with_material(crate_mat))
        .unwrap();
    world
        .insert_body(crate_a_id, RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(0.0, 0.5)).with_material(crate_mat))
        .unwrap();
    world
        .insert_body(crate_b_id, RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(1.1, 0.5)).with_material(crate_mat))
        .unwrap();

    let push_speed = 4.0;
    let steps = 60;
    for step in 1..=steps {
        let target_x = -1.5 + push_speed * DEFAULT_FIXED_DT * (step as f64);
        world.set_kinematic_target(pusher_id, Pose2::from_xy(target_x, 0.5), DEFAULT_FIXED_DT).unwrap();
        let report = world.step_fixed().unwrap();
        assert_canonical_event_order(&report);
    }

    let expected_pusher_x = -1.5 + push_speed * DEFAULT_FIXED_DT * (steps as f64);
    let pusher = world.body(pusher_id).unwrap();
    let crate_a = world.body(crate_a_id).unwrap();
    let crate_b = world.body(crate_b_id).unwrap();

    assert_vec2_close(pusher.pose.translation, Vec2::new(expected_pusher_x, 0.5), 1e-9);
    assert_f64_close(pusher.pose.rotation.angle_radians(), 0.0, 1e-9);
    assert!(
        crate_a.pose.translation.x >= expected_pusher_x + 0.90,
        "crate A not pushed cleanly ahead of kinematic mover: crate_a.x={}, pusher.x={expected_pusher_x}",
        crate_a.pose.translation.x
    );
    assert!(
        crate_b.pose.translation.x >= crate_a.pose.translation.x + 0.90,
        "crate B not pushed ahead of crate A: crate_b.x={}, crate_a.x={}",
        crate_b.pose.translation.x,
        crate_a.pose.translation.x
    );
    assert!(crate_a.pose.translation.y >= 0.45, "crate A tunneled through floor: y={}", crate_a.pose.translation.y);
    assert!(crate_b.pose.translation.y >= 0.45, "crate B tunneled through floor: y={}", crate_b.pose.translation.y);
    assert!(crate_a.linear_velocity.x > 2.0, "crate A should gain forward speed: {:?}", crate_a.linear_velocity);
    assert!(crate_b.linear_velocity.x > 2.0, "crate B should gain forward speed: {:?}", crate_b.linear_velocity);
}

#[test]
fn off_center_impact_induces_physically_correct_angular_velocity() {
    let solver = SolverConfig { restitution_threshold: 0.0, allow_sleep: false, ..SolverConfig::default() };
    let mat = Material::new(0.0, 1.0, 1.0).unwrap();
    let box_shape = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let circle_shape = Shape::circle(0.25).unwrap();
    let m_box = 2.0;
    let i_box = 4.0 / 3.0;
    let m_circle = 1.0;
    let v0 = 10.0;
    let offset_y = 0.7;

    let run_hit = |y_hit: f64| -> (Vec2, Vec2, f64) {
        let mut world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, solver).unwrap();
        let box_id = BodyId::new(1);
        let circle_id = BodyId::new(2);
        world
            .insert_body(
                box_id,
                RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(0.0, 0.0))
                    .with_material(mat)
                    .with_mass_properties(MassProperties::custom(m_box, i_box, false).unwrap())
                    .with_can_sleep(false),
            )
            .unwrap();
        world
            .insert_body(
                circle_id,
                RigidBodyDesc::dynamic(circle_shape, Pose2::from_xy(-1.30, y_hit))
                    .with_velocity(Vec2::new(v0, 0.0), 0.0)
                    .with_material(mat)
                    .with_mass_properties(MassProperties::from_mass_and_shape(circle_shape, m_circle, false).unwrap())
                    .with_can_sleep(false),
            )
            .unwrap();

        for _ in 0..8 {
            world.step(0.01).unwrap();
        }
        let b = world.body(box_id).unwrap();
        let c = world.body(circle_id).unwrap();
        (c.linear_velocity, b.linear_velocity, b.angular_velocity)
    };

    let (vc_top, vb_top, w_top) = run_hit(offset_y);
    let (vc_bot, vb_bot, w_bot) = run_hit(-offset_y);

    // Analytical 1-point frictionless elastic off-center collision:
    // k_n = 1/m_circle + 1/m_box + y_hit^2 / i_box, j = 2 * v0 / k_n.
    let k_n = (1.0 / m_circle) + (1.0 / m_box) + (offset_y * offset_y) / i_box;
    let j = (2.0 * v0) / k_n;
    let expected_vc_x = v0 - j / m_circle;
    let expected_vb_x = j / m_box;
    let expected_w_top = (-offset_y * j) / i_box;

    assert!(w_top < -1.0, "upper-left hit must induce negative (clockwise) spin, got {w_top}");
    assert!(w_bot > 1.0, "lower-left hit must induce positive (counter-clockwise) spin, got {w_bot}");
    assert_f64_close(w_top, expected_w_top, 1e-6);
    assert_f64_close(w_bot, -expected_w_top, 1e-6);
    assert_vec2_close(vc_top, Vec2::new(expected_vc_x, 0.0), 1e-6);
    assert_vec2_close(vb_top, Vec2::new(expected_vb_x, 0.0), 1e-6);
    assert_vec2_close(vc_bot, Vec2::new(expected_vc_x, 0.0), 1e-6);
    assert_vec2_close(vb_bot, Vec2::new(expected_vb_x, 0.0), 1e-6);

    // Verify linear momentum, angular momentum about origin, and total kinetic energy conservation.
    let p_final = m_circle * vc_top.x + m_box * vb_top.x;
    let l_initial = -offset_y * m_circle * v0;
    let l_final = -offset_y * m_circle * vc_top.x + i_box * w_top;
    let ke_initial = 0.5 * m_circle * v0 * v0;
    let ke_final =
        0.5 * m_circle * vc_top.length_squared() + 0.5 * m_box * vb_top.length_squared() + 0.5 * i_box * w_top * w_top;
    assert_f64_close(p_final, m_circle * v0, 1e-6);
    assert_f64_close(l_final, l_initial, 1e-6);
    assert_f64_close(ke_final, ke_initial, 1e-6);
}

#[test]
fn collision_and_sensor_events_follow_lifecycle_and_canonical_ordering() {
    // 1. Solid collision lifecycle: Started -> Persisted -> Ended.
    let solver = SolverConfig { allow_sleep: false, ..SolverConfig::default() };
    let mut world = PhysicsWorld::new(Vec2::new(0.0, -9.81), DEFAULT_CELL_SIZE, solver).unwrap();
    let floor_id = BodyId::new(10);
    let box_id = BodyId::new(20);
    let mat = Material::new(0.4, 0.0, 1.0).unwrap();

    let floor_shape = Shape::box_half_extents(Vec2::new(10.0, 0.5)).unwrap();
    let box_shape = Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap();
    world
        .insert_body(
            floor_id,
            RigidBodyDesc::static_body(floor_shape, Pose2::from_xy(0.0, -0.5)).with_material(mat).with_user_data(1001),
        )
        .unwrap();
    world
        .insert_body(
            box_id,
            RigidBodyDesc::dynamic(box_shape, Pose2::from_xy(0.0, 0.65))
                .with_material(mat)
                .with_can_sleep(false)
                .with_user_data(2002),
        )
        .unwrap();

    let mut collision_kinds = Vec::new();
    let mut persisted_impulses = Vec::new();
    for _ in 0..25 {
        let report = world.step_fixed().unwrap();
        assert_canonical_event_order(&report);
        for event in &report.collision_events {
            assert_eq!(event.a, floor_id);
            assert_eq!(event.b, box_id);
            assert_eq!(event.user_data_a, 1001);
            assert_eq!(event.user_data_b, 2002);
            if event.kind != CollisionEventKind::Ended {
                assert_vec2_close(event.normal, Vec2::new(0.0, -1.0), 1e-6);
                assert!(event.total_normal_impulse > 0.0);
            }
            if event.kind == CollisionEventKind::Persisted {
                persisted_impulses.push(event.total_normal_impulse);
            }
            collision_kinds.push(event.kind);
        }
    }

    assert_eq!(collision_kinds.first(), Some(&CollisionEventKind::Started));
    assert!(persisted_impulses.len() >= 5, "expected multiple Persisted contact ticks");
    assert!(collision_kinds[1..].iter().all(|&k| k == CollisionEventKind::Persisted));

    // Launch upward so contact cleanly ends.
    world.set_linear_velocity(box_id, Vec2::new(0.0, 12.0)).unwrap();
    let mut ended_count = 0usize;
    let mut silent_ticks_after_end = 0usize;
    for _ in 0..10 {
        let report = world.step_fixed().unwrap();
        assert_canonical_event_order(&report);
        for event in &report.collision_events {
            if event.kind == CollisionEventKind::Ended {
                ended_count += 1;
                assert_eq!(event.a, floor_id);
                assert_eq!(event.b, box_id);
                assert_eq!(event.user_data_a, 1001);
                assert_eq!(event.user_data_b, 2002);
            }
        }
        if ended_count > 0 && report.collision_events.is_empty() {
            silent_ticks_after_end += 1;
        }
    }
    assert_eq!(ended_count, 1, "expected exactly one Ended event upon separation");
    assert!(silent_ticks_after_end >= 5, "expected no events once separated");

    // 2. Sensor lifecycle: Entered -> Persisted -> Exited, with zero physical impulse on mover.
    let mut sensor_world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, solver).unwrap();
    let sensor_id = BodyId::new(50);
    let mover_id = BodyId::new(30);
    let mover_v = Vec2::new(5.0, 0.0);

    sensor_world
        .insert_body(
            sensor_id,
            RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(1.0, 2.0)).unwrap(), Pose2::from_xy(0.0, 0.0))
                .with_user_data(5050),
        )
        .unwrap();
    sensor_world
        .insert_body(
            mover_id,
            RigidBodyDesc::dynamic(Shape::circle(0.4).unwrap(), Pose2::from_xy(-2.5, 0.0))
                .with_velocity(mover_v, 0.0)
                .with_can_sleep(false)
                .with_user_data(3030),
        )
        .unwrap();

    let mut sensor_kinds = Vec::new();
    for _ in 0..60 {
        let report = sensor_world.step_fixed().unwrap();
        assert_canonical_event_order(&report);
        assert!(report.collision_events.is_empty(), "sensor overlap must not emit solid collision events");
        for event in &report.sensor_events {
            assert_eq!(event.sensor, sensor_id);
            assert_eq!(event.other, mover_id);
            assert_eq!(event.sensor_user_data, 5050);
            assert_eq!(event.other_user_data, 3030);
            sensor_kinds.push(event.kind);
        }
        assert_vec2_close(sensor_world.body(mover_id).unwrap().linear_velocity, mover_v, 1e-12);
    }

    assert_eq!(sensor_kinds.first(), Some(&SensorEventKind::Entered));
    assert_eq!(sensor_kinds.last(), Some(&SensorEventKind::Exited));
    assert!(sensor_kinds.len() >= 10, "expected Entered + multiple Persisted + Exited");
    assert!(sensor_kinds[1..sensor_kinds.len() - 1].iter().all(|&k| k == SensorEventKind::Persisted));

    // 3. Multi-pair canonical ordering independent of scrambled BodyId insertion order.
    let mut multi = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, solver).unwrap();
    let circle = Shape::circle(0.6).unwrap();
    let zone = Shape::box_half_extents(Vec2::new(5.0, 5.0)).unwrap();

    // Insert in deliberately scrambled ID order: 90, 40, 10, 70, 20.
    multi
        .insert_body(BodyId::new(90), RigidBodyDesc::sensor(zone, Pose2::from_xy(0.0, 0.0)).with_user_data(90))
        .unwrap();
    multi
        .insert_body(BodyId::new(40), RigidBodyDesc::dynamic(circle, Pose2::from_xy(0.2, 0.0)).with_user_data(40))
        .unwrap();
    multi
        .insert_body(BodyId::new(10), RigidBodyDesc::dynamic(circle, Pose2::from_xy(-0.2, 0.0)).with_user_data(10))
        .unwrap();
    multi
        .insert_body(BodyId::new(70), RigidBodyDesc::sensor(zone, Pose2::from_xy(0.0, 0.0)).with_user_data(70))
        .unwrap();
    multi
        .insert_body(BodyId::new(20), RigidBodyDesc::dynamic(circle, Pose2::from_xy(0.0, 0.2)).with_user_data(20))
        .unwrap();

    let report = multi.step_fixed().unwrap();
    assert_canonical_event_order(&report);
    let collision_pairs: Vec<(BodyId, BodyId)> = report.collision_events.iter().map(|e| (e.a, e.b)).collect();
    assert_eq!(
        collision_pairs,
        vec![
            (BodyId::new(10), BodyId::new(20)),
            (BodyId::new(10), BodyId::new(40)),
            (BodyId::new(20), BodyId::new(40)),
        ]
    );
    assert_eq!(report.active_contacts, 3);
    assert!(report.active_sensors >= 6, "expected both sensors to overlap all 3 dynamic circles");
    for sensor_raw in [70_u64, 90] {
        for other_raw in [10_u64, 20, 40] {
            let expected = (BodyId::new(sensor_raw), BodyId::new(other_raw), SensorEventKind::Entered);
            assert!(
                report.sensor_events.iter().any(|e| (e.sensor, e.other, e.kind) == expected),
                "missing expected sensor event {expected:?} in {:?}",
                report.sensor_events
            );
        }
    }
}
