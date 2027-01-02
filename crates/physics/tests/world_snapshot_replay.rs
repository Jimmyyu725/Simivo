//! Integration tests for `PhysicsWorld` orchestration, sleep/wake, spatial query bridge,
//! generational handle safety, and atomic `PhysicsSnapshot` save/restore replay parity.

use simivo_physics::{
    BodyHandle, BodyId, CollisionEventKind, CollisionFilter, DEFAULT_FIXED_DT, InitialOverlapPolicy, LayerMask,
    Material, PHYSICS_SNAPSHOT_VERSION, PhysicsError, PhysicsSnapshot, PhysicsWorld, Pose2, QueryFilter, Ray,
    RigidBody, RigidBodyDesc, Rot2, SensorEventKind, Shape, SnapshotErrorKind, SolverConfig, StepReport, Vec2,
};
use std::collections::BTreeSet;

fn assert_serde_bounds<T: serde::Serialize + serde::de::DeserializeOwned>() {}

struct ReplaySceneHandles {
    kinematic_pusher: BodyHandle,
    stack_bottom: BodyHandle,
    stack_top: BodyHandle,
    bouncer: BodyHandle,
    temp_body: Option<BodyHandle>,
}

fn build_replay_scene() -> (PhysicsWorld, ReplaySceneHandles) {
    let mut world = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).expect("valid gravity");
    let resting_mat = Material::new(0.6, 0.0, 1.0).expect("valid material");
    let bouncy_mat = Material::new(0.25, 0.7, 1.0).expect("valid material");

    // Static arena floor, side walls, and slanted segment ramp.
    let floor = RigidBodyDesc::static_body(
        Shape::box_half_extents(Vec2::new(20.0, 0.5)).expect("valid floor"),
        Pose2::from_xy(0.0, -0.5),
    )
    .with_material(resting_mat)
    .with_user_data(1);
    world.spawn_body(floor).expect("spawn floor");

    let left_wall = RigidBodyDesc::static_body(
        Shape::box_half_extents(Vec2::new(0.5, 10.0)).expect("valid wall"),
        Pose2::from_xy(-12.5, 9.5),
    )
    .with_user_data(2);
    world.spawn_body(left_wall).expect("spawn left wall");

    let right_wall = RigidBodyDesc::static_body(
        Shape::box_half_extents(Vec2::new(0.5, 10.0)).expect("valid wall"),
        Pose2::from_xy(12.5, 9.5),
    )
    .with_user_data(3);
    world.spawn_body(right_wall).expect("spawn right wall");

    let ramp = RigidBodyDesc::static_body(
        Shape::segment(Vec2::new(6.0, 0.2), Vec2::new(10.5, 2.2)).expect("valid segment"),
        Pose2::IDENTITY,
    )
    .with_user_data(4);
    world.spawn_body(ramp).expect("spawn ramp");

    // Wide arena sensor covering resting bodies so active_sensors is populated throughout,
    // plus a secondary side sensor that moving bodies cross.
    let main_sensor = RigidBodyDesc::sensor(
        Shape::box_half_extents(Vec2::new(10.0, 3.0)).expect("valid sensor"),
        Pose2::from_xy(0.0, 2.5),
    )
    .with_user_data(100);
    world.spawn_body(main_sensor).expect("spawn main sensor");

    let side_sensor =
        RigidBodyDesc::sensor(Shape::circle(1.5).expect("valid sensor"), Pose2::from_xy(4.5, 1.5)).with_user_data(101);
    world.spawn_body(side_sensor).expect("spawn side sensor");

    // Two-box resting stack on the floor.
    let stack_bottom = world
        .spawn_body(
            RigidBodyDesc::dynamic(
                Shape::box_half_extents(Vec2::new(0.5, 0.5)).expect("valid box"),
                Pose2::from_xy(-2.5, 0.5),
            )
            .with_material(resting_mat)
            .with_user_data(201),
        )
        .expect("spawn stack bottom");

    let stack_top = world
        .spawn_body(
            RigidBodyDesc::dynamic(
                Shape::box_half_extents(Vec2::new(0.5, 0.5)).expect("valid box"),
                Pose2::from_xy(-2.5, 1.5),
            )
            .with_material(resting_mat)
            .with_user_data(202),
        )
        .expect("spawn stack top");

    // Bouncing circle and spinning capsule.
    let bouncer = world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::circle(0.45).expect("valid circle"), Pose2::from_xy(2.0, 4.0))
                .with_velocity(Vec2::new(2.8, 0.0), 0.5)
                .with_material(bouncy_mat)
                .with_user_data(203),
        )
        .expect("spawn bouncer");

    let capsule = RigidBodyDesc::dynamic(
        Shape::capsule(Vec2::new(-0.35, 0.0), Vec2::new(0.35, 0.0), 0.25).expect("valid capsule"),
        Pose2::from_xy(0.5, 3.2),
    )
    .with_velocity(Vec2::new(-0.4, 0.0), 1.75)
    .with_material(resting_mat)
    .with_user_data(204);
    world.spawn_body(capsule).expect("spawn capsule");

    // Kinematic pusher and a dynamic crate in front of it.
    let kinematic_pusher = world
        .spawn_body(
            RigidBodyDesc::kinematic(
                Shape::box_half_extents(Vec2::new(0.4, 0.45)).expect("valid kinematic"),
                Pose2::from_xy(-7.5, 0.45),
            )
            .with_user_data(301),
        )
        .expect("spawn kinematic pusher");

    let crate_body = RigidBodyDesc::dynamic(
        Shape::box_half_extents(Vec2::new(0.45, 0.45)).expect("valid crate"),
        Pose2::from_xy(-5.8, 0.45),
    )
    .with_material(resting_mat)
    .with_user_data(302);
    world.spawn_body(crate_body).expect("spawn crate");

    (world, ReplaySceneHandles { kinematic_pusher, stack_bottom, stack_top, bouncer, temp_body: None })
}

/// Deterministic triangle-wave kinematic target in `[-8.0, -5.0]` without host transcendental calls.
fn kinematic_x_for_tick(next_tick: u64) -> f64 {
    let phase = (next_tick % 120) as f64;
    let frac = if phase <= 60.0 { phase / 60.0 } else { (120.0 - phase) / 60.0 };
    -8.0 + 3.0 * frac
}

fn apply_scripted_inputs(world: &mut PhysicsWorld, handles: &mut ReplaySceneHandles, next_tick: u64) {
    let target_x = kinematic_x_for_tick(next_tick);
    world
        .set_kinematic_target_handle(handles.kinematic_pusher, Pose2::from_xy(target_x, 0.45), DEFAULT_FIXED_DT)
        .expect("set kinematic target");

    // Spawn and despawn a temporary body before tick 120 so the slot pool has live free slots.
    if next_tick == 10 {
        let temp = world
            .spawn_body(
                RigidBodyDesc::dynamic(Shape::circle(0.3).expect("valid circle"), Pose2::from_xy(4.5, 5.0))
                    .with_user_data(900),
            )
            .expect("spawn temporary body");
        handles.temp_body = Some(temp);
    } else if next_tick == 20
        && let Some(temp) = handles.temp_body.take()
    {
        world.despawn_body(temp).expect("despawn temporary body");
    }

    // Exercise slot reuse and external impulse after both mid-run snapshot checkpoints.
    if next_tick == 300 {
        let reused = world
            .spawn_body(
                RigidBodyDesc::dynamic(Shape::circle(0.35).expect("valid circle"), Pose2::from_xy(3.0, 5.5))
                    .with_velocity(Vec2::new(-1.5, -2.0), 0.0)
                    .with_user_data(901),
            )
            .expect("spawn reused-slot body");
        assert!(reused.id.generation() >= 2, "reused slot must advance generation");
        world.apply_impulse_handle(handles.bouncer, Vec2::new(-2.0, 5.0)).expect("impulse bouncer");
        world.apply_impulse_handle(handles.stack_bottom, Vec2::new(1.5, 0.0)).expect("impulse stack");
    }
}

fn assert_bodies_bit_exact(actual: &[RigidBody], expected: &[RigidBody], tick: u64) {
    assert_eq!(actual.len(), expected.len(), "body count mismatch at tick {tick}");
    for (a, b) in actual.iter().zip(expected.iter()) {
        assert_eq!(a.id, b.id, "body id order mismatch at tick {tick}");
        assert_eq!(a.pose.translation.x.to_bits(), b.pose.translation.x.to_bits(), "px mismatch at tick {tick}");
        assert_eq!(a.pose.translation.y.to_bits(), b.pose.translation.y.to_bits(), "py mismatch at tick {tick}");
        assert_eq!(a.pose.rotation.cos().to_bits(), b.pose.rotation.cos().to_bits(), "cos mismatch at tick {tick}");
        assert_eq!(a.pose.rotation.sin().to_bits(), b.pose.rotation.sin().to_bits(), "sin mismatch at tick {tick}");
        assert_eq!(a.linear_velocity.x.to_bits(), b.linear_velocity.x.to_bits(), "vx mismatch at tick {tick}");
        assert_eq!(a.linear_velocity.y.to_bits(), b.linear_velocity.y.to_bits(), "vy mismatch at tick {tick}");
        assert_eq!(a.angular_velocity.to_bits(), b.angular_velocity.to_bits(), "ang_vel mismatch at tick {tick}");
        assert_eq!(a.sleeping, b.sleeping, "sleeping mismatch at tick {tick}");
        assert_eq!(a.sleep_timer.to_bits(), b.sleep_timer.to_bits(), "sleep_timer mismatch at tick {tick}");
    }
}

struct TickRecord {
    report: StepReport,
    digest: u64,
    trace: String,
    bodies: Vec<RigidBody>,
}

#[test]
fn mid_simulation_snapshot_replay_parity_at_120_and_250() {
    assert_serde_bounds::<PhysicsSnapshot>();

    let (mut continuous, mut handles) = build_replay_scene();
    let mut records: Vec<TickRecord> = Vec::with_capacity(500);
    let mut snap_120: Option<PhysicsSnapshot> = None;
    let mut trace_120 = String::new();
    let mut snap_250: Option<PhysicsSnapshot> = None;
    let mut trace_250 = String::new();

    for next_tick in 1..=500 {
        apply_scripted_inputs(&mut continuous, &mut handles, next_tick);
        let report = continuous.step_fixed().expect("step fixed");
        let digest = continuous.digest();
        let trace = continuous.format_trace_rows();
        let bodies: Vec<RigidBody> = continuous.bodies().copied().collect();

        if next_tick == 120 {
            let snap = continuous.snapshot();
            snap.validate().expect("snapshot at 120 must validate");
            assert_eq!(snap.digest, digest);
            assert!(!snap.active_contacts.is_empty(), "expected active contacts at tick 120");
            assert!(!snap.active_sensors.is_empty(), "expected active sensors at tick 120");
            assert!(!snap.slot_generations.is_empty(), "expected slot generations at tick 120");
            assert!(!snap.free_slots.is_empty(), "expected free slots at tick 120");
            snap_120 = Some(snap);
            trace_120 = trace.clone();
        } else if next_tick == 250 {
            let snap = continuous.snapshot();
            snap.validate().expect("snapshot at 250 must validate");
            assert_eq!(snap.digest, digest);
            assert!(!snap.active_contacts.is_empty(), "expected active contacts at tick 250");
            assert!(!snap.active_sensors.is_empty(), "expected active sensors at tick 250");
            snap_250 = Some(snap);
            trace_250 = trace.clone();
        }

        records.push(TickRecord { report, digest, trace, bodies });
    }

    let snap_120 = snap_120.expect("captured snapshot at tick 120");
    let snap_250 = snap_250.expect("captured snapshot at tick 250");

    // 1. Reconstruct via `from_snapshot` at tick 120 and replay 121..=500.
    let prior_contacts_120: BTreeSet<(BodyId, BodyId)> = snap_120.active_contacts.iter().copied().collect();
    let prior_sensors_120: BTreeSet<(BodyId, BodyId)> = snap_120.active_sensors.iter().copied().collect();

    let mut world_120 = PhysicsWorld::from_snapshot(snap_120.clone()).expect("from_snapshot at 120");
    assert_eq!(world_120.digest(), snap_120.digest);
    assert_eq!(world_120.snapshot(), snap_120);
    assert_eq!(world_120.format_trace_rows(), trace_120);

    let mut handles_120 = ReplaySceneHandles {
        kinematic_pusher: handles.kinematic_pusher,
        stack_bottom: handles.stack_bottom,
        stack_top: handles.stack_top,
        bouncer: handles.bouncer,
        temp_body: None,
    };

    for next_tick in 121..=500 {
        apply_scripted_inputs(&mut world_120, &mut handles_120, next_tick);
        let report = world_120.step_fixed().expect("step 120-restored world");
        if next_tick == 121 {
            for event in &report.collision_events {
                if event.kind == CollisionEventKind::Started {
                    assert!(
                        !prior_contacts_120.contains(&(event.a, event.b)),
                        "spurious Started collision event for active contact ({:?}, {:?}) after tick 120 restore",
                        event.a,
                        event.b,
                    );
                }
            }
            for event in &report.sensor_events {
                if event.kind == SensorEventKind::Entered {
                    assert!(
                        !prior_sensors_120.contains(&(event.sensor, event.other)),
                        "spurious Entered sensor event for active sensor ({:?}, {:?}) after tick 120 restore",
                        event.sensor,
                        event.other,
                    );
                }
            }
        }
        let expected = &records[(next_tick - 1) as usize];
        assert_eq!(report, expected.report, "StepReport mismatch after tick 120 restore at tick {next_tick}");
        assert_eq!(world_120.digest(), expected.digest, "digest mismatch after tick 120 restore at tick {next_tick}");
        assert_eq!(
            world_120.format_trace_rows(),
            expected.trace,
            "trace mismatch after tick 120 restore at tick {next_tick}",
        );
        let live_bodies: Vec<RigidBody> = world_120.bodies().copied().collect();
        assert_bodies_bit_exact(&live_bodies, &expected.bodies, next_tick);
    }

    // 2. Restore via `restore` into a dirty unrelated world at tick 250 and replay 251..=500.
    let prior_contacts_250: BTreeSet<(BodyId, BodyId)> = snap_250.active_contacts.iter().copied().collect();
    let prior_sensors_250: BTreeSet<(BodyId, BodyId)> = snap_250.active_sensors.iter().copied().collect();

    let mut world_250 = PhysicsWorld::with_gravity(Vec2::new(1.0, 2.0)).expect("dirty world");
    world_250
        .spawn_body(RigidBodyDesc::dynamic(Shape::circle(1.0).expect("circle"), Pose2::from_xy(99.0, 99.0)))
        .expect("spawn unrelated body");
    world_250.step_fixed().expect("advance dirty world");
    world_250.restore(snap_250.clone()).expect("restore snapshot at 250");
    assert_eq!(world_250.digest(), snap_250.digest);
    assert_eq!(world_250.snapshot(), snap_250);
    assert_eq!(world_250.format_trace_rows(), trace_250);

    let mut handles_250 = ReplaySceneHandles {
        kinematic_pusher: handles.kinematic_pusher,
        stack_bottom: handles.stack_bottom,
        stack_top: handles.stack_top,
        bouncer: handles.bouncer,
        temp_body: None,
    };

    for next_tick in 251..=500 {
        apply_scripted_inputs(&mut world_250, &mut handles_250, next_tick);
        let report = world_250.step_fixed().expect("step 250-restored world");
        if next_tick == 251 {
            for event in &report.collision_events {
                if event.kind == CollisionEventKind::Started {
                    assert!(
                        !prior_contacts_250.contains(&(event.a, event.b)),
                        "spurious Started collision event for active contact ({:?}, {:?}) after tick 250 restore",
                        event.a,
                        event.b,
                    );
                }
            }
            for event in &report.sensor_events {
                if event.kind == SensorEventKind::Entered {
                    assert!(
                        !prior_sensors_250.contains(&(event.sensor, event.other)),
                        "spurious Entered sensor event for active sensor ({:?}, {:?}) after tick 250 restore",
                        event.sensor,
                        event.other,
                    );
                }
            }
        }
        let expected = &records[(next_tick - 1) as usize];
        assert_eq!(report, expected.report, "StepReport mismatch after tick 250 restore at tick {next_tick}");
        assert_eq!(world_250.digest(), expected.digest, "digest mismatch after tick 250 restore at tick {next_tick}");
        assert_eq!(
            world_250.format_trace_rows(),
            expected.trace,
            "trace mismatch after tick 250 restore at tick {next_tick}",
        );
        let live_bodies: Vec<RigidBody> = world_250.bodies().copied().collect();
        assert_bodies_bit_exact(&live_bodies, &expected.bodies, next_tick);
    }

    assert!(world_120.is_handle_valid(handles.stack_top));
    assert!(world_250.is_handle_valid(handles.stack_top));
}

fn assert_atomic_reject(
    world: &mut PhysicsWorld,
    corrupt: PhysicsSnapshot,
    expected_err: PhysicsError,
    baseline: &PhysicsSnapshot,
) {
    let err = world.restore(corrupt).expect_err("corrupt snapshot must be rejected");
    assert_eq!(err, expected_err);
    assert_eq!(world.digest(), baseline.digest, "live world digest must remain untouched on failed restore");
    assert_eq!(world.snapshot(), *baseline, "live world state must remain untouched on failed restore");
}

#[test]
fn atomic_rejection_of_corrupt_snapshots_preserves_live_world() {
    let (mut world, mut handles) = build_replay_scene();
    for next_tick in 1..=35 {
        apply_scripted_inputs(&mut world, &mut handles, next_tick);
        world.step_fixed().expect("step scene");
    }

    let baseline = world.snapshot();
    baseline.validate().expect("baseline snapshot valid");
    assert!(baseline.bodies.len() >= 4);
    assert!(!baseline.active_contacts.is_empty());
    assert!(!baseline.active_sensors.is_empty());
    assert!(!baseline.free_slots.is_empty());

    // 1. Wrong version.
    let mut bad = baseline.clone();
    bad.version = PHYSICS_SNAPSHOT_VERSION + 1;
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::UnsupportedSnapshotVersion {
            expected: PHYSICS_SNAPSHOT_VERSION,
            found: PHYSICS_SNAPSHOT_VERSION + 1,
        },
        &baseline,
    );

    // 2. Zero world_generation.
    let mut bad = baseline.clone();
    bad.world_generation = 0;
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::ZeroWorldGeneration),
        &baseline,
    );

    // 3. Non-finite gravity, invalid cell_size, invalid solver config.
    let mut bad = baseline.clone();
    bad.gravity.y = f64::NAN;
    assert_atomic_reject(&mut world, bad, PhysicsError::NonFiniteValue, &baseline);

    let mut bad = baseline.clone();
    bad.cell_size = 0.0;
    assert_atomic_reject(&mut world, bad, PhysicsError::InvalidCellSize, &baseline);

    let mut bad = baseline.clone();
    bad.solver.velocity_iterations = 0;
    assert_atomic_reject(&mut world, bad, PhysicsError::InvalidSolverConfig, &baseline);

    // 4. NaN velocity inside a body.
    let mut bad = baseline.clone();
    bad.bodies[0].linear_velocity.x = f64::NAN;
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState),
        &baseline,
    );

    // 5. Unsorted bodies.
    let mut bad = baseline.clone();
    bad.bodies.swap(0, 1);
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateBodyId),
        &baseline,
    );

    // 6. Duplicate body ID.
    let mut bad = baseline.clone();
    let dup = bad.bodies[0];
    bad.bodies.insert(1, dup);
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateBodyId),
        &baseline,
    );

    // 7. Slot pool errors: out-of-range free slot, duplicate free slot, colliding free slot, zero generation.
    let mut bad = baseline.clone();
    bad.free_slots.push(999);
    assert_atomic_reject(&mut world, bad, PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool), &baseline);

    let mut bad = baseline.clone();
    let first_free = bad.free_slots[0];
    bad.free_slots.push(first_free);
    assert_atomic_reject(&mut world, bad, PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool), &baseline);

    let mut bad = baseline.clone();
    let live_spawned_slot = bad.bodies[0].id.index();
    bad.free_slots = vec![live_spawned_slot];
    assert_atomic_reject(&mut world, bad, PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool), &baseline);

    let mut bad = baseline.clone();
    bad.slot_generations[0] = 0;
    assert_atomic_reject(&mut world, bad, PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool), &baseline);

    // 8. Active contacts errors: inverted (b, a), duplicate, dangling missing ID, sensor in contacts, disabled body.
    let (ca, cb) = baseline.active_contacts[0];

    let mut bad = baseline.clone();
    bad.active_contacts = vec![(cb, ca)];
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateActiveContact),
        &baseline,
    );

    let mut bad = baseline.clone();
    bad.active_contacts = vec![(ca, cb), (ca, cb)];
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateActiveContact),
        &baseline,
    );

    let mut bad = baseline.clone();
    bad.active_contacts = vec![(ca, BodyId(u64::MAX - 7))];
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveContact),
        &baseline,
    );

    let (sensor_id, other_id) = baseline.active_sensors[0];
    let (lo, hi) = if sensor_id < other_id { (sensor_id, other_id) } else { (other_id, sensor_id) };
    let mut bad = baseline.clone();
    bad.active_contacts = vec![(lo, hi)];
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveContact),
        &baseline,
    );

    let mut bad = baseline.clone();
    let idx_ca = bad.bodies.iter().position(|b| b.id == ca).expect("ca body present");
    bad.bodies[idx_ca].enabled = false;
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveContact),
        &baseline,
    );

    // 9. Active sensors errors: duplicate, self-pair, missing ID, solid in sensor slot.
    let mut bad = baseline.clone();
    bad.active_sensors = vec![(sensor_id, other_id), (sensor_id, other_id)];
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateActiveSensor),
        &baseline,
    );

    let mut bad = baseline.clone();
    bad.active_sensors = vec![(sensor_id, sensor_id)];
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveSensor),
        &baseline,
    );

    let mut bad = baseline.clone();
    bad.active_sensors = vec![(sensor_id, BodyId(u64::MAX - 5))];
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveSensor),
        &baseline,
    );

    let mut bad = baseline.clone();
    bad.active_sensors = vec![(ca, cb)];
    assert_atomic_reject(
        &mut world,
        bad,
        PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveSensor),
        &baseline,
    );

    // 10. Tampered digest and tampered field without updating digest.
    let mut bad = baseline.clone();
    bad.digest ^= 1;
    assert_atomic_reject(&mut world, bad, PhysicsError::InvalidSnapshot(SnapshotErrorKind::DigestMismatch), &baseline);

    let mut bad = baseline.clone();
    bad.tick += 1;
    assert_atomic_reject(&mut world, bad, PhysicsError::InvalidSnapshot(SnapshotErrorKind::DigestMismatch), &baseline);
}

#[test]
fn resting_stack_sleep_and_auto_wake_triggers() {
    let mut world = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).expect("valid gravity");
    let mat = Material::new(0.6, 0.0, 1.0).expect("valid material");

    let floor = world
        .spawn_body(
            RigidBodyDesc::static_body(
                Shape::box_half_extents(Vec2::new(20.0, 0.5)).expect("floor"),
                Pose2::from_xy(0.0, -0.5),
            )
            .with_material(mat),
        )
        .expect("spawn floor");

    let box1 = world
        .spawn_body(
            RigidBodyDesc::dynamic(
                Shape::box_half_extents(Vec2::new(0.5, 0.5)).expect("box"),
                Pose2::from_xy(0.0, 0.5),
            )
            .with_material(mat),
        )
        .expect("spawn box1");
    let box2 = world
        .spawn_body(
            RigidBodyDesc::dynamic(
                Shape::box_half_extents(Vec2::new(0.5, 0.5)).expect("box"),
                Pose2::from_xy(0.0, 1.5),
            )
            .with_material(mat),
        )
        .expect("spawn box2");
    let box3 = world
        .spawn_body(
            RigidBodyDesc::dynamic(
                Shape::box_half_extents(Vec2::new(0.5, 0.5)).expect("box"),
                Pose2::from_xy(0.0, 2.5),
            )
            .with_material(mat),
        )
        .expect("spawn box3");

    for _ in 0..200 {
        world.step_fixed().expect("step stack");
        if world.body(box1.id).unwrap().sleeping
            && world.body(box2.id).unwrap().sleeping
            && world.body(box3.id).unwrap().sleeping
        {
            break;
        }
    }

    assert!(world.body(box1.id).unwrap().sleeping, "box1 should enter sleep");
    assert!(world.body(box2.id).unwrap().sleeping, "box2 should enter sleep");
    assert!(world.body(box3.id).unwrap().sleeping, "box3 should enter sleep");

    let rest_y1 = world.body(box1.id).unwrap().pose.translation.y;
    let rest_y2 = world.body(box2.id).unwrap().pose.translation.y;
    let rest_y3 = world.body(box3.id).unwrap().pose.translation.y;
    assert!(rest_y1 > 0.3 && rest_y2 > 1.3 && rest_y3 > 2.3, "sleeping stack must stay supported");

    let sleeping_snap = world.snapshot();
    sleeping_snap.validate().expect("sleeping snapshot valid");

    // (a1) Auto-wake via external impulse on bottom box wakes whole stack.
    let mut w_imp = PhysicsWorld::from_snapshot(sleeping_snap.clone()).expect("restore for impulse");
    w_imp.apply_impulse_handle(box1, Vec2::new(5.0, 0.0)).expect("apply impulse");
    assert!(!w_imp.body(box1.id).unwrap().sleeping, "box1 must wake immediately on impulse");
    w_imp.step_fixed().expect("step after impulse");
    assert!(!w_imp.body(box2.id).unwrap().sleeping, "box2 must wake via contact island");
    assert!(!w_imp.body(box3.id).unwrap().sleeping, "box3 must wake via contact island");
    assert!(w_imp.body(box1.id).unwrap().pose.translation.x > 0.01, "box1 must move after impulse");

    // (a2) Auto-wake via external force.
    let mut w_force = PhysicsWorld::from_snapshot(sleeping_snap.clone()).expect("restore for force");
    w_force.apply_force_handle(box3, Vec2::new(40.0, 0.0)).expect("apply force");
    assert!(!w_force.body(box3.id).unwrap().sleeping, "box3 must wake immediately on force");
    w_force.step_fixed().expect("step after force");
    assert!(w_force.body(box3.id).unwrap().linear_velocity.x > 0.1, "box3 must accelerate under force");

    // (b1) Auto-wake on removing supporting floor body via despawn_body.
    let mut w_despawn = PhysicsWorld::from_snapshot(sleeping_snap.clone()).expect("restore for despawn");
    w_despawn.despawn_body(floor).expect("despawn floor");
    assert!(!w_despawn.body(box1.id).unwrap().sleeping, "box1 must wake when floor despawns");
    assert!(!w_despawn.body(box2.id).unwrap().sleeping, "box2 must wake when floor despawns");
    assert!(!w_despawn.body(box3.id).unwrap().sleeping, "box3 must wake when floor despawns");
    w_despawn.snapshot().validate().expect("snapshot after despawning floor must have no dangling contacts");
    for _ in 0..25 {
        w_despawn.step_fixed().expect("step after floor despawn");
    }
    assert!(w_despawn.body(box1.id).unwrap().pose.translation.y < rest_y1 - 0.8);
    assert!(w_despawn.body(box2.id).unwrap().pose.translation.y < rest_y2 - 0.8);
    assert!(w_despawn.body(box3.id).unwrap().pose.translation.y < rest_y3 - 0.8);

    // (b2) Auto-wake on disabling supporting floor body via set_enabled(false).
    let mut w_disable = PhysicsWorld::from_snapshot(sleeping_snap.clone()).expect("restore for disable");
    w_disable.set_enabled_handle(floor, false).expect("disable floor");
    assert!(!w_disable.body(box1.id).unwrap().sleeping, "box1 must wake when floor is disabled");
    assert!(!w_disable.body(box2.id).unwrap().sleeping, "box2 must wake when floor is disabled");
    assert!(!w_disable.body(box3.id).unwrap().sleeping, "box3 must wake when floor is disabled");
    w_disable.snapshot().validate().expect("snapshot after disabling floor must have no dangling contacts");
    for _ in 0..25 {
        w_disable.step_fixed().expect("step after floor disable");
    }
    assert!(w_disable.body(box1.id).unwrap().pose.translation.y < rest_y1 - 0.8);

    // (c) Auto-wake when a falling body collides into the sleeping stack.
    let mut w_hit = PhysicsWorld::from_snapshot(sleeping_snap.clone()).expect("restore for impact");
    w_hit
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::circle(0.5).expect("ball"), Pose2::from_xy(0.15, 5.2))
                .with_velocity(Vec2::new(0.0, -7.0), 0.0),
        )
        .expect("spawn falling striker");
    let mut all_woke = false;
    for _ in 0..60 {
        w_hit.step_fixed().expect("step impact");
        if !w_hit.body(box1.id).unwrap().sleeping
            && !w_hit.body(box2.id).unwrap().sleeping
            && !w_hit.body(box3.id).unwrap().sleeping
        {
            all_woke = true;
            break;
        }
    }
    assert!(all_woke, "falling body impacting top of stack must wake all 3 sleeping boxes");

    // (d) Auto-wake on gravity change.
    let mut w_grav = PhysicsWorld::from_snapshot(sleeping_snap).expect("restore for gravity change");
    w_grav.set_gravity(Vec2::new(0.0, 9.81)).expect("invert gravity");
    assert!(!w_grav.body(box1.id).unwrap().sleeping);
    assert!(!w_grav.body(box2.id).unwrap().sleeping);
    assert!(!w_grav.body(box3.id).unwrap().sleeping);
    for _ in 0..15 {
        w_grav.step_fixed().expect("step upward gravity");
    }
    assert!(w_grav.body(box3.id).unwrap().pose.translation.y > rest_y3 + 0.2);
}

fn assert_handle_rejected_everywhere(world: &mut PhysicsWorld, stale: BodyHandle) {
    let expected = Err(PhysicsError::StaleBodyHandle { handle: stale });
    assert!(!world.is_handle_valid(stale));
    assert_eq!(world.body_handle(stale), Err(PhysicsError::StaleBodyHandle { handle: stale }));
    assert_eq!(world.despawn_body(stale), Err(PhysicsError::StaleBodyHandle { handle: stale }));
    assert_eq!(world.set_pose_handle(stale, Pose2::from_xy(9.0, 9.0)), expected);
    assert_eq!(world.set_linear_velocity_handle(stale, Vec2::new(1.0, 2.0)), expected);
    assert_eq!(world.set_angular_velocity_handle(stale, 3.0), expected);
    assert_eq!(world.set_kinematic_target_handle(stale, Pose2::from_xy(2.0, 3.0), DEFAULT_FIXED_DT), expected);
    assert_eq!(world.set_filter_handle(stale, CollisionFilter::NONE), expected);
    assert_eq!(world.set_enabled_handle(stale, false), expected);
    assert_eq!(world.wake_body_handle(stale), expected);
    assert_eq!(world.set_sleeping_handle(stale, true), expected);
    assert_eq!(world.apply_force_handle(stale, Vec2::new(1.0, 0.0)), expected);
    assert_eq!(world.apply_force_at_point_handle(stale, Vec2::new(1.0, 0.0), Vec2::ZERO), expected);
    assert_eq!(world.apply_torque_handle(stale, 1.0), expected);
    assert_eq!(world.apply_impulse_handle(stale, Vec2::new(1.0, 0.0)), expected);
    assert_eq!(world.apply_impulse_at_point_handle(stale, Vec2::new(1.0, 0.0), Vec2::ZERO), expected);
}

#[test]
fn stale_and_cross_reset_body_handles_rejected_everywhere() {
    let mut world = PhysicsWorld::default();
    let h1 = world
        .spawn_body(RigidBodyDesc::dynamic(Shape::circle(0.5).expect("circle"), Pose2::from_xy(1.0, 2.0)))
        .expect("spawn h1");
    assert!(world.is_handle_valid(h1));
    assert_eq!(world.body_handle(h1).expect("live h1").id, h1.id);

    // Despawn h1 and reuse slot 0 with h2.
    world.despawn_body(h1).expect("despawn h1");
    let h2 = world
        .spawn_body(RigidBodyDesc::dynamic(Shape::circle(0.75).expect("circle"), Pose2::from_xy(3.0, 4.0)))
        .expect("spawn h2");
    assert_eq!(h2.id.index(), h1.id.index());
    assert!(h2.id.generation() > h1.id.generation());

    let h2_before = *world.body_handle(h2).expect("live h2");
    assert_handle_rejected_everywhere(&mut world, h1);
    assert_eq!(*world.body_handle(h2).expect("h2 untouched"), h2_before);

    // Reset world generation and ensure prior handles from generation 1 are rejected even
    // after slot 0 generation 1 is allocated again in generation 2.
    world.step_fixed().expect("step before reset");
    let next_gen = world.reset().expect("reset world");
    assert_eq!(next_gen, 2);
    assert_eq!(world.world_generation(), 2);
    assert_eq!(world.tick(), 0);
    assert!(world.is_empty());

    let h3 = world
        .spawn_body(RigidBodyDesc::dynamic(Shape::circle(1.0).expect("circle"), Pose2::from_xy(5.0, 6.0)))
        .expect("spawn h3 in generation 2");
    assert_eq!(h3.id, h1.id, "fresh generation reuses raw slot id (generation=1, idx=0)");
    assert_eq!(h3.world_generation, 2);

    let h3_before = *world.body_handle(h3).expect("live h3");
    assert_handle_rejected_everywhere(&mut world, h1);
    assert_handle_rejected_everywhere(&mut world, h2);
    assert_eq!(*world.body_handle(h3).expect("h3 untouched"), h3_before);

    // Clear resets tick and removes bodies while preserving world_generation.
    world.step_fixed().expect("step before clear");
    world.clear();
    assert_eq!(world.world_generation(), 2);
    assert_eq!(world.tick(), 0);
    assert!(world.is_empty());
    assert_handle_rejected_everywhere(&mut world, h3);
}

#[test]
fn spatial_query_bridge_reflects_live_moved_bodies_after_step() {
    let mut world = PhysicsWorld::new(Vec2::ZERO, 8.0, SolverConfig::default()).expect("zero-g world");

    let mover = world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::circle(0.5).expect("circle"), Pose2::from_xy(0.0, 5.0))
                .with_velocity(Vec2::new(10.0, 0.0), 0.0)
                .with_user_data(77),
        )
        .expect("spawn mover");

    let kin = world
        .spawn_body(
            RigidBodyDesc::kinematic(
                Shape::box_half_extents(Vec2::new(0.5, 0.5)).expect("box"),
                Pose2::from_xy(0.0, -4.0),
            )
            .with_user_data(88),
        )
        .expect("spawn kinematic");

    let ray_old = Ray::new(Vec2::new(0.0, 1.0), Vec2::Y).expect("ray old");
    let ray_new = Ray::new(Vec2::new(5.0, 1.0), Vec2::Y).expect("ray new");
    let query_ball = Shape::circle(0.4).expect("query ball");

    // Before stepping: hit at old position, miss at new position.
    let hit_before = world
        .raycast_first(ray_old, 10.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
        .expect("raycast before")
        .expect("must hit mover at old pose");
    assert_eq!(hit_before.collider, mover.id.to_collider_id());
    assert_eq!(hit_before.user_data, 77);
    assert!(
        world
            .raycast_first(ray_new, 10.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
            .expect("raycast new before")
            .is_none()
    );

    // Step 0.5 s (25 fixed steps): mover travels from x=0 to x=5; kinematic moves to (3, -4) rotated.
    let kin_target = Pose2::new(Vec2::new(3.0, -4.0), Rot2::from_radians(0.5).expect("valid rot"));
    world.set_kinematic_target_handle(kin, kin_target, 0.5).expect("set kinematic target");
    for _ in 0..25 {
        world.step_fixed().expect("step zero-g world");
    }

    // Immediately after step(): old position misses; new live position hits on raycast, sweep, and query_shape.
    assert!(
        world
            .raycast_first(ray_old, 10.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
            .expect("raycast old after")
            .is_none(),
        "old position should no longer hit after body moved",
    );

    let hit_after = world
        .raycast_first(ray_new, 10.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
        .expect("raycast new after")
        .expect("must hit mover at live position");
    assert_eq!(hit_after.collider, mover.id.to_collider_id());
    assert!((hit_after.toi - 3.5).abs() < 1e-6, "expected toi ~3.5, got {}", hit_after.toi);

    let sweep_hit = world
        .sweep_first(
            query_ball,
            Pose2::from_xy(5.0, 1.0),
            Vec2::new(0.0, 8.0),
            QueryFilter::ALL,
            InitialOverlapPolicy::ReportAtZero,
        )
        .expect("sweep new after")
        .expect("sweep must hit moved circle");
    assert_eq!(sweep_hit.collider, mover.id.to_collider_id());

    let overlaps_old =
        world.query_shape(query_ball, Pose2::from_xy(0.0, 5.0), QueryFilter::ALL).expect("query_shape old");
    assert!(overlaps_old.is_empty());

    let overlaps_new =
        world.query_shape(query_ball, Pose2::from_xy(5.0, 5.0), QueryFilter::ALL).expect("query_shape new");
    assert_eq!(overlaps_new.len(), 1);
    assert_eq!(overlaps_new[0].collider, mover.id.to_collider_id());

    let kin_overlaps =
        world.query_shape(query_ball, Pose2::from_xy(3.0, -4.0), QueryFilter::ALL).expect("query_shape kinematic");
    assert_eq!(kin_overlaps.len(), 1);
    assert_eq!(kin_overlaps[0].collider, kin.id.to_collider_id());

    // Disabling immediately hides the body from spatial queries before any step.
    world.set_enabled_handle(mover, false).expect("disable mover");
    assert!(
        world
            .raycast_first(ray_new, 10.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
            .expect("raycast disabled")
            .is_none()
    );
}

#[test]
fn trace_csv_schema_and_insertion_order_digest_invariants() {
    let shape = Shape::box_half_extents(Vec2::new(0.5, 0.5)).expect("box");
    let mask_a = LayerMask::bit(0).expect("bit 0");
    let desc_a = RigidBodyDesc::dynamic(shape, Pose2::from_xy(-1.0, 2.0))
        .with_filter(CollisionFilter::new(mask_a, LayerMask::ALL));
    let desc_b = RigidBodyDesc::static_body(shape, Pose2::from_xy(0.0, -0.5));
    let desc_c = RigidBodyDesc::sensor(Shape::circle(1.0).expect("circle"), Pose2::from_xy(2.0, 1.0));

    let mut world_abc = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).expect("world abc");
    world_abc.insert_body(BodyId(10), desc_a).expect("insert 10");
    world_abc.insert_body(BodyId(20), desc_b).expect("insert 20");
    world_abc.insert_body(BodyId(30), desc_c).expect("insert 30");

    let mut world_cab = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81)).expect("world cab");
    world_cab.insert_body(BodyId(30), desc_c).expect("insert 30");
    world_cab.insert_body(BodyId(10), desc_a).expect("insert 10");
    world_cab.insert_body(BodyId(20), desc_b).expect("insert 20");

    assert_eq!(world_abc.digest(), world_cab.digest());
    assert_eq!(world_abc.snapshot(), world_cab.snapshot());
    assert_eq!(world_abc.format_trace_rows(), world_cab.format_trace_rows());

    let expected_hex = format!("{:016x}", world_abc.digest());
    let trace = world_abc.format_trace_rows();
    let lines: Vec<&str> = trace.lines().collect();
    assert_eq!(lines.len(), 3);
    assert!(trace.ends_with('\n'));
    assert!(!trace.contains("-0.000000000"), "canonical zero must avoid negative zero in trace");

    let mut prev_id = None;
    for line in lines {
        let cols: Vec<&str> = line.split(',').collect();
        assert_eq!(cols.len(), 11, "trace row must have 11 CSV columns: {line}");
        let step_num: u64 = cols[0].parse().expect("step column");
        let body_id: u64 = cols[1].parse().expect("body_id column");
        assert_eq!(step_num, world_abc.tick());
        if let Some(prev) = prev_id {
            assert!(body_id > prev, "trace rows must be sorted by ascending BodyId");
        }
        prev_id = Some(body_id);
        assert_eq!(cols[10], expected_hex);
    }

    // Reject duplicate explicit BodyId cleanly without mutating the world.
    assert_eq!(world_abc.insert_body(BodyId(10), desc_a), Err(PhysicsError::DuplicateBody { id: BodyId(10) }));
    assert_eq!(world_abc.digest(), world_cab.digest());
}
