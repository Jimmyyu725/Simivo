//! Integration tests for Gameplay Scenario 2: Warehouse Stacking/Loading & Projectile Knockdown.
//!
//! Validates gravity-driven 3-crate vertical stacking and sleep, smooth kinematic forklift transport
//! into a sensor dock, asymmetric layer-filtered ballistic pass-through, wake-on-impact knockdown with
//! rotational momentum, high-restitution backstop bounce, settling back to sleep, 11-column trace
//! formatting, compile-time serde trait bounds, and 0-tolerance snapshot restore parity at ticks 120
//! and 250 across both standard seeds (`0x524F554E` and `1`).

#![forbid(unsafe_code)]

use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};
use simivo_physics::{
    BodyHandle, BodyId, BodyType, CollisionEvent, CollisionEventKind, CollisionFilter, CombineRule, ContactManifold,
    DEFAULT_CELL_SIZE, DEFAULT_FIXED_DT, LayerMask, MassProperties, Material, PHYSICS_SNAPSHOT_VERSION, PhysicsError,
    PhysicsSnapshot, PhysicsWorld, Pose2, RigidBody, RigidBodyDesc, SensorEvent, SensorEventKind, Shape,
    SnapshotErrorKind, SolverConfig, StepReport, Vec2, overlaps,
};

const SEED_DEFAULT: u64 = 0x524f_554e; // 1_380_930_894
const SEED_ALT: u64 = 1;

const TOTAL_TICKS: u64 = 500;
const SNAPSHOT_TICK_1: u64 = 120;
const TOWER_SLEEP_CHECK_TICK: u64 = 150;
const TOWER_SLEEP_DEADLINE_TICK: u64 = 155;
const FORKLIFT_STOP_TICK: u64 = 159;
const PROJECTILE_1_FIRE_TICK: u64 = 160;
const SNAPSHOT_TICK_2: u64 = 250;
const PROJECTILE_2_FIRE_TICK: u64 = 320;

const GRAVITY: Vec2 = Vec2::new(0.0, -9.81);
const FLOOR_TOP_Y: f64 = 0.0;
const SHELF_TOP_Y: f64 = 2.70;
const SHELF_MIN_X: f64 = -4.05;
const SHELF_MAX_X: f64 = -1.15;
const CRATE_HALF_SIZE: f64 = 0.50;

// Scenario-local collision layers (strictly kept out of crates/physics/src).
const LAYER_FLOOR: LayerMask = LayerMask::from_bits(1_u64 << 0);
const LAYER_FORKLIFT: LayerMask = LayerMask::from_bits(1_u64 << 1);
const LAYER_CRATE: LayerMask = LayerMask::from_bits(1_u64 << 2);
const LAYER_PROJECTILE: LayerMask = LayerMask::from_bits(1_u64 << 3);
const LAYER_ZONE: LayerMask = LayerMask::from_bits(1_u64 << 4);

const TAG_FLOOR: u64 = 100;
const TAG_UPPER_SHELF: u64 = 101;
const TAG_LOADING_RAMP: u64 = 102;
const TAG_BACKSTOP_WALL: u64 = 103;
const TAG_LEFT_WALL: u64 = 104;
const TAG_FORKLIFT: u64 = 200;
const TAG_TOWER_CRATE_BASE: u64 = 300;
const TAG_CARGO_CRATE: u64 = 310;
const TAG_PROJECTILE_1: u64 = 400;
const TAG_PROJECTILE_2: u64 = 401;
const TAG_DOCK_SENSOR: u64 = 500;
const TAG_SPILL_SENSOR: u64 = 501;

#[derive(Clone, Copy, Debug)]
struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    const fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn next_unit_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1_u64 << 53) as f64))
    }

    fn range_f64(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next_unit_f64()
    }
}

#[derive(Clone, Copy, Debug)]
struct ScenarioParams {
    tower_x: f64,
    proj1_velocity: Vec2,
    proj1_spawn_y: f64,
    proj2_velocity: Vec2,
    proj2_spawn_y: f64,
}

impl ScenarioParams {
    fn from_seed(seed: u64) -> Self {
        let mut rng = SplitMix64::new(seed);
        let tower_dx = rng.range_f64(-0.08, 0.08);
        let proj1_vx = rng.range_f64(20.6, 22.4);
        let proj1_vy = rng.range_f64(1.65, 1.95);
        let proj1_spawn_y = rng.range_f64(0.94, 1.02);
        let proj2_vx = rng.range_f64(17.8, 19.2);
        let proj2_vy = rng.range_f64(1.60, 2.20);
        let proj2_spawn_y = rng.range_f64(2.75, 2.95);
        Self {
            tower_x: 4.60 + tower_dx,
            proj1_velocity: Vec2::new(proj1_vx, proj1_vy),
            proj1_spawn_y,
            proj2_velocity: Vec2::new(proj2_vx, proj2_vy),
            proj2_spawn_y,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct ScenarioHandles {
    backstop_wall: BodyHandle,
    forklift: BodyHandle,
    tower_crates: [BodyHandle; 3],
    cargo_crate: BodyHandle,
    dock_sensor: BodyHandle,
    spill_sensor: BodyHandle,
    proj1: Option<BodyHandle>,
    proj2: Option<BodyHandle>,
}

struct ScenarioRun {
    world: PhysicsWorld,
    handles: ScenarioHandles,
    digests: Vec<u64>,
    reports: Vec<StepReport>,
    snap_120: (PhysicsSnapshot, ScenarioHandles),
    snap_250: (PhysicsSnapshot, ScenarioHandles),
    tower_first_all_sleep_tick: Option<u64>,
    tower_sleeping_at_150: [bool; 3],
    dock_enter_tick: Option<u64>,
    forklift_sensor_events: usize,
    forklift_overlap_ticks: usize,
    proj1_forklift_collisions: usize,
    proj2_forklift_collisions: usize,
    proj1_tower_started_events: usize,
    max_proj1_tower_impulse: f64,
    tower_woke_after_impact: [bool; 3],
    all_tower_simultaneously_awake: bool,
    max_tower_omega: f64,
    spilled_tower_crates: BTreeSet<BodyId>,
    proj2_wall_started: bool,
    proj2_wall_impulse: f64,
    proj2_max_positive_vx: f64,
    proj2_min_negative_vx_after_wall: f64,
    min_dynamic_center_y: f64,
}

fn assert_serde_bounds<T: Serialize + for<'de> Deserialize<'de>>() {}

fn ease_in_out_quad(u: f64) -> f64 {
    let t = u.clamp(0.0, 1.0);
    if t < 0.5 { 2.0 * t * t } else { 1.0 - 2.0 * (1.0 - t) * (1.0 - t) }
}

fn forklift_pose_at_tick(tick: u64) -> Pose2 {
    if tick == 0 {
        Pose2::from_xy(-4.80, 0.25)
    } else if tick <= 55 {
        let u = (tick as f64) / 55.0;
        Pose2::from_xy(-4.80, 0.25 + 2.40 * ease_in_out_quad(u))
    } else if tick <= 125 {
        let u = ((tick - 55) as f64) / 70.0;
        Pose2::from_xy(-4.80 + 2.20 * ease_in_out_quad(u), 2.65)
    } else if tick <= 145 {
        let u = ((tick - 125) as f64) / 20.0;
        Pose2::from_xy(-2.60, 2.65 - 1.53 * ease_in_out_quad(u))
    } else if tick <= 158 {
        let u = ((tick - 145) as f64) / 13.0;
        Pose2::from_xy(-2.60 + 3.80 * ease_in_out_quad(u), 1.12)
    } else {
        Pose2::from_xy(1.20, 1.12)
    }
}

fn floor_filter() -> CollisionFilter {
    CollisionFilter::new(LAYER_FLOOR, LAYER_CRATE | LAYER_PROJECTILE)
}

fn forklift_filter() -> CollisionFilter {
    CollisionFilter::new(LAYER_FORKLIFT, LAYER_CRATE | LAYER_PROJECTILE)
}

fn crate_filter() -> CollisionFilter {
    CollisionFilter::new(LAYER_CRATE, LAYER_FLOOR | LAYER_FORKLIFT | LAYER_CRATE | LAYER_PROJECTILE | LAYER_ZONE)
}

fn projectile_filter() -> CollisionFilter {
    CollisionFilter::new(LAYER_PROJECTILE, LAYER_FLOOR | LAYER_CRATE)
}

fn zone_filter() -> CollisionFilter {
    CollisionFilter::new(LAYER_ZONE, LAYER_CRATE)
}

fn involves_pair(event: &CollisionEvent, a: BodyId, b: BodyId) -> bool {
    (event.a == a && event.b == b) || (event.a == b && event.b == a)
}

fn build_initial_world(params: &ScenarioParams) -> Result<(PhysicsWorld, ScenarioHandles), PhysicsError> {
    let solver = SolverConfig { velocity_iterations: 16, position_iterations: 6, ..SolverConfig::default() };
    let mut world = PhysicsWorld::new(GRAVITY, DEFAULT_CELL_SIZE, solver)?;

    let floor_mat = Material::new(0.70, 0.05, 1.0)?.with_static_friction(0.80)?;
    let shelf_mat = Material::new(0.75, 0.05, 1.0)?.with_static_friction(0.85)?;
    let wall_mat = Material::new(0.25, 0.50, 1.0)?.with_static_friction(0.30)?;
    let forklift_mat = Material::new(0.95, 0.0, 1.0)?
        .with_static_friction(1.10)?
        .with_combine_rules(CombineRule::Max, CombineRule::Min);
    let crate_mat = Material::new(0.65, 0.05, 1.5)?.with_static_friction(0.75)?;

    world.spawn_body(
        RigidBodyDesc::static_body(Shape::box_half_extents(Vec2::new(18.0, 0.50))?, Pose2::from_xy(4.0, -0.50))
            .with_material(floor_mat)
            .with_filter(floor_filter())
            .with_user_data(TAG_FLOOR),
    )?;
    world.spawn_body(
        RigidBodyDesc::static_body(Shape::box_half_extents(Vec2::new(1.45, 0.15))?, Pose2::from_xy(-2.60, 2.55))
            .with_material(shelf_mat)
            .with_filter(floor_filter())
            .with_user_data(TAG_UPPER_SHELF),
    )?;
    world.spawn_body(
        RigidBodyDesc::static_body(
            Shape::box_half_extents(Vec2::new(1.60, 0.14))?,
            Pose2::from_xy_radians(-7.70, 0.36, -0.24)?,
        )
        .with_material(floor_mat)
        .with_filter(floor_filter())
        .with_user_data(TAG_LOADING_RAMP),
    )?;
    let backstop_wall = world.spawn_body(
        RigidBodyDesc::static_body(Shape::box_half_extents(Vec2::new(0.50, 4.50))?, Pose2::from_xy(14.0, 4.50))
            .with_material(wall_mat)
            .with_filter(floor_filter())
            .with_user_data(TAG_BACKSTOP_WALL),
    )?;
    world.spawn_body(
        RigidBodyDesc::static_body(Shape::box_half_extents(Vec2::new(0.50, 4.50))?, Pose2::from_xy(-10.0, 4.50))
            .with_material(wall_mat)
            .with_filter(floor_filter())
            .with_user_data(TAG_LEFT_WALL),
    )?;

    let forklift = world.spawn_body(
        RigidBodyDesc::kinematic(Shape::box_half_extents(Vec2::new(0.95, 0.15))?, forklift_pose_at_tick(0))
            .with_material(forklift_mat)
            .with_filter(forklift_filter())
            .with_user_data(TAG_FORKLIFT),
    )?;

    let tower_shape = Shape::box_half_extents(Vec2::new(CRATE_HALF_SIZE, CRATE_HALF_SIZE))?;
    let mut tower_crates = [BodyHandle::default(); 3];
    for (idx, slot) in tower_crates.iter_mut().enumerate() {
        let center_y = FLOOR_TOP_Y + CRATE_HALF_SIZE + (idx as f64) * (2.0 * CRATE_HALF_SIZE);
        *slot = world.spawn_body(
            RigidBodyDesc::dynamic(tower_shape, Pose2::from_xy(params.tower_x, center_y))
                .with_material(crate_mat)
                .with_damping(0.35, 0.55)
                .with_filter(crate_filter())
                .with_user_data(TAG_TOWER_CRATE_BASE + idx as u64),
        )?;
    }

    let cargo_crate = world.spawn_body(
        RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.55, 0.40))?, Pose2::from_xy(-4.80, 0.80))
            .with_material(crate_mat)
            .with_damping(0.15, 0.25)
            .with_filter(crate_filter())
            .with_user_data(TAG_CARGO_CRATE),
    )?;

    let dock_sensor = world.spawn_body(
        RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(1.40, 0.55))?, Pose2::from_xy(-2.60, 3.30))
            .with_filter(zone_filter())
            .with_user_data(TAG_DOCK_SENSOR),
    )?;
    let spill_sensor = world.spawn_body(
        RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(4.00, 2.45))?, Pose2::from_xy(9.40, 2.50))
            .with_filter(zone_filter())
            .with_user_data(TAG_SPILL_SENSOR),
    )?;

    let handles = ScenarioHandles {
        backstop_wall,
        forklift,
        tower_crates,
        cargo_crate,
        dock_sensor,
        spill_sensor,
        proj1: None,
        proj2: None,
    };
    Ok((world, handles))
}

fn spawn_projectile_1(world: &mut PhysicsWorld, params: &ScenarioParams) -> Result<BodyHandle, PhysicsError> {
    let mat = Material::new(0.20, 0.75, 10.0)?.with_combine_rules(CombineRule::Average, CombineRule::Max);
    let handle = world.spawn_body(
        RigidBodyDesc::dynamic(Shape::circle(0.45)?, Pose2::from_xy(-0.80, params.proj1_spawn_y))
            .with_material(mat)
            .with_damping(1.4, 1.8)
            .with_filter(projectile_filter())
            .with_user_data(TAG_PROJECTILE_1),
    )?;
    let mass = world.body_handle(handle)?.mass.mass;
    world.apply_impulse_handle(handle, params.proj1_velocity * mass)?;
    Ok(handle)
}

fn spawn_projectile_2(world: &mut PhysicsWorld, params: &ScenarioParams) -> Result<BodyHandle, PhysicsError> {
    let mat = Material::new(0.20, 0.85, 3.5)?.with_combine_rules(CombineRule::Average, CombineRule::Max);
    let handle = world.spawn_body(
        RigidBodyDesc::dynamic(Shape::circle(0.32)?, Pose2::from_xy(8.80, params.proj2_spawn_y))
            .with_material(mat)
            .with_damping(2.6, 3.2)
            .with_filter(projectile_filter())
            .with_user_data(TAG_PROJECTILE_2),
    )?;
    let mass = world.body_handle(handle)?.mass.mass;
    world.apply_impulse_handle(handle, params.proj2_velocity * mass)?;
    Ok(handle)
}

fn step_scenario_tick(
    world: &mut PhysicsWorld,
    handles: &mut ScenarioHandles,
    params: &ScenarioParams,
    tick: u64,
) -> Result<StepReport, PhysicsError> {
    if tick <= FORKLIFT_STOP_TICK {
        world.set_kinematic_target_handle(handles.forklift, forklift_pose_at_tick(tick), DEFAULT_FIXED_DT)?;
    }
    if tick == PROJECTILE_1_FIRE_TICK {
        handles.proj1 = Some(spawn_projectile_1(world, params)?);
    }
    if tick == PROJECTILE_2_FIRE_TICK {
        handles.proj2 = Some(spawn_projectile_2(world, params)?);
    }
    world.step_fixed()
}

fn run_warehouse_scenario(seed: u64) -> Result<ScenarioRun, PhysicsError> {
    let params = ScenarioParams::from_seed(seed);
    let (mut world, mut handles) = build_initial_world(&params)?;

    let mut digests = Vec::with_capacity((TOTAL_TICKS + 1) as usize);
    let mut reports = Vec::with_capacity(TOTAL_TICKS as usize);
    digests.push(world.digest());

    let mut snap_120 = None;
    let mut snap_250 = None;
    let mut tower_first_all_sleep_tick = None;
    let mut tower_sleeping_at_150 = [false; 3];
    let mut dock_enter_tick = None;
    let mut forklift_sensor_events = 0_usize;
    let mut forklift_overlap_ticks = 0_usize;
    let mut proj1_forklift_collisions = 0_usize;
    let mut proj2_forklift_collisions = 0_usize;
    let mut proj1_tower_started_events = 0_usize;
    let mut max_proj1_tower_impulse = 0.0_f64;
    let mut tower_woke_after_impact = [false; 3];
    let mut all_tower_simultaneously_awake = false;
    let mut max_tower_omega = 0.0_f64;
    let mut spilled_tower_crates = BTreeSet::new();
    let mut proj2_wall_started = false;
    let mut proj2_wall_impulse = 0.0_f64;
    let mut proj2_max_positive_vx = 0.0_f64;
    let mut proj2_min_negative_vx_after_wall = 0.0_f64;
    let mut min_dynamic_center_y = f64::INFINITY;

    for tick in 1..=TOTAL_TICKS {
        let report = step_scenario_tick(&mut world, &mut handles, &params, tick)?;
        assert_eq!(report.tick, tick);
        assert_eq!(world.tick(), tick);
        digests.push(world.digest());

        for body in world.bodies() {
            if body.body_type == BodyType::Dynamic {
                min_dynamic_center_y = min_dynamic_center_y.min(body.pose.translation.y);
                assert!(
                    body.pose.translation.y > FLOOR_TOP_Y - 0.05,
                    "seed {seed} tick {tick}: dynamic body {:?} tunneled below floor: y={}",
                    body.id,
                    body.pose.translation.y
                );
            }
        }

        let mut sleeping_now = [false; 3];
        for (idx, &crate_handle) in handles.tower_crates.iter().enumerate() {
            let body = world.body_handle(crate_handle)?;
            sleeping_now[idx] = body.sleeping;
            if tick < TOWER_SLEEP_DEADLINE_TICK {
                let bottom_y = body.pose.translation.y - CRATE_HALF_SIZE;
                assert!(
                    bottom_y > FLOOR_TOP_Y - 0.05,
                    "seed {seed} tick {tick}: tower crate {idx} sank into floor (bottom_y={bottom_y})"
                );
            }
            if tick >= PROJECTILE_1_FIRE_TICK {
                if !body.sleeping {
                    tower_woke_after_impact[idx] = true;
                }
                max_tower_omega = max_tower_omega.max(body.angular_velocity.abs());
            }
        }
        if tick < TOWER_SLEEP_DEADLINE_TICK && sleeping_now.iter().all(|&s| s) && tower_first_all_sleep_tick.is_none() {
            tower_first_all_sleep_tick = Some(tick);
        }
        if tick == TOWER_SLEEP_CHECK_TICK {
            tower_sleeping_at_150 = sleeping_now;
        }
        if tick > PROJECTILE_1_FIRE_TICK && sleeping_now.iter().all(|&s| !s) {
            all_tower_simultaneously_awake = true;
        }

        if let Some(p1_handle) = handles.proj1 {
            let proj1 = world.body_handle(p1_handle)?;
            let fork = world.body_handle(handles.forklift)?;
            if overlaps(proj1.shape, proj1.pose, fork.shape, fork.pose) {
                forklift_overlap_ticks += 1;
                if tick < PROJECTILE_1_FIRE_TICK + 12 {
                    assert!(
                        proj1.linear_velocity.x > 5.0,
                        "seed {seed} tick {tick}: projectile 1 impeded by filtered forklift: vx={}",
                        proj1.linear_velocity.x
                    );
                }
            }
        }

        for event in &report.collision_events {
            if let Some(p1_handle) = handles.proj1 {
                if involves_pair(event, p1_handle.id, handles.forklift.id) {
                    proj1_forklift_collisions += 1;
                }
                let hit_tower = handles.tower_crates.iter().any(|&c| involves_pair(event, p1_handle.id, c.id));
                if hit_tower && event.kind == CollisionEventKind::Started {
                    proj1_tower_started_events += 1;
                    max_proj1_tower_impulse = max_proj1_tower_impulse.max(event.total_normal_impulse);
                }
            }
            if let Some(p2_handle) = handles.proj2 {
                if involves_pair(event, p2_handle.id, handles.forklift.id) {
                    proj2_forklift_collisions += 1;
                }
                if involves_pair(event, p2_handle.id, handles.backstop_wall.id) {
                    if event.kind == CollisionEventKind::Started {
                        proj2_wall_started = true;
                    }
                    proj2_wall_impulse = proj2_wall_impulse.max(event.total_normal_impulse);
                }
            }
        }

        if let Some(p2_handle) = handles.proj2 {
            let vx = world.body_handle(p2_handle)?.linear_velocity.x;
            proj2_max_positive_vx = proj2_max_positive_vx.max(vx);
            if proj2_wall_started {
                proj2_min_negative_vx_after_wall = proj2_min_negative_vx_after_wall.min(vx);
            }
        }

        for event in &report.sensor_events {
            if event.other == handles.forklift.id {
                forklift_sensor_events += 1;
            }
            if event.kind == SensorEventKind::Entered
                && event.sensor == handles.dock_sensor.id
                && event.other == handles.cargo_crate.id
            {
                dock_enter_tick.get_or_insert(tick);
            }
            if event.kind == SensorEventKind::Entered
                && event.sensor == handles.spill_sensor.id
                && handles.tower_crates.iter().any(|&c| c.id == event.other)
            {
                assert!(tick >= PROJECTILE_1_FIRE_TICK, "seed {seed} tick {tick}: premature tower spill");
                spilled_tower_crates.insert(event.other);
            }
        }

        if tick == SNAPSHOT_TICK_1 {
            let snap = world.snapshot();
            assert_eq!(snap.version, PHYSICS_SNAPSHOT_VERSION);
            snap.validate()?;
            snap_120 = Some((snap, handles));
        }
        if tick == SNAPSHOT_TICK_2 {
            let snap = world.snapshot();
            assert_eq!(snap.version, PHYSICS_SNAPSHOT_VERSION);
            snap.validate()?;
            snap_250 = Some((snap, handles));
        }

        reports.push(report);
    }

    Ok(ScenarioRun {
        world,
        handles,
        digests,
        reports,
        snap_120: snap_120.expect("snapshot at tick 120 must exist"),
        snap_250: snap_250.expect("snapshot at tick 250 must exist"),
        tower_first_all_sleep_tick,
        tower_sleeping_at_150,
        dock_enter_tick,
        forklift_sensor_events,
        forklift_overlap_ticks,
        proj1_forklift_collisions,
        proj2_forklift_collisions,
        proj1_tower_started_events,
        max_proj1_tower_impulse,
        tower_woke_after_impact,
        all_tower_simultaneously_awake,
        max_tower_omega,
        spilled_tower_crates,
        proj2_wall_started,
        proj2_wall_impulse,
        proj2_max_positive_vx,
        proj2_min_negative_vx_after_wall,
        min_dynamic_center_y,
    })
}

fn assert_bodies_bit_exact(actual: &PhysicsWorld, expected: &PhysicsWorld, label: &str) {
    assert_eq!(actual.len(), expected.len(), "{label}: body count mismatch");
    for (a, b) in actual.bodies().zip(expected.bodies()) {
        assert_eq!(a.id, b.id, "{label}: body id mismatch");
        assert_eq!(a.pose.translation.x.to_bits(), b.pose.translation.x.to_bits(), "{label}: px mismatch");
        assert_eq!(a.pose.translation.y.to_bits(), b.pose.translation.y.to_bits(), "{label}: py mismatch");
        assert_eq!(a.pose.rotation.cos().to_bits(), b.pose.rotation.cos().to_bits(), "{label}: cos mismatch");
        assert_eq!(a.pose.rotation.sin().to_bits(), b.pose.rotation.sin().to_bits(), "{label}: sin mismatch");
        assert_eq!(a.linear_velocity.x.to_bits(), b.linear_velocity.x.to_bits(), "{label}: vx mismatch");
        assert_eq!(a.linear_velocity.y.to_bits(), b.linear_velocity.y.to_bits(), "{label}: vy mismatch");
        assert_eq!(a.angular_velocity.to_bits(), b.angular_velocity.to_bits(), "{label}: ang_vel mismatch");
        assert_eq!(a.sleeping, b.sleeping, "{label}: sleeping mismatch");
    }
}

fn assert_scenario_invariants(run: &ScenarioRun, seed: u64) -> Result<(), PhysicsError> {
    let f_filter = forklift_filter();
    let p_filter = projectile_filter();
    assert!(f_filter.mask.intersects(LAYER_PROJECTILE));
    assert!(!p_filter.mask.intersects(LAYER_FORKLIFT));
    assert!(!f_filter.interacts_with(p_filter));

    let sleep_tick = run.tower_first_all_sleep_tick.expect("3-crate stack must sleep before tick 155");
    assert!(sleep_tick < TOWER_SLEEP_DEADLINE_TICK);
    assert_eq!(run.tower_sleeping_at_150, [true, true, true], "seed {seed}: tower must remain asleep at tick 150");

    let dock_tick = run.dock_enter_tick.expect("cargo crate must enter upper loading dock sensor");
    assert!(dock_tick <= 140, "seed {seed}: cargo crate entered dock at tick {dock_tick}");
    assert_eq!(run.forklift_sensor_events, 0, "forklift must never trigger sensors");

    let cargo_end = run.world.body_handle(run.handles.cargo_crate)?;
    assert!((SHELF_MIN_X..=SHELF_MAX_X).contains(&cargo_end.pose.translation.x));
    assert!(cargo_end.pose.translation.y > SHELF_TOP_Y);

    assert!(
        run.forklift_overlap_ticks >= 3,
        "seed {seed}: projectile 1 should cross forklift geometry cleanly (got {} ticks)",
        run.forklift_overlap_ticks
    );
    assert_eq!(run.proj1_forklift_collisions, 0);
    assert_eq!(run.proj2_forklift_collisions, 0);
    assert!(run.proj1_tower_started_events >= 1);
    assert!(
        run.max_proj1_tower_impulse > 5.0,
        "seed {seed}: projectile 1 impact impulse too low: {}",
        run.max_proj1_tower_impulse
    );
    assert_eq!(run.tower_woke_after_impact, [true, true, true]);
    assert!(run.all_tower_simultaneously_awake);
    assert!(
        run.max_tower_omega > 0.2,
        "seed {seed}: expected strong tower rotation (> 0.2 rad/s), got {}",
        run.max_tower_omega
    );
    assert!(!run.spilled_tower_crates.is_empty(), "seed {seed}: at least one tower crate must enter spill zone");

    assert!(run.proj2_wall_started, "seed {seed}: projectile 2 must hit backstop wall");
    assert!(run.proj2_wall_impulse > 0.5, "seed {seed}: projectile 2 wall impulse too low: {}", run.proj2_wall_impulse);
    assert!(run.proj2_max_positive_vx > 5.0);
    assert!(
        run.proj2_min_negative_vx_after_wall < -1.5,
        "seed {seed}: projectile 2 must bounce backward elastically (min vx={})",
        run.proj2_min_negative_vx_after_wall
    );

    assert!(run.min_dynamic_center_y > FLOOR_TOP_Y - 0.05);
    assert!(cargo_end.sleeping, "seed {seed}: cargo crate should sleep on shelf by tick 500");

    let mut sleeping_tower_end = 0_usize;
    for &handle in &run.handles.tower_crates {
        let body = run.world.body_handle(handle)?;
        assert!(body.linear_velocity.length() < 0.5);
        assert!(body.angular_velocity.abs() < 0.5);
        if body.sleeping {
            sleeping_tower_end += 1;
        }
    }
    let mut sleeping_proj_end = 0_usize;
    for handle in [run.handles.proj1, run.handles.proj2].into_iter().flatten() {
        let body = run.world.body_handle(handle)?;
        assert!(body.linear_velocity.length() < 0.5);
        assert!(body.angular_velocity.abs() < 0.5);
        if body.sleeping {
            sleeping_proj_end += 1;
        }
    }
    assert!(sleeping_tower_end >= 2, "seed {seed}: expected >= 2 tower crates asleep at tick 500");
    assert!(sleeping_proj_end >= 1, "seed {seed}: expected >= 1 projectile asleep at tick 500");
    Ok(())
}

fn verify_snapshot_cut_point(
    run: &ScenarioRun,
    seed: u64,
    cut_tick: u64,
    snap: PhysicsSnapshot,
    mut handles: ScenarioHandles,
    use_restore: bool,
) -> Result<(), PhysicsError> {
    let params = ScenarioParams::from_seed(seed);
    let mut resumed = if use_restore {
        let mut dirty = PhysicsWorld::with_gravity(Vec2::ZERO)?;
        dirty.spawn_body(RigidBodyDesc::dynamic(Shape::circle(0.5)?, Pose2::from_xy(42.0, 42.0)))?;
        dirty.step_fixed()?;
        dirty.restore(snap)?;
        dirty
    } else {
        PhysicsWorld::from_snapshot(snap)?
    };

    assert_eq!(resumed.tick(), cut_tick);
    assert_eq!(resumed.digest(), run.digests[cut_tick as usize]);

    for tick in (cut_tick + 1)..=TOTAL_TICKS {
        let report = step_scenario_tick(&mut resumed, &mut handles, &params, tick)?;
        assert_eq!(
            resumed.digest(),
            run.digests[tick as usize],
            "seed {seed}: snapshot resume from tick {cut_tick} diverged at tick {tick}"
        );
        assert_eq!(
            report,
            run.reports[(tick - 1) as usize],
            "seed {seed}: snapshot resume from tick {cut_tick} event mismatch at tick {tick}"
        );
    }

    assert_bodies_bit_exact(&resumed, &run.world, if use_restore { "restore" } else { "from_snapshot" });
    Ok(())
}

#[test]
fn snapshot_and_dynamics_types_implement_serde_bounds() {
    assert_serde_bounds::<PhysicsSnapshot>();
    assert_serde_bounds::<SolverConfig>();
    assert_serde_bounds::<RigidBody>();
    assert_serde_bounds::<RigidBodyDesc>();
    assert_serde_bounds::<Material>();
    assert_serde_bounds::<MassProperties>();
    assert_serde_bounds::<StepReport>();
    assert_serde_bounds::<CollisionEvent>();
    assert_serde_bounds::<SensorEvent>();
    assert_serde_bounds::<BodyHandle>();
    assert_serde_bounds::<BodyId>();
    assert_serde_bounds::<ContactManifold>();
}

#[test]
fn warehouse_knockdown_default_seed_full_invariants() -> Result<(), PhysicsError> {
    let run = run_warehouse_scenario(SEED_DEFAULT)?;
    assert_scenario_invariants(&run, SEED_DEFAULT)
}

#[test]
fn warehouse_knockdown_alt_seed_full_invariants() -> Result<(), PhysicsError> {
    let run_default = run_warehouse_scenario(SEED_DEFAULT)?;
    let run_alt = run_warehouse_scenario(SEED_ALT)?;
    assert_scenario_invariants(&run_alt, SEED_ALT)?;
    assert_ne!(
        run_default.world.digest(),
        run_alt.world.digest(),
        "distinct SplitMix64 seeds must produce distinct final warehouse states"
    );
    Ok(())
}

#[test]
fn warehouse_knockdown_snapshot_restore_parity_both_seeds() -> Result<(), PhysicsError> {
    for seed in [SEED_DEFAULT, SEED_ALT] {
        let baseline = run_warehouse_scenario(seed)?;
        let fresh_replay = run_warehouse_scenario(seed)?;

        assert_eq!(baseline.digests, fresh_replay.digests, "seed {seed}: fresh replay diverged");
        assert_eq!(baseline.reports, fresh_replay.reports, "seed {seed}: fresh replay reports diverged");
        assert_bodies_bit_exact(&fresh_replay.world, &baseline.world, "fresh_replay");

        let (snap_120, handles_120) = baseline.snap_120.clone();
        let (snap_250, handles_250) = baseline.snap_250.clone();
        verify_snapshot_cut_point(&baseline, seed, SNAPSHOT_TICK_1, snap_120, handles_120, false)?;
        verify_snapshot_cut_point(&baseline, seed, SNAPSHOT_TICK_2, snap_250, handles_250, true)?;
    }
    Ok(())
}

#[test]
fn warehouse_knockdown_trace_rows_match_eleven_column_schema() -> Result<(), PhysicsError> {
    let params = ScenarioParams::from_seed(SEED_DEFAULT);
    let (mut world, mut handles) = build_initial_world(&params)?;

    for target_tick in [0_u64, SNAPSHOT_TICK_1, PROJECTILE_1_FIRE_TICK + 13] {
        while world.tick() < target_tick {
            let next_tick = world.tick() + 1;
            step_scenario_tick(&mut world, &mut handles, &params, next_tick)?;
        }
        let rows = world.format_trace_rows();
        let lines: Vec<&str> = rows.lines().collect();
        assert_eq!(lines.len(), world.len(), "tick {target_tick}: expected one CSV trace row per live body");
        let tick_prefix = format!("{target_tick},");
        for line in lines {
            assert!(line.starts_with(&tick_prefix), "tick {target_tick}: unexpected step column in '{line}'");
            assert_eq!(
                line.split(',').count(),
                11,
                "tick {target_tick}: expected 11 CSV columns matching V schema in '{line}'"
            );
        }
    }
    Ok(())
}

#[test]
fn warehouse_knockdown_invalid_snapshot_restore_is_atomic() -> Result<(), PhysicsError> {
    let baseline = run_warehouse_scenario(SEED_DEFAULT)?;
    let (snap_120, _) = baseline.snap_120;

    let mut world = PhysicsWorld::from_snapshot(snap_120.clone())?;
    let expected_digest = world.digest();
    let expected_tick = world.tick();

    let mut bad_digest = snap_120.clone();
    bad_digest.digest ^= 1;
    assert_eq!(world.restore(bad_digest), Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::DigestMismatch)));
    assert_eq!(world.digest(), expected_digest);
    assert_eq!(world.tick(), expected_tick);

    let mut bad_version = snap_120;
    bad_version.version = PHYSICS_SNAPSHOT_VERSION + 1;
    assert_eq!(
        world.restore(bad_version),
        Err(PhysicsError::UnsupportedSnapshotVersion {
            expected: PHYSICS_SNAPSHOT_VERSION,
            found: PHYSICS_SNAPSHOT_VERSION + 1,
        })
    );
    assert_eq!(world.digest(), expected_digest);
    assert_eq!(world.tick(), expected_tick);
    Ok(())
}
