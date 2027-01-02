//! Gameplay Scenario 2: Warehouse Stacking/Loading & Projectile Knockdown.
//!
//! Demonstrates side-view gravity dynamics (`y = -9.81`), stable 3-crate tower stacking and sleep,
//! smooth kinematic forklift lifting and horizontal friction transport (`set_kinematic_target_handle`),
//! asymmetric layer-filtered ballistic pass-through, wake-on-impact toppling with angular velocity,
//! sensor zone detection, high-restitution backstop wall ricochet, settling back to sleep, and
//! 0-tolerance `PhysicsSnapshot` save/restore parity at ticks 120 and 250.
//!
//! Run:
//! `cargo run -p simivo-physics --example warehouse_knockdown -- [--seed <u64>] [--dump-trace <PATH>]`

#![forbid(unsafe_code)]

use std::collections::BTreeSet;
use std::env;
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use serde::{Deserialize, Serialize};
use simivo_physics::{
    BodyHandle, BodyId, BodyType, CollisionEvent, CollisionEventKind, CollisionFilter, CombineRule, DEFAULT_CELL_SIZE,
    DEFAULT_FIXED_DT, LayerMask, Material, PHYSICS_SNAPSHOT_VERSION, PhysicsError, PhysicsSnapshot, PhysicsWorld,
    Pose2, RigidBody, RigidBodyDesc, SensorEventKind, Shape, SolverConfig, StepReport, Vec2, overlaps,
};

const DEFAULT_SEED: u64 = 1_380_930_894; // 0x524F_554E
const TOTAL_TICKS: u64 = 500;
const SNAPSHOT_TICK_1: u64 = 120;
const TOWER_SLEEP_DEADLINE_TICK: u64 = 155;
const TOWER_SLEEP_CHECK_TICK: u64 = 150;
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

const TRACE_HEADER: &str = "step,body_id,px,py,rot,vx,vy,ang_vel,sleeping,contacts,digest";

// Scenario-local collision layers (never hardcoded inside simivo-physics/src).
const LAYER_FLOOR: LayerMask = LayerMask::from_bits(1_u64 << 0);
const LAYER_FORKLIFT: LayerMask = LayerMask::from_bits(1_u64 << 1);
const LAYER_CRATE: LayerMask = LayerMask::from_bits(1_u64 << 2);
const LAYER_PROJECTILE: LayerMask = LayerMask::from_bits(1_u64 << 3);
const LAYER_ZONE: LayerMask = LayerMask::from_bits(1_u64 << 4);

// Scenario-local user_data tags.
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
    snap_120: Option<(PhysicsSnapshot, ScenarioHandles)>,
    snap_250: Option<(PhysicsSnapshot, ScenarioHandles)>,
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

struct CliArgs {
    seed: u64,
    dump_trace: Option<PathBuf>,
    show_help: bool,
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
    // Intentionally allows LAYER_PROJECTILE on the forklift side so asymmetric rejection
    // by projectile_filter (which excludes LAYER_FORKLIFT) is actively exercised.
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

    // Static warehouse floor (top at y = 0.0).
    world.spawn_body(
        RigidBodyDesc::static_body(Shape::box_half_extents(Vec2::new(18.0, 0.50))?, Pose2::from_xy(4.0, -0.50))
            .with_material(floor_mat)
            .with_filter(floor_filter())
            .with_user_data(TAG_FLOOR),
    )?;

    // Static upper loading shelf (x in [-4.05, -1.15], top at y = 2.70).
    world.spawn_body(
        RigidBodyDesc::static_body(Shape::box_half_extents(Vec2::new(1.45, 0.15))?, Pose2::from_xy(-2.60, 2.55))
            .with_material(shelf_mat)
            .with_filter(floor_filter())
            .with_user_data(TAG_UPPER_SHELF),
    )?;

    // Static angled loading ramp leading down from the left loading bay onto the warehouse floor.
    world.spawn_body(
        RigidBodyDesc::static_body(
            Shape::box_half_extents(Vec2::new(1.60, 0.14))?,
            Pose2::from_xy_radians(-7.70, 0.36, -0.24)?,
        )
        .with_material(floor_mat)
        .with_filter(floor_filter())
        .with_user_data(TAG_LOADING_RAMP),
    )?;

    // Static backstop wall (left face at x = 13.50) and far-left containment wall.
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

    // Kinematic forklift lift platform (top at y = 0.40 at tick 0).
    let forklift = world.spawn_body(
        RigidBodyDesc::kinematic(Shape::box_half_extents(Vec2::new(0.95, 0.15))?, forklift_pose_at_tick(0))
            .with_material(forklift_mat)
            .with_filter(forklift_filter())
            .with_user_data(TAG_FORKLIFT),
    )?;

    // Three-crate floor tower resting on y = 0.0.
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

    // Dynamic cargo crate resting flush on the kinematic forklift top (y = 0.40).
    let cargo_crate = world.spawn_body(
        RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.55, 0.40))?, Pose2::from_xy(-4.80, 0.80))
            .with_material(crate_mat)
            .with_damping(0.15, 0.25)
            .with_filter(crate_filter())
            .with_user_data(TAG_CARGO_CRATE),
    )?;

    // Non-blocking sensor zones (LAYER_ZONE interacts only with LAYER_CRATE).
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

fn write_trace_rows(writer: &mut BufWriter<File>, world: &PhysicsWorld) -> io::Result<()> {
    let rows = world.format_trace_rows();
    if !rows.is_empty() {
        writer.write_all(rows.as_bytes())?;
        if !rows.ends_with('\n') {
            writer.write_all(b"\n")?;
        }
    }
    Ok(())
}

fn run_warehouse_scenario(seed: u64, dump_trace: Option<&Path>) -> Result<ScenarioRun, Box<dyn std::error::Error>> {
    let params = ScenarioParams::from_seed(seed);
    let (mut world, mut handles) = build_initial_world(&params)?;

    let mut trace_writer = match dump_trace {
        Some(path) => {
            if let Some(parent) = path.parent()
                && !parent.as_os_str().is_empty()
            {
                fs::create_dir_all(parent)?;
            }
            let mut writer = BufWriter::new(File::create(path)?);
            writeln!(writer, "{TRACE_HEADER}")?;
            write_trace_rows(&mut writer, &world)?;
            Some(writer)
        }
        None => None,
    };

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

        if let Some(writer) = trace_writer.as_mut() {
            write_trace_rows(writer, &world)?;
        }

        // Check floor anti-tunneling across all dynamic bodies.
        for body in world.bodies() {
            if body.body_type == BodyType::Dynamic {
                min_dynamic_center_y = min_dynamic_center_y.min(body.pose.translation.y);
                assert!(
                    body.pose.translation.y > FLOOR_TOP_Y - 0.05,
                    "tick {tick}: dynamic body {:?} tunneled below floor: y={}",
                    body.id,
                    body.pose.translation.y
                );
            }
        }

        // Track 3-crate tower settling, sleep, and wake behavior.
        let mut sleeping_now = [false; 3];
        for (idx, &crate_handle) in handles.tower_crates.iter().enumerate() {
            let body = world.body_handle(crate_handle)?;
            sleeping_now[idx] = body.sleeping;
            if tick < TOWER_SLEEP_DEADLINE_TICK {
                let bottom_y = body.pose.translation.y - CRATE_HALF_SIZE;
                assert!(
                    bottom_y > FLOOR_TOP_Y - 0.05,
                    "tick {tick}: tower crate {idx} sank into floor (bottom_y={bottom_y})"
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

        // Track layer-filtered geometric pass-through of projectile 1 across the parked forklift.
        if let Some(p1_handle) = handles.proj1 {
            let proj1 = world.body_handle(p1_handle)?;
            let fork = world.body_handle(handles.forklift)?;
            if overlaps(proj1.shape, proj1.pose, fork.shape, fork.pose) {
                forklift_overlap_ticks += 1;
                if tick < PROJECTILE_1_FIRE_TICK + 12 {
                    assert!(
                        proj1.linear_velocity.x > 5.0,
                        "tick {tick}: projectile 1 slowed down while overlapping filtered forklift: vx={}",
                        proj1.linear_velocity.x
                    );
                }
            }
        }

        // Inspect collision events for layer filtering, tower impact, and backstop ricochet.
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

        // Track elastic rebound velocity of projectile 2.
        if let Some(p2_handle) = handles.proj2 {
            let vx = world.body_handle(p2_handle)?.linear_velocity.x;
            proj2_max_positive_vx = proj2_max_positive_vx.max(vx);
            if proj2_wall_started {
                proj2_min_negative_vx_after_wall = proj2_min_negative_vx_after_wall.min(vx);
            }
        }

        // Inspect sensor events for upper loading dock and knockdown spill zone.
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
                assert!(tick >= PROJECTILE_1_FIRE_TICK, "tick {tick}: tower crate spilled prematurely");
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

    if let Some(mut writer) = trace_writer {
        writer.flush()?;
    }

    Ok(ScenarioRun {
        world,
        handles,
        digests,
        reports,
        snap_120,
        snap_250,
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

fn verify_snapshot_resume(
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
        dirty.spawn_body(RigidBodyDesc::dynamic(Shape::circle(0.5)?, Pose2::from_xy(99.0, 99.0)))?;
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
            "snapshot resume from tick {cut_tick} diverged at tick {tick}"
        );
        assert_eq!(
            report,
            run.reports[(tick - 1) as usize],
            "snapshot resume from tick {cut_tick} produced mismatched StepReport at tick {tick}"
        );
    }

    assert_bodies_bit_exact(&resumed, &run.world, if use_restore { "restore_250" } else { "from_snapshot_120" });
    Ok(())
}

fn verify_invariants(run: &ScenarioRun, seed: u64) -> Result<usize, PhysicsError> {
    // 0. Compile-time serde Serialize + Deserialize trait bounds.
    assert_serde_bounds::<PhysicsSnapshot>();
    assert_serde_bounds::<RigidBody>();
    assert_serde_bounds::<StepReport>();

    // 1. Asymmetric layer filtering contract between forklift and projectiles.
    let f_filter = forklift_filter();
    let p_filter = projectile_filter();
    assert!(f_filter.mask.intersects(LAYER_PROJECTILE));
    assert!(!p_filter.mask.intersects(LAYER_FORKLIFT));
    assert!(!f_filter.interacts_with(p_filter));

    // 2. 3-crate tower settled and entered sleep before tick 155.
    assert!(run.tower_first_all_sleep_tick.is_some(), "seed {seed}: 3-crate tower never entered sleep before tick 155");
    assert_eq!(run.tower_sleeping_at_150, [true, true, true], "seed {seed}: tower crates should be asleep at tick 150");

    // 3. Kinematic forklift delivered cargo onto the upper loading shelf & dock sensor.
    let dock_tick = run.dock_enter_tick.expect("cargo crate must enter upper loading dock sensor");
    assert!(dock_tick <= 140, "seed {seed}: cargo crate entered dock too late at tick {dock_tick}");
    assert_eq!(run.forklift_sensor_events, 0, "forklift must never trigger sensor zones");
    let cargo_end = run.world.body_handle(run.handles.cargo_crate)?;
    assert!(
        (SHELF_MIN_X..=SHELF_MAX_X).contains(&cargo_end.pose.translation.x),
        "seed {seed}: cargo crate not on upper shelf X: {}",
        cargo_end.pose.translation.x
    );
    assert!(
        cargo_end.pose.translation.y > SHELF_TOP_Y,
        "seed {seed}: cargo crate fell below upper shelf: y={}",
        cargo_end.pose.translation.y
    );

    // 4. Projectile 1 bypassed forklift via layer filter, woke tower, rotated & spilled crates.
    assert!(
        run.forklift_overlap_ticks >= 3,
        "seed {seed}: projectile 1 should geometrically cross forklift (got {} ticks)",
        run.forklift_overlap_ticks
    );
    assert_eq!(run.proj1_forklift_collisions, 0, "projectile 1 must not collide with forklift");
    assert_eq!(run.proj2_forklift_collisions, 0, "projectile 2 must not collide with forklift");
    assert!(run.proj1_tower_started_events >= 1, "projectile 1 must emit CollisionEvent::Started on tower");
    assert!(
        run.max_proj1_tower_impulse > 5.0,
        "seed {seed}: projectile 1 normal impulse too small: {}",
        run.max_proj1_tower_impulse
    );
    assert_eq!(run.tower_woke_after_impact, [true, true, true], "all 3 sleeping tower crates must wake on impact");
    assert!(run.all_tower_simultaneously_awake, "entire 3-crate stack should be awake after impact");
    assert!(
        run.max_tower_omega > 0.2,
        "seed {seed}: off-center hit should induce rotation (> 0.2 rad/s), got {}",
        run.max_tower_omega
    );
    assert!(!run.spilled_tower_crates.is_empty(), "seed {seed}: knockdown should push crate(s) into spill zone");

    // 5. Projectile 2 demonstrated elastic bounce off backstop wall.
    assert!(run.proj2_wall_started, "seed {seed}: projectile 2 must hit backstop wall");
    assert!(
        run.proj2_wall_impulse > 0.5,
        "seed {seed}: projectile 2 wall impulse too small: {}",
        run.proj2_wall_impulse
    );
    assert!(run.proj2_max_positive_vx > 5.0, "projectile 2 should approach wall at positive speed");
    assert!(
        run.proj2_min_negative_vx_after_wall < -1.5,
        "seed {seed}: projectile 2 should rebound elastically from wall (min vx={})",
        run.proj2_min_negative_vx_after_wall
    );

    // 6. Crates and spheres settled under friction/damping and re-entered sleep by tick 500.
    assert!(run.min_dynamic_center_y > FLOOR_TOP_Y - 0.05);
    assert!(cargo_end.sleeping, "seed {seed}: cargo crate on upper shelf should be asleep at tick 500");

    let mut sleeping_tower_end = 0_usize;
    for &handle in &run.handles.tower_crates {
        let body = run.world.body_handle(handle)?;
        assert!(body.linear_velocity.length() < 0.5, "tower crate still moving fast at tick 500");
        assert!(body.angular_velocity.abs() < 0.5, "tower crate still spinning fast at tick 500");
        if body.sleeping {
            sleeping_tower_end += 1;
        }
    }
    let mut sleeping_proj_end = 0_usize;
    for handle in [run.handles.proj1, run.handles.proj2].into_iter().flatten() {
        let body = run.world.body_handle(handle)?;
        assert!(body.linear_velocity.length() < 0.5, "projectile still moving fast at tick 500");
        assert!(body.angular_velocity.abs() < 0.5, "projectile still spinning fast at tick 500");
        if body.sleeping {
            sleeping_proj_end += 1;
        }
    }
    assert!(
        sleeping_tower_end >= 2,
        "seed {seed}: expected >= 2 tower crates asleep at tick 500, got {sleeping_tower_end}"
    );
    assert!(
        sleeping_proj_end >= 1,
        "seed {seed}: expected >= 1 projectile asleep at tick 500, got {sleeping_proj_end}"
    );

    // 7. 0-tolerance snapshot restore parity at tick 120 (from_snapshot) and tick 250 (restore).
    let (snap_120, handles_120) = run.snap_120.clone().expect("snapshot at tick 120 captured");
    let (snap_250, handles_250) = run.snap_250.clone().expect("snapshot at tick 250 captured");
    verify_snapshot_resume(run, seed, SNAPSHOT_TICK_1, snap_120, handles_120, false)?;
    verify_snapshot_resume(run, seed, SNAPSHOT_TICK_2, snap_250, handles_250, true)?;

    Ok(1 + sleeping_tower_end + sleeping_proj_end)
}

fn parse_seed_value(raw: &str) -> Result<u64, String> {
    if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        u64::from_str_radix(hex, 16).map_err(|err| format!("invalid hex seed '{raw}': {err}"))
    } else {
        raw.parse::<u64>().map_err(|err| format!("invalid decimal seed '{raw}': {err}"))
    }
}

fn parse_args() -> Result<CliArgs, String> {
    let mut parsed = CliArgs { seed: DEFAULT_SEED, dump_trace: None, show_help: false };
    let mut args = env::args().skip(1);

    while let Some(arg) = args.next() {
        if arg == "-h" || arg == "--help" {
            parsed.show_help = true;
        } else if arg == "--seed" {
            let raw = args.next().ok_or_else(|| "missing u64 value after --seed".to_string())?;
            parsed.seed = parse_seed_value(&raw)?;
        } else if let Some(raw) = arg.strip_prefix("--seed=") {
            parsed.seed = parse_seed_value(raw)?;
        } else if arg == "--dump-trace" {
            let raw = args.next().ok_or_else(|| "missing PATH after --dump-trace".to_string())?;
            parsed.dump_trace = Some(PathBuf::from(raw));
        } else if let Some(raw) = arg.strip_prefix("--dump-trace=") {
            parsed.dump_trace = Some(PathBuf::from(raw));
        } else {
            return Err(format!("unknown argument '{arg}' (pass --help for usage)"));
        }
    }

    Ok(parsed)
}

fn print_usage() {
    println!(
        "warehouse_knockdown — Simivo 2D rigid-body stacking, kinematic lift & projectile knockdown\n\
         \n\
         USAGE:\n\
           cargo run -p simivo-physics --example warehouse_knockdown -- [--seed <u64>] [--dump-trace <PATH>]\n\
         \n\
         OPTIONS:\n\
           --seed <u64>         Deterministic SplitMix64 seed (default: {DEFAULT_SEED} / 0x524F554E)\n\
           --dump-trace <PATH>  Write 11-column CSV trace for ticks 0..={TOTAL_TICKS}\n\
           -h, --help           Show this help message"
    );
}

fn main() -> ExitCode {
    let args = match parse_args() {
        Ok(parsed) => parsed,
        Err(message) => {
            eprintln!("error: {message}");
            return ExitCode::FAILURE;
        }
    };
    if args.show_help {
        print_usage();
        return ExitCode::SUCCESS;
    }

    let run = match run_warehouse_scenario(args.seed, args.dump_trace.as_deref()) {
        Ok(result) => result,
        Err(err) => {
            eprintln!("error: scenario execution failed: {err}");
            return ExitCode::FAILURE;
        }
    };

    let sleeping_end = match verify_invariants(&run, args.seed) {
        Ok(count) => count,
        Err(err) => {
            eprintln!("error: invariant verification failed: {err}");
            return ExitCode::FAILURE;
        }
    };

    let final_digest = run.world.digest();
    println!(
        "example=warehouse_knockdown seed={} ticks={TOTAL_TICKS} tower_sleep_tick={} dock_enter_tick={} \
         forklift_pass_ticks={} impact_impulse={:.3} max_tower_omega={:.3} spill_crates={} \
         ricochet_vx={:.3} final_sleeping={sleeping_end}/6 snap120_parity=exact snap250_parity=exact \
         digest={final_digest:016x}",
        args.seed,
        run.tower_first_all_sleep_tick.unwrap_or(0),
        run.dock_enter_tick.unwrap_or(0),
        run.forklift_overlap_ticks,
        run.max_proj1_tower_impulse,
        run.max_tower_omega,
        run.spilled_tower_crates.len(),
        run.proj2_min_negative_vx_after_wall,
    );
    if let Some(path) = args.dump_trace.as_deref() {
        println!("trace_path={}", path.display());
    }

    ExitCode::SUCCESS
}
