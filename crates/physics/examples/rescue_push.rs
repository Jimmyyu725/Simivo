//! Gameplay Scenario 1: Rescue Rubble-Clearing & Pushing (救援清障推挤).
//!
//! Demonstrates a top-down zero-gravity 2D disaster corridor using only `simivo-physics`'s
//! frozen public API:
//! - Static concrete corridor walls (`Shape::Box` and `Shape::Segment`).
//! - Dynamic rubble obstacles (`Shape::Box` slabs, `Shape::Circle` boulder, rotated
//!   `Shape::Capsule` beam) with distinct densities, restitution, Coulomb friction, and ground drag.
//! - A force- and torque-driven heavy dynamic rescue dozer with a forward `raycast_first`
//!   proximity sensor.
//! - A `BodyType::Kinematic` blast safety gate driven by `set_kinematic_target` that cycles its
//!   locking bar against staged rubble and retracts open at tick 180, exercising both
//!   dynamic-vs-dynamic pushing and kinematic-vs-dynamic contact.
//! - Two static `ColliderKind::Sensor` zones (corridor chokepoint and side-alcove debris dump bay).
//! - Deterministic 500-tick fixed-step simulation (`DEFAULT_FIXED_DT = 0.02`), `raycast_first` /
//!   `sweep_first` corridor clearance verification, and 0-tolerance bit-exact `PhysicsSnapshot`
//!   restore parity from cut-points `tick = 120` and `tick = 250`.
//!
//! Run:
//! `cargo run -p simivo-physics --example rescue_push -- --seed 1380930894`
//! `cargo run -p simivo-physics --example rescue_push -- --seed 1380930894 --dump-trace trace.csv`

#![forbid(unsafe_code)]

use simivo_physics::{
    BodyId, CollisionEvent, CollisionEventKind, CollisionFilter, DEFAULT_CELL_SIZE, DEFAULT_FIXED_DT,
    InitialOverlapPolicy, LayerMask, Material, PHYSICS_SNAPSHOT_VERSION, PhysicsError, PhysicsSnapshot, PhysicsWorld,
    Pose2, QueryFilter, Ray, RayHit, RigidBody, RigidBodyDesc, SensorEvent, SensorEventKind, Shape, SolverConfig,
    StepReport, SweepHit, Vec2,
};
use std::collections::BTreeSet;
use std::env;
use std::error::Error;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

const DEFAULT_SEED: u64 = 0x524F_554E; // 1380930894
const TOTAL_TICKS: u64 = 500;
const GATE_LOCK_START_TICK: u64 = 155;
const GATE_LOCK_END_TICK: u64 = 170;
const GATE_OPEN_TICK: u64 = 180;
const GATE_OPEN_DURATION: u64 = 25;
const SNAPSHOT_CUT_1: u64 = 120;
const SNAPSHOT_CUT_2: u64 = 250;
const SCRAPE_IMPULSE_THRESHOLD: f64 = 1.0;

const TRACE_HEADER: &str = "step,body_id,px,py,rot,vx,vy,ang_vel,sleeping,contacts,digest";

const LAYER_WALL: LayerMask = LayerMask::from_bits(1 << 0);
const LAYER_RUBBLE: LayerMask = LayerMask::from_bits(1 << 1);
const LAYER_ZONE: LayerMask = LayerMask::from_bits(1 << 2);
const LAYER_DOZER: LayerMask = LayerMask::from_bits(1 << 3);
const LAYER_GATE: LayerMask = LayerMask::from_bits(1 << 4);

const TAG_WALL_BOX: u64 = 100;
const TAG_WALL_SEGMENT: u64 = 101;
const TAG_GATE: u64 = 200;
const TAG_DOZER: u64 = 300;
const TAG_RUBBLE_SLAB_A: u64 = 401;
const TAG_RUBBLE_BOULDER: u64 = 402;
const TAG_RUBBLE_SLAB_B: u64 = 403;
const TAG_RUBBLE_BEAM: u64 = 404;
const TAG_SENSOR_CHOKEPOINT: u64 = 501;
const TAG_SENSOR_DUMP_BAY: u64 = 502;

const GATE_X: f64 = 11.50;
const GATE_CLOSED_Y: f64 = 3.30;
const GATE_LOCKED_Y: f64 = 3.16;
const GATE_OPEN_Y: f64 = 10.60;
const GATE_HALF_EXTENTS: Vec2 = Vec2::new(5.50, 0.30);

const DOZER_HALF_EXTENTS: Vec2 = Vec2::new(0.60, 1.00);
const DOZER_LINEAR_DAMPING: f64 = 2.0;
const DOZER_ANGULAR_DAMPING: f64 = 3.0;
const DOZER_CRUISE_SPEED: f64 = 9.0;
const DOZER_PUSH_SPEED: f64 = 7.2;
const DOZER_PROXIMITY_BOOST_SPEED: f64 = 7.4;
const DOZER_MAX_FORCE: f64 = 1150.0;
const DOZER_MAX_TORQUE: f64 = 220.0;
const DOZER_PARK_POS: Vec2 = Vec2::new(3.5, -1.75);

const LANE_SOUTH_Y: f64 = -1.75;
const RUBBLE_COUNT: usize = 4;

#[derive(Clone, Copy, Debug)]
struct SplitMix64(u64);

impl SplitMix64 {
    const fn new(seed: u64) -> Self {
        Self(seed)
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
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
struct ScenarioIds {
    dozer: BodyId,
    gate: BodyId,
    chokepoint_sensor: BodyId,
    dump_bay_sensor: BodyId,
    /// Ordered as `[slab_a, boulder, slab_b, beam]`.
    rubble: [BodyId; RUBBLE_COUNT],
    initial_rubble_poses: [Pose2; RUBBLE_COUNT],
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct EventCounts {
    collision_started: usize,
    collision_persisted: usize,
    collision_ended: usize,
    sensor_entered: usize,
    sensor_persisted: usize,
    sensor_exited: usize,
}

#[derive(Clone, Debug)]
struct BodyFinalBits {
    id: BodyId,
    px: u64,
    py: u64,
    cos: u64,
    sin: u64,
    vx: u64,
    vy: u64,
    ang_vel: u64,
    sleeping: bool,
}

#[derive(Clone, Debug)]
struct RunResult {
    seed: u64,
    ids: ScenarioIds,
    initial_sightline_hit: Option<RayHit>,
    final_sightline_hit: Option<RayHit>,
    initial_convoy_hit: Option<SweepHit>,
    final_convoy_hit: Option<SweepHit>,
    sightline_clear_tick: Option<u64>,
    corridor_clear_tick: Option<u64>,
    chokepoint_entered_rubble: BTreeSet<BodyId>,
    chokepoint_exited_rubble: BTreeSet<BodyId>,
    dump_bay_entered_rubble: BTreeSet<BodyId>,
    final_dump_bay_occupants: BTreeSet<BodyId>,
    dozer_proximity_hits: usize,
    high_impulse_scrapes: usize,
    total_normal_impulse: f64,
    total_tangent_impulse: f64,
    dozer_rubble_contacts: usize,
    rubble_rubble_contacts: usize,
    gate_rubble_contacts: usize,
    max_rubble_abs_ang_vel: f64,
    final_rubble_poses: [Pose2; RUBBLE_COUNT],
    event_counts: EventCounts,
    digests: Vec<u64>,
    reports: Vec<StepReport>,
    final_bodies: Vec<BodyFinalBits>,
    snapshot_120: PhysicsSnapshot,
    snapshot_250: PhysicsSnapshot,
}

#[derive(Clone, Debug)]
struct CliArgs {
    seed: u64,
    dump_trace: Option<PathBuf>,
}

fn parse_u64_arg(raw: &str) -> Result<u64, String> {
    if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        u64::from_str_radix(hex, 16).map_err(|err| format!("invalid hex seed '{raw}': {err}"))
    } else {
        raw.parse::<u64>().map_err(|err| format!("invalid seed '{raw}': {err}"))
    }
}

fn parse_cli_args() -> Result<CliArgs, String> {
    let mut seed = DEFAULT_SEED;
    let mut dump_trace = None;
    let mut iter = env::args().skip(1);

    while let Some(arg) = iter.next() {
        if arg == "--seed" {
            let value = iter.next().ok_or_else(|| String::from("--seed requires a u64 argument"))?;
            seed = parse_u64_arg(&value)?;
        } else if let Some(value) = arg.strip_prefix("--seed=") {
            seed = parse_u64_arg(value)?;
        } else if arg == "--dump-trace" {
            let value = iter.next().ok_or_else(|| String::from("--dump-trace requires a file path"))?;
            dump_trace = Some(PathBuf::from(value));
        } else if let Some(value) = arg.strip_prefix("--dump-trace=") {
            dump_trace = Some(PathBuf::from(value));
        } else if arg == "--help" || arg == "-h" {
            return Err(String::from(
                "usage: rescue_push [--seed <u64>] [--dump-trace <PATH>] (default seed: 1380930894)",
            ));
        } else {
            return Err(format!("unrecognized argument: {arg}"));
        }
    }

    Ok(CliArgs { seed, dump_trace })
}

fn clamp_vec_length(v: Vec2, max_len: f64) -> Vec2 {
    let len_sq = v.length_squared();
    if len_sq <= max_len * max_len || len_sq == 0.0 { v } else { v * (max_len / len_sq.sqrt()) }
}

/// Pure function of simulation tick driving the kinematic blast safety gate:
/// closed through tick 155, cycles locking bar south (`3.30 -> 3.16`) over ticks 155..=170 to
/// push against staged rubble, holds until tick 180, then retracts straight north to `y = 10.60`.
fn gate_y_for_tick(tick: u64) -> f64 {
    if tick <= GATE_LOCK_START_TICK {
        GATE_CLOSED_Y
    } else if tick <= GATE_LOCK_END_TICK {
        let frac = ((tick - GATE_LOCK_START_TICK) as f64) / ((GATE_LOCK_END_TICK - GATE_LOCK_START_TICK) as f64);
        GATE_CLOSED_Y + (GATE_LOCKED_Y - GATE_CLOSED_Y) * frac
    } else if tick <= GATE_OPEN_TICK {
        GATE_LOCKED_Y
    } else if tick >= GATE_OPEN_TICK + GATE_OPEN_DURATION {
        GATE_OPEN_Y
    } else {
        let frac = ((tick - GATE_OPEN_TICK) as f64) / (GATE_OPEN_DURATION as f64);
        GATE_LOCKED_Y + (GATE_OPEN_Y - GATE_LOCKED_Y) * frac
    }
}

fn is_rubble_cleared(body: &RigidBody) -> bool {
    let pos = body.pose.translation;
    if !(6.8..=16.2).contains(&pos.x) {
        return false;
    }
    let coast_y = pos.y + body.linear_velocity.y.max(0.0) / 2.2;
    pos.y >= 5.25 || (pos.y >= 4.25 && coast_y >= 5.25)
}

fn is_rubble_pre_staged(index: usize, body: &RigidBody) -> bool {
    let y = body.pose.translation.y;
    match index {
        0 => y >= 2.05,
        1 => y >= 1.35,
        2 => y >= 2.10,
        _ => y >= 2.05,
    }
}

fn build_rescue_world(seed: u64) -> Result<(PhysicsWorld, ScenarioIds), PhysicsError> {
    let mut world = PhysicsWorld::new(Vec2::ZERO, DEFAULT_CELL_SIZE, SolverConfig::default())?;
    let mut rng = SplitMix64::new(seed);

    let wall_filter = CollisionFilter::new(LAYER_WALL, LAYER_RUBBLE.union(LAYER_DOZER));
    let gate_filter = CollisionFilter::new(LAYER_GATE, LAYER_RUBBLE.union(LAYER_DOZER));
    let zone_filter = CollisionFilter::new(LAYER_ZONE, LAYER_RUBBLE);
    let rubble_filter = CollisionFilter::new(
        LAYER_RUBBLE,
        LAYER_WALL.union(LAYER_GATE).union(LAYER_RUBBLE).union(LAYER_DOZER).union(LAYER_ZONE),
    );
    let dozer_filter = CollisionFilter::new(LAYER_DOZER, LAYER_WALL.union(LAYER_GATE).union(LAYER_RUBBLE));

    let wall_material = Material::new(0.65, 0.05, 0.0)?;
    let gate_material = Material::new(0.20, 0.05, 0.0)?;

    // Static concrete corridor walls (Box primitives) enclosing x in [0.0, 20.5], y in [-3.0, 3.0],
    // plus the north debris dump bay alcove x in [6.0, 17.0], y in [3.0, 9.4].
    let box_walls = [
        (Vec2::new(0.5, 3.5), Pose2::from_xy(-0.5, 0.0)), // West corridor wall (inner x = 0.0)
        (Vec2::new(10.75, 0.5), Pose2::from_xy(10.25, -3.5)), // South corridor wall (inner y = -3.0)
        (Vec2::new(3.25, 0.5), Pose2::from_xy(2.75, 3.5)), // North-west corridor wall (x <= 6.0)
        (Vec2::new(2.0, 0.5), Pose2::from_xy(19.0, 3.5)), // North-east corridor wall (x >= 17.0)
        (Vec2::new(0.5, 3.7), Pose2::from_xy(5.5, 6.7)),  // Dump bay west wall (inner x = 6.0)
        (Vec2::new(0.5, 3.7), Pose2::from_xy(17.5, 6.7)), // Dump bay east wall (inner x = 17.0)
        (Vec2::new(6.5, 0.5), Pose2::from_xy(11.5, 9.9)), // Dump bay north backstop (inner y = 9.4)
    ];
    for (half_extents, pose) in box_walls {
        world.spawn_body(
            RigidBodyDesc::static_body(Shape::box_half_extents(half_extents)?, pose)
                .with_material(wall_material)
                .with_filter(wall_filter)
                .with_user_data(TAG_WALL_BOX),
        )?;
    }

    // Static Segment walls: east corridor bulkhead and north dump-bay steel bumper rail.
    world.spawn_body(
        RigidBodyDesc::static_body(
            Shape::segment(Vec2::new(0.0, -3.0), Vec2::new(0.0, 3.0))?,
            Pose2::from_xy(20.5, 0.0),
        )
        .with_material(wall_material)
        .with_filter(wall_filter)
        .with_user_data(TAG_WALL_SEGMENT),
    )?;
    world.spawn_body(
        RigidBodyDesc::static_body(
            Shape::segment(Vec2::new(-5.5, 0.0), Vec2::new(5.5, 0.0))?,
            Pose2::from_xy(11.5, 9.2),
        )
        .with_material(wall_material)
        .with_filter(wall_filter)
        .with_user_data(TAG_WALL_SEGMENT),
    )?;

    // Sensor zones: chokepoint (initially occupied by rubble) and dump bay (destination).
    let chokepoint_sensor = world
        .spawn_body(
            RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(5.0, 2.25))?, Pose2::from_xy(11.5, 0.25))
                .with_filter(zone_filter)
                .with_user_data(TAG_SENSOR_CHOKEPOINT),
        )?
        .id;
    let dump_bay_sensor = world
        .spawn_body(
            RigidBodyDesc::sensor(Shape::box_half_extents(Vec2::new(5.2, 2.5))?, Pose2::from_xy(11.5, 6.7))
                .with_filter(zone_filter)
                .with_user_data(TAG_SENSOR_DUMP_BAY),
        )?
        .id;

    // Kinematic safety gate across the dump-bay mouth (retracts north behind backstop at tick 180).
    let gate = world
        .spawn_body(
            RigidBodyDesc::kinematic(
                Shape::box_half_extents(GATE_HALF_EXTENTS)?,
                Pose2::from_xy(GATE_X, GATE_CLOSED_Y),
            )
            .with_material(gate_material)
            .with_filter(gate_filter)
            .with_user_data(TAG_GATE),
        )?
        .id;

    // Dynamic rubble obstacles with seeded deterministic variation.
    let slab_material = Material::new(0.7, 0.05, 3.0)?;
    let boulder_material = Material::new(0.4, 0.2, 2.0)?;
    let beam_material = Material::new(0.6, 0.1, 2.5)?;

    let slab_a_pose = Pose2::from_xy_radians(
        8.5 + rng.range_f64(-0.14, 0.14),
        0.20 + rng.range_f64(-0.12, 0.12),
        0.18 + rng.range_f64(-0.08, 0.08),
    )?;
    let boulder_pose = Pose2::from_xy_radians(
        11.5 + rng.range_f64(-0.14, 0.14),
        0.05 + rng.range_f64(-0.12, 0.12),
        rng.range_f64(-0.50, 0.50),
    )?;
    let slab_b_pose = Pose2::from_xy_radians(
        11.5 + rng.range_f64(-0.12, 0.12),
        1.60 + rng.range_f64(-0.08, 0.08),
        -0.20 + rng.range_f64(-0.08, 0.08),
    )?;
    let beam_pose = Pose2::from_xy_radians(
        14.5 + rng.range_f64(-0.14, 0.14),
        0.15 + rng.range_f64(-0.12, 0.12),
        0.42 + rng.range_f64(-0.10, 0.10),
    )?;

    let slab_a = world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.75, 0.45))?, slab_a_pose)
                .with_material(slab_material)
                .with_damping(1.8, 2.2)
                .with_filter(rubble_filter)
                .with_user_data(TAG_RUBBLE_SLAB_A),
        )?
        .id;
    let boulder = world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::circle(0.55)?, boulder_pose)
                .with_material(boulder_material)
                .with_damping(1.4, 1.6)
                .with_filter(rubble_filter)
                .with_user_data(TAG_RUBBLE_BOULDER),
        )?
        .id;
    let slab_b = world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::box_half_extents(Vec2::new(0.65, 0.40))?, slab_b_pose)
                .with_material(slab_material)
                .with_damping(1.8, 2.2)
                .with_filter(rubble_filter)
                .with_user_data(TAG_RUBBLE_SLAB_B),
        )?
        .id;
    let beam = world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::capsule(Vec2::new(-0.70, 0.0), Vec2::new(0.70, 0.0), 0.28)?, beam_pose)
                .with_material(beam_material)
                .with_damping(1.8, 2.2)
                .with_filter(rubble_filter)
                .with_user_data(TAG_RUBBLE_BEAM),
        )?
        .id;

    // Force- and torque-driven heavy dynamic rescue dozer.
    let dozer_material = Material::new(0.65, 0.05, 14.0)?;
    let dozer = world
        .spawn_body(
            RigidBodyDesc::dynamic(Shape::box_half_extents(DOZER_HALF_EXTENTS)?, Pose2::from_xy(6.0, LANE_SOUTH_Y))
                .with_material(dozer_material)
                .with_damping(DOZER_LINEAR_DAMPING, DOZER_ANGULAR_DAMPING)
                .with_can_sleep(false)
                .with_filter(dozer_filter)
                .with_user_data(TAG_DOZER),
        )?
        .id;

    let ids = ScenarioIds {
        dozer,
        gate,
        chokepoint_sensor,
        dump_bay_sensor,
        rubble: [slab_a, boulder, slab_b, beam],
        initial_rubble_poses: [slab_a_pose, boulder_pose, slab_b_pose, beam_pose],
    };
    Ok((world, ids))
}

fn select_active_target(world: &PhysicsWorld, ids: &ScenarioIds) -> Option<BodyId> {
    let tick = world.tick();
    if tick < GATE_LOCK_START_TICK {
        for idx in [0, 1, 2, 3] {
            let id = ids.rubble[idx];
            if let Some(body) = world.body(id)
                && !is_rubble_pre_staged(idx, body)
            {
                return Some(id);
            }
        }
        None
    } else if tick < GATE_OPEN_TICK {
        None
    } else {
        for idx in [3, 1, 2, 0] {
            let id = ids.rubble[idx];
            if let Some(body) = world.body(id)
                && !is_rubble_cleared(body)
            {
                return Some(id);
            }
        }
        None
    }
}

/// Pure stateless rescue controller computed solely from live `PhysicsWorld` state so mid-run
/// snapshot restoration reproduces identical forces, torques, and kinematic gate motion.
fn step_rescue_controller(world: &mut PhysicsWorld, ids: &ScenarioIds) -> Result<bool, PhysicsError> {
    let tick = world.tick();
    let next_gate_y = gate_y_for_tick(tick + 1);
    world.set_kinematic_target(ids.gate, Pose2::from_xy(GATE_X, next_gate_y), DEFAULT_FIXED_DT)?;

    let dozer = *world.body(ids.dozer).ok_or(PhysicsError::UnknownBody { id: ids.dozer })?;
    let dozer_pos = dozer.pose.translation;
    let forward = Vec2::new(dozer.pose.rotation.cos(), dozer.pose.rotation.sin());

    // Dozer-mounted forward raycast proximity sensor scanning for rubble directly ahead.
    let nose = dozer_pos + forward * (DOZER_HALF_EXTENTS.x + 0.05);
    let proximity_ray = Ray::new(nose, forward)?;
    let proximity_filter = QueryFilter::solids(LAYER_RUBBLE).excluding(ids.dozer.to_collider_id());
    let proximity_hit =
        world.raycast_first(proximity_ray, 6.0, proximity_filter, InitialOverlapPolicy::ReportAtZero)?;
    let rubble_ahead = proximity_hit.is_some_and(|hit| hit.toi <= 3.0);

    let (v_desired, desired_heading) = if let Some(target_id) = select_active_target(world, ids) {
        let target = *world.body(target_id).ok_or(PhysicsError::UnknownBody { id: target_id })?;
        let target_pos = target.pose.translation;
        let dump_dest = Vec2::new(target_pos.x.clamp(8.4, 14.6), 8.8);
        let push_dir = (dump_dest - target_pos).try_normalize().unwrap_or(Vec2::Y);

        let stage_raw = target_pos - push_dir * 1.65;
        let stage = Vec2::new(stage_raw.x.clamp(7.2, 15.8), stage_raw.y.clamp(LANE_SOUTH_Y, 3.4));

        let rel = target_pos - dozer_pos;
        let along = rel.dot(push_dir);
        let lat_vec = rel - push_dir * along;
        let lateral = lat_vec.length();
        let heading_ok = forward.dot(push_dir) > 0.78;

        let close_shove = along > 0.60 && along < 2.25 && lateral < 0.85 && dozer_pos.y < target_pos.y - 0.50;
        let entry_shove = along > 0.75 && along < 3.40 && lateral < 0.42 && dozer_pos.y < target_pos.y - 0.70;

        // Keep the bulldozer blade facing `push_dir` while backing and aligning between lanes.
        let v_cmd = if heading_ok && (close_shove || entry_shove) {
            let push_speed = if rubble_ahead { DOZER_PROXIMITY_BOOST_SPEED } else { DOZER_PUSH_SPEED };
            clamp_vec_length(push_dir * push_speed + lat_vec * 4.8, DOZER_CRUISE_SPEED)
        } else if dozer_pos.y > target_pos.y - 0.55 && (dozer_pos.x - target_pos.x).abs() < 1.55 {
            let side_x =
                if dozer_pos.x >= 11.5 { (target_pos.x + 2.3).min(15.5) } else { (target_pos.x - 2.3).max(7.5) };
            let detour = Vec2::new(side_x, (target_pos.y - 1.8).clamp(LANE_SOUTH_Y, 2.5));
            let dir = (detour - dozer_pos).try_normalize().unwrap_or(Vec2::new(0.0, -1.0));
            dir * DOZER_CRUISE_SPEED
        } else if dozer_pos.y > stage.y + 0.55 && (dozer_pos.x - stage.x).abs() > 0.80 {
            let retreat_goal = Vec2::new(dozer_pos.x.clamp(7.2, 15.8), stage.y);
            let dir = (retreat_goal - dozer_pos).try_normalize().unwrap_or(Vec2::new(0.0, -1.0));
            dir * DOZER_CRUISE_SPEED
        } else {
            let to_stage = stage - dozer_pos;
            let dist = to_stage.length();
            let dir = to_stage.try_normalize().unwrap_or(push_dir);
            let speed = if dist < 0.75 && !heading_ok {
                (dist * 3.8).min(3.2)
            } else if dist < 0.9 {
                (dist * 6.5).clamp(4.0, DOZER_CRUISE_SPEED)
            } else {
                DOZER_CRUISE_SPEED
            };
            dir * speed
        };
        (v_cmd, push_dir)
    } else if tick < GATE_OPEN_TICK {
        let beam = *world.body(ids.rubble[3]).ok_or(PhysicsError::UnknownBody { id: ids.rubble[3] })?;
        let wait_x = beam.pose.translation.x.clamp(7.5, 15.5);
        let wait_y = (beam.pose.translation.y - 1.65).clamp(LANE_SOUTH_Y, 1.4);
        let wait_spot = Vec2::new(wait_x, wait_y);
        if dozer_pos.y > wait_spot.y + 0.55 && (dozer_pos.x - wait_spot.x).abs() > 0.80 {
            let retreat_goal = Vec2::new(dozer_pos.x.clamp(7.2, 15.8), wait_spot.y);
            let dir = (retreat_goal - dozer_pos).try_normalize().unwrap_or(Vec2::new(0.0, -1.0));
            (dir * DOZER_CRUISE_SPEED, Vec2::Y)
        } else {
            let to_wait = wait_spot - dozer_pos;
            let dist = to_wait.length();
            let speed = (dist * 4.2).min(DOZER_CRUISE_SPEED);
            let dir = to_wait.try_normalize().unwrap_or(Vec2::Y);
            (dir * speed, Vec2::Y)
        }
    } else if dozer_pos.y > LANE_SOUTH_Y + 0.55 && (dozer_pos.x - DOZER_PARK_POS.x).abs() > 0.75 {
        let retreat_goal = Vec2::new(dozer_pos.x.clamp(7.2, 15.8), LANE_SOUTH_Y);
        let dir = (retreat_goal - dozer_pos).try_normalize().unwrap_or(Vec2::new(0.0, -1.0));
        (dir * DOZER_CRUISE_SPEED, Vec2::Y)
    } else {
        let to_park = DOZER_PARK_POS - dozer_pos;
        let dist = to_park.length();
        let speed = (dist * 3.2).min(DOZER_CRUISE_SPEED);
        let dir = to_park.try_normalize().unwrap_or(Vec2::X);
        (dir * speed, Vec2::X)
    };

    let damping_ff = v_desired * (dozer.mass.mass * DOZER_LINEAR_DAMPING);
    let raw_force = (v_desired - dozer.linear_velocity) * 360.0 + damping_ff;
    let force = clamp_vec_length(raw_force, DOZER_MAX_FORCE);

    let sin_err = forward.perp_dot(desired_heading);
    let cos_err = forward.dot(desired_heading);
    let turn_err = if cos_err >= 0.0 {
        sin_err
    } else if sin_err >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let torque = (180.0 * turn_err - 28.0 * dozer.angular_velocity).clamp(-DOZER_MAX_TORQUE, DOZER_MAX_TORQUE);

    world.apply_force(ids.dozer, force)?;
    world.apply_torque(ids.dozer, torque)?;
    Ok(rubble_ahead)
}

fn corridor_sightline_query(world: &PhysicsWorld) -> Result<Option<RayHit>, PhysicsError> {
    let (ray, max_toi) = Ray::from_segment(Vec2::new(1.0, 0.0), Vec2::new(19.5, 0.0))?;
    let filter = QueryFilter::solids(LAYER_RUBBLE.union(LAYER_WALL).union(LAYER_GATE));
    world.raycast_first(ray, max_toi, filter, InitialOverlapPolicy::ReportAtZero)
}

fn corridor_convoy_sweep(world: &PhysicsWorld) -> Result<Option<SweepHit>, PhysicsError> {
    let convoy = Shape::circle(0.8)?;
    let filter = QueryFilter::solids(LAYER_RUBBLE.union(LAYER_WALL).union(LAYER_GATE));
    world.sweep_first(
        convoy,
        Pose2::from_xy(1.5, 0.0),
        Vec2::new(17.0, 0.0),
        filter,
        InitialOverlapPolicy::ReportAtZero,
    )
}

fn write_trace_rows(writer: &mut BufWriter<File>, world: &PhysicsWorld) -> std::io::Result<()> {
    let rows = world.format_trace_rows();
    if rows.is_empty() {
        return Ok(());
    }
    writer.write_all(rows.as_bytes())?;
    if !rows.ends_with('\n') {
        writer.write_all(b"\n")?;
    }
    Ok(())
}

fn verify_containment_and_finiteness(world: &PhysicsWorld, ids: &ScenarioIds, tick: u64) {
    for body in world.bodies() {
        assert!(body.pose.translation.is_finite(), "tick {tick}: body {:?} non-finite position", body.id);
        assert!(body.pose.rotation.is_valid(), "tick {tick}: body {:?} invalid rotation", body.id);
        assert!(body.linear_velocity.is_finite(), "tick {tick}: body {:?} non-finite linear velocity", body.id);
        assert!(body.angular_velocity.is_finite(), "tick {tick}: body {:?} non-finite angular velocity", body.id);
    }

    for id in [ids.dozer, ids.rubble[0], ids.rubble[1], ids.rubble[2], ids.rubble[3]] {
        let body = world.body(id).expect("dynamic scenario body must remain live");
        let pos = body.pose.translation;
        assert!(
            (0.0..=20.5).contains(&pos.x) && (-3.0..=9.5).contains(&pos.y),
            "tick {tick}: body {:?} (tag={}) tunneled outside outer corridor/alcove bounds: {:?}",
            id,
            body.user_data,
            pos
        );
        if pos.y > 3.15 {
            assert!(
                (5.9..=17.1).contains(&pos.x),
                "tick {tick}: body {:?} (tag={}) tunneled through alcove side walls: {:?}",
                id,
                body.user_data,
                pos
            );
        }
        if tick < GATE_OPEN_TICK {
            assert!(
                pos.y <= 3.15,
                "tick {tick}: body {:?} (tag={}) tunneled across closed kinematic gate: {:?}",
                id,
                body.user_data,
                pos
            );
        }
    }
}

fn verify_collision_events(
    events: &[CollisionEvent],
    active_contacts: &mut BTreeSet<(BodyId, BodyId)>,
    expected_active: usize,
    counts: &mut EventCounts,
    tick: u64,
) {
    let mut prev_pair: Option<(BodyId, BodyId)> = None;
    for ev in events {
        assert!(ev.a < ev.b, "tick {tick}: collision event pair not canonical (a < b): {:?}", (ev.a, ev.b));
        if let Some(prev) = prev_pair {
            assert!(prev < (ev.a, ev.b), "tick {tick}: collision events not strictly sorted");
        }
        prev_pair = Some((ev.a, ev.b));

        match ev.kind {
            CollisionEventKind::Started => {
                assert!(
                    active_contacts.insert((ev.a, ev.b)),
                    "tick {tick}: duplicate Started for active contact {:?}",
                    (ev.a, ev.b)
                );
                counts.collision_started += 1;
                assert!(ev.max_depth >= 0.0 && ev.max_depth.is_finite());
                assert!(ev.total_normal_impulse >= 0.0 && ev.total_normal_impulse.is_finite());
                assert!(ev.total_tangent_impulse >= 0.0 && ev.total_tangent_impulse.is_finite());
                assert!((ev.normal.length() - 1.0).abs() <= 1e-6);
                assert!(ev.point.is_finite());
            }
            CollisionEventKind::Persisted => {
                assert!(
                    active_contacts.contains(&(ev.a, ev.b)),
                    "tick {tick}: Persisted without prior Started for {:?}",
                    (ev.a, ev.b)
                );
                counts.collision_persisted += 1;
                assert!(ev.max_depth >= 0.0 && ev.max_depth.is_finite());
                assert!(ev.total_normal_impulse >= 0.0 && ev.total_normal_impulse.is_finite());
                assert!(ev.total_tangent_impulse >= 0.0 && ev.total_tangent_impulse.is_finite());
                assert!((ev.normal.length() - 1.0).abs() <= 1e-6);
                assert!(ev.point.is_finite());
            }
            CollisionEventKind::Ended => {
                assert!(
                    active_contacts.remove(&(ev.a, ev.b)),
                    "tick {tick}: Ended without active contact for {:?}",
                    (ev.a, ev.b)
                );
                counts.collision_ended += 1;
                assert_eq!(ev.max_depth.to_bits(), 0.0_f64.to_bits());
                assert_eq!(ev.total_normal_impulse.to_bits(), 0.0_f64.to_bits());
                assert_eq!(ev.total_tangent_impulse.to_bits(), 0.0_f64.to_bits());
                assert_eq!(ev.normal, Vec2::ZERO);
                assert_eq!(ev.point, Vec2::ZERO);
            }
        }
    }
    assert_eq!(active_contacts.len(), expected_active, "tick {tick}: active_contacts count mismatch");
}

fn verify_sensor_events(
    events: &[SensorEvent],
    active_sensors: &mut BTreeSet<(BodyId, BodyId)>,
    expected_active: usize,
    counts: &mut EventCounts,
    tick: u64,
) {
    let mut prev_pair: Option<(BodyId, BodyId)> = None;
    for ev in events {
        if let Some(prev) = prev_pair {
            assert!(prev < (ev.sensor, ev.other), "tick {tick}: sensor events not strictly sorted");
        }
        prev_pair = Some((ev.sensor, ev.other));

        match ev.kind {
            SensorEventKind::Entered => {
                assert!(
                    active_sensors.insert((ev.sensor, ev.other)),
                    "tick {tick}: duplicate Entered for sensor pair {:?}",
                    (ev.sensor, ev.other)
                );
                counts.sensor_entered += 1;
            }
            SensorEventKind::Persisted => {
                assert!(
                    active_sensors.contains(&(ev.sensor, ev.other)),
                    "tick {tick}: sensor Persisted without Entered for {:?}",
                    (ev.sensor, ev.other)
                );
                counts.sensor_persisted += 1;
            }
            SensorEventKind::Exited => {
                assert!(
                    active_sensors.remove(&(ev.sensor, ev.other)),
                    "tick {tick}: sensor Exited without active overlap for {:?}",
                    (ev.sensor, ev.other)
                );
                counts.sensor_exited += 1;
            }
        }
    }
    assert_eq!(active_sensors.len(), expected_active, "tick {tick}: active_sensors count mismatch");
}

fn capture_body_bits(world: &PhysicsWorld) -> Vec<BodyFinalBits> {
    world
        .bodies()
        .map(|b| BodyFinalBits {
            id: b.id,
            px: b.pose.translation.x.to_bits(),
            py: b.pose.translation.y.to_bits(),
            cos: b.pose.rotation.cos().to_bits(),
            sin: b.pose.rotation.sin().to_bits(),
            vx: b.linear_velocity.x.to_bits(),
            vy: b.linear_velocity.y.to_bits(),
            ang_vel: b.angular_velocity.to_bits(),
            sleeping: b.sleeping,
        })
        .collect()
}

fn is_rubble_tag(tag: u64) -> bool {
    (TAG_RUBBLE_SLAB_A..=TAG_RUBBLE_BEAM).contains(&tag)
}

fn run_simulation(seed: u64, trace_path: Option<&Path>) -> Result<RunResult, Box<dyn Error>> {
    let (mut world, ids) = build_rescue_world(seed)?;
    let mut trace_writer = if let Some(path) = trace_path {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)?;
        }
        let mut writer = BufWriter::new(File::create(path)?);
        writeln!(writer, "{TRACE_HEADER}")?;
        write_trace_rows(&mut writer, &world)?;
        Some(writer)
    } else {
        None
    };

    let initial_sightline_hit = corridor_sightline_query(&world)?;
    let initial_convoy_hit = corridor_convoy_sweep(&world)?;

    let mut digests = Vec::with_capacity((TOTAL_TICKS + 1) as usize);
    digests.push(world.digest());
    let mut reports = Vec::with_capacity(TOTAL_TICKS as usize);

    let mut active_contacts = BTreeSet::new();
    let mut active_sensors = BTreeSet::new();
    let mut event_counts = EventCounts::default();

    let mut chokepoint_occupants = BTreeSet::new();
    let mut chokepoint_entered_rubble = BTreeSet::new();
    let mut chokepoint_exited_rubble = BTreeSet::new();
    let mut dump_bay_occupants = BTreeSet::new();
    let mut dump_bay_entered_rubble = BTreeSet::new();

    let mut sightline_clear_tick = None;
    let mut corridor_clear_tick = None;
    let mut dozer_proximity_hits = 0_usize;
    let mut high_impulse_scrapes = 0_usize;
    let mut total_normal_impulse = 0.0_f64;
    let mut total_tangent_impulse = 0.0_f64;
    let mut dozer_rubble_contacts = 0_usize;
    let mut rubble_rubble_contacts = 0_usize;
    let mut gate_rubble_contacts = 0_usize;
    let mut max_rubble_abs_ang_vel = 0.0_f64;

    let mut snapshot_120: Option<PhysicsSnapshot> = None;
    let mut snapshot_250: Option<PhysicsSnapshot> = None;

    for step in 1..=TOTAL_TICKS {
        let saw_rubble = step_rescue_controller(&mut world, &ids)?;
        if saw_rubble {
            dozer_proximity_hits += 1;
        }
        let report = world.step_fixed()?;
        assert_eq!(report.tick, step);
        assert_eq!(world.tick(), step);

        if let Some(writer) = trace_writer.as_mut() {
            write_trace_rows(writer, &world)?;
        }

        verify_containment_and_finiteness(&world, &ids, step);
        verify_collision_events(
            &report.collision_events,
            &mut active_contacts,
            report.active_contacts,
            &mut event_counts,
            step,
        );
        verify_sensor_events(
            &report.sensor_events,
            &mut active_sensors,
            report.active_sensors,
            &mut event_counts,
            step,
        );

        for ev in &report.collision_events {
            total_normal_impulse += ev.total_normal_impulse;
            total_tangent_impulse += ev.total_tangent_impulse;
            if ev.total_normal_impulse > SCRAPE_IMPULSE_THRESHOLD {
                high_impulse_scrapes += 1;
            }
            if ev.kind != CollisionEventKind::Ended {
                let a_rubble = is_rubble_tag(ev.user_data_a);
                let b_rubble = is_rubble_tag(ev.user_data_b);
                if (ev.user_data_a == TAG_DOZER && b_rubble) || (ev.user_data_b == TAG_DOZER && a_rubble) {
                    dozer_rubble_contacts += 1;
                } else if a_rubble && b_rubble {
                    rubble_rubble_contacts += 1;
                } else if (ev.user_data_a == TAG_GATE && b_rubble) || (ev.user_data_b == TAG_GATE && a_rubble) {
                    gate_rubble_contacts += 1;
                }
            }
        }

        for ev in &report.sensor_events {
            if ev.sensor == ids.chokepoint_sensor {
                match ev.kind {
                    SensorEventKind::Entered => {
                        chokepoint_entered_rubble.insert(ev.other);
                        chokepoint_occupants.insert(ev.other);
                    }
                    SensorEventKind::Persisted => {}
                    SensorEventKind::Exited => {
                        chokepoint_exited_rubble.insert(ev.other);
                        chokepoint_occupants.remove(&ev.other);
                    }
                }
            } else if ev.sensor == ids.dump_bay_sensor {
                match ev.kind {
                    SensorEventKind::Entered => {
                        dump_bay_entered_rubble.insert(ev.other);
                        dump_bay_occupants.insert(ev.other);
                    }
                    SensorEventKind::Persisted => {}
                    SensorEventKind::Exited => {
                        dump_bay_occupants.remove(&ev.other);
                    }
                }
            }
        }

        if corridor_clear_tick.is_none()
            && chokepoint_entered_rubble.len() == RUBBLE_COUNT
            && chokepoint_occupants.is_empty()
        {
            corridor_clear_tick = Some(step);
        }

        if sightline_clear_tick.is_none() && corridor_sightline_query(&world)?.is_none() {
            sightline_clear_tick = Some(step);
        }

        for rubble_id in ids.rubble {
            let body = world.body(rubble_id).expect("rubble body must exist");
            max_rubble_abs_ang_vel = max_rubble_abs_ang_vel.max(body.angular_velocity.abs());
        }

        if step == SNAPSHOT_CUT_1 {
            let snap = world.snapshot();
            snap.validate()?;
            assert_eq!(snap.version, PHYSICS_SNAPSHOT_VERSION);
            snapshot_120 = Some(snap);
        }
        if step == SNAPSHOT_CUT_2 {
            let snap = world.snapshot();
            snap.validate()?;
            assert_eq!(snap.version, PHYSICS_SNAPSHOT_VERSION);
            snapshot_250 = Some(snap);
        }

        digests.push(world.digest());
        reports.push(report);
    }

    if let Some(mut writer) = trace_writer {
        writer.flush()?;
    }

    let final_sightline_hit = corridor_sightline_query(&world)?;
    let final_convoy_hit = corridor_convoy_sweep(&world)?;
    let final_rubble_poses = [
        world.body(ids.rubble[0]).expect("slab_a exists").pose,
        world.body(ids.rubble[1]).expect("boulder exists").pose,
        world.body(ids.rubble[2]).expect("slab_b exists").pose,
        world.body(ids.rubble[3]).expect("beam exists").pose,
    ];
    let final_bodies = capture_body_bits(&world);

    Ok(RunResult {
        seed,
        ids,
        initial_sightline_hit,
        final_sightline_hit,
        initial_convoy_hit,
        final_convoy_hit,
        sightline_clear_tick,
        corridor_clear_tick,
        chokepoint_entered_rubble,
        chokepoint_exited_rubble,
        dump_bay_entered_rubble,
        final_dump_bay_occupants: dump_bay_occupants,
        dozer_proximity_hits,
        high_impulse_scrapes,
        total_normal_impulse,
        total_tangent_impulse,
        dozer_rubble_contacts,
        rubble_rubble_contacts,
        gate_rubble_contacts,
        max_rubble_abs_ang_vel,
        final_rubble_poses,
        event_counts,
        digests,
        reports,
        final_bodies,
        snapshot_120: snapshot_120.expect("tick 120 snapshot captured"),
        snapshot_250: snapshot_250.expect("tick 250 snapshot captured"),
    })
}

fn verify_snapshot_restore_parity(
    reference: &RunResult,
    snapshot: &PhysicsSnapshot,
    cut_tick: u64,
    use_restore_method: bool,
) -> Result<(), PhysicsError> {
    assert_eq!(snapshot.tick, cut_tick);
    assert!(!snapshot.active_sensors.is_empty(), "cut tick {cut_tick}: expected non-empty active sensors");

    let mut restored = if use_restore_method {
        let mut scratch = PhysicsWorld::with_gravity(Vec2::new(0.0, -9.81))?;
        scratch.restore(snapshot.clone())?;
        scratch
    } else {
        PhysicsWorld::from_snapshot(snapshot.clone())?
    };

    assert_eq!(restored.tick(), cut_tick);
    assert_eq!(restored.digest(), reference.digests[cut_tick as usize]);
    assert_eq!(restored.snapshot(), *snapshot);

    let pre_active_contacts: BTreeSet<(BodyId, BodyId)> = snapshot.active_contacts.iter().copied().collect();
    let pre_active_sensors: BTreeSet<(BodyId, BodyId)> = snapshot.active_sensors.iter().copied().collect();

    let mut restored_counts = EventCounts::default();
    let mut ref_counts = EventCounts::default();

    for step in (cut_tick + 1)..=TOTAL_TICKS {
        let _ = step_rescue_controller(&mut restored, &reference.ids)?;
        let report = restored.step_fixed()?;
        let ref_report = &reference.reports[(step - 1) as usize];

        if step == cut_tick + 1 {
            for ev in &report.collision_events {
                if ev.kind == CollisionEventKind::Started {
                    assert!(
                        !pre_active_contacts.contains(&(ev.a, ev.b)),
                        "cut tick {cut_tick}: spurious re-fired CollisionEvent::Started for {:?}",
                        (ev.a, ev.b)
                    );
                }
            }
            for ev in &report.sensor_events {
                if ev.kind == SensorEventKind::Entered {
                    assert!(
                        !pre_active_sensors.contains(&(ev.sensor, ev.other)),
                        "cut tick {cut_tick}: spurious re-fired SensorEvent::Entered for {:?}",
                        (ev.sensor, ev.other)
                    );
                }
            }
        }

        assert_eq!(report, *ref_report, "cut tick {cut_tick} step {step}: StepReport diverged after restore");
        assert_eq!(
            restored.digest(),
            reference.digests[step as usize],
            "cut tick {cut_tick} step {step}: digest diverged after restore"
        );

        accumulate_report_counts(&report, &mut restored_counts);
        accumulate_report_counts(ref_report, &mut ref_counts);
    }

    assert_eq!(restored_counts, ref_counts, "cut tick {cut_tick}: restored event count totals diverged");
    let restored_final = capture_body_bits(&restored);
    assert_eq!(restored_final.len(), reference.final_bodies.len());
    for (lhs, rhs) in restored_final.iter().zip(&reference.final_bodies) {
        assert_eq!(lhs.id, rhs.id);
        assert_eq!(lhs.px, rhs.px, "cut tick {cut_tick}: body {:?} px bits diverged", lhs.id);
        assert_eq!(lhs.py, rhs.py, "cut tick {cut_tick}: body {:?} py bits diverged", lhs.id);
        assert_eq!(lhs.cos, rhs.cos, "cut tick {cut_tick}: body {:?} rot.cos bits diverged", lhs.id);
        assert_eq!(lhs.sin, rhs.sin, "cut tick {cut_tick}: body {:?} rot.sin bits diverged", lhs.id);
        assert_eq!(lhs.vx, rhs.vx, "cut tick {cut_tick}: body {:?} vx bits diverged", lhs.id);
        assert_eq!(lhs.vy, rhs.vy, "cut tick {cut_tick}: body {:?} vy bits diverged", lhs.id);
        assert_eq!(lhs.ang_vel, rhs.ang_vel, "cut tick {cut_tick}: body {:?} ang_vel bits diverged", lhs.id);
        assert_eq!(lhs.sleeping, rhs.sleeping, "cut tick {cut_tick}: body {:?} sleeping diverged", lhs.id);
    }
    Ok(())
}

fn accumulate_report_counts(report: &StepReport, counts: &mut EventCounts) {
    for ev in &report.collision_events {
        match ev.kind {
            CollisionEventKind::Started => counts.collision_started += 1,
            CollisionEventKind::Persisted => counts.collision_persisted += 1,
            CollisionEventKind::Ended => counts.collision_ended += 1,
        }
    }
    for ev in &report.sensor_events {
        match ev.kind {
            SensorEventKind::Entered => counts.sensor_entered += 1,
            SensorEventKind::Persisted => counts.sensor_persisted += 1,
            SensorEventKind::Exited => counts.sensor_exited += 1,
        }
    }
}

fn angle_diff_abs(a: f64, b: f64) -> f64 {
    let mut diff = (a - b) % std::f64::consts::TAU;
    if diff > std::f64::consts::PI {
        diff -= std::f64::consts::TAU;
    } else if diff < -std::f64::consts::PI {
        diff += std::f64::consts::TAU;
    }
    diff.abs()
}

fn verify_invariants(res: &RunResult) -> Result<(), PhysicsError> {
    let initial_hit = res.initial_sightline_hit.expect("corridor sightline must be blocked initially");
    assert_eq!(initial_hit.user_data, TAG_RUBBLE_SLAB_A);
    assert!(res.initial_convoy_hit.is_some(), "corridor convoy sweep must be blocked initially");
    assert!(res.final_sightline_hit.is_none(), "corridor sightline must be clear at tick {TOTAL_TICKS}");
    assert!(res.final_convoy_hit.is_none(), "corridor convoy sweep must be clear at tick {TOTAL_TICKS}");

    let sightline_tick = res.sightline_clear_tick.expect("corridor sightline must clear before tick 500");
    assert!(sightline_tick < TOTAL_TICKS);
    let clear_tick = res.corridor_clear_tick.expect("chokepoint sensor must clear before tick 500");
    assert!(clear_tick > GATE_OPEN_TICK && clear_tick < TOTAL_TICKS);

    assert_eq!(res.chokepoint_entered_rubble.len(), RUBBLE_COUNT);
    assert_eq!(res.chokepoint_exited_rubble.len(), RUBBLE_COUNT);
    assert_eq!(res.dump_bay_entered_rubble.len(), RUBBLE_COUNT);
    assert_eq!(res.final_dump_bay_occupants.len(), RUBBLE_COUNT);

    let mut rotated_count = 0_usize;
    for idx in 0..RUBBLE_COUNT {
        let initial = res.ids.initial_rubble_poses[idx];
        let final_pose = res.final_rubble_poses[idx];
        let displacement = (final_pose.translation - initial.translation).length();
        assert!(displacement >= 3.0, "rubble[{idx}] must translate cleanly into dump bay (moved {displacement:.3} m)");
        assert!(
            final_pose.translation.y >= 4.5,
            "rubble[{idx}] final y must rest inside dump bay: {:?}",
            final_pose.translation
        );
        if angle_diff_abs(final_pose.rotation.angle_radians(), initial.rotation.angle_radians()) > 0.02 {
            rotated_count += 1;
        }
    }
    assert!(rotated_count >= 2, "expected at least 2 rubble bodies to physically rotate (got {rotated_count})");
    assert!(res.max_rubble_abs_ang_vel > 0.1, "expected measurable rubble angular velocity");

    assert!(res.dozer_proximity_hits > 0, "dozer forward raycast must detect rubble ahead");
    assert!(res.event_counts.collision_started > 0);
    assert!(res.event_counts.collision_persisted > 0);
    assert!(res.event_counts.collision_ended > 0);
    assert!(res.total_normal_impulse > 0.0);
    assert!(res.total_tangent_impulse > 0.0);
    assert!(res.high_impulse_scrapes > 0, "expected high-impulse collision scrapes");
    assert!(res.dozer_rubble_contacts > 0, "expected dynamic dozer-vs-rubble collisions");
    assert!(res.rubble_rubble_contacts > 0, "expected dynamic rubble-vs-rubble collisions");
    assert!(res.gate_rubble_contacts > 0, "expected kinematic gate-vs-rubble collisions");

    verify_snapshot_restore_parity(res, &res.snapshot_120, SNAPSHOT_CUT_1, false)?;
    verify_snapshot_restore_parity(res, &res.snapshot_250, SNAPSHOT_CUT_2, true)?;
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let args = parse_cli_args().map_err(std::io::Error::other)?;
    let res = run_simulation(args.seed, args.dump_trace.as_deref())?;
    verify_invariants(&res)?;

    println!(
        "example=rescue_push seed={} ticks={TOTAL_TICKS} cleared={}/{} corridor_clear_tick={} \
         sightline_clear_tick={} scrapes={} proximity_hits={} collisions=(S:{},P:{},E:{}) \
         sensors=(In:{},P:{},Out:{}) digest={:016x} snapshot_parity=bit_exact",
        res.seed,
        res.final_dump_bay_occupants.len(),
        RUBBLE_COUNT,
        res.corridor_clear_tick.unwrap_or(0),
        res.sightline_clear_tick.unwrap_or(0),
        res.high_impulse_scrapes,
        res.dozer_proximity_hits,
        res.event_counts.collision_started,
        res.event_counts.collision_persisted,
        res.event_counts.collision_ended,
        res.event_counts.sensor_entered,
        res.event_counts.sensor_persisted,
        res.event_counts.sensor_exited,
        res.digests[TOTAL_TICKS as usize],
    );
    Ok(())
}
