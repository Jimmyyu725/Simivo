//! Demonstrate deterministic 120-step kinematic sweep-and-slide navigation through
//! a multi-corridor obstacle course and verify bit-exact replay determinism.
//!
//! Run: `cargo run -p simivo-physics --example corridor_sweep`

#![forbid(unsafe_code)]

use simivo_physics::{
    ColliderKind, CollisionFilter, CollisionWorld, InitialOverlapPolicy, LayerMask, PhysicsError, Pose2, QueryFilter,
    Rot2, Shape, SlideConfig, Vec2, slide_move,
};

const STEPS: u32 = 120;
const GATE_PERIOD: u32 = 48;
const GATE_1_PHASE_OFFSET: u32 = 28;
const GATE_2_PHASE_OFFSET: u32 = 24;

const TAG_CORRIDOR_WALL: u64 = 1;
const TAG_OBB_RAMP: u64 = 2;
const TAG_CIRCLE_PILLAR: u64 = 3;
const TAG_SLANTED_SEGMENT: u64 = 4;
const TAG_CAPSULE_BAFFLE: u64 = 5;
const TAG_EAST_SEGMENT: u64 = 6;
const TAG_GATE_1: u64 = 7;
const TAG_GATE_2: u64 = 8;
const TAG_SENSOR_ZONE: u64 = 9;
const TAG_MOVER: u64 = 10;

#[derive(Clone, Debug, PartialEq)]
struct RunSummary {
    final_pose: Pose2,
    world_digest: u64,
    total_moved: Vec2,
    sweep_hit_steps: usize,
    slide_hit_count: usize,
    sensor_overlap_steps: usize,
    hit_obb: bool,
    hit_circle: bool,
    hit_slanted_segment: bool,
    hit_capsule: bool,
    hit_gate_1: bool,
    hit_gate_2: bool,
    hit_east_segment: bool,
}

fn oscillating_gate_y(step: u32, phase_offset: u32) -> f64 {
    let phase = (step + phase_offset) % GATE_PERIOD;
    match phase {
        0..=23 => 2.4,
        24..=31 => 2.4 - f64::from(phase - 24) * 0.6,
        32..=39 => -2.4,
        _ => -2.4 + f64::from(phase - 40) * 0.6,
    }
}

fn run_corridor_simulation() -> Result<RunSummary, PhysicsError> {
    let layer_walls = LayerMask::single(0).expect("layer bit 0 is valid");
    let layer_barriers = LayerMask::single(1).expect("layer bit 1 is valid");
    let layer_movers = LayerMask::single(2).expect("layer bit 2 is valid");
    let layer_sensors = LayerMask::single(3).expect("layer bit 3 is valid");

    let wall_filter = CollisionFilter::new(layer_walls, layer_movers);
    let barrier_filter = CollisionFilter::new(layer_barriers, layer_movers);
    let mover_filter = CollisionFilter::new(layer_movers, layer_walls | layer_barriers | layer_sensors);
    let sensor_filter_cfg = CollisionFilter::new(layer_sensors, layer_movers);

    let mut world = CollisionWorld::with_default_cell_size();

    // Outer corridor walls (axis-aligned boxes on bottom, top, west; thin vertical segment on east).
    world.spawn(
        Shape::box_half_extents(Vec2::new(20.0, 0.5))?,
        Pose2::from_xy(18.0, -5.5),
        wall_filter,
        ColliderKind::Solid,
        TAG_CORRIDOR_WALL,
    )?;
    world.spawn(
        Shape::box_half_extents(Vec2::new(20.0, 0.5))?,
        Pose2::from_xy(18.0, 5.5),
        wall_filter,
        ColliderKind::Solid,
        TAG_CORRIDOR_WALL,
    )?;
    world.spawn(
        Shape::box_half_extents(Vec2::new(0.5, 5.0))?,
        Pose2::from_xy(-2.5, 0.0),
        wall_filter,
        ColliderKind::Solid,
        TAG_CORRIDOR_WALL,
    )?;
    let east_segment = world.spawn(
        Shape::segment(Vec2::new(0.0, -5.0), Vec2::new(0.0, 5.0))?,
        Pose2::from_xy(34.0, 0.0),
        wall_filter,
        ColliderKind::Solid,
        TAG_EAST_SEGMENT,
    )?;

    // Interior course: rotated OBB ramp, circular pillar, slanted thin segment, angled capsule, and sensor zone.
    let obb_ramp = world.spawn(
        Shape::box_half_extents(Vec2::new(3.5, 0.4))?,
        Pose2::new(Vec2::new(7.0, -0.8), Rot2::from_cos_sin(0.8, 0.6)?),
        wall_filter,
        ColliderKind::Solid,
        TAG_OBB_RAMP,
    )?;
    let circle_pillar = world.spawn(
        Shape::circle(1.1)?,
        Pose2::from_xy(13.5, 1.5),
        wall_filter,
        ColliderKind::Solid,
        TAG_CIRCLE_PILLAR,
    )?;
    let slanted_segment = world.spawn(
        Shape::segment(Vec2::ZERO, Vec2::new(6.0, -4.5))?,
        Pose2::from_xy(16.5, 5.0),
        wall_filter,
        ColliderKind::Solid,
        TAG_SLANTED_SEGMENT,
    )?;
    let capsule_baffle = world.spawn(
        Shape::capsule(Vec2::new(-1.2, -1.6), Vec2::new(1.2, 1.6), 0.5)?,
        Pose2::from_xy(26.0, -0.5),
        wall_filter,
        ColliderKind::Solid,
        TAG_CAPSULE_BAFFLE,
    )?;
    let sensor_zone = world.spawn(
        Shape::box_half_extents(Vec2::new(1.3, 2.5))?,
        Pose2::from_xy(29.2, 2.0),
        sensor_filter_cfg,
        ColliderKind::Sensor,
        TAG_SENSOR_ZONE,
    )?;

    // Two dynamic vertical barriers oscillating deterministically across the corridor.
    let gate_shape = Shape::box_half_extents(Vec2::new(0.4, 1.4))?;
    let gate_1 = world.spawn(
        gate_shape,
        Pose2::from_xy(15.8, oscillating_gate_y(0, GATE_1_PHASE_OFFSET)),
        barrier_filter,
        ColliderKind::Solid,
        TAG_GATE_1,
    )?;
    let gate_2 = world.spawn(
        gate_shape,
        Pose2::from_xy(31.5, oscillating_gate_y(0, GATE_2_PHASE_OFFSET)),
        barrier_filter,
        ColliderKind::Solid,
        TAG_GATE_2,
    )?;

    let mover_shape = Shape::circle(0.5)?;
    let mut mover_pose = Pose2::from_xy(1.0, -1.5);
    let mover_handle = world.spawn(mover_shape, mover_pose, mover_filter, ColliderKind::Solid, TAG_MOVER)?;

    let solid_filter = QueryFilter::solids(layer_walls | layer_barriers)
        .with_querier_layers(layer_movers)
        .excluding_handle(mover_handle);
    let sensor_query_filter = QueryFilter::sensors(layer_sensors).with_querier_layers(layer_movers);
    let slide_config = SlideConfig::default();

    let mut total_moved = Vec2::ZERO;
    let mut sweep_hit_steps = 0_usize;
    let mut slide_hit_count = 0_usize;
    let mut sensor_overlap_steps = 0_usize;
    let mut hit_obb = false;
    let mut hit_circle = false;
    let mut hit_slanted_segment = false;
    let mut hit_capsule = false;
    let mut hit_gate_1 = false;
    let mut hit_gate_2 = false;
    let mut hit_east_segment = false;

    for step in 0..STEPS {
        world.set_pose_handle(gate_1, Pose2::from_xy(15.8, oscillating_gate_y(step, GATE_1_PHASE_OFFSET)))?;
        world.set_pose_handle(gate_2, Pose2::from_xy(31.5, oscillating_gate_y(step, GATE_2_PHASE_OFFSET)))?;

        // Use fast steps at the end of the run to stress anti-tunneling against the thin east segment.
        let step_motion = if step < 112 { Vec2::new(0.45, 0.0) } else { Vec2::new(1.5, 0.0) };

        let sweep_hit = world.sweep_first(
            mover_shape,
            mover_pose,
            step_motion,
            solid_filter,
            InitialOverlapPolicy::ReportAtZero,
        )?;

        let mut record_hit = |id| {
            if id == obb_ramp.id {
                hit_obb = true;
            } else if id == circle_pillar.id {
                hit_circle = true;
            } else if id == slanted_segment.id {
                hit_slanted_segment = true;
            } else if id == capsule_baffle.id {
                hit_capsule = true;
            } else if id == gate_1.id {
                hit_gate_1 = true;
            } else if id == gate_2.id {
                hit_gate_2 = true;
            } else if id == east_segment.id {
                hit_east_segment = true;
            }
        };

        if let Some(hit) = sweep_hit {
            sweep_hit_steps += 1;
            assert!((0.0..=1.0).contains(&hit.toi), "step {step}: sweep toi out of [0, 1]: {}", hit.toi);
            assert!(hit.distance >= 0.0, "step {step}: negative sweep distance {}", hit.distance);
            if !hit.started_overlapping {
                assert!(
                    (hit.normal.length() - 1.0).abs() <= 1e-6,
                    "step {step}: sweep normal is not unit length: {:?}",
                    hit.normal
                );
            }
            record_hit(hit.collider);
        }

        let slide = slide_move(&world, mover_shape, mover_pose, step_motion, solid_filter, slide_config)?;
        if sweep_hit.is_none() {
            assert!(slide.hits.is_empty(), "step {step}: slide reported hits when sweep_first was clear");
            assert!(!slide.blocked, "step {step}: slide reported blocked in open space");
            assert!(
                (slide.moved - step_motion).length() <= 1e-9,
                "step {step}: open-space slide moved {:?}, expected {:?}",
                slide.moved,
                step_motion
            );
        } else {
            assert!(!slide.hits.is_empty(), "step {step}: sweep_first hit but slide_move reported no hits");
        }
        assert!(
            (slide.pose.translation - mover_pose.translation - slide.moved).length() <= 1e-9,
            "step {step}: slide.moved did not match pose translation delta"
        );
        for hit in &slide.hits {
            record_hit(hit.collider);
        }
        slide_hit_count += slide.hits.len();
        total_moved += slide.moved;

        if step == STEPS - 1 {
            assert!(slide.blocked, "final fast step into the east segment barrier must be blocked");
        }

        mover_pose = slide.pose;
        world.set_pose_handle(mover_handle, mover_pose)?;

        // Anti-tunneling bounds against outer corridor walls and thin segment barriers.
        assert!(
            (-1.5..=33.501).contains(&mover_pose.translation.x),
            "step {step}: mover tunneled past corridor X bounds: {:?}",
            mover_pose.translation
        );
        assert!(
            (-4.501..=4.501).contains(&mover_pose.translation.y),
            "step {step}: mover tunneled past corridor Y bounds: {:?}",
            mover_pose.translation
        );
        if (16.5..=22.5).contains(&mover_pose.translation.x) {
            let signed_dist = Vec2::new(-0.6, -0.8).dot(mover_pose.translation - Vec2::new(16.5, 5.0));
            assert!(
                signed_dist > 0.0,
                "step {step}: mover tunneled across slanted segment (signed_dist={signed_dist})"
            );
        }

        // Verify no solid penetration after sliding.
        for contact_hit in world.query_contacts(mover_shape, mover_pose, solid_filter)? {
            assert!(
                contact_hit.contact.depth <= 1e-3,
                "step {step}: mover penetrated collider {:?} with depth {}",
                contact_hit.collider,
                contact_hit.contact.depth
            );
        }

        // Verify non-blocking sensor zone detection along the corridor.
        let sensor_hits = world.query_shape(mover_shape, mover_pose, sensor_query_filter)?;
        if !sensor_hits.is_empty() {
            assert_eq!(sensor_hits.len(), 1);
            assert_eq!(sensor_hits[0].collider, sensor_zone.id);
            assert_eq!(sensor_hits[0].user_data, TAG_SENSOR_ZONE);
            sensor_overlap_steps += 1;
        }
    }

    Ok(RunSummary {
        final_pose: mover_pose,
        world_digest: world.digest(),
        total_moved,
        sweep_hit_steps,
        slide_hit_count,
        sensor_overlap_steps,
        hit_obb,
        hit_circle,
        hit_slanted_segment,
        hit_capsule,
        hit_gate_1,
        hit_gate_2,
        hit_east_segment,
    })
}

fn main() -> Result<(), PhysicsError> {
    let run_a = run_corridor_simulation()?;
    let run_b = run_corridor_simulation()?;

    assert!(run_a.hit_obb, "mover should slide along rotated OBB ramp");
    assert!(run_a.hit_circle, "mover should deflect around circular pillar");
    assert!(run_a.hit_slanted_segment, "mover should slide along slanted thin segment");
    assert!(run_a.hit_capsule, "mover should deflect around angled capsule baffle");
    assert!(run_a.hit_gate_1, "mover should interact with dynamic gate 1");
    assert!(run_a.hit_gate_2, "mover should interact with dynamic gate 2");
    assert!(run_a.hit_east_segment, "mover should stop against east end-cap segment");
    assert!(run_a.sensor_overlap_steps > 0, "mover should pass through corridor sensor zone");
    assert!(run_a.sweep_hit_steps > 0 && run_a.slide_hit_count >= run_a.sweep_hit_steps);
    assert!(
        (33.0..=33.501).contains(&run_a.final_pose.translation.x),
        "mover should reach the east segment barrier without tunneling: {:?}",
        run_a.final_pose.translation
    );
    assert!(
        (0.0..=4.501).contains(&run_a.final_pose.translation.y),
        "mover should finish in the upper east bay: {:?}",
        run_a.final_pose.translation
    );

    // Verify bit-exact replay determinism across independent CollisionWorld instances.
    assert_eq!(run_a.world_digest, run_b.world_digest);
    assert_eq!(run_a.final_pose, run_b.final_pose);
    assert_eq!(run_a.final_pose.translation.x.to_bits(), run_b.final_pose.translation.x.to_bits());
    assert_eq!(run_a.final_pose.translation.y.to_bits(), run_b.final_pose.translation.y.to_bits());
    assert_eq!(run_a.final_pose.rotation.cos().to_bits(), run_b.final_pose.rotation.cos().to_bits());
    assert_eq!(run_a.final_pose.rotation.sin().to_bits(), run_b.final_pose.rotation.sin().to_bits());
    assert_eq!(run_a, run_b);

    println!(
        "example=corridor_sweep steps={STEPS} final_pose=({:.6},{:.6}) total_moved=({:.6},{:.6}) \
         sweep_hit_steps={} slide_hits={} sensor_steps={} digest={:016x} replay_bit_exact=true",
        run_a.final_pose.translation.x,
        run_a.final_pose.translation.y,
        run_a.total_moved.x,
        run_a.total_moved.y,
        run_a.sweep_hit_steps,
        run_a.slide_hit_count,
        run_a.sensor_overlap_steps,
        run_a.world_digest,
    );

    Ok(())
}
