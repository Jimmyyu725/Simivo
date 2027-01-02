//! Demonstrate generic multi-layer collision queries, line-of-sight occlusion,
//! and generational handle validation in `simivo-physics`.
//!
//! Run: `cargo run -p simivo-physics --example collision_queries`

#![forbid(unsafe_code)]

use simivo_physics::{
    ColliderKind, CollisionFilter, CollisionWorld, InitialOverlapPolicy, LayerMask, PhysicsError, Pose2, QueryFilter,
    Ray, Shape, Vec2,
};

const EPS: f64 = 1e-9;

const TAG_QUERY_BODY: u64 = 100;
const TAG_TRIGGER_ZONE: u64 = 200;
const TAG_TARGET_BODY: u64 = 300;
const TAG_BACKSTOP_WALL: u64 = 400;
const TAG_DYNAMIC_OCCLUDER: u64 = 500;
const TAG_REUSED_SLOT: u64 = 600;
const TAG_POST_RESET_WALL: u64 = 700;

fn assert_near(actual: f64, expected: f64, label: &str) {
    assert!((actual - expected).abs() <= EPS, "{label}: actual={actual}, expected={expected}");
}

fn assert_vec_near(actual: Vec2, expected: Vec2, label: &str) {
    assert!((actual - expected).length() <= EPS, "{label}: actual={actual:?}, expected={expected:?}");
}

fn main() -> Result<(), PhysicsError> {
    let layer_walls = LayerMask::single(0).expect("layer bit 0 is valid");
    let layer_bodies = LayerMask::single(1).expect("layer bit 1 is valid");
    let layer_triggers = LayerMask::single(2).expect("layer bit 2 is valid");
    assert!(LayerMask::single(64).is_none());

    let mut world = CollisionWorld::with_default_cell_size();
    assert_eq!(world.world_generation(), 1);

    let body_filter = CollisionFilter::new(layer_bodies, layer_walls | layer_bodies | layer_triggers);
    let wall_filter = CollisionFilter::new(layer_walls, layer_bodies);
    let trigger_filter = CollisionFilter::new(layer_triggers, layer_bodies);

    // Spawn generic bodies, a static wall, and a non-blocking sensor volume along y = 0.
    let body_a =
        world.spawn(Shape::circle(1.0)?, Pose2::from_xy(0.0, 0.0), body_filter, ColliderKind::Solid, TAG_QUERY_BODY)?;
    let trigger_zone = world.spawn(
        Shape::box_half_extents(Vec2::new(1.5, 3.0))?,
        Pose2::from_xy(6.0, 0.0),
        trigger_filter,
        ColliderKind::Sensor,
        TAG_TRIGGER_ZONE,
    )?;
    let target_body = world.spawn(
        Shape::circle(1.0)?,
        Pose2::from_xy(14.0, 0.0),
        body_filter,
        ColliderKind::Solid,
        TAG_TARGET_BODY,
    )?;
    let backstop_wall = world.spawn(
        Shape::rect(1.0, 8.0)?,
        Pose2::from_xy(18.5, 0.0),
        wall_filter,
        ColliderKind::Solid,
        TAG_BACKSTOP_WALL,
    )?;
    assert_eq!(world.len(), 4);

    // 1. Solid vs Sensor and asymmetric vs symmetric filtering on point queries.
    let sensor_center = Vec2::new(6.0, 0.0);
    assert!(world.query_point(sensor_center, QueryFilter::solids(LayerMask::ALL))?.is_empty());

    let sensor_asym = world.query_point(sensor_center, QueryFilter::sensors(layer_triggers))?;
    assert_eq!(sensor_asym.len(), 1);
    assert_eq!(sensor_asym[0].collider, trigger_zone.id);
    assert_eq!(sensor_asym[0].user_data, TAG_TRIGGER_ZONE);

    let sensor_sym_body =
        world.query_point(sensor_center, QueryFilter::sensors(layer_triggers).with_querier_layers(layer_bodies))?;
    assert_eq!(sensor_sym_body, sensor_asym);

    let sensor_sym_wall =
        world.query_point(sensor_center, QueryFilter::sensors(layer_triggers).with_querier_layers(layer_walls))?;
    assert!(sensor_sym_wall.is_empty());

    // 2. Raycast filtering, initial overlap policy, and handle self-exclusion.
    let (full_ray, full_dist) = Ray::from_segment(Vec2::new(0.0, 0.0), Vec2::new(20.0, 0.0))?;
    assert_near(full_dist, 20.0, "full ray length");
    assert_vec_near(full_ray.dir(), Vec2::X, "full ray direction");

    let self_overlap = world
        .raycast_first(full_ray, full_dist, QueryFilter::solids(layer_bodies), InitialOverlapPolicy::ReportAtZero)?
        .expect("origin overlaps body_a");
    assert_eq!(self_overlap.collider, body_a.id);
    assert!(self_overlap.started_overlapping);
    assert_eq!(self_overlap.toi.to_bits(), 0.0_f64.to_bits());
    assert_eq!(self_overlap.point, full_ray.origin());
    assert_eq!(self_overlap.normal, Vec2::ZERO);

    let ignore_overlap = world
        .raycast_first(full_ray, full_dist, QueryFilter::solids(layer_bodies), InitialOverlapPolicy::Ignore)?
        .expect("target_body should be hit when ignoring initial overlap");
    assert_eq!(ignore_overlap.collider, target_body.id);
    assert!(!ignore_overlap.started_overlapping);
    assert_near(ignore_overlap.toi, 13.0, "target_body toi");

    // Symmetric vs asymmetric wall raycast (backstop_wall interacts with layer_bodies, not layer_walls).
    let wall_asym = world
        .raycast_first(full_ray, full_dist, QueryFilter::solids(layer_walls), InitialOverlapPolicy::ReportAtZero)?
        .expect("asymmetric wall filter should hit backstop_wall");
    assert_eq!(wall_asym.collider, backstop_wall.id);
    assert_near(wall_asym.toi, 18.0, "backstop_wall toi");

    let wall_sym_body = world.raycast_first(
        full_ray,
        full_dist,
        QueryFilter::solids(layer_walls).with_querier_layers(layer_bodies),
        InitialOverlapPolicy::ReportAtZero,
    )?;
    assert_eq!(wall_sym_body, Some(wall_asym));

    let wall_sym_wall = world.raycast_first(
        full_ray,
        full_dist,
        QueryFilter::solids(layer_walls).with_querier_layers(layer_walls),
        InitialOverlapPolicy::ReportAtZero,
    )?;
    assert!(wall_sym_wall.is_none());

    let solid_all_filter = QueryFilter::solids(layer_walls | layer_bodies).excluding_handle(body_a);
    let all_kinds_filter = QueryFilter::with_mask(layer_walls | layer_bodies | layer_triggers).excluding_handle(body_a);

    let baseline_solids =
        world.raycast_all(full_ray, full_dist, solid_all_filter, InitialOverlapPolicy::ReportAtZero)?;
    assert_eq!(baseline_solids.len(), 2);
    assert_eq!(baseline_solids[0].collider, target_body.id);
    assert_eq!(baseline_solids[1].collider, backstop_wall.id);
    assert_near(baseline_solids[0].toi, 13.0, "baseline solid[0] toi");
    assert_near(baseline_solids[1].toi, 18.0, "baseline solid[1] toi");
    assert_eq!(
        world.raycast_first(full_ray, full_dist, solid_all_filter, InitialOverlapPolicy::ReportAtZero)?,
        baseline_solids.first().copied()
    );

    let baseline_all = world.raycast_all(full_ray, full_dist, all_kinds_filter, InitialOverlapPolicy::ReportAtZero)?;
    assert_eq!(baseline_all.len(), 3);
    assert_eq!(baseline_all[0].collider, trigger_zone.id);
    assert_eq!(baseline_all[1].collider, target_body.id);
    assert_eq!(baseline_all[2].collider, backstop_wall.id);
    assert_near(baseline_all[0].toi, 4.5, "trigger_zone toi");

    let sensor_ray_hit = world
        .raycast_first(full_ray, full_dist, QueryFilter::sensors(layer_triggers), InitialOverlapPolicy::ReportAtZero)?
        .expect("sensor-only ray should hit trigger_zone");
    assert_eq!(sensor_ray_hit, baseline_all[0]);

    // 3. Dynamic line-of-sight occlusion lifecycle via generational ColliderHandle.
    let (sight_ray, sight_dist) = Ray::from_segment(Vec2::new(0.0, 0.0), Vec2::new(14.0, 0.0))?;
    let los_wall_filter = QueryFilter::solids(layer_walls).with_querier_layers(layer_bodies);
    assert!(world.raycast_first(sight_ray, sight_dist, los_wall_filter, InitialOverlapPolicy::ReportAtZero)?.is_none());

    let occluder = world.spawn(
        Shape::rect(2.0, 6.0)?,
        Pose2::from_xy(10.0, 0.0),
        wall_filter,
        ColliderKind::Solid,
        TAG_DYNAMIC_OCCLUDER,
    )?;
    assert!(world.is_handle_valid(occluder));

    let occluded_hit = world
        .raycast_first(sight_ray, sight_dist, los_wall_filter, InitialOverlapPolicy::ReportAtZero)?
        .expect("inserted occluder should block line of sight");
    assert_eq!(occluded_hit.collider, occluder.id);
    assert_eq!(occluded_hit.user_data, TAG_DYNAMIC_OCCLUDER);
    assert!(!occluded_hit.started_overlapping);
    assert_near(occluded_hit.toi, 9.0, "occluder initial toi");
    assert_vec_near(occluded_hit.point, Vec2::new(9.0, 0.0), "occluder hit point");
    assert_vec_near(occluded_hit.normal, Vec2::new(-1.0, 0.0), "occluder hit normal");

    let occluded_all = world.raycast_all(full_ray, full_dist, solid_all_filter, InitialOverlapPolicy::ReportAtZero)?;
    assert_eq!(occluded_all.len(), 3);
    assert_eq!(occluded_all[0].collider, occluder.id);
    assert_eq!(occluded_all[1].collider, target_body.id);
    assert_eq!(occluded_all[2].collider, backstop_wall.id);
    assert_eq!(
        world.raycast_first(full_ray, full_dist, solid_all_filter, InitialOverlapPolicy::ReportAtZero)?,
        occluded_all.first().copied()
    );

    // Move occluder out of the corridor, then back at a new X coordinate.
    world.set_pose_handle(occluder, Pose2::from_xy(10.0, 8.0))?;
    assert!(world.raycast_first(sight_ray, sight_dist, los_wall_filter, InitialOverlapPolicy::ReportAtZero)?.is_none());

    world.set_pose_handle(occluder, Pose2::from_xy(11.0, 0.0))?;
    let moved_hit = world
        .raycast_first(sight_ray, sight_dist, los_wall_filter, InitialOverlapPolicy::ReportAtZero)?
        .expect("moved occluder should block line of sight again");
    assert_eq!(moved_hit.collider, occluder.id);
    assert_near(moved_hit.toi, 10.0, "moved occluder toi");

    // Disable and re-enable the occluder.
    world.set_enabled_handle(occluder, false)?;
    assert!(!world.get_handle(occluder)?.enabled);
    assert!(world.raycast_first(sight_ray, sight_dist, los_wall_filter, InitialOverlapPolicy::ReportAtZero)?.is_none());

    world.set_enabled_handle(occluder, true)?;
    assert!(world.get_handle(occluder)?.enabled);
    let reenabled_hit = world
        .raycast_first(sight_ray, sight_dist, los_wall_filter, InitialOverlapPolicy::ReportAtZero)?
        .expect("re-enabled occluder should block line of sight");
    assert_eq!(reenabled_hit.collider, occluder.id);
    assert_near(reenabled_hit.toi, 10.0, "re-enabled occluder toi");

    // Despawn occluder and verify stale handle rejection even after slot reuse.
    let removed = world.despawn(occluder)?;
    assert_eq!(removed.id, occluder.id);
    assert_eq!(removed.user_data, TAG_DYNAMIC_OCCLUDER);
    assert!(world.raycast_first(sight_ray, sight_dist, los_wall_filter, InitialOverlapPolicy::ReportAtZero)?.is_none());

    assert!(!world.is_handle_valid(occluder));
    assert_eq!(world.get_handle(occluder), Err(PhysicsError::StaleHandle { handle: occluder }));
    assert_eq!(
        world.set_pose_handle(occluder, Pose2::from_xy(10.0, 0.0)),
        Err(PhysicsError::StaleHandle { handle: occluder })
    );
    assert_eq!(world.set_enabled_handle(occluder, true), Err(PhysicsError::StaleHandle { handle: occluder }));
    assert_eq!(world.despawn(occluder), Err(PhysicsError::StaleHandle { handle: occluder }));

    let replacement = world.spawn(
        Shape::circle(0.5)?,
        Pose2::from_xy(10.0, 0.0),
        wall_filter,
        ColliderKind::Solid,
        TAG_REUSED_SLOT,
    )?;
    assert_eq!(replacement.world_generation, occluder.world_generation);
    assert_eq!(replacement.id.index(), occluder.id.index());
    assert!(replacement.id.generation() > occluder.id.generation());
    assert_eq!(
        world.set_pose_handle(occluder, Pose2::from_xy(50.0, 0.0)),
        Err(PhysicsError::StaleHandle { handle: occluder })
    );
    assert_eq!(world.get_handle(replacement)?.pose, Pose2::from_xy(10.0, 0.0));

    let stale_excl_hit = world
        .raycast_first(
            sight_ray,
            sight_dist,
            los_wall_filter.excluding_handle(occluder),
            InitialOverlapPolicy::ReportAtZero,
        )?
        .expect("stale handle must not exclude newly spawned collider in reused slot");
    assert_eq!(stale_excl_hit.collider, replacement.id);
    assert_near(stale_excl_hit.toi, 9.5, "replacement toi");
    assert!(
        world
            .raycast_first(
                sight_ray,
                sight_dist,
                los_wall_filter.excluding_handle(replacement),
                InitialOverlapPolicy::ReportAtZero,
            )?
            .is_none()
    );

    // 4. Reset world generation and verify cross-reset stale handle rejection.
    let pre_reset_digest = world.digest();
    let post_reset_gen = world.reset()?;
    assert_eq!(post_reset_gen, 2);
    assert_eq!(world.world_generation(), 2);
    assert!(world.is_empty());

    for stale in [body_a, trigger_zone, target_body, backstop_wall, replacement] {
        assert!(!world.is_handle_valid(stale));
        assert_eq!(world.get_handle(stale), Err(PhysicsError::StaleHandle { handle: stale }));
        assert_eq!(world.set_enabled_handle(stale, false), Err(PhysicsError::StaleHandle { handle: stale }));
        assert_eq!(world.despawn(stale), Err(PhysicsError::StaleHandle { handle: stale }));
    }

    let post_reset_wall = world.spawn(
        Shape::rect(2.0, 4.0)?,
        Pose2::from_xy(5.0, 0.0),
        wall_filter,
        ColliderKind::Solid,
        TAG_POST_RESET_WALL,
    )?;
    assert_eq!(post_reset_wall.world_generation, 2);
    assert!(world.is_handle_valid(post_reset_wall));
    assert_eq!(world.get_handle(body_a), Err(PhysicsError::StaleHandle { handle: body_a }));

    let post_reset_hit = world
        .raycast_first(
            sight_ray,
            sight_dist,
            los_wall_filter.excluding_handle(body_a),
            InitialOverlapPolicy::ReportAtZero,
        )?
        .expect("prior-generation handle must not exclude post-reset collider");
    assert_eq!(post_reset_hit.collider, post_reset_wall.id);
    assert_near(post_reset_hit.toi, 4.0, "post-reset wall toi");
    assert!(
        world
            .raycast_first(
                sight_ray,
                sight_dist,
                los_wall_filter.excluding_handle(post_reset_wall),
                InitialOverlapPolicy::ReportAtZero,
            )?
            .is_none()
    );

    println!(
        "example=collision_queries baseline_solids={} baseline_all={} occluded_all={} \
         slot_reused_gen={}->{} pre_reset_digest={pre_reset_digest:016x} post_reset_gen={post_reset_gen} \
         stale_checks=passed",
        baseline_solids.len(),
        baseline_all.len(),
        occluded_all.len(),
        occluder.id.generation(),
        replacement.id.generation(),
    );

    Ok(())
}
