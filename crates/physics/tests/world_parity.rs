use simivo_physics::{
    Aabb, Collider, ColliderHandle, ColliderId, ColliderKind, CollisionFilter, CollisionWorld, Contact, ContactHit,
    ContactPair, InitialOverlapPolicy, LayerMask, OverlapHit, PhysicsError, Pose2, QueryFilter, Ray, RayHit, Rot2,
    Shape, SweepHit, Vec2, cmp_ray_hits, cmp_sweep_hits, contact, contains_point, overlaps, raycast_shape, sweep_shape,
};

#[derive(Clone, Copy)]
struct XorShift64(u64);

impl XorShift64 {
    fn new(seed: u64) -> Self {
        Self(if seed == 0 { 0x9e37_79b9_7f4a_7c15 } else { seed })
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn next_unit_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) * (1.0 / ((1_u64 << 53) as f64))
    }

    fn range_f64(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next_unit_f64()
    }

    fn range_usize(&mut self, upper: usize) -> usize {
        (self.next_u64() as usize) % upper
    }

    fn chance(&mut self, num: u64, den: u64) -> bool {
        (self.next_u64() % den) < num
    }

    fn shuffle<T>(&mut self, slice: &mut [T]) {
        for i in (1..slice.len()).rev() {
            let j = self.range_usize(i + 1);
            slice.swap(i, j);
        }
    }
}

fn canonical_f64(value: f64) -> f64 {
    if value == 0.0 { 0.0 } else { value }
}

fn oracle_aabb_overlaps(aabb: Aabb, collider: &Collider) -> bool {
    let diff = aabb.max - aabb.min;
    let sum = aabb.min + aabb.max;
    let half = Vec2::new(
        if diff.x.is_finite() { diff.x * 0.5 } else { aabb.max.x * 0.5 - aabb.min.x * 0.5 },
        if diff.y.is_finite() { diff.y * 0.5 } else { aabb.max.y * 0.5 - aabb.min.y * 0.5 },
    );
    let center = Vec2::new(
        if sum.x.is_finite() { sum.x * 0.5 } else { aabb.min.x * 0.5 + aabb.max.x * 0.5 },
        if sum.y.is_finite() { sum.y * 0.5 } else { aabb.min.y * 0.5 + aabb.max.y * 0.5 },
    );
    if half.x > 0.0 && half.y > 0.0 {
        overlaps(Shape::Box { half_extents: half }, Pose2::from_translation(center), collider.shape, collider.pose)
    } else if aabb.min == aabb.max {
        contains_point(collider.shape, collider.pose, aabb.min)
    } else {
        overlaps(Shape::Segment { a: aabb.min, b: aabb.max }, Pose2::IDENTITY, collider.shape, collider.pose)
    }
}

fn oracle_query_point(world: &CollisionWorld, point: Vec2, filter: QueryFilter) -> Vec<OverlapHit> {
    let world_gen = world.world_generation();
    let mut hits = Vec::new();
    for collider in world.iter() {
        if filter.matches_in_world(world_gen, collider) && contains_point(collider.shape, collider.pose, point) {
            hits.push(OverlapHit { collider: collider.id, user_data: collider.user_data });
        }
    }
    hits.sort_by_key(|hit| hit.collider);
    hits
}

fn oracle_query_aabb(world: &CollisionWorld, aabb: Aabb, filter: QueryFilter) -> Vec<OverlapHit> {
    let world_gen = world.world_generation();
    let mut hits = Vec::new();
    for collider in world.iter() {
        if filter.matches_in_world(world_gen, collider) && oracle_aabb_overlaps(aabb, collider) {
            hits.push(OverlapHit { collider: collider.id, user_data: collider.user_data });
        }
    }
    hits.sort_by_key(|hit| hit.collider);
    hits
}

fn oracle_query_shape(world: &CollisionWorld, shape: Shape, pose: Pose2, filter: QueryFilter) -> Vec<OverlapHit> {
    let world_gen = world.world_generation();
    let mut hits = Vec::new();
    for collider in world.iter() {
        if filter.matches_in_world(world_gen, collider) && overlaps(shape, pose, collider.shape, collider.pose) {
            hits.push(OverlapHit { collider: collider.id, user_data: collider.user_data });
        }
    }
    hits.sort_by_key(|hit| hit.collider);
    hits
}

fn oracle_query_contacts(world: &CollisionWorld, shape: Shape, pose: Pose2, filter: QueryFilter) -> Vec<ContactHit> {
    let world_gen = world.world_generation();
    let mut hits = Vec::new();
    for collider in world.iter() {
        if !filter.matches_in_world(world_gen, collider) {
            continue;
        }
        if let Some(hit_contact) = contact(shape, pose, collider.shape, collider.pose) {
            hits.push(ContactHit { collider: collider.id, user_data: collider.user_data, contact: hit_contact });
        }
    }
    hits.sort_by_key(|hit| hit.collider);
    hits
}

fn oracle_overlapping_pairs(world: &CollisionWorld, include_sensors: bool) -> Vec<ContactPair> {
    let all: Vec<&Collider> = world.iter().collect();
    let mut pairs = Vec::new();
    for (i, a) in all.iter().enumerate() {
        if !a.enabled || (!include_sensors && a.kind == ColliderKind::Sensor) {
            continue;
        }
        for b in &all[(i + 1)..] {
            if !b.enabled || (!include_sensors && b.kind == ColliderKind::Sensor) {
                continue;
            }
            if !a.filter.interacts_with(b.filter) {
                continue;
            }
            if let Some(hit_contact) = contact(a.shape, a.pose, b.shape, b.pose) {
                pairs.push(ContactPair { a: a.id, b: b.id, contact: hit_contact });
            }
        }
    }
    pairs.sort_by_key(|pair| (pair.a, pair.b));
    pairs
}

fn oracle_raycast_all(
    world: &CollisionWorld,
    ray: Ray,
    max_toi: f64,
    filter: QueryFilter,
    overlap: InitialOverlapPolicy,
) -> Vec<RayHit> {
    let world_gen = world.world_generation();
    let mut hits = Vec::new();
    for collider in world.iter() {
        if !filter.matches_in_world(world_gen, collider) {
            continue;
        }
        if let Some(hit) = raycast_shape(ray, max_toi, collider.shape, collider.pose, overlap) {
            hits.push(RayHit {
                collider: collider.id,
                user_data: collider.user_data,
                toi: canonical_f64(hit.toi),
                point: hit.point,
                normal: hit.normal,
                started_overlapping: hit.started_overlapping,
            });
        }
    }
    hits.sort_by(cmp_ray_hits);
    hits
}

fn oracle_sweep_all(
    world: &CollisionWorld,
    shape: Shape,
    pose: Pose2,
    motion: Vec2,
    filter: QueryFilter,
    overlap: InitialOverlapPolicy,
) -> Vec<SweepHit> {
    let world_gen = world.world_generation();
    let mut hits = Vec::new();
    for collider in world.iter() {
        if !filter.matches_in_world(world_gen, collider) {
            continue;
        }
        if let Some(hit) = sweep_shape(shape, pose, motion, collider.shape, collider.pose, overlap) {
            hits.push(SweepHit {
                collider: collider.id,
                user_data: collider.user_data,
                toi: canonical_f64(hit.toi),
                distance: hit.distance,
                point: hit.point,
                normal: hit.normal,
                started_overlapping: hit.started_overlapping,
            });
        }
    }
    hits.sort_by(cmp_sweep_hits);
    hits
}

fn assert_vec2_bits_eq(actual: Vec2, expected: Vec2, ctx: &str) {
    assert_eq!(actual.x.to_bits(), expected.x.to_bits(), "{ctx}: x mismatch ({actual:?} vs {expected:?})");
    assert_eq!(actual.y.to_bits(), expected.y.to_bits(), "{ctx}: y mismatch ({actual:?} vs {expected:?})");
}

fn assert_contact_bits_eq(actual: &Contact, expected: &Contact, ctx: &str) {
    assert_vec2_bits_eq(actual.point, expected.point, ctx);
    assert_vec2_bits_eq(actual.normal, expected.normal, ctx);
    assert_eq!(
        actual.depth.to_bits(),
        expected.depth.to_bits(),
        "{ctx}: depth mismatch ({} vs {})",
        actual.depth,
        expected.depth
    );
}

fn assert_contact_hits_bits_eq(actual: &[ContactHit], expected: &[ContactHit], ctx: &str) {
    assert_eq!(actual.len(), expected.len(), "{ctx}: contact hit count mismatch");
    for (idx, (a, e)) in actual.iter().zip(expected.iter()).enumerate() {
        assert_eq!(a.collider, e.collider, "{ctx}[{idx}]: collider mismatch");
        assert_eq!(a.user_data, e.user_data, "{ctx}[{idx}]: user_data mismatch");
        assert_contact_bits_eq(&a.contact, &e.contact, ctx);
    }
}

fn assert_contact_pairs_bits_eq(actual: &[ContactPair], expected: &[ContactPair], ctx: &str) {
    assert_eq!(actual.len(), expected.len(), "{ctx}: contact pair count mismatch");
    for (idx, (a, e)) in actual.iter().zip(expected.iter()).enumerate() {
        assert_eq!((a.a, a.b), (e.a, e.b), "{ctx}[{idx}]: pair id mismatch");
        assert_contact_bits_eq(&a.contact, &e.contact, ctx);
    }
}

fn assert_ray_hit_bits_eq(actual: &RayHit, expected: &RayHit, ctx: &str) {
    assert_eq!(actual.collider, expected.collider, "{ctx}: ray collider mismatch");
    assert_eq!(actual.user_data, expected.user_data, "{ctx}: ray user_data mismatch");
    assert_eq!(actual.toi.to_bits(), expected.toi.to_bits(), "{ctx}: ray toi mismatch");
    assert_vec2_bits_eq(actual.point, expected.point, ctx);
    assert_vec2_bits_eq(actual.normal, expected.normal, ctx);
    assert_eq!(actual.started_overlapping, expected.started_overlapping, "{ctx}: ray overlap flag mismatch");
}

fn assert_ray_hits_bits_eq(actual: &[RayHit], expected: &[RayHit], ctx: &str) {
    assert_eq!(actual.len(), expected.len(), "{ctx}: ray hit count mismatch");
    for (a, e) in actual.iter().zip(expected.iter()) {
        assert_ray_hit_bits_eq(a, e, ctx);
    }
}

fn assert_opt_ray_hit_bits_eq(actual: Option<RayHit>, expected: Option<RayHit>, ctx: &str) {
    match (actual, expected) {
        (Some(a), Some(e)) => assert_ray_hit_bits_eq(&a, &e, ctx),
        (None, None) => {}
        (a, e) => panic!("{ctx}: ray first mismatch ({a:?} vs {e:?})"),
    }
}

fn assert_sweep_hit_bits_eq(actual: &SweepHit, expected: &SweepHit, ctx: &str) {
    assert_eq!(actual.collider, expected.collider, "{ctx}: sweep collider mismatch");
    assert_eq!(actual.user_data, expected.user_data, "{ctx}: sweep user_data mismatch");
    assert_eq!(actual.toi.to_bits(), expected.toi.to_bits(), "{ctx}: sweep toi mismatch");
    assert_eq!(actual.distance.to_bits(), expected.distance.to_bits(), "{ctx}: sweep distance mismatch");
    assert_vec2_bits_eq(actual.point, expected.point, ctx);
    assert_vec2_bits_eq(actual.normal, expected.normal, ctx);
    assert_eq!(actual.started_overlapping, expected.started_overlapping, "{ctx}: sweep overlap flag mismatch");
}

fn assert_sweep_hits_bits_eq(actual: &[SweepHit], expected: &[SweepHit], ctx: &str) {
    assert_eq!(actual.len(), expected.len(), "{ctx}: sweep hit count mismatch");
    for (a, e) in actual.iter().zip(expected.iter()) {
        assert_sweep_hit_bits_eq(a, e, ctx);
    }
}

fn assert_opt_sweep_hit_bits_eq(actual: Option<SweepHit>, expected: Option<SweepHit>, ctx: &str) {
    match (actual, expected) {
        (Some(a), Some(e)) => assert_sweep_hit_bits_eq(&a, &e, ctx),
        (None, None) => {}
        (a, e) => panic!("{ctx}: sweep first mismatch ({a:?} vs {e:?})"),
    }
}

fn random_shape(rng: &mut XorShift64) -> Shape {
    match rng.range_usize(4) {
        0 => Shape::circle(rng.range_f64(0.3, 6.0)).expect("valid circle"),
        1 => Shape::box_half_extents(Vec2::new(rng.range_f64(0.4, 7.0), rng.range_f64(0.4, 7.0))).expect("valid box"),
        2 => {
            if rng.chance(1, 5) {
                let p = Vec2::new(rng.range_f64(-2.0, 2.0), rng.range_f64(-2.0, 2.0));
                Shape::capsule(p, p, rng.range_f64(0.3, 3.5)).expect("valid degenerate capsule")
            } else {
                let a = Vec2::new(rng.range_f64(-6.0, 0.0), rng.range_f64(-6.0, 6.0));
                let b = Vec2::new(rng.range_f64(0.5, 6.0), rng.range_f64(-6.0, 6.0));
                Shape::capsule(a, b, rng.range_f64(0.25, 3.0)).expect("valid capsule")
            }
        }
        _ => {
            let a = Vec2::new(rng.range_f64(-8.0, 0.0), rng.range_f64(-8.0, 8.0));
            let b = Vec2::new(rng.range_f64(0.5, 8.0), rng.range_f64(-8.0, 8.0));
            Shape::segment(a, b).expect("valid segment")
        }
    }
}

fn random_pose(rng: &mut XorShift64, bound: f64) -> Pose2 {
    let x = rng.range_f64(-bound, bound);
    let y = rng.range_f64(-bound, bound);
    let rot = if rng.chance(1, 3) {
        Rot2::IDENTITY
    } else {
        Rot2::from_radians(rng.range_f64(-std::f64::consts::PI, std::f64::consts::PI)).expect("valid rot")
    };
    Pose2::new(Vec2::new(x, y), rot)
}

fn random_layer_mask(rng: &mut XorShift64) -> LayerMask {
    let bits = (rng.next_u64() & 0x3f) | 1;
    LayerMask::from_bits(bits)
}

fn build_diverse_colliders(rng: &mut XorShift64) -> Vec<Collider> {
    let mut colliders = Vec::new();
    let mut next_id = 100_u64;

    // 70 randomized diverse colliders across negative & positive coordinates, layers, kinds, enabled states.
    for idx in 0..70_u64 {
        let id = ColliderId::new(next_id);
        next_id += 3 + (rng.next_u64() % 7);
        let shape = random_shape(rng);
        let pose = random_pose(rng, 70.0);
        let membership = random_layer_mask(rng);
        let mask = if rng.chance(1, 4) { LayerMask::ALL } else { random_layer_mask(rng) };
        let filter = CollisionFilter::new(membership, mask);
        let kind = if rng.chance(3, 10) { ColliderKind::Sensor } else { ColliderKind::Solid };
        let enabled = !rng.chance(1, 8);
        colliders.push(Collider { id, shape, pose, filter, kind, enabled, user_data: 10_000 + idx });
    }

    // Colliders placed right on exact cell boundaries & corners.
    let boundary_specs = [
        (Shape::circle(2.0).expect("circle"), Pose2::from_xy(16.0, 0.0)),
        (Shape::box_half_extents(Vec2::new(4.0, 4.0)).expect("box"), Pose2::from_xy(-16.0, -16.0)),
        (
            Shape::capsule(Vec2::new(-4.0, 0.0), Vec2::new(4.0, 0.0), 1.0).expect("capsule"),
            Pose2::from_xy_radians(32.0, -32.0, std::f64::consts::FRAC_PI_4).expect("pose"),
        ),
        (Shape::segment(Vec2::new(0.0, -8.0), Vec2::new(0.0, 8.0)).expect("segment"), Pose2::from_xy(0.0, 16.0)),
    ];
    for (offset, (shape, pose)) in boundary_specs.into_iter().enumerate() {
        colliders.push(Collider {
            id: ColliderId::new(2000 + offset as u64),
            shape,
            pose,
            filter: CollisionFilter::ALL,
            kind: if offset.is_multiple_of(2) { ColliderKind::Solid } else { ColliderKind::Sensor },
            enabled: true,
            user_data: 20_000 + offset as u64,
        });
    }

    // Huge overflow colliders (span > 64 cells on cell_size = 1.0, 4.0, and 16.0).
    let overflow_specs = [
        (
            Shape::box_half_extents(Vec2::new(140.0, 140.0)).expect("huge box"),
            Pose2::from_xy_radians(-5.0, 10.0, 0.25).expect("pose"),
            ColliderKind::Sensor,
        ),
        (
            Shape::capsule(Vec2::new(-180.0, -20.0), Vec2::new(180.0, 20.0), 3.0).expect("huge capsule"),
            Pose2::from_xy(0.0, -40.0),
            ColliderKind::Solid,
        ),
        (
            Shape::segment(Vec2::new(-160.0, 160.0), Vec2::new(160.0, -160.0)).expect("huge segment"),
            Pose2::IDENTITY,
            ColliderKind::Solid,
        ),
    ];
    for (offset, (shape, pose, kind)) in overflow_specs.into_iter().enumerate() {
        colliders.push(Collider {
            id: ColliderId::new(5000 + offset as u64),
            shape,
            pose,
            filter: CollisionFilter::new(LayerMask::from_bits(0b1011), LayerMask::from_bits(0b1111)),
            kind,
            enabled: true,
            user_data: 50_000 + offset as u64,
        });
    }

    colliders
}

fn build_query_filters(world: &CollisionWorld, sample_ids: &[ColliderId]) -> Vec<QueryFilter> {
    let valid_handle = world.handle_for(sample_ids[0]).expect("sample handle exists");
    let stale_handle = ColliderHandle::new(world.world_generation() + 99, sample_ids[1]);
    vec![
        QueryFilter::ALL,
        QueryFilter::solids(LayerMask::ALL),
        QueryFilter::sensors(LayerMask::ALL),
        QueryFilter::with_mask(LayerMask::from_bits(0b0101)),
        QueryFilter::with_mask(LayerMask::from_bits(0b0111)).with_querier_layers(LayerMask::from_bits(0b0011)),
        QueryFilter::ALL.excluding(sample_ids[2]),
        QueryFilter::ALL.excluding_handle(valid_handle),
        QueryFilter::ALL.excluding_handle(stale_handle),
    ]
}

#[test]
fn brute_force_parity_across_cell_sizes() {
    let mut rng = XorShift64::new(0x51A0_7007_CAFE_BABE);
    let colliders = build_diverse_colliders(&mut rng);
    let sample_ids: Vec<ColliderId> = colliders.iter().take(6).map(|c| c.id).collect();
    let cell_sizes = [1.0, 4.0, 16.0, 128.0];

    let mut worlds: Vec<CollisionWorld> = cell_sizes
        .iter()
        .map(|&cell_size| {
            let mut world = CollisionWorld::new(cell_size).expect("valid cell size");
            for &collider in &colliders {
                world.insert(collider).expect("insert collider");
            }
            world
        })
        .collect();

    // Apply identical dynamic updates across all worlds to exercise broadphase update/remove/upsert paths.
    let updated_pose = Pose2::from_xy_radians(19.5, -27.25, 1.1).expect("valid pose");
    let updated_shape = Shape::box_half_extents(Vec2::new(5.5, 2.25)).expect("valid box");
    let upsert_new = Collider {
        id: ColliderId::new(9001),
        shape: Shape::circle(4.5).expect("circle"),
        pose: Pose2::from_xy(-32.0, 32.0),
        filter: CollisionFilter::ALL,
        kind: ColliderKind::Solid,
        enabled: true,
        user_data: 90_001,
    };
    for world in &mut worlds {
        world.set_pose(sample_ids[0], updated_pose).expect("set_pose");
        world.set_shape(sample_ids[1], updated_shape).expect("set_shape");
        world.set_enabled(sample_ids[2], false).expect("disable");
        world.set_enabled(sample_ids[2], true).expect("re-enable");
        let removed = world.remove(sample_ids[3]).expect("remove");
        world.insert(removed).expect("re-insert");
        assert!(world.upsert(upsert_new).expect("upsert new").is_none());
    }

    let expected_digest = worlds[0].digest();
    for (world, &cell_size) in worlds.iter().zip(&cell_sizes) {
        assert_eq!(world.digest(), expected_digest, "digest must not depend on cell_size={cell_size}");
    }

    // Prepare deterministic query batches shared across all cell sizes.
    let mut points = vec![
        Vec2::ZERO,
        Vec2::new(16.0, 0.0),
        Vec2::new(-16.0, -16.0),
        Vec2::new(32.0, -32.0),
        Vec2::new(19.5, -27.25),
    ];
    for _ in 0..35 {
        points.push(Vec2::new(rng.range_f64(-90.0, 90.0), rng.range_f64(-90.0, 90.0)));
    }

    let mut aabbs = vec![
        Aabb::new(Vec2::new(16.0, 0.0), Vec2::new(16.0, 0.0)).expect("point aabb"),
        Aabb::new(Vec2::new(-20.0, 0.0), Vec2::new(20.0, 0.0)).expect("horizontal line aabb"),
        Aabb::new(Vec2::new(0.0, -20.0), Vec2::new(0.0, 20.0)).expect("vertical line aabb"),
        Aabb::new(Vec2::new(-120.0, -120.0), Vec2::new(120.0, 120.0)).expect("huge aabb"),
    ];
    for _ in 0..24 {
        let a = Vec2::new(rng.range_f64(-80.0, 80.0), rng.range_f64(-80.0, 80.0));
        let b = Vec2::new(rng.range_f64(-80.0, 80.0), rng.range_f64(-80.0, 80.0));
        aabbs.push(Aabb::from_points(a, b).expect("valid aabb"));
    }

    let mut shapes_and_poses = Vec::new();
    for _ in 0..20 {
        shapes_and_poses.push((random_shape(&mut rng), random_pose(&mut rng, 70.0)));
    }

    let mut rays = vec![
        (Ray::new(Vec2::new(-80.0, 0.0), Vec2::X).expect("ray"), 160.0),
        (Ray::new(Vec2::new(16.0, -80.0), Vec2::Y).expect("ray"), 160.0),
        (Ray::new(Vec2::new(-48.0, -48.0), Vec2::new(1.0, 1.0)).expect("ray"), 140.0),
        (Ray::new(Vec2::new(16.0, 0.0), Vec2::X).expect("ray"), 0.0),
        (Ray::new(Vec2::new(-200.0, -40.0), Vec2::X).expect("ray"), 5000.0),
    ];
    for _ in 0..30 {
        let origin = Vec2::new(rng.range_f64(-90.0, 90.0), rng.range_f64(-90.0, 90.0));
        let angle = rng.range_f64(-std::f64::consts::PI, std::f64::consts::PI);
        let rot = Rot2::from_radians(angle).expect("rot");
        let dir = Vec2::new(rot.cos(), rot.sin());
        let max_toi = if rng.chance(1, 10) { 0.0 } else { rng.range_f64(1.0, 200.0) };
        rays.push((Ray::new(origin, dir).expect("ray"), max_toi));
    }

    let mut sweeps = vec![
        (Shape::circle(1.5).expect("circle"), Pose2::from_xy(16.0, 0.0), Vec2::ZERO),
        (
            Shape::box_half_extents(Vec2::new(1.0, 2.0)).expect("box"),
            Pose2::from_xy_radians(-50.0, -50.0, 0.4).expect("pose"),
            Vec2::new(100.0, 100.0),
        ),
    ];
    for _ in 0..18 {
        let shape = random_shape(&mut rng);
        let pose = random_pose(&mut rng, 65.0);
        let motion = if rng.chance(1, 8) {
            Vec2::ZERO
        } else {
            Vec2::new(rng.range_f64(-50.0, 50.0), rng.range_f64(-50.0, 50.0))
        };
        sweeps.push((shape, pose, motion));
    }

    for (world, &cell_size) in worlds.iter().zip(&cell_sizes) {
        let filters = build_query_filters(world, &sample_ids);

        for (p_idx, &point) in points.iter().enumerate() {
            let filter = filters[p_idx % filters.len()];
            let actual = world.query_point(point, filter).expect("query_point");
            let expected = oracle_query_point(world, point, filter);
            assert_eq!(actual, expected, "query_point mismatch cell_size={cell_size} idx={p_idx}");
        }

        for (a_idx, &aabb) in aabbs.iter().enumerate() {
            let filter = filters[a_idx % filters.len()];
            let actual = world.query_aabb(aabb, filter).expect("query_aabb");
            let expected = oracle_query_aabb(world, aabb, filter);
            assert_eq!(actual, expected, "query_aabb mismatch cell_size={cell_size} idx={a_idx}");
        }

        for (s_idx, &(shape, pose)) in shapes_and_poses.iter().enumerate() {
            let filter = filters[s_idx % filters.len()];
            let actual_ov = world.query_shape(shape, pose, filter).expect("query_shape");
            let expected_ov = oracle_query_shape(world, shape, pose, filter);
            assert_eq!(actual_ov, expected_ov, "query_shape mismatch cell_size={cell_size} idx={s_idx}");

            let actual_ct = world.query_contacts(shape, pose, filter).expect("query_contacts");
            let expected_ct = oracle_query_contacts(world, shape, pose, filter);
            assert_contact_hits_bits_eq(&actual_ct, &expected_ct, "query_contacts");
        }

        for include_sensors in [false, true] {
            let actual = world.overlapping_pairs(include_sensors);
            let expected = oracle_overlapping_pairs(world, include_sensors);
            assert_contact_pairs_bits_eq(&actual, &expected, "overlapping_pairs");
        }

        for (r_idx, &(ray, max_toi)) in rays.iter().enumerate() {
            let filter = filters[r_idx % filters.len()];
            for overlap in [InitialOverlapPolicy::ReportAtZero, InitialOverlapPolicy::Ignore] {
                let actual_all = world.raycast_all(ray, max_toi, filter, overlap).expect("raycast_all");
                let expected_all = oracle_raycast_all(world, ray, max_toi, filter, overlap);
                assert_ray_hits_bits_eq(&actual_all, &expected_all, "raycast_all");

                let actual_first = world.raycast_first(ray, max_toi, filter, overlap).expect("raycast_first");
                assert_opt_ray_hit_bits_eq(actual_first, expected_all.first().copied(), "raycast_first");
            }
        }

        for (sw_idx, &(shape, pose, motion)) in sweeps.iter().enumerate() {
            let filter = filters[sw_idx % filters.len()];
            for overlap in [InitialOverlapPolicy::ReportAtZero, InitialOverlapPolicy::Ignore] {
                let actual_all = world.sweep_all(shape, pose, motion, filter, overlap).expect("sweep_all");
                let expected_all = oracle_sweep_all(world, shape, pose, motion, filter, overlap);
                assert_sweep_hits_bits_eq(&actual_all, &expected_all, "sweep_all");

                let actual_first = world.sweep_first(shape, pose, motion, filter, overlap).expect("sweep_first");
                assert_opt_sweep_hit_bits_eq(actual_first, expected_all.first().copied(), "sweep_first");
            }
        }
    }
}

#[test]
fn ray_grazing_and_adversarial_broadphase_parity() {
    for cell_size in [1.0, 16.0] {
        let mut world = CollisionWorld::new(cell_size).expect("valid cell size");
        let eps = 1e-13;

        // Colliders right on and within 1e-13 of grid lines and grid corners.
        let colliders = [
            Collider::solid(
                ColliderId::new(1),
                Shape::circle(1.0).expect("circle"),
                Pose2::from_xy(15.0 - eps, 5.0),
                CollisionFilter::ALL,
            )
            .expect("collider"),
            Collider::solid(
                ColliderId::new(2),
                Shape::circle(1.0).expect("circle"),
                Pose2::from_xy(17.0 + eps, 10.0),
                CollisionFilter::ALL,
            )
            .expect("collider"),
            // Four boxes surrounding exact grid corner (16.0, 16.0).
            Collider::solid(
                ColliderId::new(3),
                Shape::box_half_extents(Vec2::new(1.0, 1.0)).expect("box"),
                Pose2::from_xy(15.0 - eps, 17.0),
                CollisionFilter::ALL,
            )
            .expect("collider"),
            Collider::solid(
                ColliderId::new(4),
                Shape::box_half_extents(Vec2::new(1.0, 1.0)).expect("box"),
                Pose2::from_xy(17.0, 15.0 - eps),
                CollisionFilter::ALL,
            )
            .expect("collider"),
            // Far collider triggering >4096 DDA steps on cell_size = 1.0.
            Collider::solid(
                ColliderId::new(5),
                Shape::circle(2.0).expect("circle"),
                Pose2::from_xy(6000.0, 0.0),
                CollisionFilter::ALL,
            )
            .expect("collider"),
            // Extreme coordinate overflowing i32 cell coords on cell_size = 1.0 (goes to overflow bucket).
            Collider::solid(
                ColliderId::new(6),
                Shape::circle(5.0).expect("circle"),
                Pose2::from_xy(1e12, -1e12),
                CollisionFilter::ALL,
            )
            .expect("collider"),
            // Negative coordinate boundary collider.
            Collider::solid(
                ColliderId::new(7),
                Shape::box_half_extents(Vec2::new(1.0, 1.0)).expect("box"),
                Pose2::from_xy(-17.0, -15.0),
                CollisionFilter::ALL,
            )
            .expect("collider"),
        ];

        for collider in colliders {
            world.insert(collider).expect("insert");
        }

        let adversarial_rays = [
            // Exact grid-line grazing vertical rays.
            (Ray::new(Vec2::new(16.0, 0.0), Vec2::Y).expect("ray"), 20.0),
            (Ray::new(Vec2::new(16.0 - eps, 0.0), Vec2::Y).expect("ray"), 20.0),
            (Ray::new(Vec2::new(16.0 + eps, 0.0), Vec2::Y).expect("ray"), 20.0),
            // Exact diagonal passing through (16.0, 16.0) and (-16.0, -16.0).
            (Ray::new(Vec2::new(-32.0, -32.0), Vec2::new(1.0, 1.0)).expect("ray"), 90.0),
            (Ray::new(Vec2::new(32.0, 32.0), Vec2::new(-1.0, -1.0)).expect("ray"), 90.0),
            // Zero max_toi on boundary and interior.
            (Ray::new(Vec2::new(16.0, 5.0), Vec2::X).expect("ray"), 0.0),
            (Ray::new(Vec2::new(15.0, 5.0), Vec2::Y).expect("ray"), 0.0),
            // Long ray exceeding MAX_RAY_STEPS = 4096 on cell_size = 1.0.
            (Ray::new(Vec2::new(-10.0, 0.0), Vec2::X).expect("ray"), 7000.0),
            // Extreme coordinates outside i32 cell bounds.
            (Ray::new(Vec2::new(1e12 - 20.0, -1e12), Vec2::X).expect("ray"), 40.0),
        ];

        for (ray, max_toi) in adversarial_rays {
            for overlap in [InitialOverlapPolicy::ReportAtZero, InitialOverlapPolicy::Ignore] {
                let actual_all = world.raycast_all(ray, max_toi, QueryFilter::ALL, overlap).expect("raycast_all");
                let expected_all = oracle_raycast_all(&world, ray, max_toi, QueryFilter::ALL, overlap);
                assert_ray_hits_bits_eq(&actual_all, &expected_all, "adversarial raycast_all");

                let actual_first = world.raycast_first(ray, max_toi, QueryFilter::ALL, overlap).expect("raycast_first");
                assert_opt_ray_hit_bits_eq(actual_first, expected_all.first().copied(), "adversarial raycast_first");
            }
        }

        // Huge query AABB exceeding MAX_QUERY_CELLS = 4096 on cell_size = 1.0.
        let huge_aabb = Aabb::new(Vec2::new(-5000.0, -5000.0), Vec2::new(7000.0, 5000.0)).expect("huge aabb");
        assert_eq!(
            world.query_aabb(huge_aabb, QueryFilter::ALL).expect("huge query_aabb"),
            oracle_query_aabb(&world, huge_aabb, QueryFilter::ALL)
        );

        // Extreme point query matching overflow collider.
        let far_point = Vec2::new(1e12, -1e12);
        assert_eq!(
            world.query_point(far_point, QueryFilter::ALL).expect("far query_point"),
            oracle_query_point(&world, far_point, QueryFilter::ALL)
        );
    }
}

#[test]
fn tie_breaking_concentric_and_coincident_hits() {
    let mut world = CollisionWorld::new(8.0).expect("valid cell size");
    let insert_order = [50_u64, 10, 30, 20, 40];
    let expected_ids =
        [ColliderId::new(10), ColliderId::new(20), ColliderId::new(30), ColliderId::new(40), ColliderId::new(50)];

    for raw in insert_order {
        let collider = Collider::solid(
            ColliderId::new(raw),
            Shape::circle(2.0).expect("circle"),
            Pose2::from_xy(10.0, 0.0),
            CollisionFilter::ALL,
        )
        .expect("collider")
        .with_user_data(raw * 10);
        world.insert(collider).expect("insert");
    }

    let point_ids: Vec<ColliderId> = world
        .query_point(Vec2::new(10.0, 0.0), QueryFilter::ALL)
        .expect("query_point")
        .iter()
        .map(|h| h.collider)
        .collect();
    assert_eq!(point_ids, expected_ids);

    let aabb_ids: Vec<ColliderId> = world
        .query_aabb(Aabb::new(Vec2::new(8.0, -2.0), Vec2::new(12.0, 2.0)).expect("aabb"), QueryFilter::ALL)
        .expect("query_aabb")
        .iter()
        .map(|h| h.collider)
        .collect();
    assert_eq!(aabb_ids, expected_ids);

    let probe_shape = Shape::circle(1.0).expect("circle");
    let probe_pose = Pose2::from_xy(10.0, 0.0);
    let shape_ids: Vec<ColliderId> = world
        .query_shape(probe_shape, probe_pose, QueryFilter::ALL)
        .expect("query_shape")
        .iter()
        .map(|h| h.collider)
        .collect();
    assert_eq!(shape_ids, expected_ids);

    let contact_ids: Vec<ColliderId> = world
        .query_contacts(probe_shape, probe_pose, QueryFilter::ALL)
        .expect("query_contacts")
        .iter()
        .map(|h| h.collider)
        .collect();
    assert_eq!(contact_ids, expected_ids);

    // External ray hitting all 5 coincident circles at identical toi == 8.0.
    let ext_ray = Ray::new(Vec2::ZERO, Vec2::X).expect("ray");
    let ext_hits = world.raycast_all(ext_ray, 20.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).expect("ray");
    let ext_ids: Vec<ColliderId> = ext_hits.iter().map(|h| h.collider).collect();
    assert_eq!(ext_ids, expected_ids);
    for hit in &ext_hits {
        assert_eq!(hit.toi.to_bits(), ext_hits[0].toi.to_bits(), "coincident hits must share exact toi");
    }
    let ext_first =
        world.raycast_first(ext_ray, 20.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).expect("ray_first");
    assert_opt_ray_hit_bits_eq(ext_first, ext_hits.first().copied(), "coincident external raycast_first");

    // Internal ray hitting all 5 coincident circles at toi == 0.0.
    let int_ray = Ray::new(Vec2::new(10.0, 0.0), Vec2::X).expect("ray");
    let int_hits = world.raycast_all(int_ray, 5.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).expect("ray");
    let int_ids: Vec<ColliderId> = int_hits.iter().map(|h| h.collider).collect();
    assert_eq!(int_ids, expected_ids);
    let int_first =
        world.raycast_first(int_ray, 5.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).expect("ray_first");
    assert_opt_ray_hit_bits_eq(int_first, int_hits.first().copied(), "coincident internal raycast_first");

    // External sweep hitting all 5 coincident circles at identical toi.
    let sweep_hits = world
        .sweep_all(
            Shape::circle(1.0).expect("circle"),
            Pose2::from_xy(0.0, 0.0),
            Vec2::new(10.0, 0.0),
            QueryFilter::ALL,
            InitialOverlapPolicy::ReportAtZero,
        )
        .expect("sweep_all");
    let sweep_ids: Vec<ColliderId> = sweep_hits.iter().map(|h| h.collider).collect();
    assert_eq!(sweep_ids, expected_ids);
    for hit in &sweep_hits {
        assert_eq!(hit.toi.to_bits(), sweep_hits[0].toi.to_bits(), "coincident sweep hits must share exact toi");
    }
    let sweep_first = world
        .sweep_first(
            Shape::circle(1.0).expect("circle"),
            Pose2::from_xy(0.0, 0.0),
            Vec2::new(10.0, 0.0),
            QueryFilter::ALL,
            InitialOverlapPolicy::ReportAtZero,
        )
        .expect("sweep_first");
    assert_opt_sweep_hit_bits_eq(sweep_first, sweep_hits.first().copied(), "coincident sweep_first");

    // Pairwise overlaps: strictly ascending (a, b) with a < b.
    let pairs = world.overlapping_pairs(true);
    let pair_ids: Vec<(ColliderId, ColliderId)> = pairs.iter().map(|p| (p.a, p.b)).collect();
    let expected_pairs = [
        (ColliderId::new(10), ColliderId::new(20)),
        (ColliderId::new(10), ColliderId::new(30)),
        (ColliderId::new(10), ColliderId::new(40)),
        (ColliderId::new(10), ColliderId::new(50)),
        (ColliderId::new(20), ColliderId::new(30)),
        (ColliderId::new(20), ColliderId::new(40)),
        (ColliderId::new(20), ColliderId::new(50)),
        (ColliderId::new(30), ColliderId::new(40)),
        (ColliderId::new(30), ColliderId::new(50)),
        (ColliderId::new(40), ColliderId::new(50)),
    ];
    assert_eq!(pair_ids, expected_pairs);
}

#[test]
fn permutation_invariance_digest_and_queries() {
    let mut rng = XorShift64::new(0xA1B2_C3D4_E5F6_0708);
    let base_colliders = build_diverse_colliders(&mut rng);

    let mut temp_colliders = Vec::new();
    for i in 0..12_u64 {
        temp_colliders.push(Collider {
            id: ColliderId::new(90_000 + i),
            shape: random_shape(&mut rng),
            pose: random_pose(&mut rng, 80.0),
            filter: CollisionFilter::ALL,
            kind: ColliderKind::Solid,
            enabled: true,
            user_data: 99_000 + i,
        });
    }

    // World A: forward insertion order.
    let mut world_a = CollisionWorld::new(8.0).expect("world A");
    for &c in &base_colliders {
        world_a.insert(c).expect("insert A");
    }

    // World B: reverse insertion order + churn of temporary colliders.
    let mut world_b = CollisionWorld::new(8.0).expect("world B");
    for &c in &temp_colliders {
        world_b.insert(c).expect("insert temp B");
    }
    for &c in base_colliders.iter().rev() {
        world_b.insert(c).expect("insert B");
    }
    for c in &temp_colliders {
        assert!(world_b.remove(c.id).is_some());
    }

    // World C: shuffled insertion order + move a collider away and back to its original pose.
    let mut shuffled = base_colliders.clone();
    rng.shuffle(&mut shuffled);
    let mut world_c = CollisionWorld::new(16.0).expect("world C");
    for &c in &shuffled {
        world_c.insert(c).expect("insert C");
    }
    let moved_orig = base_colliders[0];
    world_c.set_pose(moved_orig.id, Pose2::from_xy(500.0, -500.0)).expect("move away");
    world_c.set_pose(moved_orig.id, moved_orig.pose).expect("move back");

    assert_eq!(world_a.digest(), world_b.digest());
    assert_eq!(world_a.digest(), world_c.digest());

    // Verify signed zero normalization in digest (-0.0 vs +0.0).
    let mut world_pos_zero = CollisionWorld::new(8.0).expect("pos zero");
    let mut world_neg_zero = CollisionWorld::new(8.0).expect("neg zero");
    let shape = Shape::circle(1.0).expect("circle");
    world_pos_zero
        .insert(Collider::solid(ColliderId::new(1), shape, Pose2::from_xy(0.0, 0.0), CollisionFilter::ALL).expect("c"))
        .expect("insert");
    world_neg_zero
        .insert(
            Collider::solid(ColliderId::new(1), shape, Pose2::from_xy(-0.0, -0.0), CollisionFilter::ALL).expect("c"),
        )
        .expect("insert");
    assert_eq!(world_pos_zero.digest(), world_neg_zero.digest());

    // Verify digest sensitivity to state mutations and world_generation changes.
    let base_digest = world_pos_zero.digest();
    world_pos_zero.set_enabled(ColliderId::new(1), false).expect("disable");
    assert_ne!(world_pos_zero.digest(), base_digest);
    world_pos_zero.set_enabled(ColliderId::new(1), true).expect("enable");
    assert_eq!(world_pos_zero.digest(), base_digest);
    world_pos_zero.reset().expect("reset");
    world_pos_zero
        .insert(Collider::solid(ColliderId::new(1), shape, Pose2::from_xy(0.0, 0.0), CollisionFilter::ALL).expect("c"))
        .expect("re-insert");
    assert_ne!(world_pos_zero.digest(), base_digest);

    // Verify query bit-exact identity across A, B, and C.
    let query_pt = Vec2::new(16.0, 0.0);
    let query_box = Aabb::new(Vec2::new(-30.0, -30.0), Vec2::new(30.0, 30.0)).expect("aabb");
    let query_sh = Shape::circle(8.0).expect("circle");
    let query_pose = Pose2::from_xy(5.0, -5.0);
    let ray = Ray::new(Vec2::new(-75.0, -10.0), Vec2::new(1.0, 0.25)).expect("ray");

    for other in [&world_b, &world_c] {
        assert_eq!(
            world_a.query_point(query_pt, QueryFilter::ALL).expect("pt"),
            other.query_point(query_pt, QueryFilter::ALL).expect("pt")
        );
        assert_eq!(
            world_a.query_aabb(query_box, QueryFilter::ALL).expect("aabb"),
            other.query_aabb(query_box, QueryFilter::ALL).expect("aabb")
        );
        assert_eq!(
            world_a.query_shape(query_sh, query_pose, QueryFilter::ALL).expect("shape"),
            other.query_shape(query_sh, query_pose, QueryFilter::ALL).expect("shape")
        );
        assert_contact_hits_bits_eq(
            &world_a.query_contacts(query_sh, query_pose, QueryFilter::ALL).expect("contacts"),
            &other.query_contacts(query_sh, query_pose, QueryFilter::ALL).expect("contacts"),
            "permutation contacts",
        );
        assert_contact_pairs_bits_eq(
            &world_a.overlapping_pairs(true),
            &other.overlapping_pairs(true),
            "permutation pairs",
        );
        assert_ray_hits_bits_eq(
            &world_a.raycast_all(ray, 200.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).expect("ray"),
            &other.raycast_all(ray, 200.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).expect("ray"),
            "permutation raycast_all",
        );
        assert_sweep_hits_bits_eq(
            &world_a
                .sweep_all(
                    Shape::circle(2.0).expect("circle"),
                    Pose2::from_xy(-60.0, 0.0),
                    Vec2::new(120.0, 15.0),
                    QueryFilter::ALL,
                    InitialOverlapPolicy::ReportAtZero,
                )
                .expect("sweep"),
            &other
                .sweep_all(
                    Shape::circle(2.0).expect("circle"),
                    Pose2::from_xy(-60.0, 0.0),
                    Vec2::new(120.0, 15.0),
                    QueryFilter::ALL,
                    InitialOverlapPolicy::ReportAtZero,
                )
                .expect("sweep"),
            "permutation sweep_all",
        );
    }
}

#[test]
fn dynamic_occlusion_lifecycle() {
    let mut world = CollisionWorld::new(8.0).expect("world");
    let layer_solid = LayerMask::bit(0).expect("bit 0");
    let layer_other = LayerMask::bit(1).expect("bit 1");

    let target_id = ColliderId::new(100);
    let wall_id = ColliderId::new(200);

    world
        .insert(
            Collider::solid(
                target_id,
                Shape::circle(1.5).expect("circle"),
                Pose2::from_xy(40.0, 0.0),
                CollisionFilter::new(layer_solid, LayerMask::ALL),
            )
            .expect("target"),
        )
        .expect("insert target");

    let ray = Ray::new(Vec2::ZERO, Vec2::X).expect("ray");
    let filter = QueryFilter::solids(layer_solid);

    // 1. No wall -> ray reaches target.
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(target_id));

    // 2. Insert wall -> ray blocked by wall.
    let tall_wall = Shape::box_half_extents(Vec2::new(1.0, 5.0)).expect("tall wall");
    world
        .insert(
            Collider::solid(
                wall_id,
                tall_wall,
                Pose2::from_xy(20.0, 0.0),
                CollisionFilter::new(layer_solid, LayerMask::ALL),
            )
            .expect("wall"),
        )
        .expect("insert wall");
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(wall_id));
    let all = world.raycast_all(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray_all");
    let all_ids: Vec<ColliderId> = all.iter().map(|h| h.collider).collect();
    assert_eq!(all_ids, [wall_id, target_id]);

    // 3. Move wall out of ray path across cell boundaries -> ray passes to target.
    world.set_pose(wall_id, Pose2::from_xy(20.0, 30.0)).expect("move wall away");
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(target_id));

    // 4. Move wall back -> blocked again.
    world.set_pose(wall_id, Pose2::from_xy(20.0, 0.0)).expect("move wall back");
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(wall_id));

    // 5. Disable wall -> ray passes.
    world.set_enabled(wall_id, false).expect("disable wall");
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(target_id));

    // 6. Re-enable wall -> blocked again.
    world.set_enabled(wall_id, true).expect("enable wall");
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(wall_id));

    // 7. Shrink wall away from y = 0 via set_shape (offset capsule below y = 0) -> ray passes.
    let low_capsule = Shape::capsule(Vec2::new(0.0, -10.0), Vec2::new(0.0, -6.0), 0.5).expect("capsule");
    world.set_shape(wall_id, low_capsule).expect("set_shape low");
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(target_id));

    // 8. Restore tall wall shape -> blocked again.
    world.set_shape(wall_id, tall_wall).expect("set_shape tall");
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(wall_id));

    // 9. Switch wall layer -> filtered out by solid mask.
    world.set_filter(wall_id, CollisionFilter::new(layer_other, LayerMask::ALL)).expect("set_filter");
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(target_id));

    // 10. Restore wall layer -> blocked again.
    world.set_filter(wall_id, CollisionFilter::new(layer_solid, LayerMask::ALL)).expect("restore filter");
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(wall_id));

    // 11. Remove wall -> ray passes and wall is absent.
    assert!(world.remove(wall_id).is_some());
    assert!(!world.contains(wall_id));
    let hit = world.raycast_first(ray, 60.0, filter, InitialOverlapPolicy::ReportAtZero).expect("ray");
    assert_eq!(hit.map(|h| h.collider), Some(target_id));
}

#[test]
fn stale_and_cross_generation_handles() {
    let mut world = CollisionWorld::new(8.0).expect("world");
    let circle = Shape::circle(2.0).expect("circle");
    let alt_shape = Shape::box_half_extents(Vec2::new(3.0, 3.0)).expect("box");

    // Part A: same-world slot reuse (despawn h1 -> spawn h2 at same index, higher generation).
    let h1 = world
        .spawn(circle, Pose2::from_xy(10.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 111)
        .expect("spawn h1");
    assert_eq!(h1.world_generation, 1);
    assert_eq!(h1.id.index(), 0);
    assert_eq!(h1.id.generation(), 1);
    assert!(world.is_handle_valid(h1));

    let despawned = world.despawn(h1).expect("despawn h1");
    assert_eq!(despawned.id, h1.id);
    assert!(!world.is_handle_valid(h1));

    let h2 = world
        .spawn(circle, Pose2::from_xy(10.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 222)
        .expect("spawn h2");
    assert_eq!(h2.world_generation, 1);
    assert_eq!(h2.id.index(), h1.id.index());
    assert!(h2.id.generation() > h1.id.generation());
    assert!(world.is_handle_valid(h2));
    assert!(!world.is_handle_valid(h1));

    let digest_before = world.digest();
    assert_eq!(world.get_handle(h1), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_pose_handle(h1, Pose2::from_xy(99.0, 99.0)), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_shape_handle(h1, alt_shape), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_filter_handle(h1, CollisionFilter::NONE), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_enabled_handle(h1, false), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.despawn(h1), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.digest(), digest_before, "stale handle operations must not mutate h2");
    assert_eq!(world.get_handle(h2).expect("h2 intact").user_data, 222);

    // Excluding stale h1 must NOT exclude live h2 in any query; excluding h2 MUST exclude h2.
    let filter_stale = QueryFilter::ALL.excluding_handle(h1);
    let filter_live = QueryFilter::ALL.excluding_handle(h2);
    let ray = Ray::new(Vec2::ZERO, Vec2::X).expect("ray");
    let query_aabb = Aabb::new(Vec2::new(7.0, -3.0), Vec2::new(13.0, 3.0)).expect("aabb");

    assert_eq!(world.query_point(Vec2::new(10.0, 0.0), filter_stale).expect("pt").len(), 1);
    assert!(world.query_point(Vec2::new(10.0, 0.0), filter_live).expect("pt").is_empty());
    assert_eq!(world.query_aabb(query_aabb, filter_stale).expect("aabb").len(), 1);
    assert!(world.query_aabb(query_aabb, filter_live).expect("aabb").is_empty());
    assert_eq!(world.query_shape(circle, Pose2::from_xy(10.0, 0.0), filter_stale).expect("shape").len(), 1);
    assert!(world.query_shape(circle, Pose2::from_xy(10.0, 0.0), filter_live).expect("shape").is_empty());
    assert_eq!(world.query_contacts(circle, Pose2::from_xy(10.0, 0.0), filter_stale).expect("contacts").len(), 1);
    assert!(world.query_contacts(circle, Pose2::from_xy(10.0, 0.0), filter_live).expect("contacts").is_empty());
    assert_eq!(
        world
            .raycast_first(ray, 20.0, filter_stale, InitialOverlapPolicy::ReportAtZero)
            .expect("ray")
            .map(|h| h.collider),
        Some(h2.id)
    );
    assert!(world.raycast_first(ray, 20.0, filter_live, InitialOverlapPolicy::ReportAtZero).expect("ray").is_none());
    let sweep_hit = world
        .sweep_first(circle, Pose2::IDENTITY, Vec2::new(12.0, 0.0), filter_stale, InitialOverlapPolicy::ReportAtZero)
        .expect("sweep");
    assert_eq!(sweep_hit.map(|h| h.collider), Some(h2.id));
    let sweep_miss = world
        .sweep_first(circle, Pose2::IDENTITY, Vec2::new(12.0, 0.0), filter_live, InitialOverlapPolicy::ReportAtZero)
        .expect("sweep");
    assert!(sweep_miss.is_none());

    // Part B: cross-reset generation (h3 gets identical ColliderId to h1, higher world_generation).
    let next_world_gen = world.reset().expect("reset");
    assert_eq!(next_world_gen, 2);
    let h3 = world
        .spawn(circle, Pose2::from_xy(10.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 333)
        .expect("spawn h3");
    assert_eq!(h3.world_generation, 2);
    assert_eq!(h3.id, h1.id, "after reset, first spawned ColliderId matches h1.id");
    assert!(world.is_handle_valid(h3));
    assert!(!world.is_handle_valid(h1));

    let digest_after_reset = world.digest();
    assert_eq!(world.get_handle(h1), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_pose_handle(h1, Pose2::from_xy(55.0, 55.0)), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_shape_handle(h1, alt_shape), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_filter_handle(h1, CollisionFilter::NONE), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_enabled_handle(h1, false), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.despawn(h1), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.digest(), digest_after_reset);

    // Excluding cross-reset h1 must NOT exclude h3 despite identical ColliderId.
    assert_eq!(world.query_point(Vec2::new(10.0, 0.0), QueryFilter::ALL.excluding_handle(h1)).expect("pt").len(), 1);
    assert!(world.query_point(Vec2::new(10.0, 0.0), QueryFilter::ALL.excluding_handle(h3)).expect("pt").is_empty());
    assert_eq!(
        world
            .raycast_first(ray, 20.0, QueryFilter::ALL.excluding_handle(h1), InitialOverlapPolicy::ReportAtZero)
            .expect("ray")
            .map(|h| h.collider),
        Some(h3.id)
    );
    assert!(
        world
            .raycast_first(ray, 20.0, QueryFilter::ALL.excluding_handle(h3), InitialOverlapPolicy::ReportAtZero)
            .expect("ray")
            .is_none()
    );

    // Part C: mixing spawn, remove(id), and host-inserted colliding IDs never reissues old IDs.
    assert!(world.remove(h3.id).is_some());
    assert_eq!(world.despawn(h3), Err(PhysicsError::StaleHandle { handle: h3 }));
    let h4 = world
        .spawn(circle, Pose2::from_xy(0.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 444)
        .expect("spawn h4");
    assert_eq!(h4.id.index(), h3.id.index());
    assert!(h4.id.generation() > h3.id.generation());

    // Host manually occupies the next generation of h4's slot before h4 is despawned.
    let colliding_host_id = ColliderId::from_parts(h4.id.generation() + 1, h4.id.index());
    world
        .insert(Collider::solid(colliding_host_id, circle, Pose2::from_xy(5.0, 0.0), CollisionFilter::ALL).expect("c"))
        .expect("insert colliding host id");
    world.despawn(h4).expect("despawn h4");
    let h5 = world
        .spawn(circle, Pose2::from_xy(-5.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 555)
        .expect("spawn h5");
    assert_eq!(h5.id.index(), h4.id.index());
    assert!(h5.id.generation() > colliding_host_id.generation());
    assert!(world.contains(colliding_host_id));

    // Host inserts and removes the exact next generation of a currently-free slot; spawn must not duplicate slots.
    world.despawn(h5).expect("despawn h5");
    let free_slot_id = ColliderId::from_parts(h5.id.generation() + 1, h5.id.index());
    world
        .insert(Collider::solid(free_slot_id, circle, Pose2::from_xy(8.0, 0.0), CollisionFilter::ALL).expect("c"))
        .expect("insert free slot id");
    assert!(world.remove(free_slot_id).is_some());
    let h6 = world
        .spawn(circle, Pose2::from_xy(-8.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 666)
        .expect("spawn h6");
    let h7 = world
        .spawn(circle, Pose2::from_xy(-12.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 777)
        .expect("spawn h7");
    assert_eq!(h6.id.index(), h5.id.index());
    assert!(h6.id.generation() > free_slot_id.generation());
    assert_ne!(h7.id.index(), h6.id.index());
}

#[test]
fn error_atomicity_preserves_world_and_buffers() {
    assert_eq!(CollisionWorld::new(0.0).unwrap_err(), PhysicsError::InvalidCellSize);
    assert_eq!(CollisionWorld::new(-4.0).unwrap_err(), PhysicsError::InvalidCellSize);
    assert_eq!(CollisionWorld::new(f64::NAN).unwrap_err(), PhysicsError::InvalidCellSize);
    assert_eq!(CollisionWorld::new(f64::INFINITY).unwrap_err(), PhysicsError::InvalidCellSize);

    let mut world = CollisionWorld::new(16.0).expect("world");
    let valid_circle = Shape::circle(2.0).expect("circle");
    let existing_id = ColliderId::new(42);
    world
        .insert(
            Collider::solid(existing_id, valid_circle, Pose2::from_xy(5.0, 5.0), CollisionFilter::ALL)
                .expect("collider")
                .with_user_data(77),
        )
        .expect("insert");

    let before_digest = world.digest();
    let before_len = world.len();

    // Invalid spawn must not mutate world or consume a slot index.
    assert_eq!(
        world.spawn(Shape::Circle { radius: 0.0 }, Pose2::IDENTITY, CollisionFilter::ALL, ColliderKind::Solid, 0),
        Err(PhysicsError::InvalidRadius)
    );
    assert_eq!(
        world.spawn(Shape::Circle { radius: f64::NAN }, Pose2::IDENTITY, CollisionFilter::ALL, ColliderKind::Solid, 0),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(
        world.spawn(
            Shape::Box { half_extents: Vec2::new(-1.0, 2.0) },
            Pose2::IDENTITY,
            CollisionFilter::ALL,
            ColliderKind::Solid,
            0,
        ),
        Err(PhysicsError::InvalidHalfExtents)
    );
    assert_eq!(
        world.spawn(
            Shape::Segment { a: Vec2::ZERO, b: Vec2::ZERO },
            Pose2::IDENTITY,
            CollisionFilter::ALL,
            ColliderKind::Solid,
            0,
        ),
        Err(PhysicsError::DegenerateSegment)
    );
    assert_eq!(
        world.spawn(valid_circle, Pose2::from_xy(f64::INFINITY, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 0),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(world.digest(), before_digest);
    assert_eq!(world.len(), before_len);

    // Duplicate insert & invalid upsert/insert/set_* must leave world completely intact.
    assert_eq!(
        world.insert(
            Collider::solid(existing_id, valid_circle, Pose2::from_xy(1.0, 1.0), CollisionFilter::ALL).expect("c")
        ),
        Err(PhysicsError::DuplicateCollider { id: existing_id })
    );
    assert_eq!(
        world.upsert(Collider {
            id: existing_id,
            shape: Shape::Circle { radius: -3.0 },
            pose: Pose2::IDENTITY,
            filter: CollisionFilter::ALL,
            kind: ColliderKind::Solid,
            enabled: true,
            user_data: 999,
        }),
        Err(PhysicsError::InvalidRadius)
    );
    let unknown_id = ColliderId::new(9999);
    assert_eq!(world.set_pose(unknown_id, Pose2::IDENTITY), Err(PhysicsError::UnknownCollider { id: unknown_id }));
    assert_eq!(world.set_shape(unknown_id, valid_circle), Err(PhysicsError::UnknownCollider { id: unknown_id }));
    assert_eq!(
        world.set_filter(unknown_id, CollisionFilter::NONE),
        Err(PhysicsError::UnknownCollider { id: unknown_id })
    );
    assert_eq!(world.set_enabled(unknown_id, false), Err(PhysicsError::UnknownCollider { id: unknown_id }));
    assert_eq!(world.set_pose(existing_id, Pose2::from_xy(f64::NAN, 0.0)), Err(PhysicsError::NonFiniteValue));
    assert_eq!(world.set_shape(existing_id, Shape::Circle { radius: 0.0 }), Err(PhysicsError::InvalidRadius));
    assert_eq!(world.digest(), before_digest);
    assert_eq!(world.len(), before_len);

    // Verify first valid spawn still receives slot index 0, generation 1 (failed spawns touched nothing).
    let spawned =
        world.spawn(valid_circle, Pose2::from_xy(-10.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 1).expect("s");
    assert_eq!(spawned.id.index(), 0);
    assert_eq!(spawned.id.generation(), 1);

    // Invalid query inputs must return Err and leave output buffers untouched (not cleared).
    let sentinel_overlap = vec![OverlapHit { collider: ColliderId::new(12345), user_data: 54321 }];
    let mut ov_buf = sentinel_overlap.clone();
    assert_eq!(
        world.query_point_into(Vec2::new(f64::NAN, 0.0), QueryFilter::ALL, &mut ov_buf),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(ov_buf, sentinel_overlap);
    assert_eq!(
        world.query_point_into(Vec2::new(0.0, f64::INFINITY), QueryFilter::ALL, &mut ov_buf),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(ov_buf, sentinel_overlap);

    let inverted_aabb = Aabb { min: Vec2::new(10.0, 0.0), max: Vec2::new(5.0, 1.0) };
    assert_eq!(world.query_aabb_into(inverted_aabb, QueryFilter::ALL, &mut ov_buf), Err(PhysicsError::InvalidBounds));
    assert_eq!(ov_buf, sentinel_overlap);

    let nan_aabb = Aabb { min: Vec2::new(f64::NAN, 0.0), max: Vec2::new(1.0, 1.0) };
    assert_eq!(world.query_aabb_into(nan_aabb, QueryFilter::ALL, &mut ov_buf), Err(PhysicsError::NonFiniteValue));
    assert_eq!(ov_buf, sentinel_overlap);

    assert_eq!(
        world.query_shape_into(Shape::Circle { radius: -1.0 }, Pose2::IDENTITY, QueryFilter::ALL, &mut ov_buf),
        Err(PhysicsError::InvalidRadius)
    );
    assert_eq!(ov_buf, sentinel_overlap);
    assert_eq!(
        world.query_shape_into(valid_circle, Pose2::from_xy(f64::NAN, 0.0), QueryFilter::ALL, &mut ov_buf),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(ov_buf, sentinel_overlap);

    let sentinel_contact = vec![ContactHit {
        collider: ColliderId::new(12345),
        user_data: 54321,
        contact: Contact { point: Vec2::ZERO, normal: Vec2::X, depth: 1.0 },
    }];
    let mut ct_buf = sentinel_contact.clone();
    assert_eq!(
        world.query_contacts_into(Shape::Circle { radius: 0.0 }, Pose2::IDENTITY, QueryFilter::ALL, &mut ct_buf),
        Err(PhysicsError::InvalidRadius)
    );
    assert_eq!(ct_buf, sentinel_contact);
    assert_eq!(
        world.query_contacts_into(valid_circle, Pose2::from_xy(f64::NEG_INFINITY, 0.0), QueryFilter::ALL, &mut ct_buf),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(ct_buf, sentinel_contact);

    let valid_ray = Ray::new(Vec2::ZERO, Vec2::X).expect("ray");
    let sentinel_ray = vec![RayHit {
        collider: ColliderId::new(12345),
        user_data: 54321,
        toi: 1.0,
        point: Vec2::X,
        normal: -Vec2::X,
        started_overlapping: false,
    }];
    let mut ray_buf = sentinel_ray.clone();
    for bad_toi in [-0.001, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            world.raycast_all_into(
                valid_ray,
                bad_toi,
                QueryFilter::ALL,
                InitialOverlapPolicy::ReportAtZero,
                &mut ray_buf,
            ),
            Err(PhysicsError::InvalidMaxToi)
        );
        assert_eq!(ray_buf, sentinel_ray);
        assert_eq!(
            world.raycast_first(valid_ray, bad_toi, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero),
            Err(PhysicsError::InvalidMaxToi)
        );
    }

    let sentinel_sweep = vec![SweepHit {
        collider: ColliderId::new(12345),
        user_data: 54321,
        toi: 0.5,
        distance: 5.0,
        point: Vec2::X,
        normal: -Vec2::X,
        started_overlapping: false,
    }];
    let mut sweep_buf = sentinel_sweep.clone();
    assert_eq!(
        world.sweep_all_into(
            valid_circle,
            Pose2::IDENTITY,
            Vec2::new(f64::NAN, 0.0),
            QueryFilter::ALL,
            InitialOverlapPolicy::ReportAtZero,
            &mut sweep_buf,
        ),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(sweep_buf, sentinel_sweep);
    assert_eq!(
        world.sweep_first(
            valid_circle,
            Pose2::IDENTITY,
            Vec2::new(f64::INFINITY, 0.0),
            QueryFilter::ALL,
            InitialOverlapPolicy::ReportAtZero,
        ),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(
        world.sweep_all_into(
            Shape::Circle { radius: -2.0 },
            Pose2::IDENTITY,
            Vec2::X,
            QueryFilter::ALL,
            InitialOverlapPolicy::ReportAtZero,
            &mut sweep_buf,
        ),
        Err(PhysicsError::InvalidRadius)
    );
    assert_eq!(sweep_buf, sentinel_sweep);

    // Valid *_into queries MUST clear prior sentinel entries before writing hits.
    world.query_point_into(Vec2::new(500.0, 500.0), QueryFilter::ALL, &mut ov_buf).expect("valid query_point_into");
    assert!(ov_buf.is_empty());
    world
        .raycast_all_into(valid_ray, 1.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero, &mut ray_buf)
        .expect("valid raycast_all_into");
    assert!(ray_buf.is_empty());
    world
        .sweep_all_into(
            valid_circle,
            Pose2::from_xy(500.0, 500.0),
            Vec2::X,
            QueryFilter::ALL,
            InitialOverlapPolicy::ReportAtZero,
            &mut sweep_buf,
        )
        .expect("valid sweep_all_into");
    assert!(sweep_buf.is_empty());
}
