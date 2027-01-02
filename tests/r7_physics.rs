//! Round 7 black-box and adversarial verification suite for `simivo-physics`.
//!
//! Uses only the public `simivo_physics` API (ABI v1) and contains no game-specific types.

#![forbid(unsafe_code)]

use simivo_physics::{
    API_VERSION, Aabb, Collider, ColliderHandle, ColliderId, ColliderKind, CollisionFilter, CollisionWorld, Contact,
    ContactHit, ContactPair, DEFAULT_CELL_SIZE, GEOMETRY_EPSILON, InitialOverlapPolicy, LayerMask, OverlapHit,
    PhysicsError, Pose2, QueryFilter, Ray, RayHit, Rot2, Shape, SlideConfig, SweepHit, Vec2, closest_point,
    cmp_ray_hits, cmp_sweep_hits, contact, contains_point, overlaps, raycast_shape, shape_aabb, slide_move,
    sweep_shape,
};
use std::f64::consts::FRAC_PI_4;

const EPS: f64 = 1e-9;
const ORACLE_EPS: f64 = 1e-12;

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

fn assert_canonical_non_neg_zero(value: f64, label: &str) {
    assert!(value.is_finite(), "{label}: expected finite value, got {value}");
    assert!(
        !(value == 0.0 && value.is_sign_negative()),
        "{label}: expected canonical +0.0, got -0.0 (bits = {:#x})",
        value.to_bits()
    );
}

fn assert_unit_normal(normal: Vec2, label: &str) {
    assert!(normal.is_finite(), "{label}: normal must be finite, got {normal:?}");
    let len = normal.length();
    assert!((len - 1.0).abs() <= 1e-6, "{label}: normal must be unit length, got {normal:?} (len = {len})");
}

fn assert_contact_separates(a: Shape, pose_a: Pose2, b: Shape, pose_b: Pose2, c: Contact, label: &str) {
    assert_unit_normal(c.normal, label);
    assert!(c.depth.is_finite() && c.depth >= 0.0, "{label}: depth must be finite and >= 0, got {}", c.depth);
    assert!(c.point.is_finite(), "{label}: contact point must be finite, got {:?}", c.point);

    let boundary_pose = Pose2::new(pose_a.translation + c.normal * c.depth, pose_a.rotation);
    if let Some(residual) = contact(a, boundary_pose, b, pose_b) {
        assert!(
            residual.depth <= 1e-6,
            "{label}: residual penetration after normal * depth is too large: {}",
            residual.depth
        );
    }

    let cleared_pose = Pose2::new(pose_a.translation + c.normal * (c.depth + 1e-5), pose_a.rotation);
    assert!(
        !overlaps(a, cleared_pose, b, pose_b),
        "{label}: translating shape A by normal * (depth + 1e-5) must separate shapes"
    );
}

fn assert_contact_approx(actual: Contact, expected: Contact, tol: f64, label: &str) {
    assert_approx(actual.depth, expected.depth, tol, label);
    assert_vec2_approx(actual.normal, expected.normal, tol, label);
    assert_vec2_approx(actual.point, expected.point, tol, label);
}

fn assert_send_sync<T: Send + Sync>() {}

// ---------------------------------------------------------------------------
// Section 1: Collision Layers, Masks, Solid/Sensor & Symmetric Filtering
// ---------------------------------------------------------------------------

#[test]
fn layer_mask_valid_bits_and_invalid_bit_errors() {
    let b0 = LayerMask::bit(0).expect("bit 0 must be valid");
    let b63 = LayerMask::bit(63).expect("bit 63 must be valid");
    assert_eq!(b0, LayerMask::from_bits(1));
    assert_eq!(b63, LayerMask::from_bits(1_u64 << 63));
    assert_eq!(LayerMask::single(0), Some(b0));
    assert_eq!(LayerMask::single(63), Some(b63));

    for invalid in [64_u8, 65, 127, 255] {
        assert_eq!(LayerMask::bit(invalid), Err(PhysicsError::InvalidLayerBit { bit: invalid }));
        assert_eq!(LayerMask::single(invalid), None);
    }

    let combined = b0 | b63;
    assert!(combined.contains(b0));
    assert!(combined.contains(b63));
    assert!(combined.intersects(b0));
    assert_eq!(combined.without(b0), b63);
    assert_eq!(combined & b0, b0);
    assert_eq!(combined ^ b0, b63);
    assert!(!(!LayerMask::ALL).intersects(LayerMask::ALL));
    assert!(LayerMask::NONE.is_empty());
}

#[test]
fn collision_filter_symmetry_and_overlapping_pairs_filtering() {
    let l0 = LayerMask::bit(0).unwrap();
    let l1 = LayerMask::bit(1).unwrap();
    let l2 = LayerMask::bit(2).unwrap();

    let sym_a = CollisionFilter::new(l0, l1);
    let sym_b = CollisionFilter::new(l1, l0);
    let asym_b = CollisionFilter::new(l1, l2);

    assert!(sym_a.interacts_with(sym_b));
    assert!(sym_b.interacts_with(sym_a));
    assert!(!sym_a.interacts_with(asym_b));
    assert!(!asym_b.interacts_with(sym_a));
    assert!(!CollisionFilter::ALL.interacts_with(CollisionFilter::NONE));
    assert!(!CollisionFilter::NONE.interacts_with(CollisionFilter::ALL));

    let mut world = CollisionWorld::with_default_cell_size();
    let c_sym_a = Collider::solid(ColliderId::new(10), Shape::circle(2.0).unwrap(), Pose2::from_xy(0.0, 0.0), sym_a)
        .unwrap()
        .with_user_data(10);
    let c_sym_b = Collider::solid(ColliderId::new(20), Shape::circle(2.0).unwrap(), Pose2::from_xy(1.0, 0.0), sym_b)
        .unwrap()
        .with_user_data(20);
    // Overlaps c_sym_a geometrically, but does not accept l0 in its mask (one-way mismatch).
    let c_asym = Collider::solid(ColliderId::new(15), Shape::circle(2.0).unwrap(), Pose2::from_xy(0.5, 0.0), asym_b)
        .unwrap()
        .with_user_data(15);
    // Symmetric sensor overlapping c_sym_a.
    let c_sensor = Collider::sensor(ColliderId::new(30), Shape::circle(2.0).unwrap(), Pose2::from_xy(0.25, 0.0), sym_b)
        .unwrap()
        .with_user_data(30);
    // Disabled collider overlapping everything; must never appear.
    let c_disabled = Collider::solid(
        ColliderId::new(5),
        Shape::circle(3.0).unwrap(),
        Pose2::from_xy(0.0, 0.0),
        CollisionFilter::ALL,
    )
    .unwrap()
    .with_enabled(false);

    for col in [c_sym_b, c_disabled, c_sensor, c_asym, c_sym_a] {
        world.insert(col).unwrap();
    }

    let solid_pairs = world.overlapping_pairs(false);
    assert_eq!(solid_pairs.len(), 1);
    assert_eq!(solid_pairs[0].a, ColliderId::new(10));
    assert_eq!(solid_pairs[0].b, ColliderId::new(20));
    assert!(solid_pairs[0].a < solid_pairs[0].b);
    // Normal points from b (x=1) toward a (x=0), i.e., -X.
    assert_vec2_approx(solid_pairs[0].contact.normal, Vec2::new(-1.0, 0.0), EPS, "pair normal");
    assert_approx(solid_pairs[0].contact.depth, 3.0, EPS, "pair depth");

    let all_pairs = world.overlapping_pairs(true);
    let pair_ids: Vec<(ColliderId, ColliderId)> = all_pairs.iter().map(|p| (p.a, p.b)).collect();
    assert_eq!(pair_ids, vec![(ColliderId::new(10), ColliderId::new(20)), (ColliderId::new(10), ColliderId::new(30))]);
    for pair in &all_pairs {
        assert!(pair.a < pair.b);
        assert_unit_normal(pair.contact.normal, "all_pairs normal");
    }
}

#[test]
fn query_filter_one_way_vs_symmetric_and_kind_flags() {
    let l0 = LayerMask::bit(0).unwrap();
    let l1 = LayerMask::bit(1).unwrap();
    let l2 = LayerMask::bit(2).unwrap();
    let l3 = LayerMask::bit(3).unwrap();

    let mut world = CollisionWorld::with_default_cell_size();
    // Solid in l1 accepting l0.
    let h_solid_sym = world
        .spawn(
            Shape::circle(1.5).unwrap(),
            Pose2::from_xy(5.0, 0.0),
            CollisionFilter::new(l1, l0),
            ColliderKind::Solid,
            101,
        )
        .unwrap();
    // Solid in l1 accepting NONE (matches one-way mask l1, fails symmetric querier_layers l0).
    let h_solid_oneway = world
        .spawn(
            Shape::circle(1.5).unwrap(),
            Pose2::from_xy(5.0, 0.0),
            CollisionFilter::new(l1, LayerMask::NONE),
            ColliderKind::Solid,
            102,
        )
        .unwrap();
    // Sensor in l1 accepting l0.
    let h_sensor = world
        .spawn(
            Shape::circle(1.5).unwrap(),
            Pose2::from_xy(5.0, 0.0),
            CollisionFilter::new(l1, l0),
            ColliderKind::Sensor,
            103,
        )
        .unwrap();
    // Solid in l2 accepting ALL (must never match l1 queries).
    let _h_other_layer = world
        .spawn(
            Shape::circle(1.5).unwrap(),
            Pose2::from_xy(5.0, 0.0),
            CollisionFilter::new(l2, LayerMask::ALL),
            ColliderKind::Solid,
            104,
        )
        .unwrap();

    let one_way = QueryFilter::with_mask(l1);
    let sym = QueryFilter::with_mask(l1).with_querier_layers(l0);
    let solids_only = QueryFilter::solids(l1);
    let sensors_only = QueryFilter::sensors(l1);
    let none_kind = QueryFilter::with_mask(LayerMask::ALL).with_solids(false).with_sensors(false);
    let disjoint_layer = QueryFilter::with_mask(l3);

    let pt = Vec2::new(5.0, 0.0);
    let ids_one_way: Vec<ColliderId> =
        world.query_point(pt, one_way).unwrap().into_iter().map(|h| h.collider).collect();
    assert_eq!(ids_one_way, vec![h_solid_sym.id, h_solid_oneway.id, h_sensor.id]);

    let ids_sym: Vec<ColliderId> = world.query_point(pt, sym).unwrap().into_iter().map(|h| h.collider).collect();
    assert_eq!(ids_sym, vec![h_solid_sym.id, h_sensor.id]);

    let ids_solids: Vec<ColliderId> =
        world.query_point(pt, solids_only).unwrap().into_iter().map(|h| h.collider).collect();
    assert_eq!(ids_solids, vec![h_solid_sym.id, h_solid_oneway.id]);

    let ids_sensors: Vec<ColliderId> =
        world.query_point(pt, sensors_only).unwrap().into_iter().map(|h| h.collider).collect();
    assert_eq!(ids_sensors, vec![h_sensor.id]);

    // Non-matching filters must NEVER produce false hits across every query family.
    let probe_box = Aabb::from_center_half_extents(pt, Vec2::new(3.0, 3.0)).unwrap();
    let probe_circle = Shape::circle(1.0).unwrap();
    let probe_ray = Ray::new(Vec2::new(0.0, 0.0), Vec2::X).unwrap();
    for empty_filter in [none_kind, disjoint_layer, QueryFilter::with_mask(LayerMask::NONE)] {
        assert!(world.query_point(pt, empty_filter).unwrap().is_empty());
        assert!(world.query_aabb(probe_box, empty_filter).unwrap().is_empty());
        assert!(world.query_shape(probe_circle, Pose2::from_translation(pt), empty_filter).unwrap().is_empty());
        assert!(world.query_contacts(probe_circle, Pose2::from_translation(pt), empty_filter).unwrap().is_empty());
        assert!(
            world.raycast_first(probe_ray, 20.0, empty_filter, InitialOverlapPolicy::ReportAtZero).unwrap().is_none()
        );
        assert!(
            world.raycast_all(probe_ray, 20.0, empty_filter, InitialOverlapPolicy::ReportAtZero).unwrap().is_empty()
        );
        assert!(
            world
                .sweep_first(
                    probe_circle,
                    Pose2::from_xy(0.0, 0.0),
                    Vec2::new(10.0, 0.0),
                    empty_filter,
                    InitialOverlapPolicy::ReportAtZero,
                )
                .unwrap()
                .is_none()
        );
        assert!(
            world
                .sweep_all(
                    probe_circle,
                    Pose2::from_xy(0.0, 0.0),
                    Vec2::new(10.0, 0.0),
                    empty_filter,
                    InitialOverlapPolicy::ReportAtZero,
                )
                .unwrap()
                .is_empty()
        );
    }

    // Verify symmetric filter also filters raycast and sweep consistently.
    let ray_hits: Vec<ColliderId> = world
        .raycast_all(probe_ray, 20.0, sym, InitialOverlapPolicy::ReportAtZero)
        .unwrap()
        .into_iter()
        .map(|h| h.collider)
        .collect();
    assert_eq!(ray_hits, vec![h_solid_sym.id, h_sensor.id]);

    let sweep_hits: Vec<ColliderId> = world
        .sweep_all(
            probe_circle,
            Pose2::from_xy(0.0, 0.0),
            Vec2::new(10.0, 0.0),
            sym,
            InitialOverlapPolicy::ReportAtZero,
        )
        .unwrap()
        .into_iter()
        .map(|h| h.collider)
        .collect();
    assert_eq!(sweep_hits, vec![h_solid_sym.id, h_sensor.id]);
}

#[test]
fn query_filter_exclude_by_id_and_handle() {
    let mut world = CollisionWorld::with_default_cell_size();
    let h1 = world
        .spawn(Shape::circle(1.0).unwrap(), Pose2::from_xy(6.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 1)
        .unwrap();
    let h2 = world
        .spawn(Shape::circle(1.0).unwrap(), Pose2::from_xy(6.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 2)
        .unwrap();

    let ray = Ray::new(Vec2::new(0.0, 0.0), Vec2::X).unwrap();
    let aabb = Aabb::from_center_half_extents(Vec2::new(6.0, 0.0), Vec2::new(2.0, 2.0)).unwrap();
    let probe = Shape::circle(0.5).unwrap();

    for filter in [QueryFilter::ALL.excluding(h1.id), QueryFilter::ALL.excluding_handle(h1)] {
        assert_eq!(
            world.query_point(Vec2::new(6.0, 0.0), filter).unwrap(),
            vec![OverlapHit { collider: h2.id, user_data: 2 }]
        );
        assert_eq!(world.query_aabb(aabb, filter).unwrap(), vec![OverlapHit { collider: h2.id, user_data: 2 }]);
        assert_eq!(
            world.query_shape(probe, Pose2::from_xy(6.0, 0.0), filter).unwrap(),
            vec![OverlapHit { collider: h2.id, user_data: 2 }]
        );
        let contacts = world.query_contacts(probe, Pose2::from_xy(6.0, 0.0), filter).unwrap();
        assert_eq!(contacts.len(), 1);
        assert_eq!(contacts[0].collider, h2.id);

        let ray_hit = world
            .raycast_first(ray, 20.0, filter, InitialOverlapPolicy::ReportAtZero)
            .unwrap()
            .expect("h2 must be hit");
        assert_eq!(ray_hit.collider, h2.id);

        let sweep_hit = world
            .sweep_first(
                probe,
                Pose2::from_xy(0.0, 0.0),
                Vec2::new(10.0, 0.0),
                filter,
                InitialOverlapPolicy::ReportAtZero,
            )
            .unwrap()
            .expect("h2 must be swept");
        assert_eq!(sweep_hit.collider, h2.id);
    }
}

#[test]
fn world_send_sync_and_api_version_contract() {
    assert_send_sync::<CollisionWorld>();
    assert_eq!(API_VERSION, 1);
    assert_eq!(DEFAULT_CELL_SIZE, 16.0);

    let world = CollisionWorld::default();
    assert_eq!(world.cell_size(), DEFAULT_CELL_SIZE);
    assert_eq!(world.world_generation(), 1);
    assert!(world.is_empty());
    assert_eq!(world.len(), 0);
}

// ---------------------------------------------------------------------------
// Section 2: Tangent, Grazing Boundary & Closed-Interval Determinism
// ---------------------------------------------------------------------------

#[test]
fn closed_boundary_point_containment_all_shapes() {
    // AABB closed boundary (corners & edges).
    let aabb = Aabb::new(Vec2::new(-1.0, 1.0), Vec2::new(3.0, 3.0)).unwrap();
    assert!(aabb.contains_point(Vec2::new(-1.0, 1.0)));
    assert!(aabb.contains_point(Vec2::new(3.0, 3.0)));
    assert!(aabb.contains_point(Vec2::new(1.0, 3.0)));
    assert!(!aabb.contains_point(Vec2::new(3.0 + 1e-6, 2.0)));
    assert!(!aabb.contains_point(Vec2::new(1.0, 1.0 - 1e-6)));

    // Circle closed boundary (exact binary coordinates including 3-4-5 diagonal: 1.5^2 + 2.0^2 = 2.5^2).
    let circle = Shape::circle(2.5).unwrap();
    let circle_pose = Pose2::from_xy(3.0, -2.0);
    for on_boundary in
        [Vec2::new(5.5, -2.0), Vec2::new(0.5, -2.0), Vec2::new(3.0, 0.5), Vec2::new(3.0, -4.5), Vec2::new(4.5, 0.0)]
    {
        assert!(contains_point(circle, circle_pose, on_boundary), "circle boundary {on_boundary:?} must be contained");
        assert_vec2_approx(closest_point(circle, circle_pose, on_boundary), on_boundary, EPS, "circle closest");
        assert!(shape_aabb(circle, circle_pose).contains_point(on_boundary));
    }
    assert!(!contains_point(circle, circle_pose, Vec2::new(5.5 + 1e-6, -2.0)));
    assert!(!contains_point(circle, circle_pose, Vec2::new(4.5 + 1e-6, 0.0)));

    // Axis-aligned and quarter-turn rotated Box closed boundary.
    let rect = Shape::box_half_extents(Vec2::new(2.0, 1.0)).unwrap();
    let rect_pose = Pose2::from_xy(1.0, 2.0);
    for on_boundary in [Vec2::new(3.0, 3.0), Vec2::new(-1.0, 1.0), Vec2::new(3.0, 2.0), Vec2::new(1.0, 3.0)] {
        assert!(contains_point(rect, rect_pose, on_boundary), "box boundary {on_boundary:?} must be contained");
        assert_vec2_approx(closest_point(rect, rect_pose, on_boundary), on_boundary, EPS, "box closest");
    }
    assert!(!contains_point(rect, rect_pose, Vec2::new(3.0 + 1e-6, 2.0)));
    assert!(!contains_point(rect, rect_pose, Vec2::new(1.0, 3.0 + 1e-6)));

    let rot_box_pose = Pose2::new(Vec2::new(1.0, 2.0), Rot2::QUARTER_TURN);
    // Half extents swap to (1.0, 2.0) in world space: x in [0, 2], y in [0, 4].
    assert!(contains_point(rect, rot_box_pose, Vec2::new(2.0, 4.0)));
    assert!(contains_point(rect, rot_box_pose, Vec2::new(0.0, 0.0)));
    assert!(!contains_point(rect, rot_box_pose, Vec2::new(2.0 + 1e-6, 2.0)));
    assert!(!contains_point(rect, rot_box_pose, Vec2::new(1.0, 4.0 + 1e-6)));

    // Capsule closed boundary (side, endcap, and degenerate a == b circle-equivalent capsule).
    let cap = Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 1.0).unwrap();
    for on_boundary in [Vec2::new(0.0, 1.0), Vec2::new(0.0, -1.0), Vec2::new(3.0, 0.0), Vec2::new(-3.0, 0.0)] {
        assert!(contains_point(cap, Pose2::IDENTITY, on_boundary));
    }
    assert!(!contains_point(cap, Pose2::IDENTITY, Vec2::new(3.0 + 1e-6, 0.0)));
    assert!(!contains_point(cap, Pose2::IDENTITY, Vec2::new(0.0, 1.0 + 1e-6)));

    let deg_cap = Shape::capsule(Vec2::new(1.0, 1.0), Vec2::new(1.0, 1.0), 2.0).unwrap();
    assert!(contains_point(deg_cap, Pose2::IDENTITY, Vec2::new(3.0, 1.0)));
    assert!(!contains_point(deg_cap, Pose2::IDENTITY, Vec2::new(3.0 + 1e-6, 1.0)));

    // Segment closed boundary (endpoints & midpoint).
    let seg = Shape::segment(Vec2::new(0.0, 0.0), Vec2::new(4.0, 0.0)).unwrap();
    assert!(contains_point(seg, Pose2::IDENTITY, Vec2::new(0.0, 0.0)));
    assert!(contains_point(seg, Pose2::IDENTITY, Vec2::new(2.0, 0.0)));
    assert!(contains_point(seg, Pose2::IDENTITY, Vec2::new(4.0, 0.0)));
    assert!(!contains_point(seg, Pose2::IDENTITY, Vec2::new(2.0, 1e-6)));
    assert!(!contains_point(seg, Pose2::IDENTITY, Vec2::new(4.0 + 1e-6, 0.0)));
}

#[test]
fn pairwise_grazing_contact_zero_depth_and_unit_normal() {
    // Two circles at exact dist == r1 + r2 (2.0 + 3.0 == 5.0).
    let c1 = Shape::circle(2.0).unwrap();
    let c2 = Shape::circle(3.0).unwrap();
    let p1 = Pose2::from_xy(0.0, 0.0);
    let p2 = Pose2::from_xy(5.0, 0.0);
    assert!(overlaps(c1, p1, c2, p2));
    let hit = contact(c1, p1, c2, p2).expect("grazing circles must produce contact");
    assert_approx(hit.depth, 0.0, GEOMETRY_EPSILON, "grazing circle depth");
    assert_canonical_non_neg_zero(hit.depth, "grazing circle depth sign");
    assert_unit_normal(hit.normal, "grazing circle normal");
    assert_vec2_approx(hit.normal, Vec2::new(-1.0, 0.0), EPS, "grazing circle normal dir");

    assert!(!overlaps(c1, p1, c2, Pose2::from_xy(5.0 + 1e-6, 0.0)));
    assert!(contact(c1, p1, c2, Pose2::from_xy(5.0 + 1e-6, 0.0)).is_none());

    // Two boxes touching along an edge.
    let box_shape = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let ba = Pose2::from_xy(0.0, 0.0);
    let bb_edge = Pose2::from_xy(2.0, 0.0);
    assert!(overlaps(box_shape, ba, box_shape, bb_edge));
    let edge_contact = contact(box_shape, ba, box_shape, bb_edge).expect("edge-grazing boxes must produce contact");
    assert_approx(edge_contact.depth, 0.0, GEOMETRY_EPSILON, "edge box depth");
    assert_canonical_non_neg_zero(edge_contact.depth, "edge box depth sign");
    assert_unit_normal(edge_contact.normal, "edge box normal");
    assert_vec2_approx(edge_contact.normal, Vec2::new(-1.0, 0.0), EPS, "edge box normal dir");

    assert!(!overlaps(box_shape, ba, box_shape, Pose2::from_xy(2.0 + 1e-6, 0.0)));
    assert!(contact(box_shape, ba, box_shape, Pose2::from_xy(2.0 + 1e-6, 0.0)).is_none());

    // Two boxes touching at an exact corner.
    let bb_corner = Pose2::from_xy(2.0, 2.0);
    assert!(overlaps(box_shape, ba, box_shape, bb_corner));
    let corner_contact =
        contact(box_shape, ba, box_shape, bb_corner).expect("corner-grazing boxes must produce contact");
    assert_approx(corner_contact.depth, 0.0, GEOMETRY_EPSILON, "corner box depth");
    assert_canonical_non_neg_zero(corner_contact.depth, "corner box depth sign");
    assert_unit_normal(corner_contact.normal, "corner box normal");
    assert!(
        corner_contact.normal.dot(ba.translation - bb_corner.translation) > 0.0,
        "corner contact normal must point from B toward A: {:?}",
        corner_contact.normal
    );

    // Circle grazing segment endpoint.
    let seg = Shape::segment(Vec2::new(2.0, 0.0), Vec2::new(6.0, 0.0)).unwrap();
    let unit_circle = Shape::circle(2.0).unwrap();
    assert!(overlaps(unit_circle, Pose2::IDENTITY, seg, Pose2::IDENTITY));
    let seg_contact =
        contact(unit_circle, Pose2::IDENTITY, seg, Pose2::IDENTITY).expect("circle grazing segment must contact");
    assert_approx(seg_contact.depth, 0.0, GEOMETRY_EPSILON, "circle-segment grazing depth");
    assert_unit_normal(seg_contact.normal, "circle-segment grazing normal");
}

#[test]
fn tangent_rays_all_shapes_deterministic_and_canonical_zero() {
    // 1. Tangent ray against Circle.
    let circle = Shape::circle(1.0).unwrap();
    let circle_pose = Pose2::from_xy(5.0, 0.0);
    let ray_circle = Ray::new(Vec2::new(0.0, 1.0), Vec2::X).unwrap();
    let hit_circle = raycast_shape(ray_circle, 10.0, circle, circle_pose, InitialOverlapPolicy::ReportAtZero)
        .expect("tangent ray must hit circle");
    assert!(!hit_circle.started_overlapping);
    assert_approx(hit_circle.toi, 5.0, 1e-6, "circle tangent toi");
    assert_vec2_approx(hit_circle.point, Vec2::new(5.0, 1.0), 1e-6, "circle tangent point");
    assert_unit_normal(hit_circle.normal, "circle tangent normal");
    assert_vec2_approx(hit_circle.normal, Vec2::Y, 1e-6, "circle tangent normal dir");

    // 2. Tangent ray against axis-aligned Box (grazing top edge y = 1.0).
    let aabb_box = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let box_pose = Pose2::from_xy(5.0, 0.0);
    let hit_aabb_box = raycast_shape(ray_circle, 10.0, aabb_box, box_pose, InitialOverlapPolicy::ReportAtZero)
        .expect("edge-grazing ray must hit axis-aligned box");
    assert!(!hit_aabb_box.started_overlapping);
    assert_approx(hit_aabb_box.toi, 4.0, 1e-6, "aabb box tangent toi");
    assert_vec2_approx(hit_aabb_box.point, Vec2::new(4.0, 1.0), 1e-6, "aabb box tangent point");
    assert_unit_normal(hit_aabb_box.normal, "aabb box tangent normal");

    // 3. Vertex-grazing tangent ray against rotated Box (3-4-5 rotation).
    let rot_box = Shape::box_half_extents(Vec2::new(5.0, 5.0)).unwrap();
    let rot_pose = Pose2::new(Vec2::new(10.0, 0.0), Rot2::from_cos_sin(0.6, 0.8).unwrap());
    let top_vertex = rot_pose.transform_point(Vec2::new(5.0, 5.0));
    let ray_rot = Ray::new(Vec2::new(0.0, top_vertex.y), Vec2::X).unwrap();
    let hit_rot = raycast_shape(ray_rot, 20.0, rot_box, rot_pose, InitialOverlapPolicy::ReportAtZero)
        .expect("vertex-grazing ray must hit rotated box");
    assert!(!hit_rot.started_overlapping);
    assert_approx(hit_rot.toi, top_vertex.x, 1e-5, "rotated box vertex-grazing toi");
    assert_vec2_approx(hit_rot.point, top_vertex, 1e-5, "rotated box vertex-grazing point");
    assert_unit_normal(hit_rot.normal, "rotated box vertex-grazing normal");

    // 4. Tangent rays against Capsule (endcap tangent and straight-side tangent).
    let capsule = Shape::capsule(Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0), 1.0).unwrap();
    let cap_pose = Pose2::from_xy(5.0, 0.0);
    let ray_cap_top = Ray::new(Vec2::new(0.0, 3.0), Vec2::X).unwrap();
    let hit_cap_top = raycast_shape(ray_cap_top, 10.0, capsule, cap_pose, InitialOverlapPolicy::ReportAtZero)
        .expect("endcap tangent ray must hit capsule");
    assert!(!hit_cap_top.started_overlapping);
    assert_approx(hit_cap_top.toi, 5.0, 1e-6, "capsule endcap tangent toi");
    assert_vec2_approx(hit_cap_top.point, Vec2::new(5.0, 3.0), 1e-6, "capsule endcap tangent point");
    assert_unit_normal(hit_cap_top.normal, "capsule endcap tangent normal");

    let ray_cap_side = Ray::new(Vec2::new(4.0, -5.0), Vec2::Y).unwrap();
    let hit_cap_side = raycast_shape(ray_cap_side, 10.0, capsule, cap_pose, InitialOverlapPolicy::ReportAtZero)
        .expect("side tangent ray must hit capsule");
    assert!(!hit_cap_side.started_overlapping);
    assert_approx(hit_cap_side.toi, 3.0, 1e-6, "capsule side tangent toi");
    assert_vec2_approx(hit_cap_side.point, Vec2::new(4.0, -2.0), 1e-6, "capsule side tangent point");
    assert_unit_normal(hit_cap_side.normal, "capsule side tangent normal");

    // 5. Collinear and endpoint-grazing rays against Segment.
    let segment = Shape::segment(Vec2::new(4.0, 0.0), Vec2::new(8.0, 0.0)).unwrap();
    let ray_collinear = Ray::new(Vec2::new(0.0, 0.0), Vec2::X).unwrap();
    let hit_collinear =
        raycast_shape(ray_collinear, 10.0, segment, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero)
            .expect("collinear ray must hit segment");
    assert!(!hit_collinear.started_overlapping);
    assert_approx(hit_collinear.toi, 4.0, 1e-6, "collinear segment toi");
    assert_vec2_approx(hit_collinear.point, Vec2::new(4.0, 0.0), 1e-6, "collinear segment point");
    assert_unit_normal(hit_collinear.normal, "collinear segment normal");

    let ray_ep_a = Ray::new(Vec2::new(4.0, -3.0), Vec2::Y).unwrap();
    let hit_ep_a = raycast_shape(ray_ep_a, 10.0, segment, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero)
        .expect("endpoint-a grazing ray must hit segment");
    assert!(!hit_ep_a.started_overlapping);
    assert_approx(hit_ep_a.toi, 3.0, 1e-6, "segment endpoint-a toi");
    assert_vec2_approx(hit_ep_a.point, Vec2::new(4.0, 0.0), 1e-6, "segment endpoint-a point");
    assert_unit_normal(hit_ep_a.normal, "segment endpoint-a normal");

    let ray_ep_b = Ray::new(Vec2::new(8.0, 3.0), Vec2::new(0.0, -1.0)).unwrap();
    let hit_ep_b = raycast_shape(ray_ep_b, 10.0, segment, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero)
        .expect("endpoint-b grazing ray must hit segment");
    assert!(!hit_ep_b.started_overlapping);
    assert_approx(hit_ep_b.toi, 3.0, 1e-6, "segment endpoint-b toi");
    assert_vec2_approx(hit_ep_b.point, Vec2::new(8.0, 0.0), 1e-6, "segment endpoint-b point");
    assert_unit_normal(hit_ep_b.normal, "segment endpoint-b normal");

    // 6. Canonical +0.0 (never -0.0) on boundary-origin hits across all shapes and world raycast.
    let neg_zero_ray = Ray::new(Vec2::new(-0.0, -0.0), Vec2::X).unwrap();
    assert_canonical_non_neg_zero(neg_zero_ray.origin().x, "ray origin x");
    assert_canonical_non_neg_zero(neg_zero_ray.origin().y, "ray origin y");

    let boundary_cases = [
        (Shape::circle(1.0).unwrap(), Pose2::from_xy(0.0, -1.0)),
        (Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap(), Pose2::from_xy(0.0, -1.0)),
        (Shape::capsule(Vec2::new(0.0, -2.0), Vec2::new(0.0, -1.0), 1.0).unwrap(), Pose2::IDENTITY),
        (Shape::segment(Vec2::new(0.0, 0.0), Vec2::new(3.0, 0.0)).unwrap(), Pose2::IDENTITY),
    ];
    for (shape, pose) in boundary_cases {
        let hit = raycast_shape(neg_zero_ray, -0.0, shape, pose, InitialOverlapPolicy::ReportAtZero)
            .expect("origin on closed boundary must hit at toi = +0.0");
        assert_eq!(hit.toi, 0.0);
        assert_canonical_non_neg_zero(hit.toi, "shape raycast canonical +0.0 toi");

        let mut world = CollisionWorld::with_default_cell_size();
        world.spawn(shape, pose, CollisionFilter::ALL, ColliderKind::Solid, 1).unwrap();
        let w_hit = world
            .raycast_first(neg_zero_ray, -0.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
            .unwrap()
            .expect("world raycast on closed boundary must hit at +0.0");
        assert_eq!(w_hit.toi, 0.0);
        assert_canonical_non_neg_zero(w_hit.toi, "world raycast canonical +0.0 toi");
    }
}

#[test]
fn raycast_closed_interval_max_toi_inclusion_and_exclusion() {
    let mut world = CollisionWorld::with_default_cell_size();
    let circle_h = world
        .spawn(Shape::circle(1.0).unwrap(), Pose2::from_xy(6.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 10)
        .unwrap();
    let box_h = world
        .spawn(
            Shape::box_half_extents(Vec2::new(1.0, 2.0)).unwrap(),
            Pose2::from_xy(6.0, 10.0),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            20,
        )
        .unwrap();

    // Ray toward circle: surface at x = 5.0.
    let ray_c = Ray::new(Vec2::new(0.0, 0.0), Vec2::X).unwrap();
    let hit_exact_c = world
        .raycast_first(ray_c, 5.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
        .unwrap()
        .expect("toi == max_toi must be included");
    assert_eq!(hit_exact_c.collider, circle_h.id);
    assert_approx(hit_exact_c.toi, 5.0, EPS, "circle exact max_toi");
    assert_vec2_approx(hit_exact_c.point, Vec2::new(5.0, 0.0), EPS, "circle exact point");
    assert_vec2_approx(hit_exact_c.normal, Vec2::new(-1.0, 0.0), EPS, "circle exact normal");
    assert!(
        world.raycast_first(ray_c, 5.0 - 1e-4, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).unwrap().is_none()
    );

    // Ray toward box: front face at x = 5.0.
    let ray_b = Ray::new(Vec2::new(0.0, 10.0), Vec2::X).unwrap();
    let hit_exact_b = world
        .raycast_first(ray_b, 5.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
        .unwrap()
        .expect("box hit at exact max_toi must be included");
    assert_eq!(hit_exact_b.collider, box_h.id);
    assert_approx(hit_exact_b.toi, 5.0, EPS, "box exact max_toi");
    assert!(
        world.raycast_first(ray_b, 5.0 - 1e-4, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).unwrap().is_none()
    );

    // max_toi == 0.0 misses outside targets and hits when starting inside/on boundary.
    assert!(world.raycast_first(ray_c, 0.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).unwrap().is_none());
    let inside_ray = Ray::new(Vec2::new(6.0, 0.0), Vec2::X).unwrap();
    let zero_hit = world
        .raycast_first(inside_ray, 0.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
        .unwrap()
        .expect("inside ray with max_toi = 0 must hit");
    assert_eq!(zero_hit.collider, circle_h.id);
    assert!(zero_hit.started_overlapping);
    assert_eq!(zero_hit.toi, 0.0);
    assert_canonical_non_neg_zero(zero_hit.toi, "max_toi=0 hit toi");
}

#[test]
fn sweep_closed_interval_toi_one_and_grazing_pass() {
    // Circle-vs-Circle exact toi == 1.0 (gap = 3.0, motion = 3.0).
    let circle = Shape::circle(1.0).unwrap();
    let hit_c = sweep_shape(
        circle,
        Pose2::from_xy(0.0, 0.0),
        Vec2::new(3.0, 0.0),
        circle,
        Pose2::from_xy(5.0, 0.0),
        InitialOverlapPolicy::ReportAtZero,
    )
    .expect("circle sweep at exact toi == 1.0 must hit");
    assert!(!hit_c.started_overlapping);
    assert_approx(hit_c.toi, 1.0, 1e-6, "circle sweep exact toi == 1.0");
    assert_approx(hit_c.distance, 3.0, 1e-6, "circle sweep exact distance");
    assert_vec2_approx(hit_c.normal, Vec2::new(-1.0, 0.0), 1e-6, "circle sweep normal");

    assert!(
        sweep_shape(
            circle,
            Pose2::from_xy(0.0, 0.0),
            Vec2::new(3.0 - 1e-4, 0.0),
            circle,
            Pose2::from_xy(5.0, 0.0),
            InitialOverlapPolicy::ReportAtZero,
        )
        .is_none()
    );

    // Box-vs-Box exact toi == 1.0 (half_extents = 1.0, centers 0 -> 5, gap = 3.0).
    let unit_box = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let hit_b = sweep_shape(
        unit_box,
        Pose2::from_xy(0.0, 0.0),
        Vec2::new(3.0, 0.0),
        unit_box,
        Pose2::from_xy(5.0, 0.0),
        InitialOverlapPolicy::ReportAtZero,
    )
    .expect("box sweep at exact toi == 1.0 must hit");
    assert!(!hit_b.started_overlapping);
    assert_approx(hit_b.toi, 1.0, 1e-6, "box sweep exact toi == 1.0");
    assert_approx(hit_b.distance, 3.0, 1e-6, "box sweep exact distance");
    assert_unit_normal(hit_b.normal, "box sweep normal");

    assert!(
        sweep_shape(
            unit_box,
            Pose2::from_xy(0.0, 0.0),
            Vec2::new(3.0 - 1e-4, 0.0),
            unit_box,
            Pose2::from_xy(5.0, 0.0),
            InitialOverlapPolicy::ReportAtZero,
        )
        .is_none()
    );

    // Exact tangent / grazing sweep: circle (r=1) passing at y=2.0 over circle (r=1) at (5.0, 0.0).
    let graze = sweep_shape(
        circle,
        Pose2::from_xy(0.0, 2.0),
        Vec2::new(10.0, 0.0),
        circle,
        Pose2::from_xy(5.0, 0.0),
        InitialOverlapPolicy::ReportAtZero,
    )
    .expect("exact tangent circle sweep must hit");
    assert!(!graze.started_overlapping);
    assert_approx(graze.toi, 0.5, 1e-6, "grazing sweep toi");
    assert_approx(graze.distance, 5.0, 1e-6, "grazing sweep distance");
    assert_vec2_approx(graze.normal, Vec2::Y, 1e-6, "grazing sweep normal");

    // Grazing slide along a wall via slide_move (shallow impact angle).
    let mut world = CollisionWorld::with_default_cell_size();
    world
        .spawn(
            Shape::box_half_extents(Vec2::new(20.0, 1.0)).unwrap(),
            Pose2::from_xy(5.0, 0.0),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            1,
        )
        .unwrap();
    let res = slide_move(
        &world,
        circle,
        Pose2::from_xy(0.0, 2.01),
        Vec2::new(8.0, -0.05),
        QueryFilter::solids(LayerMask::ALL),
        SlideConfig::default(),
    )
    .unwrap();
    assert!(res.pose.translation.x > 7.5, "grazing slide must keep tangent travel, got {:?}", res.pose.translation);
    assert!(res.pose.translation.y >= 2.0 - 1e-5, "grazing slide must not penetrate wall: {:?}", res.pose.translation);
    assert!(
        world
            .query_contacts(circle, res.pose, QueryFilter::solids(LayerMask::ALL))
            .unwrap()
            .iter()
            .all(|c| c.contact.depth <= 1e-5)
    );
}

// ---------------------------------------------------------------------------
// Section 3: Initial Overlap & Degenerate / Non-Finite Inputs (No Panic!)
// ---------------------------------------------------------------------------

#[test]
fn invalid_constructors_return_explicit_errors_without_panicking() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(Rot2::from_cos_sin(bad, 0.0), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Rot2::from_cos_sin(1.0, bad), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Rot2::from_radians(bad), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Pose2::from_xy_radians(bad, 0.0, 0.0), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Pose2::from_xy_radians(0.0, 0.0, bad), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Pose2::from_xy(bad, 1.0).validate(), Err(PhysicsError::NonFiniteValue));

        assert_eq!(Shape::circle(bad), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Shape::box_half_extents(Vec2::new(bad, 1.0)), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Shape::rect(1.0, bad), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Shape::capsule(Vec2::new(bad, 0.0), Vec2::X, 1.0), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Shape::capsule(Vec2::ZERO, Vec2::X, bad), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Shape::segment(Vec2::ZERO, Vec2::new(0.0, bad)), Err(PhysicsError::NonFiniteValue));

        assert_eq!(Aabb::new(Vec2::new(bad, 0.0), Vec2::X), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Aabb::from_center_half_extents(Vec2::ZERO, Vec2::new(bad, 1.0)), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Aabb::from_points(Vec2::ZERO, Vec2::new(1.0, bad)), Err(PhysicsError::NonFiniteValue));
        let valid_aabb = Aabb::new(Vec2::ZERO, Vec2::new(2.0, 2.0)).unwrap();
        assert_eq!(valid_aabb.expand(bad), Err(PhysicsError::NonFiniteValue));

        assert_eq!(Ray::new(Vec2::new(bad, 0.0), Vec2::X), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Ray::new(Vec2::ZERO, Vec2::new(bad, 1.0)), Err(PhysicsError::NonFiniteValue));
        assert_eq!(Ray::from_segment(Vec2::ZERO, Vec2::new(bad, 0.0)), Err(PhysicsError::NonFiniteValue));

        assert_eq!(CollisionWorld::new(bad).unwrap_err(), PhysicsError::InvalidCellSize);

        let bad_skin = SlideConfig { max_iterations: 4, skin_width: bad, min_step_epsilon: 1e-9 };
        assert_eq!(bad_skin.validate(), Err(PhysicsError::NonFiniteValue));
        let bad_eps = SlideConfig { max_iterations: 4, skin_width: 1e-4, min_step_epsilon: bad };
        assert_eq!(bad_eps.validate(), Err(PhysicsError::NonFiniteValue));
    }

    // InvalidRadius
    for bad_r in [0.0, -0.0, -1e-9, -5.0] {
        assert_eq!(Shape::circle(bad_r), Err(PhysicsError::InvalidRadius));
        assert_eq!(Shape::capsule(Vec2::ZERO, Vec2::X, bad_r), Err(PhysicsError::InvalidRadius));
    }

    // InvalidHalfExtents
    for bad_he in [Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(-1.0, 2.0), Vec2::new(2.0, -0.5)] {
        assert_eq!(Shape::box_half_extents(bad_he), Err(PhysicsError::InvalidHalfExtents));
    }
    assert_eq!(Shape::rect(0.0, 2.0), Err(PhysicsError::InvalidHalfExtents));
    assert_eq!(Shape::rect(2.0, -1.0), Err(PhysicsError::InvalidHalfExtents));
    let zero_area = Aabb::new(Vec2::new(1.0, 1.0), Vec2::new(1.0, 3.0)).unwrap();
    assert_eq!(
        Collider::from_aabb(ColliderId::new(1), zero_area, CollisionFilter::ALL, ColliderKind::Solid),
        Err(PhysicsError::InvalidHalfExtents)
    );

    // DegenerateSegment
    assert_eq!(Shape::segment(Vec2::new(2.0, -3.0), Vec2::new(2.0, -3.0)), Err(PhysicsError::DegenerateSegment));

    // InvalidBounds
    assert_eq!(Aabb::new(Vec2::new(2.0, 0.0), Vec2::new(1.0, 1.0)), Err(PhysicsError::InvalidBounds));
    assert_eq!(Aabb::new(Vec2::new(0.0, 3.0), Vec2::new(1.0, 2.0)), Err(PhysicsError::InvalidBounds));
    assert_eq!(Aabb::from_center_half_extents(Vec2::ZERO, Vec2::new(-0.5, 1.0)), Err(PhysicsError::InvalidBounds));
    let unit_aabb = Aabb::new(Vec2::ZERO, Vec2::new(1.0, 1.0)).unwrap();
    assert_eq!(unit_aabb.expand(-1.0), Err(PhysicsError::InvalidBounds));

    // InvalidDirection
    assert_eq!(Ray::new(Vec2::ZERO, Vec2::ZERO), Err(PhysicsError::InvalidDirection));
    assert_eq!(Ray::from_segment(Vec2::new(1.0, 2.0), Vec2::new(1.0, 2.0)), Err(PhysicsError::InvalidDirection));
    assert_eq!(Rot2::from_cos_sin(0.0, 0.0), Err(PhysicsError::InvalidDirection));

    // InvalidCellSize
    assert_eq!(CollisionWorld::new(0.0).unwrap_err(), PhysicsError::InvalidCellSize);
    assert_eq!(CollisionWorld::new(-4.0).unwrap_err(), PhysicsError::InvalidCellSize);

    // InvalidSlideConfig
    assert_eq!(
        SlideConfig { max_iterations: 0, skin_width: 1e-4, min_step_epsilon: 1e-9 }.validate(),
        Err(PhysicsError::InvalidSlideConfig)
    );
    assert_eq!(
        SlideConfig { max_iterations: 4, skin_width: -1e-4, min_step_epsilon: 1e-9 }.validate(),
        Err(PhysicsError::InvalidSlideConfig)
    );
    assert_eq!(
        SlideConfig { max_iterations: 4, skin_width: 1e-4, min_step_epsilon: -1e-9 }.validate(),
        Err(PhysicsError::InvalidSlideConfig)
    );
}

#[test]
fn world_methods_reject_invalid_and_non_finite_inputs_without_mutating_state() {
    let mut world = CollisionWorld::with_default_cell_size();
    let existing_id = ColliderId::new(42);
    let valid_col =
        Collider::solid(existing_id, Shape::circle(1.0).unwrap(), Pose2::from_xy(2.0, 3.0), CollisionFilter::ALL)
            .unwrap();
    world.insert(valid_col).unwrap();
    let digest_before = world.digest();

    // Duplicate & unknown IDs.
    assert_eq!(world.insert(valid_col), Err(PhysicsError::DuplicateCollider { id: existing_id }));
    let missing_id = ColliderId::new(999);
    assert_eq!(world.set_pose(missing_id, Pose2::IDENTITY), Err(PhysicsError::UnknownCollider { id: missing_id }));
    assert_eq!(
        world.set_shape(missing_id, Shape::circle(1.0).unwrap()),
        Err(PhysicsError::UnknownCollider { id: missing_id })
    );
    assert_eq!(
        world.set_filter(missing_id, CollisionFilter::ALL),
        Err(PhysicsError::UnknownCollider { id: missing_id })
    );
    assert_eq!(world.set_enabled(missing_id, false), Err(PhysicsError::UnknownCollider { id: missing_id }));

    // Unvalidated struct literals passed directly to mutators.
    let bad_circle = Shape::Circle { radius: -1.0 };
    let bad_box = Shape::Box { half_extents: Vec2::new(1.0, 0.0) };
    let bad_seg = Shape::Segment { a: Vec2::X, b: Vec2::X };
    let nan_pose = Pose2::from_xy(f64::NAN, 0.0);
    let inv_aabb = Aabb { min: Vec2::new(5.0, 0.0), max: Vec2::new(1.0, 1.0) };
    let nan_aabb = Aabb { min: Vec2::new(f64::NAN, 0.0), max: Vec2::new(1.0, 1.0) };

    assert_eq!(
        world.spawn(bad_circle, Pose2::IDENTITY, CollisionFilter::ALL, ColliderKind::Solid, 0),
        Err(PhysicsError::InvalidRadius)
    );
    assert_eq!(
        world.spawn(bad_box, Pose2::IDENTITY, CollisionFilter::ALL, ColliderKind::Solid, 0),
        Err(PhysicsError::InvalidHalfExtents)
    );
    assert_eq!(
        world.spawn(bad_seg, Pose2::IDENTITY, CollisionFilter::ALL, ColliderKind::Solid, 0),
        Err(PhysicsError::DegenerateSegment)
    );
    assert_eq!(
        world.spawn(Shape::circle(1.0).unwrap(), nan_pose, CollisionFilter::ALL, ColliderKind::Solid, 0),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(world.set_pose(existing_id, nan_pose), Err(PhysicsError::NonFiniteValue));
    assert_eq!(world.set_shape(existing_id, bad_circle), Err(PhysicsError::InvalidRadius));
    let bad_collider = Collider {
        id: ColliderId::new(77),
        shape: Shape::Circle { radius: f64::INFINITY },
        pose: Pose2::IDENTITY,
        filter: CollisionFilter::ALL,
        kind: ColliderKind::Solid,
        enabled: true,
        user_data: 0,
    };
    assert_eq!(world.insert(bad_collider), Err(PhysicsError::NonFiniteValue));
    assert_eq!(world.upsert(bad_collider), Err(PhysicsError::NonFiniteValue));

    // Queries with non-finite or invalid inputs.
    assert_eq!(world.query_point(Vec2::new(f64::NAN, 0.0), QueryFilter::ALL), Err(PhysicsError::NonFiniteValue));
    assert_eq!(world.query_point(Vec2::new(0.0, f64::INFINITY), QueryFilter::ALL), Err(PhysicsError::NonFiniteValue));
    assert_eq!(world.query_aabb(inv_aabb, QueryFilter::ALL), Err(PhysicsError::InvalidBounds));
    assert_eq!(world.query_aabb(nan_aabb, QueryFilter::ALL), Err(PhysicsError::NonFiniteValue));
    assert_eq!(world.query_shape(bad_circle, Pose2::IDENTITY, QueryFilter::ALL), Err(PhysicsError::InvalidRadius));
    assert_eq!(
        world.query_shape(Shape::circle(1.0).unwrap(), nan_pose, QueryFilter::ALL),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(world.query_contacts(bad_seg, Pose2::IDENTITY, QueryFilter::ALL), Err(PhysicsError::DegenerateSegment));
    assert_eq!(
        world.query_contacts(Shape::circle(1.0).unwrap(), nan_pose, QueryFilter::ALL),
        Err(PhysicsError::NonFiniteValue)
    );

    // Raycast with negative and non-finite max_toi.
    let ray = Ray::new(Vec2::ZERO, Vec2::X).unwrap();
    for neg_toi in [-1.0, -1e-12] {
        assert_eq!(
            world.raycast_first(ray, neg_toi, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero),
            Err(PhysicsError::InvalidMaxToi)
        );
        assert_eq!(
            world.raycast_all(ray, neg_toi, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero),
            Err(PhysicsError::InvalidMaxToi)
        );
    }
    for non_finite_toi in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let first_err = world.raycast_first(ray, non_finite_toi, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero);
        assert!(
            matches!(first_err, Err(PhysicsError::InvalidMaxToi | PhysicsError::NonFiniteValue)),
            "unexpected raycast_first result for {non_finite_toi}: {first_err:?}"
        );
        let all_err = world.raycast_all(ray, non_finite_toi, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero);
        assert!(
            matches!(all_err, Err(PhysicsError::InvalidMaxToi | PhysicsError::NonFiniteValue)),
            "unexpected raycast_all result for {non_finite_toi}: {all_err:?}"
        );
    }

    // Sweep and slide_move with invalid motion, shape, pose, or config.
    assert_eq!(
        world.sweep_first(
            Shape::circle(1.0).unwrap(),
            Pose2::IDENTITY,
            Vec2::new(f64::NAN, 0.0),
            QueryFilter::ALL,
            InitialOverlapPolicy::ReportAtZero,
        ),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(
        world.sweep_all(bad_box, Pose2::IDENTITY, Vec2::X, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero,),
        Err(PhysicsError::InvalidHalfExtents)
    );
    assert_eq!(
        slide_move(
            &world,
            Shape::circle(1.0).unwrap(),
            Pose2::IDENTITY,
            Vec2::new(f64::INFINITY, 0.0),
            QueryFilter::ALL,
            SlideConfig::default(),
        ),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(
        slide_move(
            &world,
            Shape::circle(1.0).unwrap(),
            Pose2::IDENTITY,
            Vec2::X,
            QueryFilter::ALL,
            SlideConfig { max_iterations: 0, skin_width: 1e-4, min_step_epsilon: 1e-9 },
        ),
        Err(PhysicsError::InvalidSlideConfig)
    );

    // None of the rejected operations mutated the world.
    assert_eq!(world.len(), 1);
    assert_eq!(world.digest(), digest_before);
}

#[test]
fn concentric_and_deep_overlap_canonical_normal_and_separation() {
    // 1. Concentric circles.
    let ca = Shape::circle(2.0).unwrap();
    let cb = Shape::circle(3.0).unwrap();
    let p_circle = Pose2::from_xy(3.0, 4.0);
    let c_circle = contact(ca, p_circle, cb, p_circle).expect("concentric circles must contact");
    assert_vec2_approx(c_circle.normal, Vec2::X, EPS, "concentric circle canonical normal");
    assert_approx(c_circle.depth, 5.0, EPS, "concentric circle depth");
    assert_contact_separates(ca, p_circle, cb, p_circle, c_circle, "concentric circles");

    // 2. Coincident square boxes.
    let sq = Shape::box_half_extents(Vec2::new(2.0, 2.0)).unwrap();
    let p_box = Pose2::from_xy(-2.0, 5.0);
    let c_box = contact(sq, p_box, sq, p_box).expect("coincident boxes must contact");
    assert_vec2_approx(c_box.normal, Vec2::X, EPS, "coincident square box canonical normal");
    assert_approx(c_box.depth, 4.0, EPS, "coincident square box depth");
    assert_contact_separates(sq, p_box, sq, p_box, c_box, "coincident boxes");

    // 3. Concentric vertical capsules & concentric degenerate-axis capsules.
    let vcap = Shape::capsule(Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0), 1.0).unwrap();
    let p_cap = Pose2::from_xy(1.0, -1.0);
    let c_cap = contact(vcap, p_cap, vcap, p_cap).expect("concentric capsules must contact");
    assert_vec2_approx(c_cap.normal, Vec2::X, EPS, "concentric vertical capsule canonical normal");
    assert_approx(c_cap.depth, 2.0, EPS, "concentric vertical capsule depth");
    assert_contact_separates(vcap, p_cap, vcap, p_cap, c_cap, "concentric vertical capsules");

    let dcap = Shape::capsule(Vec2::ZERO, Vec2::ZERO, 1.5).unwrap();
    let c_dcap = contact(dcap, p_cap, dcap, p_cap).expect("concentric degenerate capsules must contact");
    assert_vec2_approx(c_dcap.normal, Vec2::X, EPS, "concentric degenerate capsule normal");
    assert_approx(c_dcap.depth, 3.0, EPS, "concentric degenerate capsule depth");
    assert_contact_separates(dcap, p_cap, dcap, p_cap, c_dcap, "concentric degenerate capsules");

    // 4. Deep off-center overlap of rotated boxes.
    let obb = Shape::box_half_extents(Vec2::new(3.0, 1.5)).unwrap();
    let p_obb_a = Pose2::from_xy_radians(0.4, 0.3, FRAC_PI_4).unwrap();
    let p_obb_b = Pose2::from_xy_radians(0.0, 0.0, 0.2).unwrap();
    let c_obb = contact(obb, p_obb_a, obb, p_obb_b).expect("deep rotated boxes must contact");
    assert!(c_obb.depth > 0.0);
    assert_contact_separates(obb, p_obb_a, obb, p_obb_b, c_obb, "deep rotated boxes");
}

#[test]
fn raycast_initial_overlap_report_at_zero_vs_ignore() {
    let origin = Vec2::new(0.5, 0.0);
    let ray = Ray::new(origin, Vec2::X).unwrap();

    // Direct narrowphase check for every shape when ray starts inside/on shape.
    let overlap_shapes = [
        (Shape::circle(2.0).unwrap(), Pose2::IDENTITY),
        (Shape::box_half_extents(Vec2::new(2.0, 2.0)).unwrap(), Pose2::IDENTITY),
        (Shape::capsule(Vec2::new(0.0, -1.0), Vec2::new(0.0, 1.0), 2.0).unwrap(), Pose2::IDENTITY),
        (Shape::segment(Vec2::new(0.0, 0.0), Vec2::new(3.0, 0.0)).unwrap(), Pose2::IDENTITY),
    ];
    for (shape, pose) in overlap_shapes {
        let reported = raycast_shape(ray, 20.0, shape, pose, InitialOverlapPolicy::ReportAtZero)
            .expect("ReportAtZero must report initial overlap");
        assert!(reported.started_overlapping);
        assert_eq!(reported.toi, 0.0);
        assert_canonical_non_neg_zero(reported.toi, "initial overlap ray toi");
        assert_eq!(reported.point, ray.origin());
        assert_eq!(reported.normal, Vec2::ZERO);

        let ignored = raycast_shape(ray, 20.0, shape, pose, InitialOverlapPolicy::Ignore);
        assert!(ignored.is_none(), "Ignore must skip initially overlapping shape");
    }

    // World test: overlapping collider 1 at origin, non-overlapping collider 2 ahead at x = 10.
    let mut world = CollisionWorld::with_default_cell_size();
    let h1 = world
        .spawn(Shape::circle(2.0).unwrap(), Pose2::from_xy(0.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 11)
        .unwrap();
    let h2 = world
        .spawn(Shape::circle(1.0).unwrap(), Pose2::from_xy(10.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 22)
        .unwrap();

    let first_report = world
        .raycast_first(ray, 20.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
        .unwrap()
        .expect("ReportAtZero first hit");
    assert_eq!(first_report.collider, h1.id);
    assert!(first_report.started_overlapping);
    assert_eq!(first_report.toi, 0.0);
    assert_canonical_non_neg_zero(first_report.toi, "world ReportAtZero toi");
    assert_eq!(first_report.point, ray.origin());
    assert_eq!(first_report.normal, Vec2::ZERO);

    let all_report = world.raycast_all(ray, 20.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_eq!(all_report.len(), 2);
    assert_eq!(all_report[0], first_report);
    assert_eq!(all_report[1].collider, h2.id);
    assert!(!all_report[1].started_overlapping);
    assert_approx(all_report[1].toi, 8.5, EPS, "second collider toi");

    let first_ignore = world
        .raycast_first(ray, 20.0, QueryFilter::ALL, InitialOverlapPolicy::Ignore)
        .unwrap()
        .expect("Ignore must hit next non-overlapping collider");
    assert_eq!(first_ignore.collider, h2.id);
    assert!(!first_ignore.started_overlapping);
    assert_approx(first_ignore.toi, 8.5, EPS, "Ignore hit toi");
    assert_vec2_approx(first_ignore.point, Vec2::new(9.0, 0.0), EPS, "Ignore hit point");
    assert_vec2_approx(first_ignore.normal, Vec2::new(-1.0, 0.0), EPS, "Ignore hit normal");

    let all_ignore = world.raycast_all(ray, 20.0, QueryFilter::ALL, InitialOverlapPolicy::Ignore).unwrap();
    assert_eq!(all_ignore, vec![first_ignore]);
}

#[test]
fn sweep_initial_overlap_report_at_zero_vs_ignore_and_zero_motion() {
    let mover = Shape::circle(1.0).unwrap();
    let start = Pose2::from_xy(0.0, 0.0);
    let motion = Vec2::new(15.0, 0.0);

    let mut world = CollisionWorld::with_default_cell_size();
    let h1 = world
        .spawn(Shape::circle(2.0).unwrap(), Pose2::from_xy(1.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 1)
        .unwrap();
    let h2 = world
        .spawn(
            Shape::box_half_extents(Vec2::new(1.0, 2.0)).unwrap(),
            Pose2::from_xy(11.0, 0.0),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            2,
        )
        .unwrap();

    // Direct narrowphase check against overlapping collider.
    let direct_rep = sweep_shape(
        mover,
        start,
        motion,
        Shape::circle(2.0).unwrap(),
        Pose2::from_xy(1.0, 0.0),
        InitialOverlapPolicy::ReportAtZero,
    )
    .expect("ReportAtZero sweep must report initial overlap");
    assert!(direct_rep.started_overlapping);
    assert_eq!(direct_rep.toi, 0.0);
    assert_eq!(direct_rep.distance, 0.0);
    assert_canonical_non_neg_zero(direct_rep.toi, "direct sweep ReportAtZero toi");
    assert_canonical_non_neg_zero(direct_rep.distance, "direct sweep ReportAtZero distance");
    assert!(direct_rep.normal.is_finite());

    assert!(
        sweep_shape(
            mover,
            start,
            motion,
            Shape::circle(2.0).unwrap(),
            Pose2::from_xy(1.0, 0.0),
            InitialOverlapPolicy::Ignore,
        )
        .is_none()
    );

    // World sweep under ReportAtZero vs Ignore.
    let first_rep = world
        .sweep_first(mover, start, motion, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
        .unwrap()
        .expect("ReportAtZero world sweep");
    assert_eq!(first_rep.collider, h1.id);
    assert!(first_rep.started_overlapping);
    assert_eq!(first_rep.toi, 0.0);
    assert_eq!(first_rep.distance, 0.0);

    let all_rep = world.sweep_all(mover, start, motion, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_eq!(all_rep.len(), 2);
    assert_eq!(all_rep[0], first_rep);
    assert_eq!(all_rep[1].collider, h2.id);
    assert!(!all_rep[1].started_overlapping);
    // Box front face is at x = 10.0; circle radius = 1.0 hits at x = 9.0 -> toi = 9/15 = 0.6.
    assert_approx(all_rep[1].toi, 0.6, 1e-6, "sweep second collider toi");
    assert_approx(all_rep[1].distance, 9.0, 1e-6, "sweep second collider distance");

    let first_ign = world
        .sweep_first(mover, start, motion, QueryFilter::ALL, InitialOverlapPolicy::Ignore)
        .unwrap()
        .expect("Ignore must skip h1 and hit h2");
    assert_eq!(first_ign.collider, h2.id);
    assert!(!first_ign.started_overlapping);
    assert_approx(first_ign.toi, 0.6, 1e-6, "Ignore sweep toi");
    assert_approx(first_ign.distance, 9.0, 1e-6, "Ignore sweep distance");
    assert_vec2_approx(first_ign.normal, Vec2::new(-1.0, 0.0), 1e-6, "Ignore sweep normal");

    let all_ign = world.sweep_all(mover, start, motion, QueryFilter::ALL, InitialOverlapPolicy::Ignore).unwrap();
    assert_eq!(all_ign, vec![first_ign]);

    // Zero-length motion.
    let zero_rep = world
        .sweep_first(mover, start, Vec2::ZERO, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero)
        .unwrap()
        .expect("zero motion overlapping must hit under ReportAtZero");
    assert_eq!(zero_rep.collider, h1.id);
    assert!(zero_rep.started_overlapping);
    assert_eq!(zero_rep.toi, 0.0);
    assert_eq!(zero_rep.distance, 0.0);

    assert!(
        world.sweep_first(mover, start, Vec2::ZERO, QueryFilter::ALL, InitialOverlapPolicy::Ignore).unwrap().is_none()
    );
    assert!(
        world
            .sweep_first(
                mover,
                Pose2::from_xy(-20.0, 0.0),
                Vec2::ZERO,
                QueryFilter::ALL,
                InitialOverlapPolicy::ReportAtZero,
            )
            .unwrap()
            .is_none()
    );
}

// ---------------------------------------------------------------------------
// Section 4: Occlusion, Multi-Collider Raycast Ordering & Dynamic Updates
// ---------------------------------------------------------------------------

#[test]
fn multi_collider_raycast_ordering_tie_breaking_and_layer_occlusion() {
    let l_sensor = LayerMask::bit(0).unwrap();
    let l_wall = LayerMask::bit(1).unwrap();
    let l_target = LayerMask::bit(2).unwrap();

    let mut world = CollisionWorld::with_default_cell_size();
    // Insert out of ID and distance order to stress canonical (toi, ColliderId) sorting.
    world
        .insert(
            Collider::solid(
                ColliderId::new(300),
                Shape::box_half_extents(Vec2::new(1.0, 2.0)).unwrap(),
                Pose2::from_xy(15.0, 0.0),
                CollisionFilter::new(l_target, LayerMask::ALL),
            )
            .unwrap()
            .with_user_data(300),
        )
        .unwrap();
    // Two walls sharing exact front face x = 8.0, inserted high ID first to verify tie-breaking.
    world
        .insert(
            Collider::solid(
                ColliderId::new(50),
                Shape::box_half_extents(Vec2::new(1.0, 3.0)).unwrap(),
                Pose2::from_xy(9.0, 0.0),
                CollisionFilter::new(l_wall, LayerMask::ALL),
            )
            .unwrap()
            .with_user_data(50),
        )
        .unwrap();
    world
        .insert(
            Collider::solid(
                ColliderId::new(10),
                Shape::box_half_extents(Vec2::new(1.0, 3.0)).unwrap(),
                Pose2::from_xy(9.0, 0.0),
                CollisionFilter::new(l_wall, LayerMask::ALL),
            )
            .unwrap()
            .with_user_data(10),
        )
        .unwrap();
    world
        .insert(
            Collider::sensor(
                ColliderId::new(100),
                Shape::box_half_extents(Vec2::new(1.0, 3.0)).unwrap(),
                Pose2::from_xy(4.0, 0.0),
                CollisionFilter::new(l_sensor, LayerMask::ALL),
            )
            .unwrap()
            .with_user_data(100),
        )
        .unwrap();

    let ray = Ray::new(Vec2::new(0.0, 0.0), Vec2::X).unwrap();
    let all = world.raycast_all(ray, 30.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).unwrap();
    let first = world.raycast_first(ray, 30.0, QueryFilter::ALL, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_eq!(first, all.first().copied());

    let ids: Vec<ColliderId> = all.iter().map(|h| h.collider).collect();
    assert_eq!(ids, vec![ColliderId::new(100), ColliderId::new(10), ColliderId::new(50), ColliderId::new(300)]);
    for pair in all.windows(2) {
        assert!(cmp_ray_hits(&pair[0], &pair[1]).is_le(), "raycast_all must be canonically sorted");
    }

    // Layer-masked LOS query ignores transparent sensor and stops at opaque wall (never target).
    let los_filter = QueryFilter::solids(l_wall | l_target);
    let los_first = world
        .raycast_first(ray, 30.0, los_filter, InitialOverlapPolicy::ReportAtZero)
        .unwrap()
        .expect("LOS must hit wall");
    assert_eq!(los_first.collider, ColliderId::new(10));
    assert_approx(los_first.toi, 8.0, EPS, "LOS wall toi");
}

#[test]
fn dynamic_world_updates_immediately_alter_occlusion_and_queries() {
    let l_wall = LayerMask::bit(0).unwrap();
    let l_target = LayerMask::bit(1).unwrap();
    let l_ghost = LayerMask::bit(2).unwrap();

    let mut world = CollisionWorld::new(8.0).unwrap();
    let target = world
        .spawn(
            Shape::circle(1.0).unwrap(),
            Pose2::from_xy(20.0, 0.0),
            CollisionFilter::new(l_target, LayerMask::ALL),
            ColliderKind::Solid,
            200,
        )
        .unwrap();

    let ray = Ray::new(Vec2::new(0.0, 0.0), Vec2::X).unwrap();
    let los = QueryFilter::solids(l_wall | l_target);

    // 1. Initially clear LOS -> hits target.
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(target.id)
    );

    // 2. Spawn wall in path -> immediately occluded.
    let wall = world
        .spawn(
            Shape::box_half_extents(Vec2::new(1.0, 3.0)).unwrap(),
            Pose2::from_xy(10.0, 0.0),
            CollisionFilter::new(l_wall, LayerMask::ALL),
            ColliderKind::Solid,
            100,
        )
        .unwrap();
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(wall.id)
    );

    // 3. Move wall far away across broadphase cells -> LOS clears, wall appears at new location.
    world.set_pose_handle(wall, Pose2::from_xy(10.0, 95.0)).unwrap();
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(target.id)
    );
    let moved_pt = world.query_point(Vec2::new(10.0, 95.0), QueryFilter::ALL).unwrap();
    assert_eq!(moved_pt, vec![OverlapHit { collider: wall.id, user_data: 100 }]);
    let point_aabb = Aabb::new(Vec2::new(10.0, 95.0), Vec2::new(10.0, 95.0)).unwrap();
    assert_eq!(world.query_aabb(point_aabb, QueryFilter::ALL).unwrap(), moved_pt);
    assert!(world.query_point(Vec2::new(10.0, 0.0), QueryFilter::ALL).unwrap().is_empty());

    // 4. Move wall back via set_pose -> occluded again.
    world.set_pose(wall.id, Pose2::from_xy(10.0, 0.0)).unwrap();
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(wall.id)
    );

    // 5. Disable wall -> LOS clears and point query skips disabled collider.
    world.set_enabled_handle(wall, false).unwrap();
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(target.id)
    );
    assert!(world.query_point(Vec2::new(10.0, 0.0), QueryFilter::ALL).unwrap().is_empty());

    // 6. Re-enable wall -> occluded again.
    world.set_enabled_handle(wall, true).unwrap();
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(wall.id)
    );

    // 7. Resize shape via set_shape_handle so it sits above y = 0 -> clears, then restore.
    world.set_pose_handle(wall, Pose2::from_xy(10.0, 2.0)).unwrap();
    world.set_shape_handle(wall, Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap()).unwrap();
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(target.id)
    );
    world.set_shape_handle(wall, Shape::box_half_extents(Vec2::new(1.0, 3.0)).unwrap()).unwrap();
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(wall.id)
    );

    // 8. Change layer via set_filter_handle -> LOS clears, restore -> occluded again.
    world.set_filter_handle(wall, CollisionFilter::new(l_ghost, LayerMask::ALL)).unwrap();
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(target.id)
    );
    world.set_filter_handle(wall, CollisionFilter::new(l_wall, LayerMask::ALL)).unwrap();
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(wall.id)
    );

    // 9. Despawn wall -> LOS clears permanently and len drops to 1.
    let removed = world.despawn(wall).unwrap();
    assert_eq!(removed.id, wall.id);
    assert_eq!(world.len(), 1);
    assert_eq!(
        world.raycast_first(ray, 30.0, los, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(target.id)
    );
}

#[test]
fn world_broadphase_matches_bruteforce_oracle_all_queries() {
    let l0 = LayerMask::bit(0).unwrap();
    let l1 = LayerMask::bit(1).unwrap();
    let l2 = LayerMask::bit(2).unwrap();

    // Small cell_size stresses multi-cell insertion, update, removal, and large-collider overflow.
    let mut world = CollisionWorld::new(4.0).unwrap();

    let initial_colliders = [
        Collider::solid(
            ColliderId::new(100),
            Shape::circle(1.5).unwrap(),
            Pose2::from_xy(-8.0, -5.0),
            CollisionFilter::new(l0, l0 | l1),
        )
        .unwrap()
        .with_user_data(100),
        Collider::solid(
            ColliderId::new(5),
            Shape::box_half_extents(Vec2::new(2.0, 1.5)).unwrap(),
            Pose2::from_xy(-7.0, -4.5),
            CollisionFilter::new(l1, l0 | l1),
        )
        .unwrap()
        .with_user_data(5),
        Collider::solid(
            ColliderId::new(42),
            Shape::box_half_extents(Vec2::new(2.5, 1.0)).unwrap(),
            Pose2::from_xy_radians(3.0, 2.0, 0.5).unwrap(),
            CollisionFilter::new(l0, LayerMask::ALL),
        )
        .unwrap()
        .with_user_data(42),
        Collider::sensor(
            ColliderId::new(17),
            Shape::capsule(Vec2::new(-1.5, -0.5), Vec2::new(2.0, 1.5), 1.0).unwrap(),
            Pose2::from_xy_radians(2.5, 2.5, -0.3).unwrap(),
            CollisionFilter::new(l1, l0),
        )
        .unwrap()
        .with_user_data(17),
        Collider::solid(
            ColliderId::new(88),
            Shape::segment(Vec2::new(-4.0, 6.0), Vec2::new(6.0, 8.0)).unwrap(),
            Pose2::IDENTITY,
            CollisionFilter::new(l0 | l2, LayerMask::ALL),
        )
        .unwrap()
        .with_user_data(88),
        // Oversized collider spanning > 20 cells (broadphase overflow bucket).
        Collider::solid(
            ColliderId::new(200),
            Shape::box_half_extents(Vec2::new(45.0, 1.0)).unwrap(),
            Pose2::from_xy(0.0, 14.0),
            CollisionFilter::new(l0, LayerMask::ALL),
        )
        .unwrap()
        .with_user_data(200),
        // Disabled collider that must be ignored everywhere.
        Collider::solid(ColliderId::new(1), Shape::circle(30.0).unwrap(), Pose2::IDENTITY, CollisionFilter::ALL)
            .unwrap()
            .with_enabled(false)
            .with_user_data(1),
        // Asymmetric pair member overlapping id=42 (l2 accepts only l2).
        Collider::solid(
            ColliderId::new(60),
            Shape::circle(1.5).unwrap(),
            Pose2::from_xy(3.5, 2.0),
            CollisionFilter::new(l2, l2),
        )
        .unwrap()
        .with_user_data(60),
        // Extra colliders for dynamic move/upsert/remove stress.
        Collider::solid(
            ColliderId::new(73),
            Shape::circle(1.25).unwrap(),
            Pose2::from_xy(12.0, -6.0),
            CollisionFilter::new(l1, l0 | l1),
        )
        .unwrap()
        .with_user_data(73),
        Collider::solid(
            ColliderId::new(74),
            Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap(),
            Pose2::from_xy(25.0, 25.0),
            CollisionFilter::ALL,
        )
        .unwrap()
        .with_user_data(74),
    ];

    for col in initial_colliders {
        world.insert(col).unwrap();
    }
    // Mutate and remove to verify broadphase cleans old cells properly.
    world.set_pose(ColliderId::new(73), Pose2::from_xy(3.0, 1.5)).unwrap();
    world.remove(ColliderId::new(74)).expect("collider 74 existed");
    let replaced = world
        .upsert(
            Collider::solid(
                ColliderId::new(99),
                Shape::capsule(Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0), 0.75).unwrap(),
                Pose2::from_xy(10.0, 0.0),
                CollisionFilter::new(l0, LayerMask::ALL),
            )
            .unwrap()
            .with_user_data(99),
        )
        .unwrap();
    assert!(replaced.is_none());

    let snapshot: Vec<Collider> = world.iter().copied().collect();
    let world_gen = world.world_generation();

    let filters = [
        QueryFilter::ALL,
        QueryFilter::solids(l0 | l1),
        QueryFilter::sensors(LayerMask::ALL),
        QueryFilter::with_mask(l0 | l1).with_querier_layers(l0),
        QueryFilter::ALL.excluding(ColliderId::new(42)),
    ];

    // 1. query_point + query_point_into vs O(N) oracle.
    let points = [
        Vec2::new(-7.5, -4.5),
        Vec2::new(3.0, 2.0),
        Vec2::new(0.0, 14.0),
        Vec2::new(10.0, 0.0),
        Vec2::new(1.0, 7.0),
        Vec2::new(12.0, -6.0),
        Vec2::new(25.0, 25.0),
    ];
    for pt in points {
        for filter in filters {
            let actual = world.query_point(pt, filter).unwrap();
            let mut into_buf = Vec::new();
            world.query_point_into(pt, filter, &mut into_buf).unwrap();
            assert_eq!(actual, into_buf);

            let mut expected: Vec<OverlapHit> = snapshot
                .iter()
                .filter(|c| filter.matches_in_world(world_gen, c) && contains_point(c.shape, c.pose, pt))
                .map(|c| OverlapHit { collider: c.id, user_data: c.user_data })
                .collect();
            expected.sort_by_key(|h| h.collider);
            assert_eq!(actual, expected, "query_point mismatch at {pt:?} filter={filter:?}");
        }
    }

    // 2. query_aabb + query_aabb_into invariants & exact match on non-ambiguous boxes.
    let aabbs = [
        Aabb::new(Vec2::new(-12.0, -8.0), Vec2::new(-4.0, -2.0)).unwrap(),
        Aabb::new(Vec2::new(-1.0, -1.0), Vec2::new(8.0, 9.0)).unwrap(),
        Aabb::new(Vec2::new(-20.0, 12.0), Vec2::new(20.0, 16.0)).unwrap(),
        Aabb::new(Vec2::new(20.0, 20.0), Vec2::new(30.0, 30.0)).unwrap(),
    ];
    for aabb in aabbs {
        let aabb_shape = Shape::box_half_extents(aabb.half_extents()).unwrap();
        let aabb_pose = Pose2::from_translation(aabb.center());
        for filter in filters {
            let actual = world.query_aabb(aabb, filter).unwrap();
            let mut into_buf = Vec::new();
            world.query_aabb_into(aabb, filter, &mut into_buf).unwrap();
            assert_eq!(actual, into_buf);

            // Strict ascending ColliderId order.
            assert!(actual.windows(2).all(|w| w[0].collider < w[1].collider));
            // Every exact shape overlap must be included, and every hit must intersect collider AABB.
            let exact_ids: Vec<ColliderId> = snapshot
                .iter()
                .filter(|c| filter.matches_in_world(world_gen, c) && overlaps(aabb_shape, aabb_pose, c.shape, c.pose))
                .map(|c| c.id)
                .collect();
            let aabb_ids: Vec<ColliderId> = snapshot
                .iter()
                .filter(|c| filter.matches_in_world(world_gen, c) && aabb.intersects(c.aabb()))
                .map(|c| c.id)
                .collect();
            let actual_ids: Vec<ColliderId> = actual.iter().map(|h| h.collider).collect();
            for id in &exact_ids {
                assert!(actual_ids.contains(id), "query_aabb missed overlapping collider {id:?}");
            }
            for id in &actual_ids {
                assert!(aabb_ids.contains(id), "query_aabb returned non-intersecting collider {id:?}");
            }
            if exact_ids == aabb_ids {
                assert_eq!(actual_ids, exact_ids);
            }
        }
    }

    // 3. query_shape & query_contacts vs O(N) oracle.
    let probe_shapes = [
        (Shape::circle(2.5).unwrap(), Pose2::from_xy(3.0, 2.0)),
        (Shape::box_half_extents(Vec2::new(3.0, 2.0)).unwrap(), Pose2::from_xy_radians(-7.0, -4.0, 0.4).unwrap()),
        (Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 1.0).unwrap(), Pose2::from_xy(2.0, 7.0)),
    ];
    for (shape, pose) in probe_shapes {
        for filter in filters {
            let actual_ov = world.query_shape(shape, pose, filter).unwrap();
            let mut ov_buf = Vec::new();
            world.query_shape_into(shape, pose, filter, &mut ov_buf).unwrap();
            assert_eq!(actual_ov, ov_buf);

            let mut expected_ov: Vec<OverlapHit> = snapshot
                .iter()
                .filter(|c| filter.matches_in_world(world_gen, c) && overlaps(shape, pose, c.shape, c.pose))
                .map(|c| OverlapHit { collider: c.id, user_data: c.user_data })
                .collect();
            expected_ov.sort_by_key(|h| h.collider);
            assert_eq!(actual_ov, expected_ov, "query_shape mismatch");

            let actual_ct = world.query_contacts(shape, pose, filter).unwrap();
            let mut ct_buf = Vec::new();
            world.query_contacts_into(shape, pose, filter, &mut ct_buf).unwrap();
            assert_eq!(actual_ct, ct_buf);

            let mut expected_ct: Vec<ContactHit> = snapshot
                .iter()
                .filter(|c| filter.matches_in_world(world_gen, c))
                .filter_map(|c| {
                    contact(shape, pose, c.shape, c.pose).map(|ct| ContactHit {
                        collider: c.id,
                        user_data: c.user_data,
                        contact: ct,
                    })
                })
                .collect();
            expected_ct.sort_by_key(|h| h.collider);
            assert_eq!(actual_ct.len(), expected_ct.len(), "query_contacts len mismatch");
            for (act, exp) in actual_ct.iter().zip(&expected_ct) {
                assert_eq!(act.collider, exp.collider);
                assert_eq!(act.user_data, exp.user_data);
                assert_contact_approx(act.contact, exp.contact, ORACLE_EPS, "query_contacts oracle");
            }
        }
    }

    // 4. overlapping_pairs & overlapping_pairs_into vs O(N^2) oracle.
    for include_sensors in [false, true] {
        let actual = world.overlapping_pairs(include_sensors);
        let mut pairs_buf = Vec::new();
        world.overlapping_pairs_into(include_sensors, &mut pairs_buf);
        assert_eq!(actual, pairs_buf);

        let mut expected: Vec<ContactPair> = Vec::new();
        for (i, a) in snapshot.iter().enumerate() {
            for b in &snapshot[(i + 1)..] {
                if !(a.enabled && b.enabled) {
                    continue;
                }
                if !include_sensors && (a.kind == ColliderKind::Sensor || b.kind == ColliderKind::Sensor) {
                    continue;
                }
                if !a.filter.interacts_with(b.filter) {
                    continue;
                }
                if let Some(ct) = contact(a.shape, a.pose, b.shape, b.pose) {
                    expected.push(ContactPair { a: a.id, b: b.id, contact: ct });
                }
            }
        }
        expected.sort_by_key(|p| (p.a, p.b));
        assert_eq!(actual.len(), expected.len(), "overlapping_pairs({include_sensors}) len mismatch");
        for (act, exp) in actual.iter().zip(&expected) {
            assert_eq!((act.a, act.b), (exp.a, exp.b));
            assert!(act.a < act.b);
            assert_contact_approx(act.contact, exp.contact, ORACLE_EPS, "overlapping_pairs oracle");
        }
    }

    // 5. raycast_all, raycast_all_into, raycast_first vs O(N) oracle.
    let rays = [
        (Ray::new(Vec2::new(-15.0, -5.0), Vec2::new(1.0, 0.35)).unwrap(), 40.0),
        (Ray::new(Vec2::new(3.0, 2.0), Vec2::new(0.6, 0.8)).unwrap(), 25.0),
        (Ray::new(Vec2::new(15.0, 18.0), Vec2::new(-0.7, -0.7)).unwrap(), 50.0),
        (Ray::new(Vec2::new(-5.0, 0.0), Vec2::X).unwrap(), 30.0),
    ];
    for (ray, max_toi) in rays {
        for policy in [InitialOverlapPolicy::ReportAtZero, InitialOverlapPolicy::Ignore] {
            for filter in filters {
                let actual = world.raycast_all(ray, max_toi, filter, policy).unwrap();
                let mut ray_buf = Vec::new();
                world.raycast_all_into(ray, max_toi, filter, policy, &mut ray_buf).unwrap();
                assert_eq!(actual, ray_buf);

                let first = world.raycast_first(ray, max_toi, filter, policy).unwrap();
                assert_eq!(first, actual.first().copied(), "raycast_first must equal raycast_all.first()");

                let mut expected: Vec<RayHit> = snapshot
                    .iter()
                    .filter(|c| filter.matches_in_world(world_gen, c))
                    .filter_map(|c| {
                        raycast_shape(ray, max_toi, c.shape, c.pose, policy).map(|h| RayHit {
                            collider: c.id,
                            user_data: c.user_data,
                            toi: h.toi,
                            point: h.point,
                            normal: h.normal,
                            started_overlapping: h.started_overlapping,
                        })
                    })
                    .collect();
                expected.sort_by(cmp_ray_hits);
                assert_eq!(actual.len(), expected.len(), "raycast_all len mismatch");
                for (act, exp) in actual.iter().zip(&expected) {
                    assert_eq!(act.collider, exp.collider);
                    assert_eq!(act.user_data, exp.user_data);
                    assert_eq!(act.started_overlapping, exp.started_overlapping);
                    assert_approx(act.toi, exp.toi, ORACLE_EPS, "raycast oracle toi");
                    assert_vec2_approx(act.point, exp.point, ORACLE_EPS, "raycast oracle point");
                    assert_vec2_approx(act.normal, exp.normal, ORACLE_EPS, "raycast oracle normal");
                }
            }
        }
    }

    // 6. sweep_all, sweep_all_into, sweep_first vs O(N) oracle.
    let sweeps = [
        (Shape::circle(0.75).unwrap(), Pose2::from_xy(-12.0, -5.0), Vec2::new(26.0, 10.0)),
        (Shape::box_half_extents(Vec2::new(0.6, 0.6)).unwrap(), Pose2::from_xy(3.0, 2.0), Vec2::new(10.0, 14.0)),
    ];
    for (shape, pose, motion) in sweeps {
        for policy in [InitialOverlapPolicy::ReportAtZero, InitialOverlapPolicy::Ignore] {
            for filter in filters {
                let actual = world.sweep_all(shape, pose, motion, filter, policy).unwrap();
                let mut sw_buf = Vec::new();
                world.sweep_all_into(shape, pose, motion, filter, policy, &mut sw_buf).unwrap();
                assert_eq!(actual, sw_buf);

                let first = world.sweep_first(shape, pose, motion, filter, policy).unwrap();
                assert_eq!(first, actual.first().copied(), "sweep_first must equal sweep_all.first()");

                let mut expected: Vec<SweepHit> = snapshot
                    .iter()
                    .filter(|c| filter.matches_in_world(world_gen, c))
                    .filter_map(|c| {
                        sweep_shape(shape, pose, motion, c.shape, c.pose, policy).map(|h| SweepHit {
                            collider: c.id,
                            user_data: c.user_data,
                            toi: h.toi,
                            distance: h.distance,
                            point: h.point,
                            normal: h.normal,
                            started_overlapping: h.started_overlapping,
                        })
                    })
                    .collect();
                expected.sort_by(cmp_sweep_hits);
                assert_eq!(actual.len(), expected.len(), "sweep_all len mismatch");
                for (act, exp) in actual.iter().zip(&expected) {
                    assert_eq!(act.collider, exp.collider);
                    assert_eq!(act.user_data, exp.user_data);
                    assert_eq!(act.started_overlapping, exp.started_overlapping);
                    assert_approx(act.toi, exp.toi, ORACLE_EPS, "sweep oracle toi");
                    assert_approx(act.distance, exp.distance, ORACLE_EPS, "sweep oracle distance");
                    assert_vec2_approx(act.point, exp.point, ORACLE_EPS, "sweep oracle point");
                    assert_vec2_approx(act.normal, exp.normal, ORACLE_EPS, "sweep oracle normal");
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Section 5: Generational Handles, Stale ID Reuse Anti-Cheat & Digest
// ---------------------------------------------------------------------------

#[test]
fn generational_handle_slot_reuse_rejects_stale_ops_and_exclusion() {
    let l0 = LayerMask::bit(0).unwrap();
    let l1 = LayerMask::bit(1).unwrap();

    let mut world = CollisionWorld::with_default_cell_size();
    let h1 = world
        .spawn(
            Shape::circle(1.0).unwrap(),
            Pose2::from_xy(0.0, 0.0),
            CollisionFilter::new(l0, LayerMask::ALL),
            ColliderKind::Solid,
            111,
        )
        .unwrap();
    assert!(world.is_handle_valid(h1));
    assert_eq!(world.handle_for(h1.id), Some(h1));

    let despawned = world.despawn(h1).unwrap();
    assert_eq!(despawned.id, h1.id);
    assert!(!world.is_handle_valid(h1));
    assert_eq!(world.handle_for(h1.id), None);

    // Respawn reuses slot index with incremented generation.
    let h2_shape = Shape::box_half_extents(Vec2::new(2.0, 2.0)).unwrap();
    let h2_pose = Pose2::from_xy(5.0, 0.0);
    let h2_filter = CollisionFilter::new(l1, LayerMask::ALL);
    let h2 = world.spawn(h2_shape, h2_pose, h2_filter, ColliderKind::Solid, 222).unwrap();

    assert_eq!(h2.world_generation, h1.world_generation);
    assert_eq!(h2.id.index(), h1.id.index());
    assert!(h2.id.generation() > h1.id.generation());
    assert_ne!(h2.id, h1.id);
    assert!(!world.is_handle_valid(h1));
    assert!(world.is_handle_valid(h2));

    let h2_snapshot = *world.get_handle(h2).unwrap();

    // Every stale handle operation MUST return StaleHandle and leave h2 untouched.
    assert_eq!(world.get_handle(h1), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.despawn(h1), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_pose_handle(h1, Pose2::from_xy(99.0, 99.0)), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_shape_handle(h1, Shape::circle(9.0).unwrap()), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_filter_handle(h1, CollisionFilter::NONE), Err(PhysicsError::StaleHandle { handle: h1 }));
    assert_eq!(world.set_enabled_handle(h1, false), Err(PhysicsError::StaleHandle { handle: h1 }));

    assert_eq!(world.len(), 1);
    assert_eq!(*world.get_handle(h2).unwrap(), h2_snapshot);

    // Excluding stale handle h1 MUST NOT exclude h2 occupying the reused slot.
    let stale_excl = QueryFilter::ALL.excluding_handle(h1);
    let ray = Ray::new(Vec2::new(0.0, 0.0), Vec2::X).unwrap();
    let probe = Shape::circle(0.5).unwrap();
    let aabb = Aabb::from_center_half_extents(Vec2::new(5.0, 0.0), Vec2::new(3.0, 3.0)).unwrap();

    assert_eq!(world.query_point(Vec2::new(5.0, 0.0), stale_excl).unwrap().len(), 1);
    assert_eq!(world.query_aabb(aabb, stale_excl).unwrap().len(), 1);
    assert_eq!(world.query_shape(probe, Pose2::from_xy(5.0, 0.0), stale_excl).unwrap().len(), 1);
    assert_eq!(world.query_contacts(probe, Pose2::from_xy(5.0, 0.0), stale_excl).unwrap().len(), 1);
    assert_eq!(
        world.raycast_first(ray, 20.0, stale_excl, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.collider),
        Some(h2.id)
    );
    assert_eq!(
        world
            .sweep_first(
                probe,
                Pose2::from_xy(0.0, 0.0),
                Vec2::new(10.0, 0.0),
                stale_excl,
                InitialOverlapPolicy::ReportAtZero,
            )
            .unwrap()
            .map(|h| h.collider),
        Some(h2.id)
    );

    // Excluding live handle h2 DOES exclude h2.
    let live_excl = QueryFilter::ALL.excluding_handle(h2);
    assert!(world.query_point(Vec2::new(5.0, 0.0), live_excl).unwrap().is_empty());
    assert!(world.raycast_first(ray, 20.0, live_excl, InitialOverlapPolicy::ReportAtZero).unwrap().is_none());
}

#[test]
fn world_reset_bumps_generation_and_invalidates_handles_even_with_same_id() {
    let mut world = CollisionWorld::with_default_cell_size();
    assert_eq!(world.world_generation(), 1);

    let h_old = world
        .spawn(Shape::circle(1.5).unwrap(), Pose2::from_xy(5.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 10)
        .unwrap();
    assert_eq!(h_old.world_generation, 1);

    let next_gen = world.reset().unwrap();
    assert_eq!(next_gen, 2);
    assert_eq!(world.world_generation(), 2);
    assert!(world.is_empty());
    assert!(!world.is_handle_valid(h_old));

    // Fresh spawn after reset starts from slot 0 gen 0, producing the exact same ColliderId!
    let h_new = world
        .spawn(Shape::circle(1.5).unwrap(), Pose2::from_xy(5.0, 0.0), CollisionFilter::ALL, ColliderKind::Solid, 20)
        .unwrap();
    assert_eq!(h_new.world_generation, 2);
    assert_eq!(h_new.id, h_old.id, "reset restarts slot pool so ColliderId matches");
    assert_ne!(h_new, h_old);
    assert!(!world.is_handle_valid(h_old));
    assert!(world.is_handle_valid(h_new));

    let h_new_snapshot = *world.get_handle(h_new).unwrap();
    assert_eq!(world.get_handle(h_old), Err(PhysicsError::StaleHandle { handle: h_old }));
    assert_eq!(world.despawn(h_old), Err(PhysicsError::StaleHandle { handle: h_old }));
    assert_eq!(world.set_pose_handle(h_old, Pose2::IDENTITY), Err(PhysicsError::StaleHandle { handle: h_old }));
    assert_eq!(
        world.set_shape_handle(h_old, Shape::circle(9.0).unwrap()),
        Err(PhysicsError::StaleHandle { handle: h_old })
    );
    assert_eq!(world.set_filter_handle(h_old, CollisionFilter::NONE), Err(PhysicsError::StaleHandle { handle: h_old }));
    assert_eq!(world.set_enabled_handle(h_old, false), Err(PhysicsError::StaleHandle { handle: h_old }));
    assert_eq!(*world.get_handle(h_new).unwrap(), h_new_snapshot);

    // Stale cross-reset handle MUST NOT exclude h_new even though h_old.id == h_new.id.
    let stale_excl = QueryFilter::ALL.excluding_handle(h_old);
    let ray = Ray::new(Vec2::ZERO, Vec2::X).unwrap();
    assert_eq!(world.query_point(Vec2::new(5.0, 0.0), stale_excl).unwrap().len(), 1);
    assert_eq!(
        world.raycast_first(ray, 20.0, stale_excl, InitialOverlapPolicy::ReportAtZero).unwrap().map(|h| h.user_data),
        Some(20)
    );
    assert_eq!(
        world
            .sweep_first(
                Shape::circle(0.5).unwrap(),
                Pose2::IDENTITY,
                Vec2::new(10.0, 0.0),
                stale_excl,
                InitialOverlapPolicy::ReportAtZero,
            )
            .unwrap()
            .map(|h| h.user_data),
        Some(20)
    );
}

#[test]
fn world_digest_is_history_and_broadphase_invariant_and_sensitive_to_changes() {
    let l0 = LayerMask::bit(0).unwrap();
    let l1 = LayerMask::bit(1).unwrap();

    let c1 = Collider::solid(
        ColliderId::new(10),
        Shape::circle(1.5).unwrap(),
        Pose2::from_xy(0.0, 0.0),
        CollisionFilter::new(l0, LayerMask::ALL),
    )
    .unwrap()
    .with_user_data(1);
    let c2 = Collider::solid(
        ColliderId::new(20),
        Shape::box_half_extents(Vec2::new(2.0, 3.0)).unwrap(),
        Pose2::from_xy_radians(12.0, -4.0, 0.25).unwrap(),
        CollisionFilter::new(l1, l0 | l1),
    )
    .unwrap()
    .with_user_data(2);
    let c3 = Collider::sensor(
        ColliderId::new(30),
        Shape::capsule(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0), 0.5).unwrap(),
        Pose2::from_xy(-5.0, 8.0),
        CollisionFilter::ALL,
    )
    .unwrap()
    .with_user_data(3);

    // World A: ascending insertion order, cell_size = 4.0.
    let mut world_a = CollisionWorld::new(4.0).unwrap();
    world_a.insert(c1).unwrap();
    world_a.insert(c2).unwrap();
    world_a.insert(c3).unwrap();

    // World B: scrambled insertion order, different broadphase cell_size = 64.0,
    // temporary colliders added/moved/removed, and -0.0 translation on c1.
    let mut world_b = CollisionWorld::new(64.0).unwrap();
    let temp = Collider::solid(
        ColliderId::new(999),
        Shape::circle(10.0).unwrap(),
        Pose2::from_xy(50.0, 50.0),
        CollisionFilter::ALL,
    )
    .unwrap();
    world_b.insert(c3).unwrap();
    world_b.insert(temp).unwrap();
    let mut c1_neg_zero = c1;
    c1_neg_zero.pose = Pose2::from_xy(-0.0, -0.0);
    world_b.insert(c1_neg_zero).unwrap();
    world_b.insert(c2).unwrap();
    world_b.set_pose(ColliderId::new(20), Pose2::from_xy(99.0, 99.0)).unwrap();
    world_b.set_pose(ColliderId::new(20), c2.pose).unwrap();
    world_b.remove(ColliderId::new(999)).unwrap();

    let base_digest = world_a.digest();
    assert_eq!(base_digest, world_b.digest(), "digest must be history, cell_size, and -0.0 invariant");

    // Sensitivity to pose, shape, filter, enabled, user_data, membership, and world_generation.
    let mut w_pose = world_a.clone();
    w_pose.set_pose(ColliderId::new(10), Pose2::from_xy(0.1, 0.0)).unwrap();
    assert_ne!(w_pose.digest(), base_digest);

    let mut w_shape = world_a.clone();
    w_shape.set_shape(ColliderId::new(10), Shape::circle(1.6).unwrap()).unwrap();
    assert_ne!(w_shape.digest(), base_digest);

    let mut w_filter = world_a.clone();
    w_filter.set_filter(ColliderId::new(10), CollisionFilter::new(l1, LayerMask::ALL)).unwrap();
    assert_ne!(w_filter.digest(), base_digest);

    let mut w_enabled = world_a.clone();
    w_enabled.set_enabled(ColliderId::new(10), false).unwrap();
    assert_ne!(w_enabled.digest(), base_digest);

    let mut w_ud = world_a.clone();
    w_ud.upsert(c1.with_user_data(99)).unwrap();
    assert_ne!(w_ud.digest(), base_digest);

    let mut w_removed = world_a.clone();
    w_removed.remove(ColliderId::new(30)).unwrap();
    assert_ne!(w_removed.digest(), base_digest);

    // Empty world digest changes when world_generation increments via reset().
    let mut empty_w = CollisionWorld::with_default_cell_size();
    let empty_gen1 = empty_w.digest();
    empty_w.reset().unwrap();
    assert_ne!(empty_w.digest(), empty_gen1, "world_generation bump must alter digest");
}

// ---------------------------------------------------------------------------
// Section 6: Kinematic `slide_move` & Dual-Gameplay Scenarios
// ---------------------------------------------------------------------------

#[test]
fn kinematic_slide_move_diagonal_wall_and_sensor_passthrough() {
    let mut world = CollisionWorld::with_default_cell_size();
    // Horizontal solid wall with bottom face at y = 5.0.
    let wall = world
        .spawn(
            Shape::box_half_extents(Vec2::new(20.0, 1.0)).unwrap(),
            Pose2::from_xy(0.0, 6.0),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            10,
        )
        .unwrap();
    // Non-blocking sensor across the entire approach and slide corridor.
    let sensor = world
        .spawn(
            Shape::box_half_extents(Vec2::new(10.0, 1.5)).unwrap(),
            Pose2::from_xy(3.0, 3.0),
            CollisionFilter::ALL,
            ColliderKind::Sensor,
            20,
        )
        .unwrap();

    let actor = Shape::circle(1.0).unwrap();
    let start = Pose2::from_xy(0.0, 2.0);
    let motion = Vec2::new(6.0, 4.0);
    let solid_filter = QueryFilter::solids(LayerMask::ALL);

    // Unobstructed move away from wall.
    let free_res =
        slide_move(&world, actor, start, Vec2::new(2.0, -1.0), solid_filter, SlideConfig::default()).unwrap();
    assert!(!free_res.blocked);
    assert!(free_res.hits.is_empty());
    assert_vec2_approx(free_res.moved, Vec2::new(2.0, -1.0), EPS, "free slide moved");
    assert_vec2_approx(free_res.pose.translation, Vec2::new(2.0, 1.0), EPS, "free slide pose");

    // Diagonal move into wall: slides smoothly along +X, ignores sensor, never penetrates wall.
    let slide = slide_move(&world, actor, start, motion, solid_filter, SlideConfig::default()).unwrap();
    assert!(slide.pose.translation.is_finite());
    assert!(slide.moved.is_finite());
    assert_vec2_approx(slide.moved, slide.pose.translation - start.translation, EPS, "slide moved delta");
    assert!(slide.pose.translation.x > 5.5, "actor should slide smoothly along wall, got {:?}", slide.pose.translation);
    assert!(
        slide.pose.translation.y <= 4.0 + 1e-5,
        "actor must not penetrate wall bottom y=5 (radius=1 -> center y<=4), got {:?}",
        slide.pose.translation
    );
    assert!(!slide.hits.is_empty(), "sliding into wall must record wall hit");
    assert!(slide.hits.iter().all(|h| h.collider == wall.id), "sensor must never appear in solid slide hits");
    assert!(
        world.query_contacts(actor, slide.pose, solid_filter).unwrap().iter().all(|c| c.contact.depth <= 1e-5),
        "actor must end outside solid wall"
    );

    // Sensor IS detected when queried with a sensor filter.
    let sensor_hits = world.query_shape(actor, slide.pose, QueryFilter::sensors(LayerMask::ALL)).unwrap();
    assert_eq!(sensor_hits, vec![OverlapHit { collider: sensor.id, user_data: 20 }]);
}

#[test]
fn kinematic_slide_move_acute_corner_wedge_and_right_angle_corner() {
    let solid_filter = QueryFilter::solids(LayerMask::ALL);

    // 1. Acute V-shaped corner wedge (~33.4 degree apex at (10, 0)).
    let mut acute_world = CollisionWorld::with_default_cell_size();
    acute_world
        .spawn(
            Shape::segment(Vec2::new(0.0, 3.0), Vec2::new(10.0, 0.0)).unwrap(),
            Pose2::IDENTITY,
            CollisionFilter::ALL,
            ColliderKind::Solid,
            1,
        )
        .unwrap();
    acute_world
        .spawn(
            Shape::segment(Vec2::new(0.0, -3.0), Vec2::new(10.0, 0.0)).unwrap(),
            Pose2::IDENTITY,
            CollisionFilter::ALL,
            ColliderKind::Solid,
            2,
        )
        .unwrap();

    let radius = 0.8;
    let circle = Shape::circle(radius).unwrap();
    let start = Pose2::from_xy(1.5, 0.25);
    let wedge =
        slide_move(&acute_world, circle, start, Vec2::new(12.0, 0.6), solid_filter, SlideConfig::default()).unwrap();

    assert!(wedge.pose.translation.is_finite());
    assert!(wedge.moved.is_finite());
    assert_vec2_approx(wedge.moved, wedge.pose.translation - start.translation, EPS, "acute wedge moved delta");
    assert!(wedge.blocked, "acute corner wedge must terminate with blocked == true");
    assert!(!wedge.hits.is_empty());
    assert!(
        wedge.pose.translation.x < 7.35,
        "circle of radius 0.8 cannot pass acute wedge limit (~7.22), got {:?}",
        wedge.pose.translation
    );
    let acute_contacts = acute_world.query_contacts(circle, wedge.pose, solid_filter).unwrap();
    assert!(
        acute_contacts.iter().all(|c| c.contact.depth <= 1e-5),
        "acute corner wedge must leave circle outside solids, got {acute_contacts:?}"
    );

    // 2. 90-degree right-angle corner formed by two solid walls (x >= 5 and y >= 5).
    let mut corner_world = CollisionWorld::with_default_cell_size();
    corner_world
        .spawn(
            Shape::box_half_extents(Vec2::new(1.0, 10.0)).unwrap(),
            Pose2::from_xy(6.0, 0.0),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            10,
        )
        .unwrap();
    corner_world
        .spawn(
            Shape::box_half_extents(Vec2::new(10.0, 1.0)).unwrap(),
            Pose2::from_xy(0.0, 6.0),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            11,
        )
        .unwrap();

    let box_mover = Shape::circle(1.0).unwrap();
    let corner_res = slide_move(
        &corner_world,
        box_mover,
        Pose2::from_xy(1.0, 1.0),
        Vec2::new(8.0, 6.0),
        solid_filter,
        SlideConfig::default(),
    )
    .unwrap();
    assert!(corner_res.pose.translation.is_finite());
    assert!(corner_res.blocked, "right-angle corner must report blocked == true");
    assert!(corner_res.pose.translation.x <= 4.0 + 1e-5);
    assert!(corner_res.pose.translation.y <= 4.0 + 1e-5);
    assert!(
        corner_world
            .query_contacts(box_mover, corner_res.pose, solid_filter)
            .unwrap()
            .iter()
            .all(|c| c.contact.depth <= 1e-5)
    );
}

#[test]
fn scenario_a_tactical_strategy_placement_los_blast_and_reset() {
    // Generic tactical strategy / base-builder layers (no game-specific crate types).
    let l_ridge = LayerMask::bit(0).unwrap();
    let l_structure = LayerMask::bit(1).unwrap();
    let l_ground_unit = LayerMask::bit(2).unwrap();
    let l_air_unit = LayerMask::bit(3).unwrap();
    let l_resource_sensor = LayerMask::bit(4).unwrap();

    let mut world = CollisionWorld::new(16.0).unwrap();

    // Terrain ridge blocking placement and ground LOS.
    let _ridge = world
        .spawn(
            Shape::box_half_extents(Vec2::new(2.0, 6.0)).unwrap(),
            Pose2::from_xy(0.0, 12.0),
            CollisionFilter::new(l_ridge, LayerMask::ALL),
            ColliderKind::Solid,
            1000,
        )
        .unwrap();
    // Non-blocking resource sensor zone where building IS allowed.
    let _sensor_patch = world
        .spawn(
            Shape::circle(4.0).unwrap(),
            Pose2::from_xy(10.0, 0.0),
            CollisionFilter::new(l_resource_sensor, LayerMask::ALL),
            ColliderKind::Sensor,
            2000,
        )
        .unwrap();
    // Ground units on opposite sides of the central build lane.
    let scout = world
        .spawn(
            Shape::circle(0.75).unwrap(),
            Pose2::from_xy(0.0, 0.0),
            CollisionFilter::new(l_ground_unit, LayerMask::ALL),
            ColliderKind::Solid,
            3001,
        )
        .unwrap();
    let target_near = world
        .spawn(
            Shape::circle(0.75).unwrap(),
            Pose2::from_xy(20.0, 0.0),
            CollisionFilter::new(l_ground_unit, LayerMask::ALL),
            ColliderKind::Solid,
            3002,
        )
        .unwrap();
    let target_flank = world
        .spawn(
            Shape::circle(0.75).unwrap(),
            Pose2::from_xy(12.0, 3.25),
            CollisionFilter::new(l_ground_unit, LayerMask::ALL),
            ColliderKind::Solid,
            3003,
        )
        .unwrap();
    let air_craft = world
        .spawn(
            Shape::circle(0.75).unwrap(),
            Pose2::from_xy(12.0, 0.0),
            CollisionFilter::new(l_air_unit, LayerMask::ALL),
            ColliderKind::Solid,
            4001,
        )
        .unwrap();

    // 1. Building footprint placement check: rejected over ridge, accepted on open ground + sensor.
    let footprint = Shape::rect(6.0, 4.0).unwrap();
    let placement_filter = QueryFilter::solids(l_ridge | l_structure | l_ground_unit);
    assert!(!world.query_shape(footprint, Pose2::from_xy(1.0, 10.0), placement_filter).unwrap().is_empty());
    assert!(world.query_shape(footprint, Pose2::from_xy(10.0, 0.0), placement_filter).unwrap().is_empty());

    let depot = world
        .spawn(
            footprint,
            Pose2::from_xy(10.0, 0.0),
            CollisionFilter::new(l_structure, LayerMask::ALL),
            ColliderKind::Solid,
            5001,
        )
        .unwrap();

    // 2. Ground LOS raycast from scout to target_near is now occluded by depot; air LOS ignores depot.
    let (los_ray, los_len) = Ray::from_segment(Vec2::new(0.0, 0.0), Vec2::new(20.0, 0.0)).unwrap();
    let ground_los = QueryFilter::solids(l_ridge | l_structure | l_ground_unit).excluding_handle(scout);
    let los_hit = world
        .raycast_first(los_ray, los_len, ground_los, InitialOverlapPolicy::Ignore)
        .unwrap()
        .expect("depot must occlude ground LOS");
    assert_eq!(los_hit.collider, depot.id);

    let air_los = QueryFilter::solids(l_air_unit | l_ground_unit).excluding_handle(scout);
    let air_hit = world
        .raycast_first(los_ray, los_len, air_los, InitialOverlapPolicy::Ignore)
        .unwrap()
        .expect("air sightline bypasses ground depot");
    assert_eq!(air_hit.collider, air_craft.id);

    // 3. Area blast overlap query around (11.0, 1.0) radius 4.0 hits depot + target_flank, not scout or target_near.
    let blast_shape = Shape::circle(4.0).unwrap();
    let blast_filter = QueryFilter::solids(l_structure | l_ground_unit);
    let blast_hits = world.query_contacts(blast_shape, Pose2::from_xy(11.0, 1.0), blast_filter).unwrap();
    let blast_ids: Vec<ColliderId> = blast_hits.iter().map(|h| h.collider).collect();
    let mut expected_blast = vec![target_flank.id, depot.id];
    expected_blast.sort();
    assert_eq!(blast_ids, expected_blast);

    // Destroying the depot reopens ground LOS to target_near.
    world.despawn(depot).unwrap();
    let reopened = world
        .raycast_first(los_ray, los_len, ground_los, InitialOverlapPolicy::Ignore)
        .unwrap()
        .expect("LOS must reach target_near after depot removal");
    assert_eq!(reopened.collider, target_near.id);

    // 4. Generational match reset invalidates every prior handle.
    let digest_before_reset = world.digest();
    let match2_gen = world.reset().unwrap();
    assert_eq!(match2_gen, 2);
    assert!(world.is_empty());
    assert_ne!(world.digest(), digest_before_reset);
    assert_eq!(world.get_handle(scout), Err(PhysicsError::StaleHandle { handle: scout }));
    assert_eq!(world.despawn(target_near), Err(PhysicsError::StaleHandle { handle: target_near }));
}

#[test]
fn scenario_b_facility_corridor_crowd_slide_gate_and_reset() {
    // Non-combat indoor corridor/crowd scenario using the exact same simivo_physics public API.
    let l_wall = LayerMask::bit(0).unwrap();
    let l_gate = LayerMask::bit(1).unwrap();
    let l_actor = LayerMask::bit(2).unwrap();
    let l_doorway_sensor = LayerMask::bit(3).unwrap();

    let mut world = CollisionWorld::new(8.0).unwrap();

    // Corridor north & south walls (inner hallway y in [-2.5, 2.5]).
    let _north_wall = world
        .spawn(
            Shape::box_half_extents(Vec2::new(12.0, 0.5)).unwrap(),
            Pose2::from_xy(6.0, 3.0),
            CollisionFilter::new(l_wall, LayerMask::ALL),
            ColliderKind::Solid,
            1,
        )
        .unwrap();
    let _south_wall = world
        .spawn(
            Shape::box_half_extents(Vec2::new(12.0, 0.5)).unwrap(),
            Pose2::from_xy(6.0, -3.0),
            CollisionFilter::new(l_wall, LayerMask::ALL),
            ColliderKind::Solid,
            2,
        )
        .unwrap();
    // Doorway trigger zone near hallway entrance.
    let doorway = world
        .spawn(
            Shape::box_half_extents(Vec2::new(0.6, 2.4)).unwrap(),
            Pose2::from_xy(2.5, 0.0),
            CollisionFilter::new(l_doorway_sensor, l_actor),
            ColliderKind::Sensor,
            3,
        )
        .unwrap();
    // Stationary crowd member standing slightly north of centerline.
    let bystander = world
        .spawn(
            Shape::circle(0.6).unwrap(),
            Pose2::from_xy(5.0, 0.35),
            CollisionFilter::new(l_actor, l_wall | l_gate | l_actor),
            ColliderKind::Solid,
            4,
        )
        .unwrap();
    // Dynamic motorized security gate initially CLOSED across hallway at x = 10.0.
    let gate = world
        .spawn(
            Shape::box_half_extents(Vec2::new(0.4, 2.4)).unwrap(),
            Pose2::from_xy(10.0, 0.0),
            CollisionFilter::new(l_gate, LayerMask::ALL),
            ColliderKind::Solid,
            5,
        )
        .unwrap();

    // Pedestrian collider registered in world so sensor pair queries can also observe it.
    let ped_shape = Shape::circle(0.5).unwrap();
    let ped_handle = world
        .spawn(
            ped_shape,
            Pose2::from_xy(2.5, 0.0),
            CollisionFilter::new(l_actor, l_wall | l_gate | l_actor | l_doorway_sensor),
            ColliderKind::Solid,
            6,
        )
        .unwrap();

    // 1. Sensor doorway trigger fires on overlapping_pairs(true) and sensor query, skipped by overlapping_pairs(false).
    assert!(world.overlapping_pairs(false).is_empty());
    let sensor_pairs = world.overlapping_pairs(true);
    assert_eq!(sensor_pairs.len(), 1);
    let expected_pair =
        if doorway.id < ped_handle.id { (doorway.id, ped_handle.id) } else { (ped_handle.id, doorway.id) };
    assert_eq!((sensor_pairs[0].a, sensor_pairs[0].b), expected_pair);

    // 2. Kinematic slide_move navigates past doorway sensor and slides around stationary bystander.
    let move_filter = QueryFilter::solids(l_wall | l_gate | l_actor).excluding_handle(ped_handle);
    let step1 = slide_move(
        &world,
        ped_shape,
        Pose2::from_xy(1.0, 0.0),
        Vec2::new(5.5, 0.0),
        move_filter,
        SlideConfig::default(),
    )
    .unwrap();
    // Must pass through doorway sensor without hitting it, and deflect around bystander without penetrating.
    assert!(step1.hits.iter().all(|h| h.collider != doorway.id));
    assert!(step1.hits.iter().any(|h| h.collider == bystander.id));
    assert!(
        step1.pose.translation.y < 0.0,
        "pedestrian should slide south around bystander: {:?}",
        step1.pose.translation
    );
    assert!(world.query_contacts(ped_shape, step1.pose, move_filter).unwrap().iter().all(|c| c.contact.depth <= 1e-5));

    // Verify doorway trigger sweep detects crossing with sensor filter.
    let doorway_sweep = world
        .sweep_first(
            ped_shape,
            Pose2::from_xy(1.0, 0.0),
            Vec2::new(5.5, 0.0),
            QueryFilter::sensors(l_doorway_sensor),
            InitialOverlapPolicy::ReportAtZero,
        )
        .unwrap()
        .expect("sensor sweep must detect doorway crossing");
    assert_eq!(doorway_sweep.collider, doorway.id);

    // 3. Dynamic gate blocks both hallway raycast and pedestrian slide_move when closed.
    let hallway_ray = Ray::new(Vec2::new(0.5, 0.0), Vec2::X).unwrap();
    let gate_los = QueryFilter::solids(l_wall | l_gate);
    let closed_hit = world
        .raycast_first(hallway_ray, 15.0, gate_los, InitialOverlapPolicy::ReportAtZero)
        .unwrap()
        .expect("closed gate must block hallway raycast");
    assert_eq!(closed_hit.collider, gate.id);
    assert_approx(closed_hit.toi, 9.1, EPS, "closed gate raycast toi");

    let blocked_walk = slide_move(
        &world,
        ped_shape,
        Pose2::from_xy(8.5, 0.0),
        Vec2::new(4.0, 0.0),
        move_filter,
        SlideConfig::default(),
    )
    .unwrap();
    assert!(blocked_walk.blocked);
    assert!(blocked_walk.pose.translation.x <= 9.1 + 1e-5);
    assert!(blocked_walk.hits.iter().any(|h| h.collider == gate.id));

    // Open the gate via set_pose_handle -> raycast clears and pedestrian walks through cleanly.
    world.set_pose_handle(gate, Pose2::from_xy(10.0, 6.0)).unwrap();
    assert!(world.raycast_first(hallway_ray, 15.0, gate_los, InitialOverlapPolicy::ReportAtZero).unwrap().is_none());
    let open_walk = slide_move(
        &world,
        ped_shape,
        Pose2::from_xy(8.5, 0.0),
        Vec2::new(4.0, 0.0),
        move_filter,
        SlideConfig::default(),
    )
    .unwrap();
    assert!(!open_walk.blocked);
    assert!(open_walk.hits.is_empty());
    assert_vec2_approx(open_walk.pose.translation, Vec2::new(12.5, 0.0), EPS, "walk through open gate");

    // 4. Session reset invalidates old gate & pedestrian handles cleanly.
    assert_eq!(world.reset().unwrap(), 2);
    assert_eq!(world.set_pose_handle(gate, Pose2::from_xy(10.0, 0.0)), Err(PhysicsError::StaleHandle { handle: gate }));
    assert_eq!(world.get_handle(ped_handle), Err(PhysicsError::StaleHandle { handle: ped_handle }));
    let fresh_actor: ColliderHandle = world
        .spawn(
            ped_shape,
            Pose2::from_xy(8.5, 0.0),
            CollisionFilter::new(l_actor, LayerMask::ALL),
            ColliderKind::Solid,
            99,
        )
        .unwrap();
    assert!(world.is_handle_valid(fresh_actor));
    assert_eq!(world.query_point(Vec2::new(8.5, 0.0), QueryFilter::ALL.excluding_handle(ped_handle)).unwrap().len(), 1);
}
