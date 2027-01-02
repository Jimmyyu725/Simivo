//! Edge-case tests for exact analytical raycast, all 16 linear sweep pairs, and kinematic `slide_move`.

use simivo_physics::{
    ColliderKind, CollisionFilter, CollisionWorld, InitialOverlapPolicy, LayerMask, PhysicsError, Pose2, QueryFilter,
    Ray, Rot2, Shape, SlideConfig, Vec2, closest_point, overlaps, raycast_shape, slide_move, sweep_shape,
};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4, SQRT_2};

const EPS: f64 = 1e-9;

fn assert_close(actual: f64, expected: f64, eps: f64, ctx: &str) {
    assert!((actual - expected).abs() <= eps, "{ctx}: expected {expected:.15}, got {actual:.15}");
}

fn assert_vec_close(actual: Vec2, expected: Vec2, eps: f64, ctx: &str) {
    assert!(
        actual.distance(expected) <= eps,
        "{ctx}: expected ({:.12}, {:.12}), got ({:.12}, {:.12})",
        expected.x,
        expected.y,
        actual.x,
        actual.y
    );
}

fn assert_no_neg_zero(value: f64, ctx: &str) {
    assert_ne!(value.to_bits(), (-0.0_f64).to_bits(), "{ctx}: unexpected -0.0");
}

fn assert_unit_normal(normal: Vec2, ctx: &str) {
    assert!(normal.is_finite(), "{ctx}: non-finite normal {normal:?}");
    assert_close(normal.length(), 1.0, 1e-9, &format!("{ctx}: normal unit length"));
    assert_no_neg_zero(normal.x, &format!("{ctx}: normal.x"));
    assert_no_neg_zero(normal.y, &format!("{ctx}: normal.y"));
}

#[test]
fn ray_validation_rejects_zero_and_non_finite() {
    assert_eq!(Ray::new(Vec2::ZERO, Vec2::ZERO), Err(PhysicsError::InvalidDirection));
    assert_eq!(Ray::new(Vec2::new(f64::NAN, 0.0), Vec2::X), Err(PhysicsError::NonFiniteValue));
    assert_eq!(Ray::new(Vec2::ZERO, Vec2::new(f64::NAN, 1.0)), Err(PhysicsError::NonFiniteValue));
    assert_eq!(Ray::new(Vec2::ZERO, Vec2::new(f64::INFINITY, 0.0)), Err(PhysicsError::NonFiniteValue));
    assert_eq!(Ray::new(Vec2::new(f64::NEG_INFINITY, 0.0), Vec2::Y), Err(PhysicsError::NonFiniteValue));
    assert_eq!(Ray::from_segment(Vec2::new(1.0, 2.0), Vec2::new(1.0, 2.0)), Err(PhysicsError::InvalidDirection));
    assert_eq!(Ray::from_segment(Vec2::new(f64::NAN, 0.0), Vec2::X), Err(PhysicsError::NonFiniteValue));
}

#[test]
fn raycast_circle_direct_and_exact_tangent_hits() {
    let circle = Shape::circle(2.0).unwrap();
    let pose = Pose2::from_xy(5.0, 1.0);

    let direct_ray = Ray::new(Vec2::new(0.0, 1.0), Vec2::X).unwrap();
    let direct = raycast_shape(direct_ray, 10.0, circle, pose, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert!(!direct.started_overlapping);
    assert_close(direct.toi, 3.0, EPS, "circle direct toi");
    assert_vec_close(direct.point, Vec2::new(3.0, 1.0), EPS, "circle direct point");
    assert_vec_close(direct.normal, -Vec2::X, EPS, "circle direct normal");
    assert_unit_normal(direct.normal, "circle direct");

    let tangent_ray = Ray::new(Vec2::new(0.0, 3.0), Vec2::X).unwrap();
    let tangent = raycast_shape(tangent_ray, 10.0, circle, pose, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert!(!tangent.started_overlapping);
    assert_close(tangent.toi, 5.0, EPS, "circle axis tangent toi");
    assert_vec_close(tangent.point, Vec2::new(5.0, 3.0), EPS, "circle axis tangent point");
    assert_vec_close(tangent.normal, Vec2::Y, EPS, "circle axis tangent normal");
    assert_unit_normal(tangent.normal, "circle axis tangent");

    // Diagonal exact tangent ray exercises discriminant grazing snap under irrational directions.
    let diag_circle = Shape::circle(1.5).unwrap();
    let diag_dir = Vec2::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2);
    let diag_perp = Vec2::new(-FRAC_1_SQRT_2, FRAC_1_SQRT_2);
    let diag_origin = diag_perp * 1.5 - diag_dir * 6.0;
    let diag_ray = Ray::new(diag_origin, diag_dir).unwrap();
    let diag = raycast_shape(diag_ray, 10.0, diag_circle, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert!(!diag.started_overlapping);
    assert_close(diag.toi, 6.0, EPS, "circle diagonal tangent toi");
    assert_vec_close(diag.point, diag_perp * 1.5, EPS, "circle diagonal tangent point");
    assert_vec_close(diag.normal, diag_perp, EPS, "circle diagonal tangent normal");
    assert_unit_normal(diag.normal, "circle diagonal tangent");

    let miss_ray = Ray::new(Vec2::new(0.0, 3.0 + 1e-5), Vec2::X).unwrap();
    assert!(raycast_shape(miss_ray, 10.0, circle, pose, InitialOverlapPolicy::ReportAtZero).is_none());
}

#[test]
fn raycast_obb_corner_tiebreak_vertex_graze_and_parallel() {
    let unit_box = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();

    // Exact corner tie: t_x == t_y -> deterministic X axis normal before Y axis.
    let corner_ray = Ray::new(Vec2::new(-4.0, -4.0), Vec2::new(1.0, 1.0)).unwrap();
    let corner =
        raycast_shape(corner_ray, 10.0, unit_box, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert!(!corner.started_overlapping);
    assert_close(corner.toi, 3.0 * SQRT_2, EPS, "box corner tie toi");
    assert_vec_close(corner.point, Vec2::new(-1.0, -1.0), EPS, "box corner tie point");
    assert_vec_close(corner.normal, -Vec2::X, EPS, "box corner X-before-Y tie-break");

    // Vertex-grazing ray touching only (-1, 1).
    let graze_ray = Ray::new(Vec2::new(-3.0, -1.0), Vec2::new(1.0, 1.0)).unwrap();
    let graze = raycast_shape(graze_ray, 10.0, unit_box, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert!(!graze.started_overlapping);
    assert_close(graze.toi, 2.0 * SQRT_2, EPS, "box vertex graze toi");
    assert_vec_close(graze.point, Vec2::new(-1.0, 1.0), EPS, "box vertex graze point");
    assert_unit_normal(graze.normal, "box vertex graze");

    // Parallel-to-top-edge exact hit vs outside miss.
    let edge_hit_ray = Ray::new(Vec2::new(-5.0, 1.0), Vec2::X).unwrap();
    let edge_hit =
        raycast_shape(edge_hit_ray, 10.0, unit_box, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(edge_hit.toi, 4.0, EPS, "box parallel edge hit toi");
    assert_vec_close(edge_hit.point, Vec2::new(-1.0, 1.0), EPS, "box parallel edge hit point");
    assert_vec_close(edge_hit.normal, -Vec2::X, EPS, "box parallel edge hit normal");

    let edge_miss_ray = Ray::new(Vec2::new(-5.0, 1.0 + 1e-5), Vec2::X).unwrap();
    assert!(
        raycast_shape(edge_miss_ray, 10.0, unit_box, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).is_none()
    );

    // Rotated 45-degree OBB: direct hit and topmost vertex-grazing hit.
    let obb = Shape::box_half_extents(Vec2::new(2.0, 1.0)).unwrap();
    let obb_pose = Pose2::from_xy_radians(0.0, 0.0, FRAC_PI_4).unwrap();

    let obb_ray = Ray::new(Vec2::new(-6.0, 0.0), Vec2::X).unwrap();
    let obb_hit = raycast_shape(obb_ray, 10.0, obb, obb_pose, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(obb_hit.toi, 6.0 - SQRT_2, EPS, "rotated obb toi");
    assert_vec_close(obb_hit.point, Vec2::new(-SQRT_2, 0.0), EPS, "rotated obb point");
    assert_vec_close(obb_hit.normal, Vec2::new(-FRAC_1_SQRT_2, FRAC_1_SQRT_2), EPS, "rotated obb normal");
    assert_unit_normal(obb_hit.normal, "rotated obb");

    let v_top = Vec2::new(FRAC_1_SQRT_2, 3.0 * FRAC_1_SQRT_2);
    let obb_graze_ray = Ray::new(Vec2::new(-5.0, v_top.y), Vec2::X).unwrap();
    let obb_graze = raycast_shape(obb_graze_ray, 10.0, obb, obb_pose, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(obb_graze.toi, 5.0 + FRAC_1_SQRT_2, EPS, "rotated obb vertex graze toi");
    assert_vec_close(obb_graze.point, v_top, EPS, "rotated obb vertex graze point");
    assert_unit_normal(obb_graze.normal, "rotated obb vertex graze");
}

#[test]
fn raycast_capsule_side_endcap_tangent_and_degenerate() {
    let capsule = Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 1.0).unwrap();

    let side_ray = Ray::new(Vec2::new(0.5, 4.0), -Vec2::Y).unwrap();
    let side = raycast_shape(side_ray, 10.0, capsule, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(side.toi, 3.0, EPS, "capsule side toi");
    assert_vec_close(side.point, Vec2::new(0.5, 1.0), EPS, "capsule side point");
    assert_vec_close(side.normal, Vec2::Y, EPS, "capsule side normal");

    let cap_ray = Ray::new(Vec2::new(-6.0, 0.0), Vec2::X).unwrap();
    let cap = raycast_shape(cap_ray, 10.0, capsule, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(cap.toi, 3.0, EPS, "capsule endcap toi");
    assert_vec_close(cap.point, Vec2::new(-3.0, 0.0), EPS, "capsule endcap point");
    assert_vec_close(cap.normal, -Vec2::X, EPS, "capsule endcap normal");

    let graze_ray = Ray::new(Vec2::new(-5.0, 1.0), Vec2::X).unwrap();
    let graze = raycast_shape(graze_ray, 10.0, capsule, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(graze.toi, 3.0, EPS, "capsule top tangent toi");
    assert_vec_close(graze.point, Vec2::new(-2.0, 1.0), EPS, "capsule top tangent point");
    assert_vec_close(graze.normal, Vec2::Y, EPS, "capsule top tangent normal");

    // Degenerate capsule (a == b != origin) must behave identically to a circle at pose.transform_point(a).
    let degen = Shape::capsule(Vec2::new(1.0, 2.0), Vec2::new(1.0, 2.0), 1.0).unwrap();
    let degen_pose = Pose2::from_xy(3.0, 0.0);
    let degen_ray = Ray::new(Vec2::new(0.0, 2.0), Vec2::X).unwrap();
    let hit = raycast_shape(degen_ray, 10.0, degen, degen_pose, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(hit.toi, 3.0, EPS, "degenerate capsule toi");
    assert_vec_close(hit.point, Vec2::new(3.0, 2.0), EPS, "degenerate capsule point");
    assert_vec_close(hit.normal, -Vec2::X, EPS, "degenerate capsule normal");
}

#[test]
fn raycast_segment_crossing_endpoint_collinear_and_parallel() {
    let seg = Shape::segment(Vec2::new(2.0, -2.0), Vec2::new(2.0, 2.0)).unwrap();

    let cross_left = Ray::new(Vec2::new(0.0, 0.5), Vec2::X).unwrap();
    let hit_l = raycast_shape(cross_left, 10.0, seg, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(hit_l.toi, 2.0, EPS, "segment left cross toi");
    assert_vec_close(hit_l.point, Vec2::new(2.0, 0.5), EPS, "segment left cross point");
    assert_vec_close(hit_l.normal, -Vec2::X, EPS, "segment left cross normal");

    let cross_right = Ray::new(Vec2::new(5.0, -0.5), -Vec2::X).unwrap();
    let hit_r = raycast_shape(cross_right, 10.0, seg, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(hit_r.toi, 3.0, EPS, "segment right cross toi");
    assert_vec_close(hit_r.point, Vec2::new(2.0, -0.5), EPS, "segment right cross point");
    assert_vec_close(hit_r.normal, Vec2::X, EPS, "segment right cross normal");

    let endpoint_ray = Ray::new(Vec2::new(0.0, 2.0), Vec2::X).unwrap();
    let hit_end = raycast_shape(endpoint_ray, 10.0, seg, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(hit_end.toi, 2.0, EPS, "segment endpoint hit toi");
    assert_vec_close(hit_end.point, Vec2::new(2.0, 2.0), EPS, "segment endpoint hit point");
    assert!(hit_end.normal.dot(endpoint_ray.dir()) <= 0.0);

    // Collinear approach from both ends.
    let col_lo = Ray::new(Vec2::new(2.0, -5.0), Vec2::Y).unwrap();
    let hit_lo = raycast_shape(col_lo, 10.0, seg, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(hit_lo.toi, 3.0, EPS, "segment collinear low toi");
    assert_vec_close(hit_lo.point, Vec2::new(2.0, -2.0), EPS, "segment collinear low point");
    assert_unit_normal(hit_lo.normal, "segment collinear low");
    assert_close(hit_lo.normal.dot(Vec2::Y), 0.0, EPS, "segment collinear normal perpendicular");
    assert!(hit_lo.normal.dot(col_lo.dir()) <= 0.0);

    let col_hi = Ray::new(Vec2::new(2.0, 6.0), -Vec2::Y).unwrap();
    let hit_hi = raycast_shape(col_hi, 10.0, seg, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).unwrap();
    assert_close(hit_hi.toi, 4.0, EPS, "segment collinear high toi");
    assert_vec_close(hit_hi.point, Vec2::new(2.0, 2.0), EPS, "segment collinear high point");
    assert_unit_normal(hit_hi.normal, "segment collinear high");
    assert!(hit_hi.normal.dot(col_hi.dir()) <= 0.0);

    // Collinear pointing away and parallel offset miss.
    let col_away = Ray::new(Vec2::new(2.0, 6.0), Vec2::Y).unwrap();
    assert!(raycast_shape(col_away, 10.0, seg, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).is_none());

    let parallel_miss = Ray::new(Vec2::new(2.0 + 1e-5, -5.0), Vec2::Y).unwrap();
    assert!(raycast_shape(parallel_miss, 10.0, seg, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).is_none());
}

#[test]
fn raycast_max_toi_zero_and_initial_overlap_policies_all_shapes() {
    let cases = [
        ("circle", Shape::circle(1.0).unwrap(), Vec2::new(0.25, -0.25), Vec2::new(-3.0, 0.0)),
        ("box", Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap(), Vec2::new(0.5, 0.5), Vec2::new(-3.0, 0.0)),
        (
            "capsule",
            Shape::capsule(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0), 0.5).unwrap(),
            Vec2::new(0.0, 0.25),
            Vec2::new(-3.0, 0.0),
        ),
        (
            "segment",
            Shape::segment(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0)).unwrap(),
            Vec2::new(0.25, 0.0),
            Vec2::new(-3.0, 0.0),
        ),
    ];

    for (name, shape, inside_origin, outside_origin) in cases {
        let out_ray = Ray::new(outside_origin, Vec2::X).unwrap();
        assert!(
            raycast_shape(out_ray, 0.0, shape, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).is_none(),
            "{name}: exterior max_toi=0 must miss (ReportAtZero)"
        );
        assert!(
            raycast_shape(out_ray, 0.0, shape, Pose2::IDENTITY, InitialOverlapPolicy::Ignore).is_none(),
            "{name}: exterior max_toi=0 must miss (Ignore)"
        );
        assert!(
            raycast_shape(out_ray, -1.0, shape, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).is_none(),
            "{name}: negative max_toi must return None"
        );
        assert!(
            raycast_shape(out_ray, f64::NAN, shape, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero).is_none(),
            "{name}: NaN max_toi must return None"
        );

        let in_ray = Ray::new(inside_origin, Vec2::X).unwrap();
        for max_toi in [0.0, 10.0] {
            let hit = raycast_shape(in_ray, max_toi, shape, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero)
                .unwrap_or_else(|| panic!("{name}: expected ReportAtZero hit at max_toi={max_toi}"));
            assert!(hit.started_overlapping, "{name}: started_overlapping");
            assert_eq!(hit.toi, 0.0, "{name}: toi == 0.0");
            assert_no_neg_zero(hit.toi, name);
            assert_vec_close(hit.point, inside_origin, EPS, name);
            assert_eq!(hit.normal, Vec2::ZERO, "{name}: initial overlap normal must be Vec2::ZERO");

            assert!(
                raycast_shape(in_ray, max_toi, shape, Pose2::IDENTITY, InitialOverlapPolicy::Ignore).is_none(),
                "{name}: Ignore must skip initial overlap at max_toi={max_toi}"
            );
        }
    }
}

#[test]
fn sweep_all_16_ordered_shape_pairs_hit_witness_and_symmetry() {
    let shapes_a = [
        ("Circle", Shape::circle(0.75).unwrap(), Pose2::from_xy(-4.0, 0.25)),
        (
            "Box",
            Shape::box_half_extents(Vec2::new(1.0, 0.6)).unwrap(),
            Pose2::from_xy_radians(-4.0, 0.25, 0.35).unwrap(),
        ),
        (
            "Capsule",
            Shape::capsule(Vec2::new(-0.6, -0.3), Vec2::new(0.6, 0.4), 0.4).unwrap(),
            Pose2::from_xy_radians(-4.0, 0.25, 0.2).unwrap(),
        ),
        (
            "Segment",
            Shape::segment(Vec2::new(-0.5, -0.8), Vec2::new(0.5, 0.9)).unwrap(),
            Pose2::from_xy_radians(-4.0, 0.25, 0.25).unwrap(),
        ),
    ];

    let shapes_b = [
        ("Circle", Shape::circle(0.75).unwrap(), Pose2::from_xy(4.0, -0.25)),
        (
            "Box",
            Shape::box_half_extents(Vec2::new(1.0, 0.6)).unwrap(),
            Pose2::from_xy_radians(4.0, -0.25, -0.45).unwrap(),
        ),
        (
            "Capsule",
            Shape::capsule(Vec2::new(-0.6, -0.3), Vec2::new(0.6, 0.4), 0.4).unwrap(),
            Pose2::from_xy_radians(4.0, -0.25, -0.3).unwrap(),
        ),
        (
            "Segment",
            Shape::segment(Vec2::new(-0.5, -0.8), Vec2::new(0.5, 0.9)).unwrap(),
            Pose2::from_xy_radians(4.0, -0.25, -0.2).unwrap(),
        ),
    ];

    let motion = Vec2::new(12.0, -0.5);
    let motion_len = motion.length();

    for (name_a, shape_a, pose_a) in shapes_a {
        for (name_b, shape_b, pose_b) in shapes_b {
            let label = format!("{name_a}->{name_b}");
            let fwd = sweep_shape(shape_a, pose_a, motion, shape_b, pose_b, InitialOverlapPolicy::ReportAtZero)
                .unwrap_or_else(|| panic!("{label}: expected forward sweep hit"));
            assert!(!fwd.started_overlapping, "{label}: unexpected initial overlap");
            assert!(fwd.toi > 0.0 && fwd.toi < 1.0, "{label}: toi out of interior range ({})", fwd.toi);
            assert_no_neg_zero(fwd.toi, &label);
            assert_no_neg_zero(fwd.distance, &label);
            assert_close(fwd.distance, fwd.toi * motion_len, 1e-11, &format!("{label}: distance"));
            assert_unit_normal(fwd.normal, &label);
            assert!(fwd.normal.dot(motion) <= 1e-12, "{label}: normal must oppose motion");

            // Independent narrowphase oracle: strictly separated just before toi, overlapping just after toi.
            let t_before = (fwd.toi - 1e-5).max(0.0);
            let t_after = (fwd.toi + 1e-5).min(1.0);
            let pose_before = Pose2::new(pose_a.translation + motion * t_before, pose_a.rotation);
            let pose_after = Pose2::new(pose_a.translation + motion * t_after, pose_a.rotation);
            let pose_at_hit = Pose2::new(pose_a.translation + motion * fwd.toi, pose_a.rotation);
            assert!(!overlaps(shape_a, pose_before, shape_b, pose_b), "{label}: overlapped before toi");
            assert!(overlaps(shape_a, pose_after, shape_b, pose_b), "{label}: did not overlap after toi");

            // Witness point must lie on both stationary B and translated A at toi.
            let dist_b = closest_point(shape_b, pose_b, fwd.point).distance(fwd.point);
            let dist_a = closest_point(shape_a, pose_at_hit, fwd.point).distance(fwd.point);
            assert!(dist_b <= 1e-8, "{label}: witness point not on B (dist={dist_b:e})");
            assert!(dist_a <= 1e-8, "{label}: witness point not on A(toi) (dist={dist_a:e})");

            // Reverse symmetry: sweep(B->A, -v) must agree on toi, distance, negated normal, and translated witness.
            let rev = sweep_shape(shape_b, pose_b, -motion, shape_a, pose_a, InitialOverlapPolicy::ReportAtZero)
                .unwrap_or_else(|| panic!("{label}: expected reverse sweep hit"));
            assert!(!rev.started_overlapping, "{label}: unexpected reverse initial overlap");
            assert_close(fwd.toi, rev.toi, 1e-10, &format!("{label}: symmetry toi"));
            assert_close(fwd.distance, rev.distance, 1e-9, &format!("{label}: symmetry distance"));
            assert_vec_close(fwd.normal, -rev.normal, 1e-9, &format!("{label}: symmetry normal"));
            assert_vec_close(fwd.point, rev.point + motion * fwd.toi, 1e-8, &format!("{label}: symmetry point"));
        }
    }
}

#[test]
fn sweep_thin_wall_anti_tunneling_fast_motion() {
    let seg_wall = Shape::segment(Vec2::new(10.0, -5.0), Vec2::new(10.0, 5.0)).unwrap();
    let thin_box_wall = Shape::box_half_extents(Vec2::new(1e-4, 5.0)).unwrap();
    let thin_box_pose = Pose2::from_xy(10.0, 0.0);
    let fast_motion = Vec2::new(100_000.0, 0.0);

    let movers = [
        ("Circle", Shape::circle(0.5).unwrap(), 19.5),
        ("Box", Shape::box_half_extents(Vec2::new(0.5, 0.5)).unwrap(), 19.5),
        ("Capsule", Shape::capsule(Vec2::new(-0.25, -0.5), Vec2::new(0.25, 0.5), 0.25).unwrap(), 19.5),
        ("Segment", Shape::segment(Vec2::new(0.5, -0.5), Vec2::new(0.5, 0.5)).unwrap(), 19.5),
    ];

    for (name, shape, expected_seg_dist) in movers {
        let start = Pose2::from_xy(-10.0, 0.0);

        let hit_seg =
            sweep_shape(shape, start, fast_motion, seg_wall, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero)
                .unwrap_or_else(|| panic!("{name}: tunneled through thin segment wall"));
        assert_close(hit_seg.distance, expected_seg_dist, 1e-7, &format!("{name} vs segment wall distance"));
        assert_vec_close(hit_seg.normal, -Vec2::X, 1e-9, &format!("{name} vs segment wall normal"));

        let hit_box =
            sweep_shape(shape, start, fast_motion, thin_box_wall, thin_box_pose, InitialOverlapPolicy::ReportAtZero)
                .unwrap_or_else(|| panic!("{name}: tunneled through thin box wall"));
        assert_close(hit_box.distance, expected_seg_dist - 1e-4, 1e-7, &format!("{name} vs thin box wall distance"));
        assert_vec_close(hit_box.normal, -Vec2::X, 1e-9, &format!("{name} vs thin box wall normal"));
    }
}

#[test]
fn sweep_zero_motion_and_initial_overlap_policies() {
    let c = Shape::circle(1.0).unwrap();
    let b = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let cap = Shape::capsule(Vec2::new(-0.5, 0.0), Vec2::new(0.5, 0.0), 0.5).unwrap();
    let seg = Shape::segment(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0)).unwrap();

    // Separated with zero motion -> always None.
    assert!(
        sweep_shape(c, Pose2::from_xy(-5.0, 0.0), Vec2::ZERO, b, Pose2::IDENTITY, InitialOverlapPolicy::ReportAtZero)
            .is_none()
    );
    assert!(
        sweep_shape(c, Pose2::from_xy(-5.0, 0.0), Vec2::ZERO, b, Pose2::IDENTITY, InitialOverlapPolicy::Ignore)
            .is_none()
    );

    // Overlapping pairs under both zero and non-zero motion.
    let overlapping_pairs = [
        ("Circle-Circle", c, Pose2::from_xy(0.5, 0.0), c, Pose2::IDENTITY),
        ("Box-Box", b, Pose2::from_xy(0.5, 0.2), b, Pose2::IDENTITY),
        ("Capsule-Box", cap, Pose2::from_xy(0.8, 0.0), b, Pose2::IDENTITY),
        ("Segment-Segment", seg, Pose2::from_xy_radians(0.0, 0.0, FRAC_PI_4).unwrap(), seg, Pose2::IDENTITY),
    ];

    for (label, sa, pa, sb, pb) in overlapping_pairs {
        for motion in [Vec2::ZERO, Vec2::new(5.0, 0.0)] {
            let hit = sweep_shape(sa, pa, motion, sb, pb, InitialOverlapPolicy::ReportAtZero)
                .unwrap_or_else(|| panic!("{label}: expected initial overlap hit"));
            assert!(hit.started_overlapping, "{label}: started_overlapping");
            assert_eq!(hit.toi, 0.0, "{label}: toi");
            assert_eq!(hit.distance, 0.0, "{label}: distance");
            assert_unit_normal(hit.normal, label);

            assert!(
                sweep_shape(sa, pa, motion, sb, pb, InitialOverlapPolicy::Ignore).is_none(),
                "{label}: Ignore must skip initial overlap"
            );
        }
    }
}

#[test]
fn sweep_grazing_corners_rotated_obbs_and_parallel_segments() {
    // Circle grazing past top edge of unit box.
    let circle = Shape::circle(1.0).unwrap();
    let unit_box = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let hit = sweep_shape(
        circle,
        Pose2::from_xy(-5.0, 2.0),
        Vec2::new(10.0, 0.0),
        unit_box,
        Pose2::IDENTITY,
        InitialOverlapPolicy::ReportAtZero,
    )
    .unwrap();
    assert_close(hit.toi, 0.4, EPS, "circle box corner graze toi");
    assert_vec_close(hit.point, Vec2::new(-1.0, 1.0), EPS, "circle box corner graze point");
    assert_vec_close(hit.normal, Vec2::Y, EPS, "circle box corner graze normal");

    // Box corner-to-corner diagonal sweep.
    let box_corner = sweep_shape(
        unit_box,
        Pose2::from_xy(-4.0, -4.0),
        Vec2::new(10.0, 10.0),
        unit_box,
        Pose2::IDENTITY,
        InitialOverlapPolicy::ReportAtZero,
    )
    .unwrap();
    assert_close(box_corner.toi, 0.2, EPS, "box corner-to-corner toi");
    assert_vec_close(box_corner.point, Vec2::new(-1.0, -1.0), EPS, "box corner-to-corner point");
    assert_unit_normal(box_corner.normal, "box corner-to-corner");

    // Rotated 45-degree OBB vs rotated 45-degree OBB tip-to-tip analytical hit.
    let rot45 = Rot2::from_radians(FRAC_PI_4).unwrap();
    let obb_hit = sweep_shape(
        unit_box,
        Pose2::new(Vec2::new(-5.0, 0.0), rot45),
        Vec2::new(10.0, 0.0),
        unit_box,
        Pose2::new(Vec2::ZERO, rot45),
        InitialOverlapPolicy::ReportAtZero,
    )
    .unwrap();
    assert_close(obb_hit.distance, 5.0 - 2.0 * SQRT_2, EPS, "rotated obb tip distance");
    assert_vec_close(obb_hit.point, Vec2::new(-SQRT_2, 0.0), EPS, "rotated obb tip point");
    assert_unit_normal(obb_hit.normal, "rotated obb tip");

    // Collinear Segment vs Segment sweep.
    let seg_a = Shape::segment(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)).unwrap();
    let seg_b = Shape::segment(Vec2::new(3.0, 0.0), Vec2::new(4.0, 0.0)).unwrap();
    let col_hit = sweep_shape(
        seg_a,
        Pose2::IDENTITY,
        Vec2::new(5.0, 0.0),
        seg_b,
        Pose2::IDENTITY,
        InitialOverlapPolicy::ReportAtZero,
    )
    .unwrap();
    assert_close(col_hit.toi, 0.4, EPS, "collinear segment sweep toi");
    assert_vec_close(col_hit.point, Vec2::new(3.0, 0.0), EPS, "collinear segment sweep point");
    assert_vec_close(col_hit.normal, -Vec2::X, EPS, "collinear segment sweep normal");

    // Parallel offset Segment vs Segment flush sweep.
    let par_a = Shape::segment(Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0)).unwrap();
    let par_b = Shape::segment(Vec2::new(0.0, 2.0), Vec2::new(2.0, 2.0)).unwrap();
    let par_hit = sweep_shape(
        par_a,
        Pose2::IDENTITY,
        Vec2::new(0.0, 5.0),
        par_b,
        Pose2::IDENTITY,
        InitialOverlapPolicy::ReportAtZero,
    )
    .unwrap();
    assert_close(par_hit.toi, 0.4, EPS, "parallel segment sweep toi");
    assert_vec_close(par_hit.point, Vec2::new(1.0, 2.0), EPS, "parallel segment sweep point");
    assert_vec_close(par_hit.normal, -Vec2::Y, EPS, "parallel segment sweep normal");

    // Tilted Segment grazing Capsule side/endcap seam must produce the true outward normal (0, 1).
    let tilted_seg = Shape::segment(Vec2::new(-3.0, 1.0), Vec2::new(-2.0, 2.0)).unwrap();
    let cap = Shape::capsule(Vec2::new(0.0, 0.0), Vec2::new(4.0, 0.0), 1.0).unwrap();
    let seam_hit = sweep_shape(
        tilted_seg,
        Pose2::IDENTITY,
        Vec2::new(10.0, 0.0),
        cap,
        Pose2::IDENTITY,
        InitialOverlapPolicy::ReportAtZero,
    )
    .unwrap();
    assert_close(seam_hit.toi, 0.3, EPS, "tilted segment capsule seam toi");
    assert_vec_close(seam_hit.point, Vec2::new(0.0, 1.0), EPS, "tilted segment capsule seam point");
    assert_vec_close(seam_hit.normal, Vec2::Y, EPS, "tilted segment capsule seam normal");
}

#[test]
fn sweep_degenerate_capsule_matches_circle() {
    let local_center = Vec2::new(1.5, -0.5);
    let radius = 0.8;
    let degen = Shape::capsule(local_center, local_center, radius).unwrap();
    let circle = Shape::circle(radius).unwrap();

    let degen_pose = Pose2::from_xy_radians(-5.0, 0.3, 0.6).unwrap();
    let circle_pose = Pose2::new(degen_pose.transform_point(local_center), degen_pose.rotation);
    let motion = Vec2::new(12.0, 0.4);

    let targets = [
        ("Circle", Shape::circle(0.9).unwrap(), Pose2::from_xy(3.0, 0.1)),
        ("Box", Shape::box_half_extents(Vec2::new(1.0, 0.7)).unwrap(), Pose2::from_xy_radians(3.0, 0.1, 0.3).unwrap()),
        (
            "Capsule",
            Shape::capsule(Vec2::new(-0.5, -0.6), Vec2::new(0.5, 0.6), 0.4).unwrap(),
            Pose2::from_xy_radians(3.0, 0.1, -0.2).unwrap(),
        ),
        ("Segment", Shape::segment(Vec2::new(0.0, -1.5), Vec2::new(0.0, 1.5)).unwrap(), Pose2::from_xy(3.0, 0.1)),
    ];

    for (name, target, target_pose) in targets {
        let hit_d = sweep_shape(degen, degen_pose, motion, target, target_pose, InitialOverlapPolicy::ReportAtZero)
            .unwrap_or_else(|| panic!("degen->{name} hit"));
        let hit_c = sweep_shape(circle, circle_pose, motion, target, target_pose, InitialOverlapPolicy::ReportAtZero)
            .unwrap_or_else(|| panic!("circle->{name} hit"));
        assert_close(hit_d.toi, hit_c.toi, 1e-12, &format!("degen->{name} toi"));
        assert_close(hit_d.distance, hit_c.distance, 1e-11, &format!("degen->{name} distance"));
        assert_vec_close(hit_d.normal, hit_c.normal, 1e-12, &format!("degen->{name} normal"));
        assert_vec_close(hit_d.point, hit_c.point, 1e-11, &format!("degen->{name} point"));

        let rev_d = sweep_shape(target, target_pose, -motion, degen, degen_pose, InitialOverlapPolicy::ReportAtZero)
            .unwrap_or_else(|| panic!("{name}->degen hit"));
        let rev_c = sweep_shape(target, target_pose, -motion, circle, circle_pose, InitialOverlapPolicy::ReportAtZero)
            .unwrap_or_else(|| panic!("{name}->circle hit"));
        assert_close(rev_d.toi, rev_c.toi, 1e-12, &format!("{name}->degen toi"));
        assert_vec_close(rev_d.normal, rev_c.normal, 1e-12, &format!("{name}->degen normal"));
        assert_vec_close(rev_d.point, rev_c.point, 1e-11, &format!("{name}->degen point"));
    }
}

#[test]
fn sweep_large_coordinates_retains_precision() {
    let offset = Vec2::new(1e8, -1e8);
    let box_shape = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let pose_a = Pose2::from_translation(offset + Vec2::new(-5.0, 0.0));
    let pose_b = Pose2::from_translation(offset);
    let hit =
        sweep_shape(box_shape, pose_a, Vec2::new(10.0, 0.0), box_shape, pose_b, InitialOverlapPolicy::ReportAtZero)
            .unwrap();
    assert_close(hit.toi, 0.3, 1e-12, "large coord box sweep toi");
    assert_close(hit.distance, 3.0, 1e-11, "large coord box sweep distance");
    assert_vec_close(hit.normal, -Vec2::X, 1e-12, "large coord box sweep normal");
    assert_vec_close(hit.point, offset + Vec2::new(-1.0, 0.0), 1e-7, "large coord box sweep point");

    // Near-miss by 1e-5 at 1e8 coordinates must remain a clean miss.
    let miss_pose_a = Pose2::from_translation(offset + Vec2::new(-5.0, 2.0 + 1e-5));
    assert!(
        sweep_shape(
            box_shape,
            miss_pose_a,
            Vec2::new(10.0, 0.0),
            box_shape,
            pose_b,
            InitialOverlapPolicy::ReportAtZero,
        )
        .is_none()
    );
}

#[test]
fn slide_move_validation_errors() {
    let world = CollisionWorld::with_default_cell_size();
    let circle = Shape::circle(0.5).unwrap();
    let filter = QueryFilter::solids(LayerMask::ALL);

    assert_eq!(
        slide_move(&world, Shape::Circle { radius: -1.0 }, Pose2::IDENTITY, Vec2::X, filter, SlideConfig::default()),
        Err(PhysicsError::InvalidRadius)
    );
    assert_eq!(
        slide_move(&world, circle, Pose2::IDENTITY, Vec2::new(f64::NAN, 0.0), filter, SlideConfig::default()),
        Err(PhysicsError::NonFiniteValue)
    );
    assert_eq!(
        slide_move(
            &world,
            circle,
            Pose2::IDENTITY,
            Vec2::X,
            filter,
            SlideConfig { max_iterations: 0, ..SlideConfig::default() }
        ),
        Err(PhysicsError::InvalidSlideConfig)
    );
    assert_eq!(
        slide_move(
            &world,
            circle,
            Pose2::IDENTITY,
            Vec2::X,
            filter,
            SlideConfig { skin_width: -1e-4, ..SlideConfig::default() }
        ),
        Err(PhysicsError::InvalidSlideConfig)
    );
    assert_eq!(
        slide_move(
            &world,
            circle,
            Pose2::IDENTITY,
            Vec2::X,
            filter,
            SlideConfig { min_step_epsilon: f64::INFINITY, ..SlideConfig::default() }
        ),
        Err(PhysicsError::NonFiniteValue)
    );
}

#[test]
fn slide_move_unobstructed_and_wall_slide() {
    let mut world = CollisionWorld::with_default_cell_size();
    let actor = Shape::circle(0.5).unwrap();
    let filter = QueryFilter::solids(LayerMask::ALL);
    let config = SlideConfig::default();

    // Unobstructed move in empty world.
    let free = slide_move(&world, actor, Pose2::from_xy(1.0, 2.0), Vec2::new(3.0, -4.0), filter, config).unwrap();
    assert!(!free.blocked);
    assert!(free.hits.is_empty());
    assert_vec_close(free.moved, Vec2::new(3.0, -4.0), EPS, "free moved");
    assert_vec_close(free.pose.translation, Vec2::new(4.0, -2.0), EPS, "free pose");

    // Vertical wall covering x in [2.0, 4.0], y in [-10.0, 10.0].
    world
        .spawn(
            Shape::box_half_extents(Vec2::new(1.0, 10.0)).unwrap(),
            Pose2::from_xy(3.0, 0.0),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            1,
        )
        .unwrap();

    // Diagonal slide along wall.
    let slide = slide_move(&world, actor, Pose2::IDENTITY, Vec2::new(4.0, 3.0), filter, config).unwrap();
    assert!(!slide.blocked, "diagonal slide along single wall should complete");
    assert_eq!(slide.hits.len(), 1);
    assert!(slide.pose.translation.x < 1.5, "must stay clear of wall surface");
    assert_close(slide.pose.translation.x, 1.5, config.skin_width + 1e-6, "wall slide x");
    assert_close(slide.pose.translation.y, 3.0, config.skin_width + 1e-6, "wall slide y");
    assert!(world.query_shape(actor, slide.pose, filter).unwrap().is_empty(), "final pose must not overlap wall");

    // Head-on perpendicular hit blocks completely.
    let head_on = slide_move(&world, actor, Pose2::IDENTITY, Vec2::new(4.0, 0.0), filter, config).unwrap();
    assert!(head_on.blocked);
    assert_eq!(head_on.hits.len(), 1);
    assert_close(head_on.pose.translation.x, 1.5 - config.skin_width, 1e-9, "head-on stop x");
    assert_close(head_on.pose.translation.y, 0.0, 1e-9, "head-on stop y");
    assert!(world.query_shape(actor, head_on.pose, filter).unwrap().is_empty());

    // Starting already overlapping stops immediately without teleporting.
    let overlapping_start = Pose2::from_xy(1.8, 0.0);
    let stuck = slide_move(&world, actor, overlapping_start, Vec2::new(-2.0, 1.0), filter, config).unwrap();
    assert!(stuck.blocked);
    assert_eq!(stuck.hits.len(), 1);
    assert!(stuck.hits[0].started_overlapping);
    assert_eq!(stuck.moved, Vec2::ZERO);
    assert_eq!(stuck.pose, overlapping_start);
}

#[test]
fn slide_move_right_angle_corner() {
    let mut world = CollisionWorld::with_default_cell_size();
    let actor = Shape::circle(0.5).unwrap();
    let filter = QueryFilter::solids(LayerMask::ALL);
    let config = SlideConfig::default();

    // Right wall at x = 2.0 and top wall at y = 2.0.
    world
        .spawn(
            Shape::box_half_extents(Vec2::new(1.0, 10.0)).unwrap(),
            Pose2::from_xy(3.0, 0.0),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            10,
        )
        .unwrap();
    world
        .spawn(
            Shape::box_half_extents(Vec2::new(10.0, 1.0)).unwrap(),
            Pose2::from_xy(0.0, 3.0),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            20,
        )
        .unwrap();

    let res = slide_move(&world, actor, Pose2::IDENTITY, Vec2::new(4.0, 3.0), filter, config).unwrap();
    assert!(res.blocked, "90-degree corner must block remaining motion");
    assert_eq!(res.hits.len(), 2, "must record hits against both walls");
    assert!(res.pose.translation.x < 1.5 && res.pose.translation.y < 1.5);
    assert_close(res.pose.translation.x, 1.5, config.skin_width + 1e-5, "corner x");
    assert_close(res.pose.translation.y, 1.5, config.skin_width + 1e-5, "corner y");
    assert!(world.query_shape(actor, res.pose, filter).unwrap().is_empty(), "must remain non-overlapping in corner");
}

#[test]
fn slide_move_acute_corner_wedge() {
    let mut world = CollisionWorld::with_default_cell_size();
    let actor = Shape::circle(0.4).unwrap();
    let filter = QueryFilter::solids(LayerMask::ALL);
    let config = SlideConfig { max_iterations: 6, ..SlideConfig::default() };

    // 53.13-degree acute wedge converging at (4, 0).
    world
        .spawn(
            Shape::segment(Vec2::new(0.0, 2.0), Vec2::new(4.0, 0.0)).unwrap(),
            Pose2::IDENTITY,
            CollisionFilter::ALL,
            ColliderKind::Solid,
            1,
        )
        .unwrap();
    world
        .spawn(
            Shape::segment(Vec2::new(0.0, -2.0), Vec2::new(4.0, 0.0)).unwrap(),
            Pose2::IDENTITY,
            CollisionFilter::ALL,
            ColliderKind::Solid,
            2,
        )
        .unwrap();

    let start = Pose2::from_xy(0.5, 0.1);
    let res = slide_move(&world, actor, start, Vec2::new(6.0, 0.5), filter, config).unwrap();
    assert!(res.blocked, "acute wedge must block");
    assert!(res.hits.len() >= 2, "must collide with both wedge walls");
    let max_jam_x = 4.0 - 0.4 * 5.0_f64.sqrt();
    assert!(
        res.pose.translation.x > start.translation.x && res.pose.translation.x <= max_jam_x + 1e-6,
        "wedge jam x out of bounds: {}",
        res.pose.translation.x
    );
    assert!(world.query_shape(actor, res.pose, filter).unwrap().is_empty(), "must never penetrate acute wedge");
}

#[test]
fn slide_move_blocked_corridor_ignores_sensors() {
    let mut world = CollisionWorld::with_default_cell_size();
    let actor = Shape::circle(0.5).unwrap();
    let filter = QueryFilter::solids(LayerMask::ALL);
    let config = SlideConfig::default();

    // Corridor walls: top y=1.0, bottom y=-1.0, dead-end x=3.0.
    world
        .spawn(
            Shape::box_half_extents(Vec2::new(5.0, 0.5)).unwrap(),
            Pose2::from_xy(1.0, 1.5),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            1,
        )
        .unwrap();
    world
        .spawn(
            Shape::box_half_extents(Vec2::new(5.0, 0.5)).unwrap(),
            Pose2::from_xy(1.0, -1.5),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            2,
        )
        .unwrap();
    world
        .spawn(
            Shape::box_half_extents(Vec2::new(0.5, 2.0)).unwrap(),
            Pose2::from_xy(3.5, 0.0),
            CollisionFilter::ALL,
            ColliderKind::Solid,
            3,
        )
        .unwrap();
    // Sensor gate mid-corridor must not obstruct solid-only slide queries.
    world
        .spawn(
            Shape::box_half_extents(Vec2::new(0.1, 1.0)).unwrap(),
            Pose2::from_xy(1.5, 0.0),
            CollisionFilter::ALL,
            ColliderKind::Sensor,
            99,
        )
        .unwrap();

    let res = slide_move(&world, actor, Pose2::IDENTITY, Vec2::new(6.0, 2.0), filter, config).unwrap();
    assert!(res.blocked, "dead-end corridor must block");
    assert!(res.hits.len() >= 2, "must slide along ceiling then stop at dead-end wall");
    assert!(res.hits.iter().all(|h| h.user_data != 99), "sensor must not appear in solid slide hits");
    assert!(res.pose.translation.x > 2.0 && res.pose.translation.x < 2.5, "must pass sensor and stop before x=2.5");
    assert_close(res.pose.translation.x, 2.5, config.skin_width + 1e-4, "corridor dead-end x");
    assert!(res.pose.translation.y > 0.0 && res.pose.translation.y < 0.5, "must remain inside corridor height");
    assert!(world.query_shape(actor, res.pose, filter).unwrap().is_empty(), "must not overlap any corridor wall");
}
