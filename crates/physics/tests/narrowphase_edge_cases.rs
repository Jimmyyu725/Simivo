//! Comprehensive narrowphase edge-case, rotation, symmetry, and separation tests for `simivo-physics`.

use simivo_physics::{
    Contact, GEOMETRY_EPSILON, Pose2, Rot2, Shape, Vec2, closest_point, contact, contains_point, overlaps, shape_aabb,
};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_3, FRAC_PI_4, FRAC_PI_6, PI, SQRT_2};

const SEPARATION_EPS: f64 = 1e-6;

fn rot_deg(deg: f64) -> Rot2 {
    Rot2::from_radians(deg.to_radians()).expect("finite angle")
}

fn pose_xyr(x: f64, y: f64, radians: f64) -> Pose2 {
    Pose2::from_xy_radians(x, y, radians).expect("finite pose")
}

fn assert_canonical_f64(value: f64) {
    assert!(value.is_finite(), "expected finite f64, got {value}");
    if value == 0.0 {
        assert_eq!(value.to_bits(), 0.0_f64.to_bits(), "expected +0.0, found -0.0");
    }
}

fn assert_canonical_vec2(v: Vec2) {
    assert_canonical_f64(v.x);
    assert_canonical_f64(v.y);
}

fn assert_vec2_close(actual: Vec2, expected: Vec2, tol: f64) {
    let err = actual.distance(expected);
    assert!(err <= tol, "expected {expected:?}, got {actual:?} (err={err}, tol={tol})");
}

fn assert_f64_close(actual: f64, expected: f64, tol: f64) {
    let err = (actual - expected).abs();
    assert!(err <= tol, "expected {expected}, got {actual} (err={err}, tol={tol})");
}

fn assert_separated(a: Shape, pa: Pose2, b: Shape, pb: Pose2) {
    assert!(!overlaps(a, pa, b, pb), "expected separated for ({a:?}, {pa:?}) vs ({b:?}, {pb:?})");
    assert!(contact(a, pa, b, pb).is_none());
    assert!(!overlaps(b, pb, a, pa), "expected symmetric separation");
    assert!(contact(b, pb, a, pa).is_none());
}

fn assert_contact_and_separation(a: Shape, pa: Pose2, b: Shape, pb: Pose2) -> Contact {
    assert!(overlaps(a, pa, b, pb), "expected overlap for ({a:?}, {pa:?}) vs ({b:?}, {pb:?})");
    let c = contact(a, pa, b, pb).expect("expected contact");
    assert_canonical_vec2(c.point);
    assert_canonical_vec2(c.normal);
    assert_canonical_f64(c.depth);
    assert_f64_close(c.normal.length(), 1.0, 1e-12);
    assert!(c.depth >= 0.0, "negative contact depth: {}", c.depth);

    let shifted_a = Pose2::new(pa.translation + c.normal * (c.depth + SEPARATION_EPS), pa.rotation);
    assert!(
        !overlaps(a, shifted_a, b, pb),
        "translating A by normal*(depth+eps) failed to separate: c={c:?}, a={a:?}, pa={pa:?}, b={b:?}, pb={pb:?}"
    );
    assert!(contact(a, shifted_a, b, pb).is_none());

    assert!(overlaps(b, pb, a, pa), "expected symmetric overlap");
    let c_rev = contact(b, pb, a, pa).expect("expected symmetric contact");
    assert_canonical_vec2(c_rev.point);
    assert_canonical_vec2(c_rev.normal);
    assert_canonical_f64(c_rev.depth);
    assert_f64_close(c_rev.normal.length(), 1.0, 1e-12);
    assert_f64_close(c_rev.depth, c.depth, 1e-9);

    let shifted_b = Pose2::new(pb.translation + c_rev.normal * (c_rev.depth + SEPARATION_EPS), pb.rotation);
    assert!(
        !overlaps(b, shifted_b, a, pa),
        "translating B by reverse normal*(depth+eps) failed to separate: c_rev={c_rev:?}"
    );
    c
}

fn assert_symmetric_non_degenerate(a: Shape, pa: Pose2, b: Shape, pb: Pose2) -> Contact {
    let ca = assert_contact_and_separation(a, pa, b, pb);
    let cb = contact(b, pb, a, pa).expect("expected reverse contact");
    assert_f64_close(ca.depth, cb.depth, 1e-9);
    assert_vec2_close(ca.normal, -cb.normal, 1e-9);
    assert_vec2_close(ca.point, cb.point, 1e-9);
    ca
}

#[test]
fn shape_aabb_all_primitives_and_rotations() {
    let circle = Shape::circle(2.5).unwrap();
    let circle_aabb = shape_aabb(circle, Pose2::from_xy(3.0, -4.0));
    assert_vec2_close(circle_aabb.min, Vec2::new(0.5, -6.5), 1e-12);
    assert_vec2_close(circle_aabb.max, Vec2::new(5.5, -1.5), 1e-12);

    let rect = Shape::box_half_extents(Vec2::new(2.0, 1.0)).unwrap();
    for angle in [0.0, FRAC_PI_6, FRAC_PI_4, FRAC_PI_2, 3.0 * FRAC_PI_4] {
        let pose = pose_xyr(1.5, -2.0, angle);
        let aabb = shape_aabb(rect, pose);
        assert_canonical_vec2(aabb.min);
        assert_canonical_vec2(aabb.max);
        let expected_ex = 2.0 * angle.cos().abs() + angle.sin().abs();
        let expected_ey = 2.0 * angle.sin().abs() + angle.cos().abs();
        assert_vec2_close(aabb.min, Vec2::new(1.5 - expected_ex, -2.0 - expected_ey), 1e-12);
        assert_vec2_close(aabb.max, Vec2::new(1.5 + expected_ex, -2.0 + expected_ey), 1e-12);
    }

    let cap = Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 0.5).unwrap();
    let cap_aabb = shape_aabb(cap, Pose2::new(Vec2::new(1.0, 2.0), Rot2::QUARTER_TURN));
    assert_vec2_close(cap_aabb.min, Vec2::new(0.5, -0.5), 1e-12);
    assert_vec2_close(cap_aabb.max, Vec2::new(1.5, 4.5), 1e-12);

    let deg_cap = Shape::capsule(Vec2::new(1.0, -1.0), Vec2::new(1.0, -1.0), 0.75).unwrap();
    let deg_aabb = shape_aabb(deg_cap, Pose2::from_xy(2.0, 3.0));
    assert_vec2_close(deg_aabb.min, Vec2::new(2.25, 1.25), 1e-12);
    assert_vec2_close(deg_aabb.max, Vec2::new(3.75, 2.75), 1e-12);

    let seg = Shape::segment(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0)).unwrap();
    let seg_aabb = shape_aabb(seg, pose_xyr(0.0, 0.0, FRAC_PI_4));
    assert_vec2_close(seg_aabb.min, Vec2::new(-FRAC_1_SQRT_2, -FRAC_1_SQRT_2), 1e-12);
    assert_vec2_close(seg_aabb.max, Vec2::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2), 1e-12);
}

#[test]
fn contains_and_closest_point_exact_boundaries() {
    let circle = Shape::circle(2.0).unwrap();
    let c_pose = Pose2::from_xy(1.0, -1.0);
    assert!(contains_point(circle, c_pose, Vec2::new(1.0, -1.0)));
    assert!(contains_point(circle, c_pose, Vec2::new(3.0, -1.0)));
    assert!(!contains_point(circle, c_pose, Vec2::new(3.0 + 1e-9, -1.0)));
    assert_vec2_close(closest_point(circle, c_pose, Vec2::new(2.0, -1.0)), Vec2::new(2.0, -1.0), 1e-12);
    assert_vec2_close(closest_point(circle, c_pose, Vec2::new(5.0, -1.0)), Vec2::new(3.0, -1.0), 1e-12);

    let obb = Shape::box_half_extents(Vec2::new(2.0, 1.0)).unwrap();
    for angle in [0.0, FRAC_PI_6, FRAC_PI_4, FRAC_PI_2, 3.0 * FRAC_PI_4] {
        let b_pose = pose_xyr(3.0, -2.0, angle);
        let inside = b_pose.transform_point(Vec2::new(0.5, -0.25));
        let outside = b_pose.transform_point(Vec2::new(4.0, 3.0));
        let expected_corner = b_pose.transform_point(Vec2::new(2.0, 1.0));
        assert!(contains_point(obb, b_pose, inside));
        assert!(!contains_point(obb, b_pose, outside));
        assert_vec2_close(closest_point(obb, b_pose, inside), inside, 1e-12);
        assert_vec2_close(closest_point(obb, b_pose, outside), expected_corner, 1e-12);
    }
    let aa_pose = Pose2::from_xy(1.0, 2.0);
    assert!(contains_point(obb, aa_pose, Vec2::new(3.0, 3.0)));
    assert!(contains_point(obb, aa_pose, Vec2::new(-1.0, 1.0)));
    assert!(!contains_point(obb, aa_pose, Vec2::new(3.0 + 1e-12, 2.0)));

    let cap = Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 1.0).unwrap();
    assert!(contains_point(cap, Pose2::IDENTITY, Vec2::new(3.0, 0.0)));
    assert!(contains_point(cap, Pose2::IDENTITY, Vec2::new(0.0, 1.0)));
    assert!(!contains_point(cap, Pose2::IDENTITY, Vec2::new(3.0 + 1e-9, 0.0)));
    assert_vec2_close(closest_point(cap, Pose2::IDENTITY, Vec2::new(0.5, 0.5)), Vec2::new(0.5, 0.5), 1e-12);
    assert_vec2_close(closest_point(cap, Pose2::IDENTITY, Vec2::new(0.5, 4.0)), Vec2::new(0.5, 1.0), 1e-12);
    assert_vec2_close(closest_point(cap, Pose2::IDENTITY, Vec2::new(6.0, 0.0)), Vec2::new(3.0, 0.0), 1e-12);

    let deg_cap = Shape::capsule(Vec2::new(1.0, 2.0), Vec2::new(1.0, 2.0), 1.5).unwrap();
    assert!(contains_point(deg_cap, Pose2::IDENTITY, Vec2::new(2.5, 2.0)));
    assert!(!contains_point(deg_cap, Pose2::IDENTITY, Vec2::new(2.5 + 1e-9, 2.0)));
    assert_vec2_close(closest_point(deg_cap, Pose2::IDENTITY, Vec2::new(5.0, 2.0)), Vec2::new(2.5, 2.0), 1e-12);

    let seg = Shape::segment(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0)).unwrap();
    assert!(contains_point(seg, Pose2::IDENTITY, Vec2::new(-2.0, 0.0)));
    assert!(contains_point(seg, Pose2::IDENTITY, Vec2::new(2.0, 0.0)));
    assert!(contains_point(seg, Pose2::IDENTITY, Vec2::new(0.25, 0.5 * GEOMETRY_EPSILON)));
    assert!(!contains_point(seg, Pose2::IDENTITY, Vec2::new(0.25, 2.0 * GEOMETRY_EPSILON)));
    assert_vec2_close(closest_point(seg, Pose2::IDENTITY, Vec2::new(5.0, 3.0)), Vec2::new(2.0, 0.0), 1e-12);
    assert_vec2_close(closest_point(seg, Pose2::IDENTITY, Vec2::new(-0.5, -4.0)), Vec2::new(-0.5, 0.0), 1e-12);
}

#[test]
fn pair_circle_circle_cases() {
    let c1 = Shape::circle(1.0).unwrap();
    let c2 = Shape::circle(2.0).unwrap();

    assert_separated(c1, Pose2::from_xy(0.0, 0.0), c2, Pose2::from_xy(3.1, 0.0));

    let graze = assert_symmetric_non_degenerate(c1, Pose2::from_xy(0.0, 0.0), c2, Pose2::from_xy(3.0, 0.0));
    assert_f64_close(graze.depth, 0.0, 1e-12);
    assert_vec2_close(graze.normal, -Vec2::X, 1e-12);
    assert_vec2_close(graze.point, Vec2::new(1.0, 0.0), 1e-12);

    let shallow = assert_symmetric_non_degenerate(c1, Pose2::from_xy(0.0, 0.0), c2, Pose2::from_xy(2.5, 0.0));
    assert_f64_close(shallow.depth, 0.5, 1e-12);
    assert_vec2_close(shallow.normal, -Vec2::X, 1e-12);

    let deep = assert_symmetric_non_degenerate(c1, Pose2::from_xy(0.0, 0.5), c2, Pose2::from_xy(0.0, 0.0));
    assert_f64_close(deep.depth, 2.5, 1e-12);
    assert_vec2_close(deep.normal, Vec2::Y, 1e-12);

    let concentric = assert_contact_and_separation(c1, Pose2::from_xy(2.0, -3.0), c2, Pose2::from_xy(2.0, -3.0));
    assert_eq!(concentric.normal, Vec2::X);
    assert_f64_close(concentric.depth, 3.0, 1e-12);
}

#[test]
fn pair_circle_box_cases() {
    let circle = Shape::circle(1.0).unwrap();
    let unit_box = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();

    assert_separated(circle, Pose2::from_xy(2.1, 0.0), unit_box, Pose2::IDENTITY);

    let face_graze = assert_symmetric_non_degenerate(circle, Pose2::from_xy(2.0, 0.0), unit_box, Pose2::IDENTITY);
    assert_f64_close(face_graze.depth, 0.0, 1e-12);
    assert_vec2_close(face_graze.normal, Vec2::X, 1e-12);
    assert_vec2_close(face_graze.point, Vec2::new(1.0, 0.0), 1e-12);

    // Exact 3-4-5 corner grazing.
    let big_circle = Shape::circle(5.0).unwrap();
    let corner_graze = assert_symmetric_non_degenerate(big_circle, Pose2::from_xy(4.0, 5.0), unit_box, Pose2::IDENTITY);
    assert_f64_close(corner_graze.depth, 0.0, 1e-12);
    assert_vec2_close(corner_graze.normal, Vec2::new(0.6, 0.8), 1e-12);
    assert_vec2_close(corner_graze.point, Vec2::new(1.0, 1.0), 1e-12);

    // Exterior shallow overlap against rotated OBB.
    for deg in [0.0, 30.0, 45.0, 90.0, 135.0] {
        let b_pose = Pose2::new(Vec2::new(1.0, -2.0), rot_deg(deg));
        let c_pos = b_pose.transform_point(Vec2::new(1.6, 0.2));
        let hit = assert_symmetric_non_degenerate(circle, Pose2::from_translation(c_pos), unit_box, b_pose);
        assert_f64_close(hit.depth, 0.4, 1e-12);
    }

    // Interior deepest-axis push-out (near +Y face vs near -X face).
    let rect = Shape::box_half_extents(Vec2::new(3.0, 1.5)).unwrap();
    let push_y = assert_symmetric_non_degenerate(circle, Pose2::from_xy(0.2, 1.0), rect, Pose2::IDENTITY);
    assert_vec2_close(push_y.normal, Vec2::Y, 1e-12);
    assert_f64_close(push_y.depth, 1.5, 1e-12);

    let push_neg_x = assert_symmetric_non_degenerate(circle, Pose2::from_xy(-2.6, 0.1), rect, Pose2::IDENTITY);
    assert_vec2_close(push_neg_x.normal, -Vec2::X, 1e-12);
    assert_f64_close(push_neg_x.depth, 1.4, 1e-12);

    // Exact circle center on box face and corner.
    let on_face = assert_symmetric_non_degenerate(circle, Pose2::from_xy(1.0, 0.0), unit_box, Pose2::IDENTITY);
    assert_vec2_close(on_face.normal, Vec2::X, 1e-12);
    assert_f64_close(on_face.depth, 1.0, 1e-12);

    let on_corner = assert_symmetric_non_degenerate(circle, Pose2::from_xy(1.0, 1.0), unit_box, Pose2::IDENTITY);
    assert_f64_close(on_corner.depth, 1.0, 1e-12);

    // Concentric unrotated square and rotated non-square rectangle.
    let conc_sq = assert_contact_and_separation(circle, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_eq!(conc_sq.normal, Vec2::X);
    assert_f64_close(conc_sq.depth, 2.0, 1e-12);
    let conc_sq_rev = contact(unit_box, Pose2::IDENTITY, circle, Pose2::IDENTITY).unwrap();
    assert_eq!(conc_sq_rev.normal, Vec2::X);

    let conc_rot = assert_contact_and_separation(circle, Pose2::IDENTITY, rect, pose_xyr(0.0, 0.0, FRAC_PI_6));
    assert_f64_close(conc_rot.depth, 2.5, 1e-12);
}

#[test]
fn pair_circle_capsule_cases() {
    let circle = Shape::circle(1.0).unwrap();
    let cap = Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 1.0).unwrap();

    assert_separated(circle, Pose2::from_xy(0.0, 2.1), cap, Pose2::IDENTITY);
    assert_separated(circle, Pose2::from_xy(4.1, 0.0), cap, Pose2::IDENTITY);

    let side_graze = assert_symmetric_non_degenerate(circle, Pose2::from_xy(0.0, 2.0), cap, Pose2::IDENTITY);
    assert_f64_close(side_graze.depth, 0.0, 1e-12);
    assert_vec2_close(side_graze.normal, Vec2::Y, 1e-12);
    assert_vec2_close(side_graze.point, Vec2::new(0.0, 1.0), 1e-12);

    let end_graze = assert_symmetric_non_degenerate(circle, Pose2::from_xy(4.0, 0.0), cap, Pose2::IDENTITY);
    assert_f64_close(end_graze.depth, 0.0, 1e-12);
    assert_vec2_close(end_graze.normal, Vec2::X, 1e-12);
    assert_vec2_close(end_graze.point, Vec2::new(3.0, 0.0), 1e-12);

    let shallow = assert_symmetric_non_degenerate(circle, Pose2::from_xy(0.5, -1.5), cap, Pose2::IDENTITY);
    assert_f64_close(shallow.depth, 0.5, 1e-12);
    assert_vec2_close(shallow.normal, -Vec2::Y, 1e-12);

    // Circle center directly on capsule core segment (horizontal, vertical, and rotated).
    let on_horiz = assert_contact_and_separation(circle, Pose2::from_xy(0.5, 0.0), cap, Pose2::IDENTITY);
    assert_f64_close(on_horiz.depth, 2.0, 1e-12);
    assert_vec2_close(on_horiz.normal, Vec2::Y, 1e-12);

    let on_vert =
        assert_contact_and_separation(circle, Pose2::IDENTITY, cap, Pose2::new(Vec2::ZERO, Rot2::QUARTER_TURN));
    assert_f64_close(on_vert.depth, 2.0, 1e-12);
    assert_vec2_close(on_vert.normal, Vec2::X, 1e-12);

    let on_rot = assert_contact_and_separation(circle, Pose2::IDENTITY, cap, pose_xyr(0.0, 0.0, FRAC_PI_6));
    assert_f64_close(on_rot.depth, 2.0, 1e-12);

    // Degenerate zero-length capsule concentric with circle -> canonical Vec2::X regardless of rotation.
    let deg_cap = Shape::capsule(Vec2::ZERO, Vec2::ZERO, 1.5).unwrap();
    let deg_conc = assert_contact_and_separation(circle, Pose2::IDENTITY, deg_cap, pose_xyr(0.0, 0.0, FRAC_PI_3));
    assert_eq!(deg_conc.normal, Vec2::X);
    assert_f64_close(deg_conc.depth, 2.5, 1e-12);
    let deg_conc_rev = contact(deg_cap, pose_xyr(0.0, 0.0, FRAC_PI_3), circle, Pose2::IDENTITY).unwrap();
    assert_eq!(deg_conc_rev.normal, Vec2::X);
}

#[test]
fn pair_circle_segment_cases() {
    let circle = Shape::circle(1.0).unwrap();
    let seg = Shape::segment(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0)).unwrap();

    assert_separated(circle, Pose2::from_xy(0.0, 1.1), seg, Pose2::IDENTITY);
    assert_separated(circle, Pose2::from_xy(3.1, 0.0), seg, Pose2::IDENTITY);

    let side_graze = assert_symmetric_non_degenerate(circle, Pose2::from_xy(0.0, 1.0), seg, Pose2::IDENTITY);
    assert_f64_close(side_graze.depth, 0.0, 1e-12);
    assert_vec2_close(side_graze.normal, Vec2::Y, 1e-12);
    assert_vec2_close(side_graze.point, Vec2::ZERO, 1e-12);

    let end_graze = assert_symmetric_non_degenerate(circle, Pose2::from_xy(3.0, 0.0), seg, Pose2::IDENTITY);
    assert_f64_close(end_graze.depth, 0.0, 1e-12);
    assert_vec2_close(end_graze.normal, Vec2::X, 1e-12);
    assert_vec2_close(end_graze.point, Vec2::new(2.0, 0.0), 1e-12);

    let shallow = assert_symmetric_non_degenerate(circle, Pose2::from_xy(-0.5, -0.4), seg, Pose2::IDENTITY);
    assert_f64_close(shallow.depth, 0.6, 1e-12);
    assert_vec2_close(shallow.normal, -Vec2::Y, 1e-12);

    let on_seg = assert_contact_and_separation(circle, Pose2::IDENTITY, seg, pose_xyr(0.0, 0.0, FRAC_PI_4));
    assert_f64_close(on_seg.depth, 1.0, 1e-12);
}

#[test]
fn pair_box_box_cases() {
    let unit = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let rect = Shape::box_half_extents(Vec2::new(2.0, 0.75)).unwrap();

    assert_separated(unit, Pose2::from_xy(0.0, 0.0), unit, Pose2::from_xy(2.1, 0.0));

    // Exact face-face grazing.
    let face_graze = assert_symmetric_non_degenerate(unit, Pose2::from_xy(-1.0, 0.0), unit, Pose2::from_xy(1.0, 0.0));
    assert_f64_close(face_graze.depth, 0.0, 1e-12);
    assert_vec2_close(face_graze.normal, -Vec2::X, 1e-12);
    assert_vec2_close(face_graze.point, Vec2::ZERO, 1e-12);

    // Exact corner-corner grazing.
    let corner_graze = assert_contact_and_separation(unit, Pose2::from_xy(-1.0, -1.0), unit, Pose2::from_xy(1.0, 1.0));
    assert_f64_close(corner_graze.depth, 0.0, 1e-12);
    assert_vec2_close(corner_graze.point, Vec2::ZERO, 1e-12);

    // 45-degree diamond touching an axis-aligned box at exact vertex-face grazing.
    let rot45 = Rot2::from_radians(FRAC_PI_4).unwrap();
    let diamond_ext = rot45.cos().abs() + rot45.sin().abs();
    let vf_graze = assert_symmetric_non_degenerate(
        unit,
        Pose2::new(Vec2::new(1.0 + diamond_ext, 0.0), rot45),
        unit,
        Pose2::IDENTITY,
    );
    assert_f64_close(vf_graze.depth, 0.0, 1e-12);
    assert_vec2_close(vf_graze.normal, Vec2::X, 1e-12);
    assert_vec2_close(vf_graze.point, Vec2::new(1.0, 0.0), 1e-12);

    // 45-degree diamond overlapping axis-aligned box.
    let vf_overlap =
        assert_symmetric_non_degenerate(unit, Pose2::new(Vec2::new(2.0, 0.0), rot45), unit, Pose2::IDENTITY);
    assert_f64_close(vf_overlap.depth, SQRT_2 - 1.0, 1e-12);
    assert_vec2_close(vf_overlap.normal, Vec2::X, 1e-12);

    // Rotated OBB matrix across 0, 30, 45, 90, 135 degrees.
    let angles = [0.0, 30.0, 45.0, 90.0, 135.0];
    for deg_a in angles {
        for deg_b in angles {
            let pa_sep = Pose2::new(Vec2::new(0.0, 0.0), rot_deg(deg_a));
            let pb_sep = Pose2::new(Vec2::new(6.0, 0.0), rot_deg(deg_b));
            assert_separated(rect, pa_sep, unit, pb_sep);

            let pa_hit = Pose2::new(Vec2::new(0.3, -0.2), rot_deg(deg_a));
            let pb_hit = Pose2::new(Vec2::new(1.1, 0.15), rot_deg(deg_b));
            assert_symmetric_non_degenerate(rect, pa_hit, unit, pb_hit);
        }
    }

    // Concentric boxes (identical squares -> Vec2::X; identical rectangles -> shorter Y axis).
    let conc_sq = assert_contact_and_separation(unit, Pose2::IDENTITY, unit, Pose2::IDENTITY);
    assert_eq!(conc_sq.normal, Vec2::X);
    assert_f64_close(conc_sq.depth, 2.0, 1e-12);

    let conc_rect = assert_contact_and_separation(rect, Pose2::IDENTITY, rect, Pose2::IDENTITY);
    assert_eq!(conc_rect.normal, Vec2::Y);
    assert_f64_close(conc_rect.depth, 1.5, 1e-12);
}

#[test]
fn pair_box_capsule_cases() {
    let unit_box = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let cap = Shape::capsule(Vec2::new(-1.5, 0.0), Vec2::new(1.5, 0.0), 1.0).unwrap();

    assert_separated(cap, Pose2::from_xy(0.0, 2.1), unit_box, Pose2::IDENTITY);

    // Parallel side grazing.
    let side_graze = assert_symmetric_non_degenerate(cap, Pose2::from_xy(0.0, 2.0), unit_box, Pose2::IDENTITY);
    assert_f64_close(side_graze.depth, 0.0, 1e-12);
    assert_vec2_close(side_graze.normal, Vec2::Y, 1e-12);
    assert_vec2_close(side_graze.point, Vec2::new(0.0, 1.0), 1e-12);

    // Exact 3-4-5 corner grazing (capsule endpoint at (4, 5), radius 5 against unit box corner (1, 1)).
    let corner_cap = Shape::capsule(Vec2::new(4.0, 5.0), Vec2::new(7.0, 5.0), 5.0).unwrap();
    let corner_graze = assert_symmetric_non_degenerate(corner_cap, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_f64_close(corner_graze.depth, 0.0, 1e-12);
    assert_vec2_close(corner_graze.normal, Vec2::new(0.6, 0.8), 1e-12);
    assert_vec2_close(corner_graze.point, Vec2::new(1.0, 1.0), 1e-12);

    // Shallow exterior parallel overlap.
    let shallow = assert_symmetric_non_degenerate(cap, Pose2::from_xy(0.0, 1.6), unit_box, Pose2::IDENTITY);
    assert_f64_close(shallow.depth, 0.4, 1e-12);
    assert_vec2_close(shallow.normal, Vec2::Y, 1e-12);

    // Core segment cutting across box corner (interior SAT + radius).
    let diag_cap = Shape::capsule(Vec2::new(0.5, 1.0), Vec2::new(1.0, 0.5), 0.5).unwrap();
    let cut = assert_symmetric_non_degenerate(diag_cap, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_f64_close(cut.depth, 0.5 * FRAC_1_SQRT_2 + 0.5, 1e-12);
    assert_vec2_close(cut.normal, Vec2::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2), 1e-12);

    // Core segment fully inside box (concentric and off-center).
    let inner_cap = Shape::capsule(Vec2::new(-0.5, 0.0), Vec2::new(0.5, 0.0), 0.5).unwrap();
    let concentric = assert_contact_and_separation(inner_cap, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_f64_close(concentric.depth, 1.5, 1e-12);
    assert_vec2_close(concentric.normal, Vec2::Y, 1e-12);

    // Rotated boxes across standard angles.
    for deg in [0.0, 30.0, 45.0, 90.0, 135.0] {
        let b_pose = Pose2::new(Vec2::new(-0.5, 0.5), rot_deg(deg));
        let c_pose = Pose2::new(Vec2::new(0.8, 0.7), rot_deg(deg * 0.5));
        assert_symmetric_non_degenerate(cap, c_pose, unit_box, b_pose);
    }

    // Degenerate zero-length capsule vs box.
    let deg_cap = Shape::capsule(Vec2::ZERO, Vec2::ZERO, 1.0).unwrap();
    let deg_conc = assert_contact_and_separation(deg_cap, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_eq!(deg_conc.normal, Vec2::X);
    assert_f64_close(deg_conc.depth, 2.0, 1e-12);
}

#[test]
fn pair_box_segment_cases() {
    let unit_box = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();

    // Slanted segment whose X and Y intervals overlap [-1, 1] but misses corner (1, 1) via segment normal SAT.
    let near_miss = Shape::segment(Vec2::new(0.9, 1.2), Vec2::new(1.2, 0.9)).unwrap();
    assert_separated(near_miss, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);

    // Face grazing.
    let face_seg = Shape::segment(Vec2::new(1.0, -2.0), Vec2::new(1.0, 2.0)).unwrap();
    let face_graze = assert_symmetric_non_degenerate(face_seg, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_f64_close(face_graze.depth, 0.0, 1e-12);
    assert_vec2_close(face_graze.normal, Vec2::X, 1e-12);
    assert_vec2_close(face_graze.point, Vec2::new(1.0, 0.0), 1e-12);

    // Exact diagonal corner grazing at (1, 1).
    let corner_seg = Shape::segment(Vec2::new(0.5, 1.5), Vec2::new(1.5, 0.5)).unwrap();
    let corner_graze = assert_symmetric_non_degenerate(corner_seg, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_f64_close(corner_graze.depth, 0.0, 1e-12);
    assert_vec2_close(corner_graze.normal, Vec2::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2), 1e-12);
    assert_vec2_close(corner_graze.point, Vec2::new(1.0, 1.0), 1e-12);

    // Shallow crossing across corner (1, 1).
    let cut_seg = Shape::segment(Vec2::new(0.5, 1.0), Vec2::new(1.0, 0.5)).unwrap();
    let cut = assert_symmetric_non_degenerate(cut_seg, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_f64_close(cut.depth, 0.5 * FRAC_1_SQRT_2, 1e-12);
    assert_vec2_close(cut.normal, Vec2::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2), 1e-12);

    // Endpoint inside box, other endpoint outside.
    let poke = Shape::segment(Vec2::new(0.6, 0.0), Vec2::new(3.0, 0.0)).unwrap();
    let poke_hit = assert_symmetric_non_degenerate(poke, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_f64_close(poke_hit.depth, 0.4, 1e-12);
    assert_vec2_close(poke_hit.normal, Vec2::X, 1e-12);

    // Segment midpoint coinciding with box center (horizontal, vertical, diagonal).
    let horiz = Shape::segment(Vec2::new(-0.5, 0.0), Vec2::new(0.5, 0.0)).unwrap();
    let h_hit = assert_contact_and_separation(horiz, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_f64_close(h_hit.depth, 1.0, 1e-12);
    assert_vec2_close(h_hit.normal, Vec2::Y, 1e-12);

    let vert = Shape::segment(Vec2::new(0.0, -0.5), Vec2::new(0.0, 0.5)).unwrap();
    let v_hit = assert_contact_and_separation(vert, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_f64_close(v_hit.depth, 1.0, 1e-12);
    assert_vec2_close(v_hit.normal, Vec2::X, 1e-12);

    let diag = Shape::segment(Vec2::new(-0.5, -0.5), Vec2::new(0.5, 0.5)).unwrap();
    let d_hit = assert_contact_and_separation(diag, Pose2::IDENTITY, unit_box, Pose2::IDENTITY);
    assert_f64_close(d_hit.depth, SQRT_2, 1e-12);

    // Rotated boxes across 0, 30, 45, 90, 135 degrees.
    let seg = Shape::segment(Vec2::new(-2.0, 0.3), Vec2::new(2.0, 0.3)).unwrap();
    for deg in [0.0, 30.0, 45.0, 90.0, 135.0] {
        assert_contact_and_separation(seg, Pose2::IDENTITY, unit_box, Pose2::new(Vec2::ZERO, rot_deg(deg)));
    }
}

#[test]
fn pair_capsule_capsule_cases() {
    let cap_h = Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 1.0).unwrap();
    let cap_v = Shape::capsule(Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0), 1.0).unwrap();

    assert_separated(cap_h, Pose2::from_xy(0.0, 0.0), cap_h, Pose2::from_xy(0.0, 2.1));
    assert_separated(cap_h, Pose2::from_xy(0.0, 0.0), cap_h, Pose2::from_xy(6.1, 0.0));

    // Parallel side grazing.
    let side_graze = assert_symmetric_non_degenerate(cap_h, Pose2::from_xy(0.0, 2.0), cap_h, Pose2::IDENTITY);
    assert_f64_close(side_graze.depth, 0.0, 1e-12);
    assert_vec2_close(side_graze.normal, Vec2::Y, 1e-12);
    assert_vec2_close(side_graze.point, Vec2::new(0.0, 1.0), 1e-12);

    // Collinear end-to-end grazing.
    let end_graze = assert_symmetric_non_degenerate(cap_h, Pose2::from_xy(6.0, 0.0), cap_h, Pose2::IDENTITY);
    assert_f64_close(end_graze.depth, 0.0, 1e-12);
    assert_vec2_close(end_graze.normal, Vec2::X, 1e-12);
    assert_vec2_close(end_graze.point, Vec2::new(3.0, 0.0), 1e-12);

    // Parallel shallow overlap.
    let par_hit = assert_symmetric_non_degenerate(cap_h, Pose2::from_xy(1.0, 1.5), cap_h, Pose2::IDENTITY);
    assert_f64_close(par_hit.depth, 0.5, 1e-12);
    assert_vec2_close(par_hit.normal, Vec2::Y, 1e-12);

    // Collinear overlapping capsules (unrotated and rotated 30 degrees).
    let col_hit = assert_contact_and_separation(cap_h, Pose2::from_xy(1.0, 0.0), cap_h, Pose2::IDENTITY);
    assert_f64_close(col_hit.depth, 2.0, 1e-12);
    assert_vec2_close(col_hit.normal, Vec2::Y, 1e-12);

    let rot30 = rot_deg(30.0);
    let col_rot = assert_contact_and_separation(
        cap_h,
        Pose2::new(rot30.rotate(Vec2::new(1.0, 0.0)), rot30),
        cap_h,
        Pose2::new(Vec2::ZERO, rot30),
    );
    assert_f64_close(col_rot.depth, 2.0, 1e-12);

    // Crossing "+" capsules require depth = 2.0 + 1.0 + 1.0 = 4.0 to clear core intersection + radii.
    let cross_hit = assert_contact_and_separation(cap_h, Pose2::IDENTITY, cap_v, Pose2::IDENTITY);
    assert_f64_close(cross_hit.depth, 4.0, 1e-12);

    // Asymmetric shallow crossing: cap_h pokes 0.5 past x = 0.
    let poke_h = Shape::capsule(Vec2::new(-0.5, 0.0), Vec2::new(4.0, 0.0), 0.5).unwrap();
    let wall_v = Shape::capsule(Vec2::new(0.0, -5.0), Vec2::new(0.0, 5.0), 0.5).unwrap();
    let asym_cross = assert_symmetric_non_degenerate(poke_h, Pose2::IDENTITY, wall_v, Pose2::IDENTITY);
    assert_f64_close(asym_cross.depth, 1.5, 1e-12);
    assert_vec2_close(asym_cross.normal, Vec2::X, 1e-12);

    // Degenerate zero-length capsules (concentric -> canonical Vec2::X, and against normal capsule).
    let deg1 = Shape::capsule(Vec2::ZERO, Vec2::ZERO, 1.0).unwrap();
    let deg2 = Shape::capsule(Vec2::ZERO, Vec2::ZERO, 1.5).unwrap();
    let deg_conc = assert_contact_and_separation(deg1, Pose2::IDENTITY, deg2, pose_xyr(0.0, 0.0, FRAC_PI_4));
    assert_eq!(deg_conc.normal, Vec2::X);
    assert_f64_close(deg_conc.depth, 2.5, 1e-12);

    let deg_vs_line = assert_contact_and_separation(deg1, Pose2::IDENTITY, cap_h, Pose2::IDENTITY);
    assert_f64_close(deg_vs_line.depth, 2.0, 1e-12);
    assert_vec2_close(deg_vs_line.normal, Vec2::Y, 1e-12);
}

#[test]
fn pair_capsule_segment_cases() {
    let cap = Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 1.0).unwrap();
    let seg_h = Shape::segment(Vec2::new(-3.0, 0.0), Vec2::new(3.0, 0.0)).unwrap();
    let seg_v = Shape::segment(Vec2::new(0.0, -3.0), Vec2::new(0.0, 3.0)).unwrap();

    assert_separated(cap, Pose2::from_xy(0.0, 1.1), seg_h, Pose2::IDENTITY);

    let side_graze = assert_symmetric_non_degenerate(cap, Pose2::from_xy(0.0, 1.0), seg_h, Pose2::IDENTITY);
    assert_f64_close(side_graze.depth, 0.0, 1e-12);
    assert_vec2_close(side_graze.normal, Vec2::Y, 1e-12);
    assert_vec2_close(side_graze.point, Vec2::ZERO, 1e-12);

    let shallow = assert_symmetric_non_degenerate(cap, Pose2::from_xy(0.0, -0.4), seg_h, Pose2::IDENTITY);
    assert_f64_close(shallow.depth, 0.6, 1e-12);
    assert_vec2_close(shallow.normal, -Vec2::Y, 1e-12);

    // Collinear capsule and segment.
    let col = assert_contact_and_separation(cap, Pose2::IDENTITY, seg_h, Pose2::IDENTITY);
    assert_f64_close(col.depth, 1.0, 1e-12);
    assert_vec2_close(col.normal, Vec2::Y, 1e-12);

    // Crossing capsule and segment.
    let cross = assert_contact_and_separation(cap, Pose2::IDENTITY, seg_v, Pose2::IDENTITY);
    assert_f64_close(cross.depth, 3.0, 1e-12);
    assert_vec2_close(cross.normal, Vec2::X, 1e-12);

    // Degenerate zero-length capsule vs segment.
    let deg = Shape::capsule(Vec2::ZERO, Vec2::ZERO, 1.0).unwrap();
    let deg_hit = assert_contact_and_separation(deg, Pose2::IDENTITY, seg_v, Pose2::IDENTITY);
    assert_f64_close(deg_hit.depth, 1.0, 1e-12);
    assert_vec2_close(deg_hit.normal, Vec2::X, 1e-12);
}

#[test]
fn pair_segment_segment_cases() {
    let seg_h = Shape::segment(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0)).unwrap();
    let seg_v = Shape::segment(Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0)).unwrap();

    // Separated: parallel, collinear disjoint, and non-parallel miss.
    assert_separated(seg_h, Pose2::from_xy(0.0, 0.1), seg_h, Pose2::IDENTITY);
    assert_separated(seg_h, Pose2::from_xy(4.1, 0.0), seg_h, Pose2::IDENTITY);
    assert_separated(seg_h, Pose2::from_xy(0.0, 2.1), seg_v, Pose2::IDENTITY);

    // Exact T-junction grazing (depth == 0.0).
    let t_stem = Shape::segment(Vec2::new(0.0, 0.0), Vec2::new(3.0, 0.0)).unwrap();
    let t_hit = assert_symmetric_non_degenerate(t_stem, Pose2::IDENTITY, seg_v, Pose2::IDENTITY);
    assert_f64_close(t_hit.depth, 0.0, 1e-12);
    assert_vec2_close(t_hit.normal, Vec2::X, 1e-12);
    assert_vec2_close(t_hit.point, Vec2::ZERO, 1e-12);

    // Endpoint-to-endpoint L-junction grazing.
    let seg_left = Shape::segment(Vec2::new(-2.0, 0.0), Vec2::new(0.0, 0.0)).unwrap();
    let seg_up = Shape::segment(Vec2::new(0.0, 0.0), Vec2::new(0.0, 2.0)).unwrap();
    let l_hit = assert_contact_and_separation(seg_left, Pose2::IDENTITY, seg_up, Pose2::IDENTITY);
    assert_f64_close(l_hit.depth, 0.0, 1e-12);
    assert_vec2_close(l_hit.normal, -Vec2::X, 1e-12);
    assert_vec2_close(l_hit.point, Vec2::ZERO, 1e-12);

    // Asymmetric crossing: normal perpendicular to B pointing toward A's bulk.
    let poke_h = Shape::segment(Vec2::new(-0.5, 0.0), Vec2::new(3.0, 0.0)).unwrap();
    let asym = assert_symmetric_non_degenerate(poke_h, Pose2::IDENTITY, seg_v, Pose2::IDENTITY);
    assert_f64_close(asym.depth, 0.5, 1e-12);
    assert_vec2_close(asym.normal, Vec2::X, 1e-12);
    assert_vec2_close(asym.point, Vec2::ZERO, 1e-12);

    // Symmetric "+" crossing.
    let sym_cross = assert_contact_and_separation(seg_h, Pose2::IDENTITY, seg_v, Pose2::IDENTITY);
    assert_f64_close(sym_cross.depth, 2.0, 1e-12);
    assert_vec2_close(sym_cross.normal, Vec2::X, 1e-12);
    assert_vec2_close(sym_cross.point, Vec2::ZERO, 1e-12);

    // Collinear partial overlap, containment, and rotated collinear overlap.
    let col_overlap = assert_contact_and_separation(seg_h, Pose2::from_xy(2.0, 0.0), seg_h, Pose2::IDENTITY);
    assert_f64_close(col_overlap.depth, 0.0, 1e-12);
    assert_vec2_close(col_overlap.normal, Vec2::Y, 1e-12);
    assert_vec2_close(col_overlap.point, Vec2::new(1.0, 0.0), 1e-12);

    let short_h = Shape::segment(Vec2::new(-0.5, 0.0), Vec2::new(0.5, 0.0)).unwrap();
    let contained = assert_contact_and_separation(short_h, Pose2::IDENTITY, seg_h, Pose2::IDENTITY);
    assert_f64_close(contained.depth, 0.0, 1e-12);
    assert_vec2_close(contained.normal, Vec2::Y, 1e-12);
    assert_vec2_close(contained.point, Vec2::ZERO, 1e-12);

    let rot30 = rot_deg(30.0);
    let col_rot = assert_contact_and_separation(
        seg_h,
        Pose2::new(rot30.rotate(Vec2::new(1.0, 0.0)), rot30),
        seg_h,
        Pose2::new(Vec2::ZERO, rot30),
    );
    assert_f64_close(col_rot.depth, 0.0, 1e-12);
}

#[test]
fn negative_zero_canonicalization() {
    let neg_zero_pose = Pose2::from_xy(-0.0, -0.0);
    let seg = Shape::segment(Vec2::new(-0.0, -0.0), Vec2::new(2.0, -0.0)).unwrap();
    let aabb = shape_aabb(seg, neg_zero_pose);
    assert_canonical_vec2(aabb.min);
    assert_canonical_vec2(aabb.max);

    let circle = Shape::circle(1.0).unwrap();
    let cp = closest_point(circle, neg_zero_pose, Vec2::new(-0.0, -0.0));
    assert_canonical_vec2(cp);

    let rect = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let cp_box = closest_point(rect, neg_zero_pose, Vec2::new(-0.0, -0.0));
    assert_canonical_vec2(cp_box);

    let cap = Shape::capsule(Vec2::new(-1.0, -0.0), Vec2::new(1.0, -0.0), 1.0).unwrap();
    let cp_cap = closest_point(cap, neg_zero_pose, Vec2::new(-0.0, -0.0));
    assert_canonical_vec2(cp_cap);

    let c1 = assert_contact_and_separation(circle, Pose2::from_xy(0.0, 2.0), circle, neg_zero_pose);
    assert_canonical_vec2(c1.point);
    assert_canonical_vec2(c1.normal);
    assert_canonical_f64(c1.depth);

    let c2 = assert_contact_and_separation(rect, Pose2::from_xy(-0.0, 2.0), rect, neg_zero_pose);
    assert_canonical_vec2(c2.point);
    assert_canonical_vec2(c2.normal);
    assert_canonical_f64(c2.depth);
}

#[test]
fn large_coordinates_precision() {
    let offsets = [Vec2::new(1e6, -1e6), Vec2::new(-1e6, 1e6)];
    let circle = Shape::circle(1.5).unwrap();
    let obb = Shape::box_half_extents(Vec2::new(2.0, 1.0)).unwrap();
    let cap = Shape::capsule(Vec2::new(-1.5, 0.0), Vec2::new(1.5, 0.0), 0.75).unwrap();
    let seg = Shape::segment(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0)).unwrap();
    let shapes = [circle, obb, cap, seg];

    for origin in offsets {
        for (i, &shape_a) in shapes.iter().enumerate() {
            let pose_a = Pose2::new(origin, rot_deg(30.0));
            let aabb = shape_aabb(shape_a, pose_a);
            assert_canonical_vec2(aabb.min);
            assert_canonical_vec2(aabb.max);
            assert!(aabb.contains_point(origin));
            assert!(contains_point(shape_a, pose_a, origin));
            assert_vec2_close(closest_point(shape_a, pose_a, origin), origin, 1e-8);

            for &shape_b in &shapes[i..] {
                let pose_b_sep = Pose2::new(origin + Vec2::new(12.0, -5.0), rot_deg(45.0));
                assert_separated(shape_a, pose_a, shape_b, pose_b_sep);

                let pose_b_hit = Pose2::new(origin + Vec2::new(0.4, -0.3), rot_deg(135.0));
                assert_contact_and_separation(shape_a, pose_a, shape_b, pose_b_hit);
            }
        }
    }
}

#[test]
fn overlaps_matches_contact_is_some_matrix() {
    let shapes = [
        Shape::circle(1.2).unwrap(),
        Shape::box_half_extents(Vec2::new(1.5, 0.8)).unwrap(),
        Shape::capsule(Vec2::new(-1.2, -0.2), Vec2::new(1.2, 0.2), 0.6).unwrap(),
        Shape::capsule(Vec2::new(0.25, -0.25), Vec2::new(0.25, -0.25), 0.9).unwrap(),
        Shape::segment(Vec2::new(-1.8, -0.4), Vec2::new(1.8, 0.4)).unwrap(),
    ];
    let poses = [
        Pose2::IDENTITY,
        pose_xyr(0.5, 0.25, FRAC_PI_6),
        pose_xyr(-0.7, 0.4, FRAC_PI_4),
        pose_xyr(1.9, -0.3, FRAC_PI_2),
        pose_xyr(4.5, 3.5, 3.0 * FRAC_PI_4),
        pose_xyr(0.0, 0.0, PI),
    ];

    for shape_a in shapes {
        for shape_b in shapes {
            for pa in poses {
                for pb in poses {
                    let ov_ab = overlaps(shape_a, pa, shape_b, pb);
                    let ct_ab = contact(shape_a, pa, shape_b, pb);
                    assert_eq!(ov_ab, ct_ab.is_some());

                    let ov_ba = overlaps(shape_b, pb, shape_a, pa);
                    assert_eq!(ov_ab, ov_ba, "asymmetric overlaps for {shape_a:?} vs {shape_b:?}");

                    if let Some(c) = ct_ab {
                        assert_canonical_vec2(c.point);
                        assert_canonical_vec2(c.normal);
                        assert_canonical_f64(c.depth);
                        assert_f64_close(c.normal.length(), 1.0, 1e-12);
                        assert!(c.depth >= 0.0);
                        let shifted = Pose2::new(pa.translation + c.normal * (c.depth + SEPARATION_EPS), pa.rotation);
                        assert!(
                            !overlaps(shape_a, shifted, shape_b, pb),
                            "separation failed for {shape_a:?}@{pa:?} vs {shape_b:?}@{pb:?}: {c:?}"
                        );
                    }
                }
            }
        }
    }
}
