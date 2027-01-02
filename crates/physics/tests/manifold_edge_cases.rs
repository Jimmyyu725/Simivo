//! Comprehensive multi-point contact manifold edge-case, clipping, symmetry, and precision tests.

use simivo_physics::{ContactManifold, ManifoldPoint, Pose2, Rot2, Shape, Vec2, contact, contact_manifold, overlaps};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_3, FRAC_PI_4, FRAC_PI_6, PI};

const SEPARATION_EPS: f64 = 1e-6;
const DEDUP_EPS: f64 = 1e-9;

fn rot_deg(deg: f64) -> Rot2 {
    Rot2::from_radians(deg * (PI / 180.0)).expect("finite angle")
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

fn assert_f64_close(actual: f64, expected: f64, tol: f64) {
    let err = (actual - expected).abs();
    assert!(err <= tol, "expected {expected}, got {actual} (err={err}, tol={tol})");
}

fn assert_vec2_close(actual: Vec2, expected: Vec2, tol: f64) {
    let err = actual.distance(expected);
    assert!(err <= tol, "expected {expected:?}, got {actual:?} (err={err}, tol={tol})");
}

fn assert_manifold_valid(m: ContactManifold) {
    assert!((1..=2).contains(&m.point_count), "point_count must be 1 or 2, got {}", m.point_count);
    assert_eq!(m.as_slice().len(), usize::from(m.point_count));
    assert_canonical_vec2(m.normal);
    assert_f64_close(m.normal.length(), 1.0, 1e-12);
    assert_canonical_vec2(m.representative_point());
    assert_canonical_f64(m.max_depth());

    for pt in m.points {
        assert_canonical_vec2(pt.point);
        assert_canonical_f64(pt.depth);
        assert!(pt.depth >= 0.0, "negative manifold point depth: {}", pt.depth);
    }

    if m.point_count == 1 {
        assert_eq!(m.points[1], ManifoldPoint::default(), "unused second slot must be default");
        assert_vec2_close(m.representative_point(), m.points[0].point, 1e-12);
        assert_f64_close(m.max_depth(), m.points[0].depth, 1e-12);
    } else {
        assert!(
            m.points[0].feature_id < m.points[1].feature_id,
            "active feature_ids must be strictly ascending: {:?}",
            m.as_slice()
        );
        assert!(
            m.points[0].point.distance(m.points[1].point) > DEDUP_EPS,
            "duplicate contact points not merged: {:?}",
            m.as_slice()
        );
        let expected_rep = ((m.points[0].point + m.points[1].point) * 0.5).canonical_zero();
        assert_vec2_close(m.representative_point(), expected_rep, 1e-12);
        assert_f64_close(m.max_depth(), m.points[0].depth.max(m.points[1].depth), 1e-12);
    }
}

fn assert_manifold_separated(a: Shape, pa: Pose2, b: Shape, pb: Pose2) {
    assert!(!overlaps(a, pa, b, pb));
    assert!(contact_manifold(a, pa, b, pb).is_none());
    assert!(!overlaps(b, pb, a, pa));
    assert!(contact_manifold(b, pb, a, pa).is_none());
}

fn assert_manifold_consistent(a: Shape, pa: Pose2, b: Shape, pb: Pose2) -> ContactManifold {
    assert!(overlaps(a, pa, b, pb), "expected overlap for ({a:?}, {pa:?}) vs ({b:?}, {pb:?})");
    let base = contact(a, pa, b, pb).expect("expected narrowphase contact");
    let m = contact_manifold(a, pa, b, pb).expect("expected contact manifold");
    assert_manifold_valid(m);
    assert_f64_close(m.max_depth(), base.depth, 1e-9);

    let shifted_a = Pose2::new(pa.translation + m.normal * (m.max_depth() + SEPARATION_EPS), pa.rotation);
    assert!(
        !overlaps(a, shifted_a, b, pb),
        "separating A by normal*(max_depth+eps) failed: m={m:?}, a={a:?}@{pa:?}, b={b:?}@{pb:?}"
    );
    assert!(contact_manifold(a, shifted_a, b, pb).is_none());

    let m_rev = contact_manifold(b, pb, a, pa).expect("expected reverse contact manifold");
    assert_manifold_valid(m_rev);
    assert_f64_close(m_rev.max_depth(), m.max_depth(), 1e-9);
    let shifted_b = Pose2::new(pb.translation + m_rev.normal * (m_rev.max_depth() + SEPARATION_EPS), pb.rotation);
    assert!(!overlaps(b, shifted_b, a, pa), "separating B by reverse normal*(max_depth+eps) failed: m_rev={m_rev:?}");
    m
}

fn assert_manifold_symmetric(a: Shape, pa: Pose2, b: Shape, pb: Pose2) -> ContactManifold {
    let m = assert_manifold_consistent(a, pa, b, pb);
    let m_rev = contact_manifold(b, pb, a, pa).expect("expected reverse manifold");
    assert_vec2_close(m.normal, -m_rev.normal, 1e-9);
    assert_eq!(m.point_count, m_rev.point_count, "symmetric point_count mismatch: m={m:?}, rev={m_rev:?}");
    assert_vec2_close(m.representative_point(), m_rev.representative_point(), 1e-9);
    m
}

fn sorted_points_by_x(m: ContactManifold) -> [ManifoldPoint; 2] {
    assert_eq!(m.point_count, 2, "expected 2 manifold points, got {m:?}");
    if m.points[0].point.x <= m.points[1].point.x { [m.points[0], m.points[1]] } else { [m.points[1], m.points[0]] }
}

#[test]
fn box_resting_flat_on_wider_floor_box_has_two_symmetric_points() {
    let crate_box = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let floor = Shape::box_half_extents(Vec2::new(10.0, 1.0)).unwrap();

    // Shallow penetration (depth = 0.04).
    let m = assert_manifold_symmetric(crate_box, Pose2::from_xy(0.0, 1.96), floor, Pose2::IDENTITY);
    assert_eq!(m.point_count, 2);
    assert_vec2_close(m.normal, Vec2::Y, 1e-12);
    let [left, right] = sorted_points_by_x(m);
    assert_vec2_close(left.point, Vec2::new(-1.0, 0.98), 1e-12);
    assert_vec2_close(right.point, Vec2::new(1.0, 0.98), 1e-12);
    assert_f64_close(left.depth, 0.04, 1e-12);
    assert_f64_close(right.depth, 0.04, 1e-12);

    // Exact closed-boundary grazing (depth = 0.0).
    let graze = assert_manifold_symmetric(crate_box, Pose2::from_xy(2.5, 2.0), floor, Pose2::IDENTITY);
    assert_eq!(graze.point_count, 2);
    assert_vec2_close(graze.normal, Vec2::Y, 1e-12);
    let [gl, gr] = sorted_points_by_x(graze);
    assert_vec2_close(gl.point, Vec2::new(1.5, 1.0), 1e-12);
    assert_vec2_close(gr.point, Vec2::new(3.5, 1.0), 1e-12);
    assert_f64_close(gl.depth, 0.0, 1e-12);
    assert_f64_close(gr.depth, 0.0, 1e-12);

    // Both boxes co-rotated by 30 degrees (inclined ramp).
    let ramp_rot = Rot2::from_radians(FRAC_PI_6).unwrap();
    let up = ramp_rot.rotate(Vec2::Y);
    let right_dir = ramp_rot.rotate(Vec2::X);
    let m_rot =
        assert_manifold_symmetric(crate_box, Pose2::new(up * 1.96, ramp_rot), floor, Pose2::new(Vec2::ZERO, ramp_rot));
    assert_eq!(m_rot.point_count, 2);
    assert_vec2_close(m_rot.normal, up, 1e-12);
    let p0 = m_rot.points[0];
    let p1 = m_rot.points[1];
    assert_f64_close(p0.depth, 0.04, 1e-12);
    assert_f64_close(p1.depth, 0.04, 1e-12);
    let expected_a = up * 0.98 - right_dir;
    let expected_b = up * 0.98 + right_dir;
    let match_direct = p0.point.distance(expected_a) <= 1e-12 && p1.point.distance(expected_b) <= 1e-12;
    let match_swapped = p0.point.distance(expected_b) <= 1e-12 && p1.point.distance(expected_a) <= 1e-12;
    assert!(match_direct || match_swapped, "unexpected rotated contact points: {p0:?}, {p1:?}");
}

#[test]
fn box_overhanging_floor_edge_clips_to_two_points() {
    let crate_box = Shape::box_half_extents(Vec2::new(1.5, 1.0)).unwrap();
    let floor = Shape::box_half_extents(Vec2::new(10.0, 1.0)).unwrap();

    // Right overhang: crate spans x in [8.0, 11.0], floor spans [-10.0, 10.0].
    let right_over = assert_manifold_symmetric(crate_box, Pose2::from_xy(9.5, 1.96), floor, Pose2::IDENTITY);
    assert_eq!(right_over.point_count, 2);
    assert_vec2_close(right_over.normal, Vec2::Y, 1e-12);
    let [rl, rr] = sorted_points_by_x(right_over);
    assert_vec2_close(rl.point, Vec2::new(8.0, 0.98), 1e-12);
    assert_vec2_close(rr.point, Vec2::new(10.0, 0.98), 1e-12);
    assert_f64_close(rl.depth, 0.04, 1e-12);
    assert_f64_close(rr.depth, 0.04, 1e-12);

    // Left overhang: crate spans x in [-11.0, -8.0], floor spans [-10.0, 10.0].
    let left_over = assert_manifold_symmetric(crate_box, Pose2::from_xy(-9.5, 1.96), floor, Pose2::IDENTITY);
    assert_eq!(left_over.point_count, 2);
    assert_vec2_close(left_over.normal, Vec2::Y, 1e-12);
    let [ll, lr] = sorted_points_by_x(left_over);
    assert_vec2_close(ll.point, Vec2::new(-10.0, 0.98), 1e-12);
    assert_vec2_close(lr.point, Vec2::new(-8.0, 0.98), 1e-12);
    assert_f64_close(ll.depth, 0.04, 1e-12);
    assert_f64_close(lr.depth, 0.04, 1e-12);

    // Wide beam overhanging both sides of a narrow pillar -> clipped to both pillar edges.
    let beam = Shape::box_half_extents(Vec2::new(6.0, 0.5)).unwrap();
    let pillar = Shape::box_half_extents(Vec2::new(1.2, 2.0)).unwrap();
    let on_pillar = assert_manifold_symmetric(beam, Pose2::from_xy(0.0, 2.46), pillar, Pose2::IDENTITY);
    assert_eq!(on_pillar.point_count, 2);
    assert_vec2_close(on_pillar.normal, Vec2::Y, 1e-12);
    let [pl, pr] = sorted_points_by_x(on_pillar);
    assert_vec2_close(pl.point, Vec2::new(-1.2, 1.98), 1e-12);
    assert_vec2_close(pr.point, Vec2::new(1.2, 1.98), 1e-12);
    assert_f64_close(pl.depth, 0.04, 1e-12);
    assert_f64_close(pr.depth, 0.04, 1e-12);
}

#[test]
fn rotated_box_corner_and_slight_tilt_on_floor_box() {
    let unit = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let floor = Shape::box_half_extents(Vec2::new(10.0, 1.0)).unwrap();
    let rot45 = Rot2::from_radians(FRAC_PI_4).unwrap();
    let diamond_ext = rot45.cos().abs() + rot45.sin().abs();

    // 45-degree diamond penetrating floor at single bottom corner -> strictly 1 point.
    let corner_hit = assert_manifold_symmetric(
        unit,
        Pose2::new(Vec2::new(0.0, 1.0 + diamond_ext - 0.05), rot45),
        floor,
        Pose2::IDENTITY,
    );
    assert_eq!(corner_hit.point_count, 1);
    assert_vec2_close(corner_hit.normal, Vec2::Y, 1e-12);
    assert_vec2_close(corner_hit.points[0].point, Vec2::new(0.0, 0.975), 1e-12);
    assert_f64_close(corner_hit.points[0].depth, 0.05, 1e-12);

    // 45-degree diamond exact grazing at single corner -> strictly 1 point with depth 0.0.
    let corner_graze =
        assert_manifold_symmetric(unit, Pose2::new(Vec2::new(0.0, 1.0 + diamond_ext), rot45), floor, Pose2::IDENTITY);
    assert_eq!(corner_graze.point_count, 1);
    assert_vec2_close(corner_graze.normal, Vec2::Y, 1e-12);
    assert_vec2_close(corner_graze.points[0].point, Vec2::new(0.0, 1.0), 1e-12);
    assert_f64_close(corner_graze.points[0].depth, 0.0, 1e-12);

    // Slightly tilted box where BOTH bottom corners penetrate floor -> 2 points with distinct depths.
    let slight = Rot2::from_radians(0.01).unwrap();
    let tilted_two = assert_manifold_symmetric(unit, Pose2::new(Vec2::new(0.0, 1.97), slight), floor, Pose2::IDENTITY);
    assert_eq!(tilted_two.point_count, 2);
    assert_vec2_close(tilted_two.normal, Vec2::Y, 1e-12);
    let [tl, tr] = sorted_points_by_x(tilted_two);
    assert!(tl.depth > tr.depth && tr.depth > 0.0, "expected left deeper than right: {tl:?}, {tr:?}");

    // Exact corner-corner grazing between two unit boxes -> deduplicated to 1 point at (0, 0).
    let corner_corner = assert_manifold_symmetric(unit, Pose2::from_xy(-1.0, -1.0), unit, Pose2::from_xy(1.0, 1.0));
    assert_eq!(corner_corner.point_count, 1);
    assert_vec2_close(corner_corner.points[0].point, Vec2::ZERO, 1e-12);
    assert_f64_close(corner_corner.points[0].depth, 0.0, 1e-12);
}

#[test]
fn box_on_horizontal_segment_cases() {
    let crate_box = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let floor_seg = Shape::segment(Vec2::new(-10.0, 0.0), Vec2::new(10.0, 0.0)).unwrap();

    // Flat box resting on wider horizontal segment -> strictly 2 symmetric contact points.
    let flat = assert_manifold_symmetric(crate_box, Pose2::from_xy(0.0, 0.96), floor_seg, Pose2::IDENTITY);
    assert_eq!(flat.point_count, 2);
    assert_vec2_close(flat.normal, Vec2::Y, 1e-12);
    let [fl, fr] = sorted_points_by_x(flat);
    assert_vec2_close(fl.point, Vec2::new(-1.0, -0.02), 1e-12);
    assert_vec2_close(fr.point, Vec2::new(1.0, -0.02), 1e-12);
    assert_f64_close(fl.depth, 0.04, 1e-12);
    assert_f64_close(fr.depth, 0.04, 1e-12);

    // Exact grazing on horizontal segment -> strictly 2 symmetric contact points at y = 0.
    let graze = assert_manifold_symmetric(crate_box, Pose2::from_xy(1.5, 1.0), floor_seg, Pose2::IDENTITY);
    assert_eq!(graze.point_count, 2);
    assert_vec2_close(graze.normal, Vec2::Y, 1e-12);
    let [gl, gr] = sorted_points_by_x(graze);
    assert_vec2_close(gl.point, Vec2::new(0.5, 0.0), 1e-12);
    assert_vec2_close(gr.point, Vec2::new(2.5, 0.0), 1e-12);
    assert_f64_close(gl.depth, 0.0, 1e-12);
    assert_f64_close(gr.depth, 0.0, 1e-12);

    // Overhanging segment endpoint -> 2 clipped points (left box corner and segment right end).
    let overhang = assert_manifold_symmetric(crate_box, Pose2::from_xy(9.5, 0.96), floor_seg, Pose2::IDENTITY);
    assert_eq!(overhang.point_count, 2);
    assert_vec2_close(overhang.normal, Vec2::Y, 1e-12);
    let [ol, or] = sorted_points_by_x(overhang);
    assert_vec2_close(ol.point, Vec2::new(8.5, -0.02), 1e-12);
    assert_vec2_close(or.point, Vec2::new(10.0, -0.02), 1e-12);

    // Slightly tilted box on horizontal segment (segment normal SAT branch) -> 2 contact points.
    let slight = Rot2::from_radians(0.02).unwrap();
    let tilted =
        assert_manifold_symmetric(crate_box, Pose2::new(Vec2::new(0.0, 0.95), slight), floor_seg, Pose2::IDENTITY);
    assert_eq!(tilted.point_count, 2);
    assert_vec2_close(tilted.normal, Vec2::Y, 1e-12);
    let [tl, tr] = sorted_points_by_x(tilted);
    assert!(tl.depth > tr.depth && tr.depth > 0.0, "expected left deeper than right: {tl:?}, {tr:?}");

    // 45-degree rotated box touching horizontal segment at single corner -> strictly 1 contact point.
    let rot45 = Rot2::from_radians(FRAC_PI_4).unwrap();
    let diamond_ext = rot45.cos().abs() + rot45.sin().abs();
    let corner = assert_manifold_symmetric(
        crate_box,
        Pose2::new(Vec2::new(0.0, diamond_ext - 0.05), rot45),
        floor_seg,
        Pose2::IDENTITY,
    );
    assert_eq!(corner.point_count, 1);
    assert_vec2_close(corner.normal, Vec2::Y, 1e-12);
    assert_f64_close(corner.points[0].depth, 0.05, 1e-12);

    // Diagonal segment grazing unit box corner (1, 1) -> strictly 1 contact point.
    let diag_seg = Shape::segment(Vec2::new(0.5, 1.5), Vec2::new(1.5, 0.5)).unwrap();
    let diag_graze = assert_manifold_symmetric(diag_seg, Pose2::IDENTITY, crate_box, Pose2::IDENTITY);
    assert_eq!(diag_graze.point_count, 1);
    assert_vec2_close(diag_graze.normal, Vec2::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2), 1e-12);
    assert_vec2_close(diag_graze.points[0].point, Vec2::new(1.0, 1.0), 1e-12);
}

#[test]
fn capsule_resting_on_box_and_segment_cases() {
    let cap_h = Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 0.5).unwrap();
    let floor_box = Shape::box_half_extents(Vec2::new(10.0, 1.0)).unwrap();
    let floor_seg = Shape::segment(Vec2::new(-10.0, 0.0), Vec2::new(10.0, 0.0)).unwrap();

    // Horizontal capsule resting flat on wider floor Box -> strictly 2 symmetric contact points.
    let on_box = assert_manifold_symmetric(cap_h, Pose2::from_xy(0.0, 1.46), floor_box, Pose2::IDENTITY);
    assert_eq!(on_box.point_count, 2);
    assert_vec2_close(on_box.normal, Vec2::Y, 1e-12);
    let [bl, br] = sorted_points_by_x(on_box);
    assert_vec2_close(bl.point, Vec2::new(-2.0, 0.98), 1e-12);
    assert_vec2_close(br.point, Vec2::new(2.0, 0.98), 1e-12);
    assert_f64_close(bl.depth, 0.04, 1e-12);
    assert_f64_close(br.depth, 0.04, 1e-12);

    // Horizontal capsule overhanging floor Box edge -> 2 clipped points.
    let over_box = assert_manifold_symmetric(cap_h, Pose2::from_xy(9.0, 1.46), floor_box, Pose2::IDENTITY);
    assert_eq!(over_box.point_count, 2);
    assert_vec2_close(over_box.normal, Vec2::Y, 1e-12);
    let [obl, obr] = sorted_points_by_x(over_box);
    assert_vec2_close(obl.point, Vec2::new(7.0, 0.98), 1e-12);
    assert_vec2_close(obr.point, Vec2::new(10.0, 0.98), 1e-12);

    // Slightly tilted capsule with both ends penetrating floor Box -> 2 contact points.
    let slight = Rot2::from_radians(0.005).unwrap();
    let tilted_box =
        assert_manifold_symmetric(cap_h, Pose2::new(Vec2::new(0.0, 1.47), slight), floor_box, Pose2::IDENTITY);
    assert_eq!(tilted_box.point_count, 2);
    assert_vec2_close(tilted_box.normal, Vec2::Y, 1e-12);
    let [tbl, tbr] = sorted_points_by_x(tilted_box);
    assert!(tbl.depth > tbr.depth && tbr.depth > 0.0);

    // Horizontal capsule with core penetrating inside Box (Regime 1) -> 2 symmetric points.
    let deep_box = assert_manifold_symmetric(cap_h, Pose2::from_xy(0.0, 0.9), floor_box, Pose2::IDENTITY);
    assert_eq!(deep_box.point_count, 2);
    assert_vec2_close(deep_box.normal, Vec2::Y, 1e-12);
    assert_f64_close(deep_box.max_depth(), 0.6, 1e-12);

    // Upright short vertical capsule on Box (both core ends within radius of top face) -> strictly 1 contact point.
    let cap_v_short = Shape::capsule(Vec2::new(0.0, -0.2), Vec2::new(0.0, 0.2), 1.0).unwrap();
    let upright = assert_manifold_symmetric(cap_v_short, Pose2::from_xy(0.0, 1.7), floor_box, Pose2::IDENTITY);
    assert_eq!(upright.point_count, 1);
    assert_vec2_close(upright.normal, Vec2::Y, 1e-12);
    assert_f64_close(upright.max_depth(), 0.5, 1e-12);

    // Horizontal capsule resting flat on horizontal Segment -> strictly 2 symmetric contact points.
    let on_seg = assert_manifold_symmetric(cap_h, Pose2::from_xy(0.0, 0.46), floor_seg, Pose2::IDENTITY);
    assert_eq!(on_seg.point_count, 2);
    assert_vec2_close(on_seg.normal, Vec2::Y, 1e-12);
    let [sl, sr] = sorted_points_by_x(on_seg);
    assert_vec2_close(sl.point, Vec2::new(-2.0, -0.02), 1e-12);
    assert_vec2_close(sr.point, Vec2::new(2.0, -0.02), 1e-12);
    assert_f64_close(sl.depth, 0.04, 1e-12);
    assert_f64_close(sr.depth, 0.04, 1e-12);

    // Slightly tilted capsule resting on horizontal Segment (both ends penetrating) -> 2 contact points.
    let tilted_seg =
        assert_manifold_symmetric(cap_h, Pose2::new(Vec2::new(0.0, 0.47), slight), floor_seg, Pose2::IDENTITY);
    assert_eq!(tilted_seg.point_count, 2);
    assert_vec2_close(tilted_seg.normal, Vec2::Y, 1e-12);

    // Upright short vertical capsule on horizontal Segment (both core ends within radius) -> strictly 1 contact point.
    let upright_seg = assert_manifold_symmetric(cap_v_short, Pose2::from_xy(0.0, 0.7), floor_seg, Pose2::IDENTITY);
    assert_eq!(upright_seg.point_count, 1);
    assert_vec2_close(upright_seg.normal, Vec2::Y, 1e-12);
    assert_f64_close(upright_seg.max_depth(), 0.5, 1e-12);

    // Degenerate zero-length capsule vs Box -> strictly 1 contact point.
    let deg_cap = Shape::capsule(Vec2::ZERO, Vec2::ZERO, 0.5).unwrap();
    let deg_hit = assert_manifold_symmetric(deg_cap, Pose2::from_xy(0.0, 1.4), floor_box, Pose2::IDENTITY);
    assert_eq!(deg_hit.point_count, 1);
    assert_f64_close(deg_hit.max_depth(), 0.1, 1e-12);
}

#[test]
fn parallel_overlapping_capsule_and_segment_pairs_emit_two_points() {
    let cap_h = Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 0.5).unwrap();
    let cap_v = Shape::capsule(Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0), 0.5).unwrap();
    let seg_h = Shape::segment(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0)).unwrap();
    let seg_v = Shape::segment(Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0)).unwrap();

    // Parallel offset overlapping Capsule-Capsule (overlap interval x in [-1, 2]).
    let par_cap = assert_manifold_symmetric(cap_h, Pose2::from_xy(1.0, 0.8), cap_h, Pose2::IDENTITY);
    assert_eq!(par_cap.point_count, 2);
    assert_vec2_close(par_cap.normal, Vec2::Y, 1e-12);
    let [cl, cr] = sorted_points_by_x(par_cap);
    assert_vec2_close(cl.point, Vec2::new(-1.0, 0.4), 1e-12);
    assert_vec2_close(cr.point, Vec2::new(2.0, 0.4), 1e-12);
    assert_f64_close(cl.depth, 0.2, 1e-12);
    assert_f64_close(cr.depth, 0.2, 1e-12);

    // Collinear overlapping Capsule-Capsule (overlap interval x in [-1, 2]).
    let col_cap = assert_manifold_consistent(cap_h, Pose2::from_xy(1.0, 0.0), cap_h, Pose2::IDENTITY);
    assert_eq!(col_cap.point_count, 2);
    assert_vec2_close(col_cap.normal, Vec2::Y, 1e-12);
    assert_f64_close(col_cap.max_depth(), 1.0, 1e-12);

    // Rotated 30-degree parallel overlapping Capsule-Capsule.
    let rot30 = Rot2::from_radians(FRAC_PI_6).unwrap();
    let offset = rot30.rotate(Vec2::new(0.5, 0.75));
    let par_cap_rot = assert_manifold_symmetric(cap_h, Pose2::new(offset, rot30), cap_h, Pose2::new(Vec2::ZERO, rot30));
    assert_eq!(par_cap_rot.point_count, 2);
    assert_vec2_close(par_cap_rot.normal, rot30.rotate(Vec2::Y), 1e-12);
    assert_f64_close(par_cap_rot.max_depth(), 0.25, 1e-12);

    // Endcap-to-endcap collinear Capsule-Capsule (no positive overlap interval) -> 1 point.
    let end_cap = assert_manifold_symmetric(cap_h, Pose2::from_xy(4.8, 0.0), cap_h, Pose2::IDENTITY);
    assert_eq!(end_cap.point_count, 1);
    assert_vec2_close(end_cap.normal, Vec2::X, 1e-12);
    assert_f64_close(end_cap.max_depth(), 0.2, 1e-12);

    // Crossing "+" Capsule-Capsule -> strictly 1 point.
    let cross_cap = assert_manifold_consistent(cap_h, Pose2::IDENTITY, cap_v, Pose2::IDENTITY);
    assert_eq!(cross_cap.point_count, 1);
    assert_f64_close(cross_cap.max_depth(), 3.0, 1e-12);

    // Parallel collinear overlapping Segment-Segment (overlap interval x in [0, 2]).
    let par_seg = assert_manifold_consistent(seg_h, Pose2::from_xy(2.0, 0.0), seg_h, Pose2::IDENTITY);
    assert_eq!(par_seg.point_count, 2);
    assert_vec2_close(par_seg.normal, Vec2::Y, 1e-12);
    let [sl, sr] = sorted_points_by_x(par_seg);
    assert_vec2_close(sl.point, Vec2::new(0.0, 0.0), 1e-12);
    assert_vec2_close(sr.point, Vec2::new(2.0, 0.0), 1e-12);
    assert_f64_close(sl.depth, 0.0, 1e-12);
    assert_f64_close(sr.depth, 0.0, 1e-12);

    // Rotated 45-degree collinear overlapping Segment-Segment -> 2 points.
    let rot45 = Rot2::from_radians(FRAC_PI_4).unwrap();
    let par_seg_rot = assert_manifold_consistent(
        seg_h,
        Pose2::new(rot45.rotate(Vec2::new(1.0, 0.0)), rot45),
        seg_h,
        Pose2::new(Vec2::ZERO, rot45),
    );
    assert_eq!(par_seg_rot.point_count, 2);
    assert_f64_close(par_seg_rot.max_depth(), 0.0, 1e-12);

    // Endpoint-to-endpoint collinear touch Segment-Segment -> 1 point.
    let tip_seg = assert_manifold_consistent(seg_h, Pose2::from_xy(4.0, 0.0), seg_h, Pose2::IDENTITY);
    assert_eq!(tip_seg.point_count, 1);
    assert_vec2_close(tip_seg.points[0].point, Vec2::new(2.0, 0.0), 1e-12);

    // Crossing Segment-Segment -> 1 point.
    let cross_seg = assert_manifold_consistent(seg_h, Pose2::IDENTITY, seg_v, Pose2::IDENTITY);
    assert_eq!(cross_seg.point_count, 1);
    assert_f64_close(cross_seg.max_depth(), 2.0, 1e-12);

    // T-junction Segment-Segment -> 1 point.
    let t_stem = Shape::segment(Vec2::new(0.0, 0.0), Vec2::new(3.0, 0.0)).unwrap();
    let t_hit = assert_manifold_symmetric(t_stem, Pose2::IDENTITY, seg_v, Pose2::IDENTITY);
    assert_eq!(t_hit.point_count, 1);
    assert_vec2_close(t_hit.normal, Vec2::X, 1e-12);
    assert_vec2_close(t_hit.points[0].point, Vec2::ZERO, 1e-12);
}

#[test]
fn circle_vs_all_shapes_always_emits_single_point_feature_zero() {
    let circle = Shape::circle(1.0).unwrap();
    let other_shapes = [
        Shape::circle(1.5).unwrap(),
        Shape::box_half_extents(Vec2::new(2.0, 1.0)).unwrap(),
        Shape::capsule(Vec2::new(-1.5, 0.0), Vec2::new(1.5, 0.0), 0.5).unwrap(),
        Shape::segment(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0)).unwrap(),
    ];

    for other in other_shapes {
        let pa = Pose2::from_xy(0.25, 0.85);
        let pb = pose_xyr(0.0, 0.0, FRAC_PI_6);
        let m_ab = assert_manifold_symmetric(circle, pa, other, pb);
        assert_eq!(m_ab.point_count, 1);
        assert_eq!(m_ab.points[0].feature_id, 0);

        let m_ba = contact_manifold(other, pb, circle, pa).expect("expected reverse manifold");
        assert_eq!(m_ba.point_count, 1);
        assert_eq!(m_ba.points[0].feature_id, 0);
    }

    // Concentric circles -> canonical Vec2::X.
    let conc = assert_manifold_consistent(circle, Pose2::IDENTITY, circle, Pose2::IDENTITY);
    assert_eq!(conc.point_count, 1);
    assert_eq!(conc.normal, Vec2::X);
    assert_eq!(conc.points[0].feature_id, 0);
    assert_f64_close(conc.max_depth(), 2.0, 1e-12);
}

#[test]
fn negative_zero_canonicalization_across_manifolds() {
    let neg_zero = Pose2::from_xy(-0.0, -0.0);
    let circle = Shape::circle(1.0).unwrap();
    let box_shape = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let cap = Shape::capsule(Vec2::new(-1.0, -0.0), Vec2::new(1.0, -0.0), 0.5).unwrap();
    let seg = Shape::segment(Vec2::new(-1.0, -0.0), Vec2::new(1.0, -0.0)).unwrap();

    let pairs = [
        (circle, Pose2::from_xy(-0.0, 2.0), circle, neg_zero),
        (box_shape, Pose2::from_xy(-0.0, 2.0), box_shape, neg_zero),
        (box_shape, Pose2::from_xy(-0.0, 1.0), seg, neg_zero),
        (cap, Pose2::from_xy(-0.0, 1.5), box_shape, neg_zero),
        (cap, Pose2::from_xy(-0.0, 1.0), cap, neg_zero),
        (seg, neg_zero, seg, neg_zero),
    ];

    for (a, pa, b, pb) in pairs {
        let m = assert_manifold_consistent(a, pa, b, pb);
        assert_manifold_valid(m);
    }
}

#[test]
fn all_ten_unordered_shape_pairs_matrix_consistency_and_symmetry() {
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

    for (i, &shape_a) in shapes.iter().enumerate() {
        for &shape_b in &shapes[i..] {
            for &pa in &poses {
                for &pb in &poses {
                    let ov_ab = overlaps(shape_a, pa, shape_b, pb);
                    let m_ab = contact_manifold(shape_a, pa, shape_b, pb);
                    assert_eq!(
                        m_ab.is_some(),
                        ov_ab,
                        "is_some mismatch vs overlaps for {shape_a:?}@{pa:?} vs {shape_b:?}@{pb:?}"
                    );

                    let m_ba = contact_manifold(shape_b, pb, shape_a, pa);
                    assert_eq!(m_ab.is_some(), m_ba.is_some(), "asymmetric is_some for {shape_a:?} vs {shape_b:?}");

                    if let (Some(ab), Some(ba)) = (m_ab, m_ba) {
                        assert_manifold_valid(ab);
                        assert_manifold_valid(ba);
                        let base_ab = contact(shape_a, pa, shape_b, pb).expect("narrowphase contact");
                        let base_ba = contact(shape_b, pb, shape_a, pa).expect("reverse narrowphase contact");
                        assert_f64_close(ab.max_depth(), base_ab.depth, 1e-9);
                        assert_f64_close(ba.max_depth(), base_ba.depth, 1e-9);
                        assert_f64_close(ab.max_depth(), ba.max_depth(), 1e-9);

                        // When narrowphase reports a non-degenerate antisymmetric normal, manifold must too.
                        if base_ab.normal.distance(-base_ba.normal) <= 1e-9 {
                            assert_vec2_close(ab.normal, -ba.normal, 1e-9);
                        }

                        let sep_offset = ab.normal * (ab.max_depth() + SEPARATION_EPS);
                        let shifted = Pose2::new(pa.translation + sep_offset, pa.rotation);
                        assert!(
                            !overlaps(shape_a, shifted, shape_b, pb),
                            "separation failed for {shape_a:?}@{pa:?} vs {shape_b:?}@{pb:?}: {ab:?}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn large_coordinates_precision_and_multi_point_stability() {
    let origins = [Vec2::new(1e6, -1e6), Vec2::new(-1e6, 1e6)];
    let crate_box = Shape::box_half_extents(Vec2::new(1.0, 1.0)).unwrap();
    let floor_box = Shape::box_half_extents(Vec2::new(10.0, 1.0)).unwrap();
    let floor_seg = Shape::segment(Vec2::new(-10.0, 0.0), Vec2::new(10.0, 0.0)).unwrap();
    let cap_h = Shape::capsule(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0), 0.5).unwrap();
    let seg_h = Shape::segment(Vec2::new(-2.0, 0.0), Vec2::new(2.0, 0.0)).unwrap();
    let circle = Shape::circle(1.5).unwrap();
    let all_shapes = [circle, crate_box, cap_h, seg_h];

    for origin in origins {
        // Flat box resting on wider floor box at ±1e6 -> strictly 2 symmetric contact points.
        let m_bb = assert_manifold_symmetric(
            crate_box,
            Pose2::from_translation(origin + Vec2::new(0.0, 1.96)),
            floor_box,
            Pose2::from_translation(origin),
        );
        assert_eq!(m_bb.point_count, 2);
        assert_vec2_close(m_bb.normal, Vec2::Y, 1e-12);
        let [bbl, bbr] = sorted_points_by_x(m_bb);
        assert_vec2_close(bbl.point, origin + Vec2::new(-1.0, 0.98), 1e-8);
        assert_vec2_close(bbr.point, origin + Vec2::new(1.0, 0.98), 1e-8);
        assert_f64_close(bbl.depth, 0.04, 1e-9);
        assert_f64_close(bbr.depth, 0.04, 1e-9);

        // Flat box resting on horizontal segment at ±1e6 -> strictly 2 symmetric contact points.
        let m_bs = assert_manifold_symmetric(
            crate_box,
            Pose2::from_translation(origin + Vec2::new(0.0, 0.96)),
            floor_seg,
            Pose2::from_translation(origin),
        );
        assert_eq!(m_bs.point_count, 2);
        assert_vec2_close(m_bs.normal, Vec2::Y, 1e-12);
        assert_f64_close(m_bs.max_depth(), 0.04, 1e-9);

        // Horizontal capsule on floor box and segment at ±1e6 -> strictly 2 contact points.
        let m_cb = assert_manifold_symmetric(
            cap_h,
            Pose2::from_translation(origin + Vec2::new(0.0, 1.46)),
            floor_box,
            Pose2::from_translation(origin),
        );
        assert_eq!(m_cb.point_count, 2);
        assert_vec2_close(m_cb.normal, Vec2::Y, 1e-12);

        let m_cs = assert_manifold_symmetric(
            cap_h,
            Pose2::from_translation(origin + Vec2::new(0.0, 0.46)),
            floor_seg,
            Pose2::from_translation(origin),
        );
        assert_eq!(m_cs.point_count, 2);
        assert_vec2_close(m_cs.normal, Vec2::Y, 1e-12);

        // Parallel capsules and segments at ±1e6 -> strictly 2 contact points.
        let m_cc = assert_manifold_symmetric(
            cap_h,
            Pose2::from_translation(origin + Vec2::new(1.0, 0.8)),
            cap_h,
            Pose2::from_translation(origin),
        );
        assert_eq!(m_cc.point_count, 2);
        assert_f64_close(m_cc.max_depth(), 0.2, 1e-9);

        let m_ss = assert_manifold_consistent(
            seg_h,
            Pose2::from_translation(origin + Vec2::new(1.0, 0.0)),
            seg_h,
            Pose2::from_translation(origin),
        );
        assert_eq!(m_ss.point_count, 2);
        assert_f64_close(m_ss.max_depth(), 0.0, 1e-9);

        // All 10 unordered shape pairs separated and overlapping at ±1e6 with non-trivial rotations.
        for (i, &sa) in all_shapes.iter().enumerate() {
            let pa = Pose2::new(origin, rot_deg(30.0));
            for &sb in &all_shapes[i..] {
                let pb_sep = Pose2::new(origin + Vec2::new(12.0, -5.0), rot_deg(45.0));
                assert_manifold_separated(sa, pa, sb, pb_sep);

                let pb_hit = Pose2::new(origin + Vec2::new(0.4, -0.3), rot_deg(135.0));
                assert_manifold_consistent(sa, pa, sb, pb_hit);
            }
        }
    }

    // Concentric rotated boxes at ±1e6 stay deterministic and finite.
    let rot60 = Rot2::from_radians(FRAC_PI_3).unwrap();
    let conc = assert_manifold_consistent(
        crate_box,
        Pose2::new(Vec2::new(1e6, -1e6), rot60),
        crate_box,
        Pose2::new(Vec2::new(1e6, -1e6), rot60),
    );
    assert_f64_close(conc.max_depth(), 2.0, 1e-9);
}
