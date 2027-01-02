//! Exact deterministic 2D raycast and linear sweep (shape-cast) solvers.
//!
//! All raycasts and sweeps use closed-form analytical solutions over closed intervals
//! (`[0.0, max_toi]` for rays and `[0.0, 1.0]` for sweeps) with zero iterative step drift
//! and zero thin-wall tunneling.

use crate::math::canonical_f64;
use crate::{
    GEOMETRY_EPSILON, InitialOverlapPolicy, PARALLEL_EPSILON, Pose2, Ray, Shape, ShapeRayHit, ShapeSweepHit, Vec2,
    narrowphase,
};

#[derive(Clone, Copy)]
struct Segment2 {
    a: Vec2,
    b: Vec2,
}

#[derive(Clone, Copy)]
struct RayHitLocal {
    toi: f64,
    normal: Vec2,
}

#[derive(Clone, Copy)]
struct SweepHitLocal {
    dist: f64,
    normal: Vec2,
    point: Vec2,
}

#[derive(Clone, Copy)]
struct Poly2 {
    verts: [Vec2; 4],
    len: usize,
}

impl Poly2 {
    #[inline]
    fn from_box(half_extents: Vec2, pose: Pose2) -> Self {
        let hx = half_extents.x;
        let hy = half_extents.y;
        Self {
            verts: [
                pose.transform_point(Vec2::new(-hx, -hy)),
                pose.transform_point(Vec2::new(hx, -hy)),
                pose.transform_point(Vec2::new(hx, hy)),
                pose.transform_point(Vec2::new(-hx, hy)),
            ],
            len: 4,
        }
    }

    #[inline]
    fn from_segment(seg: Segment2) -> Self {
        Self { verts: [seg.a, seg.b, Vec2::ZERO, Vec2::ZERO], len: 2 }
    }

    #[inline]
    fn as_slice(&self) -> &[Vec2] {
        &self.verts[..self.len]
    }
}

/// Cast `ray` up to `max_toi >= 0.0` against a posed `shape`.
///
/// Uses closed interval `[0.0, max_toi]`. If `ray.origin()` is already contained in `shape`,
/// returns a zero-`toi` hit with `normal == Vec2::ZERO` and `started_overlapping == true` under
/// [`InitialOverlapPolicy::ReportAtZero`], or `None` under [`InitialOverlapPolicy::Ignore`].
pub fn raycast_shape(
    ray: Ray,
    max_toi: f64,
    shape: Shape,
    pose: Pose2,
    overlap: InitialOverlapPolicy,
) -> Option<ShapeRayHit> {
    if !max_toi.is_finite()
        || max_toi < 0.0
        || ray.validate().is_err()
        || shape.validate().is_err()
        || pose.validate().is_err()
    {
        return None;
    }

    if narrowphase::contains_point(shape, pose, ray.origin()) {
        return match overlap {
            InitialOverlapPolicy::ReportAtZero => Some(ShapeRayHit {
                toi: 0.0,
                point: ray.origin().canonical_zero(),
                normal: Vec2::ZERO,
                started_overlapping: true,
            }),
            InitialOverlapPolicy::Ignore => None,
        };
    }

    if max_toi == 0.0 {
        return None;
    }

    let hit = match shape {
        Shape::Circle { radius } => raycast_circle(ray.origin(), ray.dir(), pose.translation, radius, max_toi)?,
        Shape::Box { half_extents } => {
            let local_o = pose.inv_transform_point(ray.origin());
            let local_d = pose.inv_transform_vector(ray.dir()).try_normalize()?;
            let local_hit = raycast_box_local(local_o, local_d, half_extents, max_toi)?;
            RayHitLocal { toi: local_hit.toi, normal: pose.transform_vector(local_hit.normal) }
        }
        Shape::Capsule { a, b, radius } => {
            let local_o = pose.inv_transform_point(ray.origin());
            let local_d = pose.inv_transform_vector(ray.dir()).try_normalize()?;
            let local_hit = raycast_capsule_local(local_o, local_d, Segment2 { a, b }, radius, max_toi)?;
            RayHitLocal { toi: local_hit.toi, normal: pose.transform_vector(local_hit.normal) }
        }
        Shape::Segment { a, b } => {
            let seg = Segment2 { a: pose.transform_point(a), b: pose.transform_point(b) };
            raycast_segment_world(ray.origin(), ray.dir(), seg, max_toi)?
        }
    };

    let toi = canonical_f64(hit.toi.clamp(0.0, max_toi));
    let point = ray.point_at(toi).canonical_zero();
    let normal = hit.normal.try_normalize().unwrap_or(-ray.dir()).canonical_zero();
    Some(ShapeRayHit { toi, point, normal, started_overlapping: false })
}

/// Linearly sweep `shape_a` starting at `pose_a` by `motion` against stationary `shape_b` at `pose_b`.
///
/// Uses closed fraction interval `[0.0, 1.0]`. Returned normals are unit-length vectors pointing
/// from `shape_b` toward `shape_a`, and `distance` equals `toi * motion.length()`.
pub fn sweep_shape(
    shape_a: Shape,
    pose_a: Pose2,
    motion: Vec2,
    shape_b: Shape,
    pose_b: Pose2,
    overlap: InitialOverlapPolicy,
) -> Option<ShapeSweepHit> {
    if !motion.is_finite()
        || shape_a.validate().is_err()
        || pose_a.validate().is_err()
        || shape_b.validate().is_err()
        || pose_b.validate().is_err()
    {
        return None;
    }

    if let Some(c) = narrowphase::contact(shape_a, pose_a, shape_b, pose_b) {
        return match overlap {
            InitialOverlapPolicy::ReportAtZero => Some(ShapeSweepHit {
                toi: 0.0,
                distance: 0.0,
                point: c.point.canonical_zero(),
                normal: c.normal.canonical_zero(),
                started_overlapping: true,
            }),
            InitialOverlapPolicy::Ignore => None,
        };
    }

    if motion == Vec2::ZERO || motion.length_squared() == 0.0 {
        return None;
    }

    let motion_len = motion.length();
    let dir = motion.try_normalize()?;
    let (norm_a, norm_pose_a) = normalize_shape(shape_a, pose_a);
    let (norm_b, norm_pose_b) = normalize_shape(shape_b, pose_b);

    // Recenter at B's origin so all 16 analytical pairs retain full f64 precision at large coordinates.
    let origin = norm_pose_b.translation;
    let rel_pose_a = Pose2::new(norm_pose_a.translation - origin, norm_pose_a.rotation);
    let rel_pose_b = Pose2::new(Vec2::ZERO, norm_pose_b.rotation);

    let hit = sweep_normalized(norm_a, rel_pose_a, dir, motion_len, norm_b, rel_pose_b)?;
    let toi = canonical_f64((hit.dist / motion_len).clamp(0.0, 1.0));
    let distance = canonical_f64(toi * motion_len);
    let normal = hit.normal.try_normalize().unwrap_or(-dir).canonical_zero();
    let point = (hit.point + origin).canonical_zero();

    Some(ShapeSweepHit { toi, distance, point, normal, started_overlapping: false })
}

/// Convert a degenerate capsule (`a == b`) into an equivalent circle at its world center.
#[inline]
fn normalize_shape(shape: Shape, pose: Pose2) -> (Shape, Pose2) {
    match shape {
        Shape::Capsule { a, b, radius } if (b - a).try_normalize().is_none() => {
            (Shape::Circle { radius }, Pose2::new(pose.transform_point(a), pose.rotation))
        }
        _ => (shape, pose),
    }
}

#[inline]
fn pick_earlier_ray(best: Option<RayHitLocal>, candidate: Option<RayHitLocal>) -> Option<RayHitLocal> {
    match (best, candidate) {
        (None, cand) => cand,
        (Some(b), None) => Some(b),
        (Some(b), Some(c)) => Some(if c.toi < b.toi { c } else { b }),
    }
}

#[inline]
fn pick_earlier_sweep(best: Option<SweepHitLocal>, candidate: Option<SweepHitLocal>) -> Option<SweepHitLocal> {
    match (best, candidate) {
        (None, cand) => cand,
        (Some(b), None) => Some(b),
        (Some(b), Some(c)) => Some(if c.dist < b.dist { c } else { b }),
    }
}

#[inline]
fn reverse_sweep_hit(rev: SweepHitLocal, forward_dir: Vec2) -> SweepHitLocal {
    SweepHitLocal { dist: rev.dist, normal: -rev.normal, point: rev.point + forward_dir * rev.dist }
}

/// Exact raycast against a disk centered at `center` with unit ray direction `dir`.
///
/// Uses the numerically stable 2D perpendicular-distance discriminant `r^2 - (m x d)^2`
/// with tangent grazing snap `disc >= -GEOMETRY_EPSILON * (1.0 + r^2)`.
fn raycast_circle(origin: Vec2, dir: Vec2, center: Vec2, radius: f64, max_toi: f64) -> Option<RayHitLocal> {
    let m = origin - center;
    let b = m.dot(dir);
    let h = m.perp_dot(dir);
    let mut disc = radius * radius - h * h;
    let grazing_tol = GEOMETRY_EPSILON * (1.0 + radius * radius);
    if disc < -grazing_tol {
        return None;
    }
    if disc < 0.0 {
        disc = 0.0;
    }

    let sqrt_disc = disc.sqrt();
    let t_enter = -b - sqrt_disc;
    let t_exit = -b + sqrt_disc;
    let toi = if (0.0..=max_toi).contains(&t_enter) {
        t_enter
    } else if b < 0.0 && t_exit >= 0.0 && (-GEOMETRY_EPSILON..0.0).contains(&t_enter) {
        0.0
    } else {
        return None;
    };

    let hit_p = origin + dir * toi;
    let normal = (hit_p - center).try_normalize().unwrap_or(-dir);
    Some(RayHitLocal { toi, normal })
}

/// Exact local-space slab raycast against an origin-centered box `[-hx, hx] x [-hy, hy]`.
///
/// Deterministic corner tie-breaking picks the X axis over the Y axis when `t_x == t_y`.
fn raycast_box_local(origin: Vec2, dir: Vec2, half_extents: Vec2, max_toi: f64) -> Option<RayHitLocal> {
    let (tx_min, tx_max, nx) = if dir.x.abs() <= PARALLEL_EPSILON {
        let bound = half_extents.x + GEOMETRY_EPSILON;
        if !(-bound..=bound).contains(&origin.x) {
            return None;
        }
        (f64::NEG_INFINITY, f64::INFINITY, 0.0)
    } else {
        let inv = 1.0 / dir.x;
        let t1 = (-half_extents.x - origin.x) * inv;
        let t2 = (half_extents.x - origin.x) * inv;
        if t1 <= t2 { (t1, t2, -1.0) } else { (t2, t1, 1.0) }
    };

    let (ty_min, ty_max, ny) = if dir.y.abs() <= PARALLEL_EPSILON {
        let bound = half_extents.y + GEOMETRY_EPSILON;
        if !(-bound..=bound).contains(&origin.y) {
            return None;
        }
        (f64::NEG_INFINITY, f64::INFINITY, 0.0)
    } else {
        let inv = 1.0 / dir.y;
        let t1 = (-half_extents.y - origin.y) * inv;
        let t2 = (half_extents.y - origin.y) * inv;
        if t1 <= t2 { (t1, t2, -1.0) } else { (t2, t1, 1.0) }
    };

    let (mut t_enter, normal) =
        if tx_min >= ty_min { (tx_min, Vec2::new(nx, 0.0)) } else { (ty_min, Vec2::new(0.0, ny)) };
    let t_exit = tx_max.min(ty_max);

    if t_enter > t_exit {
        let tol = GEOMETRY_EPSILON * (1.0 + t_enter.abs() + t_exit.abs());
        if t_enter - t_exit <= tol {
            t_enter = (t_enter + t_exit) * 0.5;
        } else {
            return None;
        }
    }

    if !(0.0..=max_toi).contains(&t_enter) {
        return None;
    }

    Some(RayHitLocal { toi: t_enter, normal })
}

/// Raycast against a directed convex boundary segment with known outward unit normal `out_n`.
///
/// Backface rays (`dir.dot(out_n) > PARALLEL_EPSILON`) are rejected so interior faces never
/// shadow true exterior entry points.
fn raycast_directed_segment(origin: Vec2, dir: Vec2, seg: Segment2, out_n: Vec2, max_toi: f64) -> Option<RayHitLocal> {
    let edge = seg.b - seg.a;
    let edge_len = edge.length();
    let edge_dir = edge.try_normalize()?;
    let denom = dir.dot(out_n);
    if denom > PARALLEL_EPSILON {
        return None;
    }

    let signed_dist = (origin - seg.a).dot(out_n);
    if denom < -PARALLEL_EPSILON {
        if signed_dist < -GEOMETRY_EPSILON {
            return None;
        }
        let toi = if signed_dist < 0.0 { 0.0 } else { -signed_dist / denom };
        if !(0.0..=max_toi).contains(&toi) {
            return None;
        }
        let hit_p = origin + dir * toi;
        let s = (hit_p - seg.a).dot(edge_dir);
        let s_tol = GEOMETRY_EPSILON * (1.0 + edge_len);
        if !(-s_tol..=edge_len + s_tol).contains(&s) {
            return None;
        }
        return Some(RayHitLocal { toi, normal: out_n });
    }

    if signed_dist.abs() > GEOMETRY_EPSILON {
        return None;
    }
    let t0 = (seg.a - origin).dot(dir);
    let t1 = (seg.b - origin).dot(dir);
    let t_enter = t0.min(t1);
    if !(0.0..=max_toi).contains(&t_enter) {
        return None;
    }
    Some(RayHitLocal { toi: t_enter, normal: out_n })
}

/// Exact raycast against a capsule (`seg` expanded by `radius`), handling `a == b` as a circle.
fn raycast_capsule_local(origin: Vec2, dir: Vec2, seg: Segment2, radius: f64, max_toi: f64) -> Option<RayHitLocal> {
    let ab = seg.b - seg.a;
    let Some(axis) = ab.try_normalize() else {
        return raycast_circle(origin, dir, seg.a, radius, max_toi);
    };

    let side = axis.perp();
    let offset = side * radius;
    let strip_pos = Segment2 { a: seg.a + offset, b: seg.b + offset };
    let strip_neg = Segment2 { a: seg.a - offset, b: seg.b - offset };

    let mut best = None;
    best = pick_earlier_ray(best, raycast_directed_segment(origin, dir, strip_pos, side, max_toi));
    best = pick_earlier_ray(best, raycast_directed_segment(origin, dir, strip_neg, -side, max_toi));
    best = pick_earlier_ray(best, raycast_circle(origin, dir, seg.a, radius, max_toi));
    best = pick_earlier_ray(best, raycast_circle(origin, dir, seg.b, radius, max_toi));
    best
}

/// Exact 2D raycast against a thin world-space segment, supporting both crossings and collinear hits.
fn raycast_segment_world(origin: Vec2, dir: Vec2, seg: Segment2, max_toi: f64) -> Option<RayHitLocal> {
    let ab = seg.b - seg.a;
    let ab_len = ab.length();
    let seg_dir = ab.try_normalize()?;

    let mut normal = seg_dir.perp();
    if normal.dot(dir) > 0.0 {
        normal = -normal;
    }

    let denom = dir.perp_dot(seg_dir);
    if denom.abs() > PARALLEL_EPSILON {
        let w = seg.a - origin;
        let toi = w.perp_dot(seg_dir) / denom;
        if !(0.0..=max_toi).contains(&toi) {
            return None;
        }
        let s = w.perp_dot(dir) / denom;
        let u = s / ab_len;
        if !(-GEOMETRY_EPSILON..=1.0 + GEOMETRY_EPSILON).contains(&u) {
            return None;
        }
        return Some(RayHitLocal { toi, normal });
    }

    let perp_dist = (origin - seg.a).perp_dot(seg_dir).abs();
    if perp_dist > GEOMETRY_EPSILON {
        return None;
    }
    let ta = (seg.a - origin).dot(dir);
    let tb = (seg.b - origin).dot(dir);
    let t_enter = ta.min(tb);
    if !(0.0..=max_toi).contains(&t_enter) {
        return None;
    }
    Some(RayHitLocal { toi: t_enter, normal })
}

/// Exact analytical linear sweep over all 16 normalized shape pairs (degenerate capsules already converted).
fn sweep_normalized(
    shape_a: Shape,
    pose_a: Pose2,
    dir: Vec2,
    max_t: f64,
    shape_b: Shape,
    pose_b: Pose2,
) -> Option<SweepHitLocal> {
    match (shape_a, shape_b) {
        (Shape::Circle { radius: ra }, Shape::Circle { radius: rb }) => {
            let hit = raycast_circle(pose_a.translation, dir, pose_b.translation, ra + rb, max_t)?;
            let point = pose_b.translation + hit.normal * rb;
            Some(SweepHitLocal { dist: hit.toi, normal: hit.normal, point })
        }
        (Shape::Circle { radius: ra }, Shape::Box { half_extents }) => {
            sweep_circle_vs_box(pose_a.translation, dir, max_t, ra, half_extents, pose_b)
        }
        (Shape::Circle { radius: ra }, Shape::Capsule { a, b, radius: rb }) => {
            let local_o = pose_b.inv_transform_point(pose_a.translation);
            let local_d = pose_b.inv_transform_vector(dir).try_normalize()?;
            let hit = raycast_capsule_local(local_o, local_d, Segment2 { a, b }, ra + rb, max_t)?;
            let local_point = (local_o + local_d * hit.toi) - hit.normal * ra;
            let world_normal = pose_b.transform_vector(hit.normal).try_normalize().unwrap_or(-dir);
            let world_point = pose_b.transform_point(local_point);
            Some(SweepHitLocal { dist: hit.toi, normal: world_normal, point: world_point })
        }
        (Shape::Circle { radius: ra }, Shape::Segment { a, b }) => {
            let seg = Segment2 { a: pose_b.transform_point(a), b: pose_b.transform_point(b) };
            let hit = raycast_capsule_local(pose_a.translation, dir, seg, ra, max_t)?;
            let point = (pose_a.translation + dir * hit.toi) - hit.normal * ra;
            Some(SweepHitLocal { dist: hit.toi, normal: hit.normal, point })
        }
        (other_a, Shape::Circle { .. }) => {
            let rev = sweep_normalized(shape_b, pose_b, -dir, max_t, other_a, pose_a)?;
            Some(reverse_sweep_hit(rev, dir))
        }
        (Shape::Box { half_extents: ha }, Shape::Box { half_extents: hb }) => {
            let poly_a = Poly2::from_box(ha, pose_a);
            let poly_b = Poly2::from_box(hb, pose_b);
            let axes = [
                pose_a.transform_vector(Vec2::X).try_normalize()?,
                pose_a.transform_vector(Vec2::Y).try_normalize()?,
                pose_b.transform_vector(Vec2::X).try_normalize()?,
                pose_b.transform_vector(Vec2::Y).try_normalize()?,
            ];
            sweep_poly_poly(poly_a, poly_b, &axes, dir, max_t)
        }
        (Shape::Box { half_extents: ha }, Shape::Segment { a, b }) => {
            let poly_a = Poly2::from_box(ha, pose_a);
            let seg_b = Segment2 { a: pose_b.transform_point(a), b: pose_b.transform_point(b) };
            let poly_b = Poly2::from_segment(seg_b);
            let seg_n = (seg_b.b - seg_b.a).try_normalize()?.perp();
            let axes = [
                pose_a.transform_vector(Vec2::X).try_normalize()?,
                pose_a.transform_vector(Vec2::Y).try_normalize()?,
                seg_n,
            ];
            sweep_poly_poly(poly_a, poly_b, &axes, dir, max_t)
        }
        (Shape::Segment { a, b }, Shape::Box { half_extents: hb }) => {
            let seg_a = Segment2 { a: pose_a.transform_point(a), b: pose_a.transform_point(b) };
            let poly_a = Poly2::from_segment(seg_a);
            let poly_b = Poly2::from_box(hb, pose_b);
            let seg_n = (seg_a.b - seg_a.a).try_normalize()?.perp();
            let axes = [
                pose_b.transform_vector(Vec2::X).try_normalize()?,
                pose_b.transform_vector(Vec2::Y).try_normalize()?,
                seg_n,
            ];
            sweep_poly_poly(poly_a, poly_b, &axes, dir, max_t)
        }
        (Shape::Segment { a: a0, b: a1 }, Shape::Segment { a: b0, b: b1 }) => {
            let seg_a = Segment2 { a: pose_a.transform_point(a0), b: pose_a.transform_point(a1) };
            let seg_b = Segment2 { a: pose_b.transform_point(b0), b: pose_b.transform_point(b1) };
            let dir_a = (seg_a.b - seg_a.a).try_normalize()?;
            let dir_b = (seg_b.b - seg_b.a).try_normalize()?;
            let axes = if dir_a.perp_dot(dir_b).abs() <= PARALLEL_EPSILON {
                [dir_a.perp(), dir_a]
            } else {
                [dir_a.perp(), dir_b.perp()]
            };
            sweep_poly_poly(Poly2::from_segment(seg_a), Poly2::from_segment(seg_b), &axes, dir, max_t)
        }
        (Shape::Capsule { a: a0, b: a1, radius: ra }, Shape::Segment { a: b0, b: b1 }) => {
            let seg_a = Segment2 { a: pose_a.transform_point(a0), b: pose_a.transform_point(a1) };
            let seg_b = Segment2 { a: pose_b.transform_point(b0), b: pose_b.transform_point(b1) };
            let hit = sweep_segment_vs_capsule(seg_a, dir, max_t, seg_b, ra)?;
            Some(SweepHitLocal { dist: hit.dist, normal: hit.normal, point: hit.point - hit.normal * ra })
        }
        (Shape::Segment { a: a0, b: a1 }, Shape::Capsule { a: b0, b: b1, radius: rb }) => {
            let seg_a = Segment2 { a: pose_a.transform_point(a0), b: pose_a.transform_point(a1) };
            let seg_b = Segment2 { a: pose_b.transform_point(b0), b: pose_b.transform_point(b1) };
            sweep_segment_vs_capsule(seg_a, dir, max_t, seg_b, rb)
        }
        (Shape::Capsule { a: a0, b: a1, radius: ra }, Shape::Capsule { a: b0, b: b1, radius: rb }) => {
            let seg_a = Segment2 { a: pose_a.transform_point(a0), b: pose_a.transform_point(a1) };
            let seg_b = Segment2 { a: pose_b.transform_point(b0), b: pose_b.transform_point(b1) };
            let hit = sweep_segment_vs_capsule(seg_a, dir, max_t, seg_b, ra + rb)?;
            Some(SweepHitLocal { dist: hit.dist, normal: hit.normal, point: hit.point - hit.normal * ra })
        }
        (Shape::Capsule { a, b, radius: ra }, Shape::Box { half_extents: hb }) => {
            let seg_a = Segment2 { a: pose_a.transform_point(a), b: pose_a.transform_point(b) };
            let hit = sweep_segment_vs_rounded_box(seg_a, dir, max_t, hb, pose_b, ra)?;
            Some(SweepHitLocal { dist: hit.dist, normal: hit.normal, point: hit.point - hit.normal * ra })
        }
        (Shape::Box { .. }, Shape::Capsule { .. }) => {
            let rev = sweep_normalized(shape_b, pose_b, -dir, max_t, shape_a, pose_a)?;
            Some(reverse_sweep_hit(rev, dir))
        }
    }
}

/// Exact Circle vs OBB sweep via raycast against the rounded box `Box(half_extents) + Circle(radius_a)`.
fn sweep_circle_vs_box(
    origin: Vec2,
    dir: Vec2,
    max_t: f64,
    radius_a: f64,
    half_extents: Vec2,
    pose_b: Pose2,
) -> Option<SweepHitLocal> {
    let local_o = pose_b.inv_transform_point(origin);
    let local_d = pose_b.inv_transform_vector(dir).try_normalize()?;
    let hx = half_extents.x;
    let hy = half_extents.y;

    let faces = [
        (Segment2 { a: Vec2::new(hx + radius_a, -hy), b: Vec2::new(hx + radius_a, hy) }, Vec2::X),
        (Segment2 { a: Vec2::new(-hx - radius_a, -hy), b: Vec2::new(-hx - radius_a, hy) }, -Vec2::X),
        (Segment2 { a: Vec2::new(-hx, hy + radius_a), b: Vec2::new(hx, hy + radius_a) }, Vec2::Y),
        (Segment2 { a: Vec2::new(-hx, -hy - radius_a), b: Vec2::new(hx, -hy - radius_a) }, -Vec2::Y),
    ];
    let corners = [Vec2::new(hx, hy), Vec2::new(-hx, hy), Vec2::new(-hx, -hy), Vec2::new(hx, -hy)];

    let mut best = None;
    for (seg, out_n) in faces {
        best = pick_earlier_ray(best, raycast_directed_segment(local_o, local_d, seg, out_n, max_t));
    }
    for corner in corners {
        best = pick_earlier_ray(best, raycast_circle(local_o, local_d, corner, radius_a, max_t));
    }

    let hit = best?;
    let local_point = (local_o + local_d * hit.toi) - hit.normal * radius_a;
    let world_normal = pose_b.transform_vector(hit.normal).try_normalize().unwrap_or(-dir);
    let world_point = pose_b.transform_point(local_point);
    Some(SweepHitLocal { dist: hit.toi, normal: world_normal, point: world_point })
}

/// Exact segment sweep against a flat directed boundary face of a smooth Minkowski-rounded convex body.
///
/// Parallel/grazing motion and segments already penetrating the face's tangent plane always make
/// first contact on an adjacent endcap or corner circle of strictly positive radius.
fn sweep_segment_vs_directed_face(
    seg_a: Segment2,
    dir: Vec2,
    max_t: f64,
    face: Segment2,
    out_n: Vec2,
) -> Option<SweepHitLocal> {
    let v = dir.dot(out_n);
    if v >= -PARALLEL_EPSILON {
        return None;
    }

    let face_vec = face.b - face.a;
    let face_len = face_vec.length();
    let face_dir = face_vec.try_normalize()?;

    let h0 = (seg_a.a - face.a).dot(out_n);
    let h1 = (seg_a.b - face.a).dot(out_n);
    let h_min = h0.min(h1);
    let scale = 1.0 + h0.abs().max(h1.abs());
    let plane_tol = GEOMETRY_EPSILON * scale;
    if h_min < -plane_tol {
        return None;
    }

    let dist = if h_min <= 0.0 { 0.0 } else { -h_min / v };
    if !(0.0..=max_t).contains(&dist) {
        return None;
    }

    let tol_h = 16.0 * plane_tol;
    let use0 = (h0 - h_min) <= tol_h;
    let use1 = (h1 - h_min) <= tol_h;
    let shift = dir * dist;
    let (seg_u_min, seg_u_max) = match (use0, use1) {
        (true, true) => {
            let u0 = (seg_a.a + shift - face.a).dot(face_dir);
            let u1 = (seg_a.b + shift - face.a).dot(face_dir);
            (u0.min(u1), u0.max(u1))
        }
        (true, false) => {
            let u0 = (seg_a.a + shift - face.a).dot(face_dir);
            (u0, u0)
        }
        (false, true) => {
            let u1 = (seg_a.b + shift - face.a).dot(face_dir);
            (u1, u1)
        }
        (false, false) => return None,
    };

    let u_tol = GEOMETRY_EPSILON * (1.0 + face_len);
    if seg_u_max < -u_tol || seg_u_min > face_len + u_tol {
        return None;
    }

    let c_min = seg_u_min.max(0.0);
    let c_max = seg_u_max.min(face_len);
    let u_mid = ((c_min + c_max) * 0.5).clamp(0.0, face_len);
    let point = face.a + face_dir * u_mid;
    Some(SweepHitLocal { dist, normal: out_n, point })
}

/// Exact Segment vs Circle sweep via reverse-frame raycast against `Capsule(seg_a, radius)`.
fn sweep_segment_vs_circle(seg_a: Segment2, dir: Vec2, max_t: f64, center: Vec2, radius: f64) -> Option<SweepHitLocal> {
    let rev = raycast_capsule_local(center, -dir, seg_a, radius, max_t)?;
    let normal = -rev.normal;
    let point = center + normal * radius;
    Some(SweepHitLocal { dist: rev.toi, normal, point })
}

/// Exact Segment vs Capsule sweep returning a witness point on the capsule boundary.
fn sweep_segment_vs_capsule(
    seg_a: Segment2,
    dir: Vec2,
    max_t: f64,
    cap_b: Segment2,
    radius: f64,
) -> Option<SweepHitLocal> {
    let ab = cap_b.b - cap_b.a;
    let Some(axis) = ab.try_normalize() else {
        return sweep_segment_vs_circle(seg_a, dir, max_t, cap_b.a, radius);
    };

    let side = axis.perp();
    let offset = side * radius;
    let face_pos = Segment2 { a: cap_b.a + offset, b: cap_b.b + offset };
    let face_neg = Segment2 { a: cap_b.a - offset, b: cap_b.b - offset };

    let mut best = None;
    best = pick_earlier_sweep(best, sweep_segment_vs_directed_face(seg_a, dir, max_t, face_pos, side));
    best = pick_earlier_sweep(best, sweep_segment_vs_directed_face(seg_a, dir, max_t, face_neg, -side));
    best = pick_earlier_sweep(best, sweep_segment_vs_circle(seg_a, dir, max_t, cap_b.a, radius));
    best = pick_earlier_sweep(best, sweep_segment_vs_circle(seg_a, dir, max_t, cap_b.b, radius));
    best
}

/// Exact Segment vs Rounded OBB (`Box(half_extents) + Circle(radius)`) sweep.
fn sweep_segment_vs_rounded_box(
    seg_a: Segment2,
    dir: Vec2,
    max_t: f64,
    half_extents: Vec2,
    pose_b: Pose2,
    radius: f64,
) -> Option<SweepHitLocal> {
    let local_seg = Segment2 { a: pose_b.inv_transform_point(seg_a.a), b: pose_b.inv_transform_point(seg_a.b) };
    let local_d = pose_b.inv_transform_vector(dir).try_normalize()?;
    let hx = half_extents.x;
    let hy = half_extents.y;

    let faces = [
        (Segment2 { a: Vec2::new(hx + radius, -hy), b: Vec2::new(hx + radius, hy) }, Vec2::X),
        (Segment2 { a: Vec2::new(-hx - radius, -hy), b: Vec2::new(-hx - radius, hy) }, -Vec2::X),
        (Segment2 { a: Vec2::new(-hx, hy + radius), b: Vec2::new(hx, hy + radius) }, Vec2::Y),
        (Segment2 { a: Vec2::new(-hx, -hy - radius), b: Vec2::new(hx, -hy - radius) }, -Vec2::Y),
    ];
    let corners = [Vec2::new(hx, hy), Vec2::new(-hx, hy), Vec2::new(-hx, -hy), Vec2::new(hx, -hy)];

    let mut best = None;
    for (face, out_n) in faces {
        best = pick_earlier_sweep(best, sweep_segment_vs_directed_face(local_seg, local_d, max_t, face, out_n));
    }
    for corner in corners {
        best = pick_earlier_sweep(best, sweep_segment_vs_circle(local_seg, local_d, max_t, corner, radius));
    }

    let hit = best?;
    let world_normal = pose_b.transform_vector(hit.normal).try_normalize().unwrap_or(-dir);
    let world_point = pose_b.transform_point(hit.point);
    Some(SweepHitLocal { dist: hit.dist, normal: world_normal, point: world_point })
}

#[inline]
fn project_poly(verts: &[Vec2], axis: Vec2) -> (f64, f64) {
    let mut min_p = f64::INFINITY;
    let mut max_p = f64::NEG_INFINITY;
    for &v in verts {
        let p = v.dot(axis);
        min_p = min_p.min(p);
        max_p = max_p.max(p);
    }
    (min_p, max_p)
}

/// Exact analytical 2D Linear SAT interval sweep over the finite candidate separating axes.
fn sweep_poly_poly(poly_a: Poly2, poly_b: Poly2, axes: &[Vec2], dir: Vec2, max_t: f64) -> Option<SweepHitLocal> {
    let a_verts = poly_a.as_slice();
    let b_verts = poly_b.as_slice();

    let mut t_enter = f64::NEG_INFINITY;
    let mut t_exit = f64::INFINITY;
    let mut hit_normal: Option<Vec2> = None;

    for &axis in axes {
        let (a_min, a_max) = project_poly(a_verts, axis);
        let (b_min, b_max) = project_poly(b_verts, axis);
        let d_lo = b_min - a_max;
        let d_hi = b_max - a_min;
        let v = dir.dot(axis);

        if v.abs() <= PARALLEL_EPSILON {
            let scale = 1.0 + a_min.abs().max(a_max.abs()).max(b_min.abs()).max(b_max.abs());
            let tol = GEOMETRY_EPSILON * scale;
            if d_lo > tol || d_hi < -tol {
                return None;
            }
            continue;
        }

        let (axis_enter, axis_exit, axis_normal) =
            if v > 0.0 { (d_lo / v, d_hi / v, -axis) } else { (d_hi / v, d_lo / v, axis) };

        t_exit = t_exit.min(axis_exit);
        if axis_enter > t_enter {
            t_enter = axis_enter;
            hit_normal = Some(axis_normal);
        }
    }

    let normal = hit_normal?;
    if t_exit < -GEOMETRY_EPSILON {
        return None;
    }

    if t_enter > t_exit {
        let tol = GEOMETRY_EPSILON * (1.0 + t_enter.abs() + t_exit.abs());
        if t_enter - t_exit <= tol {
            t_enter = (t_enter + t_exit) * 0.5;
        } else {
            return None;
        }
    }

    if t_enter < -GEOMETRY_EPSILON {
        return None;
    }
    let dist = t_enter.max(0.0);
    if dist > max_t {
        return None;
    }

    let point = poly_sweep_witness_point(a_verts, dir * dist, b_verts, normal);
    Some(SweepHitLocal { dist, normal, point })
}

/// Compute the contact witness point on `b_verts` along contact plane normal `normal` (from B toward A).
fn poly_sweep_witness_point(a_verts: &[Vec2], shift: Vec2, b_verts: &[Vec2], normal: Vec2) -> Vec2 {
    let tangent = normal.perp();

    let mut min_a = f64::INFINITY;
    let mut scale = 1.0_f64;
    for &v in a_verts {
        let proj = (v + shift).dot(normal);
        min_a = min_a.min(proj);
        scale = scale.max(proj.abs());
    }

    let mut max_b = f64::NEG_INFINITY;
    for &v in b_verts {
        let proj = v.dot(normal);
        max_b = max_b.max(proj);
        scale = scale.max(proj.abs());
    }

    let tol = 16.0 * GEOMETRY_EPSILON * scale;

    let mut ta_min = f64::INFINITY;
    let mut ta_max = f64::NEG_INFINITY;
    for &v in a_verts {
        let p = v + shift;
        if p.dot(normal) <= min_a + tol {
            let t = p.dot(tangent);
            ta_min = ta_min.min(t);
            ta_max = ta_max.max(t);
        }
    }

    let mut tb_min = f64::INFINITY;
    let mut tb_max = f64::NEG_INFINITY;
    for &v in b_verts {
        if v.dot(normal) >= max_b - tol {
            let t = v.dot(tangent);
            tb_min = tb_min.min(t);
            tb_max = tb_max.max(t);
        }
    }

    let c_min = ta_min.max(tb_min);
    let c_max = ta_max.min(tb_max);
    let t_mid = if c_min <= c_max { (c_min + c_max) * 0.5 } else { ((c_min + c_max) * 0.5).clamp(tb_min, tb_max) };

    (normal * max_b + tangent * t_mid).canonical_zero()
}
