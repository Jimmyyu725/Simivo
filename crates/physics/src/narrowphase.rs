//! Exact deterministic 2D narrowphase queries over [`Shape`] primitives.
//!
//! Implemented by P01 against the frozen `simivo-physics` v1 public signatures.

use crate::math::canonical_f64;
use crate::{Aabb, Contact, GEOMETRY_EPSILON, PARALLEL_EPSILON, Pose2, Shape, Vec2};

/// Compute the tight world-space [`Aabb`] of `shape` at `pose`.
pub fn shape_aabb(shape: Shape, pose: Pose2) -> Aabb {
    match shape {
        Shape::Circle { radius } => {
            let ext = Vec2::new(radius, radius);
            Aabb { min: (pose.translation - ext).canonical_zero(), max: (pose.translation + ext).canonical_zero() }
        }
        Shape::Box { half_extents } => {
            let abs_cos = pose.rotation.cos().abs();
            let abs_sin = pose.rotation.sin().abs();
            let ext = Vec2::new(
                half_extents.x * abs_cos + half_extents.y * abs_sin,
                half_extents.x * abs_sin + half_extents.y * abs_cos,
            );
            Aabb { min: (pose.translation - ext).canonical_zero(), max: (pose.translation + ext).canonical_zero() }
        }
        Shape::Capsule { a, b, radius } => {
            let wa = pose.transform_point(a);
            let wb = pose.transform_point(b);
            let ext = Vec2::new(radius, radius);
            Aabb { min: (wa.min(wb) - ext).canonical_zero(), max: (wa.max(wb) + ext).canonical_zero() }
        }
        Shape::Segment { a, b } => {
            let wa = pose.transform_point(a);
            let wb = pose.transform_point(b);
            Aabb { min: wa.min(wb).canonical_zero(), max: wa.max(wb).canonical_zero() }
        }
    }
}

/// Closed point containment test (`true` on exact surface boundary and interior).
pub fn contains_point(shape: Shape, pose: Pose2, point: Vec2) -> bool {
    match shape {
        Shape::Circle { radius } => point.distance_squared(pose.translation) <= radius * radius,
        Shape::Box { half_extents } => {
            let local = pose.inv_transform_point(point);
            local.x.abs() <= half_extents.x && local.y.abs() <= half_extents.y
        }
        Shape::Capsule { a, b, radius } => {
            let local = pose.inv_transform_point(point);
            let closest = Segment2 { a, b }.closest_point(local);
            local.distance_squared(closest) <= radius * radius
        }
        Shape::Segment { a, b } => {
            let local = pose.inv_transform_point(point);
            let closest = Segment2 { a, b }.closest_point(local);
            local.distance_squared(closest) <= GEOMETRY_EPSILON * GEOMETRY_EPSILON
        }
    }
}

/// Closest point on or inside `shape` (in world space) to `point`.
pub fn closest_point(shape: Shape, pose: Pose2, point: Vec2) -> Vec2 {
    match shape {
        Shape::Circle { radius } => {
            let delta = point - pose.translation;
            let dist_sq = delta.length_squared();
            if dist_sq <= radius * radius {
                return point.canonical_zero();
            }
            let dist = dist_sq.sqrt();
            (pose.translation + delta * (radius / dist)).canonical_zero()
        }
        Shape::Box { half_extents } => {
            let local = pose.inv_transform_point(point);
            if local.x.abs() <= half_extents.x && local.y.abs() <= half_extents.y {
                return point.canonical_zero();
            }
            let clamped = local.clamp(-half_extents, half_extents);
            pose.transform_point(clamped).canonical_zero()
        }
        Shape::Capsule { a, b, radius } => {
            let local = pose.inv_transform_point(point);
            let seg_pt = Segment2 { a, b }.closest_point(local);
            let delta = local - seg_pt;
            let dist_sq = delta.length_squared();
            if dist_sq <= radius * radius {
                return point.canonical_zero();
            }
            let dist = dist_sq.sqrt();
            pose.transform_point(seg_pt + delta * (radius / dist)).canonical_zero()
        }
        Shape::Segment { a, b } => {
            let local = pose.inv_transform_point(point);
            let seg_pt = Segment2 { a, b }.closest_point(local);
            pose.transform_point(seg_pt).canonical_zero()
        }
    }
}

/// Closed overlap test between two posed shapes (touching boundaries count as overlapping).
pub fn overlaps(a: Shape, pose_a: Pose2, b: Shape, pose_b: Pose2) -> bool {
    contact(a, pose_a, b, pose_b).is_some()
}

/// Compute penetration contact between `a` (querier) and `b` (target).
///
/// When overlapping, returns `Some(Contact)` whose `normal` points from `b` toward `a`
/// and whose `depth >= 0.0` separates `a` from `b` along `normal`.
pub fn contact(a: Shape, pose_a: Pose2, b: Shape, pose_b: Pose2) -> Option<Contact> {
    let raw = match (a, b) {
        (Shape::Circle { radius: r_a }, Shape::Circle { radius: r_b }) => {
            contact_circle_circle(pose_a.translation, r_a, pose_b.translation, r_b)
        }
        (Shape::Circle { radius: r_a }, Shape::Box { half_extents }) => {
            contact_circle_box(pose_a.translation, r_a, Obb { pose: pose_b, half_extents })
        }
        (Shape::Box { half_extents }, Shape::Circle { radius: r_b }) => {
            contact_circle_box(pose_b.translation, r_b, Obb { pose: pose_a, half_extents }).map(RawContact::flipped)
        }
        (Shape::Circle { radius: r_a }, Shape::Capsule { a: ca, b: cb, radius: r_b }) => {
            contact_circle_capsule(pose_a.translation, r_a, Segment2 { a: ca, b: cb }, pose_b, r_b)
        }
        (Shape::Capsule { a: ca, b: cb, radius: r_a }, Shape::Circle { radius: r_b }) => {
            contact_circle_capsule(pose_b.translation, r_b, Segment2 { a: ca, b: cb }, pose_a, r_a)
                .map(RawContact::flipped)
        }
        (Shape::Circle { radius: r_a }, Shape::Segment { a: sa, b: sb }) => {
            contact_circle_capsule(pose_a.translation, r_a, Segment2 { a: sa, b: sb }, pose_b, 0.0)
        }
        (Shape::Segment { a: sa, b: sb }, Shape::Circle { radius: r_b }) => {
            contact_circle_capsule(pose_b.translation, r_b, Segment2 { a: sa, b: sb }, pose_a, 0.0)
                .map(RawContact::flipped)
        }
        (Shape::Box { half_extents: ha }, Shape::Box { half_extents: hb }) => {
            contact_box_box(Obb { pose: pose_a, half_extents: ha }, Obb { pose: pose_b, half_extents: hb })
        }
        (Shape::Capsule { a: ca, b: cb, radius }, Shape::Box { half_extents }) => {
            contact_capsule_box(Segment2 { a: ca, b: cb }, radius, pose_a, Obb { pose: pose_b, half_extents })
        }
        (Shape::Box { half_extents }, Shape::Capsule { a: ca, b: cb, radius }) => {
            contact_capsule_box(Segment2 { a: ca, b: cb }, radius, pose_b, Obb { pose: pose_a, half_extents })
                .map(RawContact::flipped)
        }
        (Shape::Segment { a: sa, b: sb }, Shape::Box { half_extents }) => {
            contact_segment_box(Segment2 { a: sa, b: sb }, pose_a, Obb { pose: pose_b, half_extents })
        }
        (Shape::Box { half_extents }, Shape::Segment { a: sa, b: sb }) => {
            contact_segment_box(Segment2 { a: sa, b: sb }, pose_b, Obb { pose: pose_a, half_extents })
                .map(RawContact::flipped)
        }
        (Shape::Capsule { a: aa, b: ab, radius: r_a }, Shape::Capsule { a: ba, b: bb, radius: r_b }) => {
            let cap_a = CapsuleSpec { seg: Segment2 { a: aa, b: ab }, radius: r_a, pose: pose_a };
            let cap_b = CapsuleSpec { seg: Segment2 { a: ba, b: bb }, radius: r_b, pose: pose_b };
            contact_capsule_capsule(cap_a, cap_b)
        }
        (Shape::Capsule { a: aa, b: ab, radius: r_a }, Shape::Segment { a: ba, b: bb }) => {
            let cap_a = CapsuleSpec { seg: Segment2 { a: aa, b: ab }, radius: r_a, pose: pose_a };
            let cap_b = CapsuleSpec { seg: Segment2 { a: ba, b: bb }, radius: 0.0, pose: pose_b };
            contact_capsule_capsule(cap_a, cap_b)
        }
        (Shape::Segment { a: aa, b: ab }, Shape::Capsule { a: ba, b: bb, radius: r_b }) => {
            let cap_a = CapsuleSpec { seg: Segment2 { a: ba, b: bb }, radius: r_b, pose: pose_b };
            let cap_b = CapsuleSpec { seg: Segment2 { a: aa, b: ab }, radius: 0.0, pose: pose_a };
            contact_capsule_capsule(cap_a, cap_b).map(RawContact::flipped)
        }
        (Shape::Segment { a: aa, b: ab }, Shape::Segment { a: ba, b: bb }) => {
            contact_segment_segment(Segment2 { a: aa, b: ab }, pose_a, Segment2 { a: ba, b: bb }, pose_b)
        }
    };
    raw.map(RawContact::into_contact)
}

#[derive(Clone, Copy, Debug)]
struct Obb {
    pose: Pose2,
    half_extents: Vec2,
}

impl Obb {
    #[inline]
    fn center(self) -> Vec2 {
        self.pose.translation
    }

    #[inline]
    fn axis_x(self) -> Vec2 {
        Vec2::new(self.pose.rotation.cos(), self.pose.rotation.sin())
    }

    #[inline]
    fn axis_y(self) -> Vec2 {
        Vec2::new(-self.pose.rotation.sin(), self.pose.rotation.cos())
    }

    #[inline]
    fn to_local_point(self, world: Vec2) -> Vec2 {
        self.pose.inv_transform_point(world)
    }

    #[inline]
    fn to_world_point(self, local: Vec2) -> Vec2 {
        self.pose.transform_point(local)
    }

    #[inline]
    fn to_world_dir(self, local: Vec2) -> Vec2 {
        self.pose.transform_vector(local)
    }

    #[inline]
    fn project_radius(self, axis: Vec2) -> f64 {
        let ax = self.axis_x();
        let ay = self.axis_y();
        if axis == ax || axis == -ax {
            return self.half_extents.x;
        }
        if axis == ay || axis == -ay {
            return self.half_extents.y;
        }
        self.half_extents.x * axis.dot(ax).abs() + self.half_extents.y * axis.dot(ay).abs()
    }

    #[inline]
    fn support(self, dir: Vec2) -> Vec2 {
        let ax = self.axis_x();
        let ay = self.axis_y();
        let sx = if dir.dot(ax) >= 0.0 { self.half_extents.x } else { -self.half_extents.x };
        let sy = if dir.dot(ay) >= 0.0 { self.half_extents.y } else { -self.half_extents.y };
        self.center() + ax * sx + ay * sy
    }
}

#[derive(Clone, Copy, Debug)]
struct Segment2 {
    a: Vec2,
    b: Vec2,
}

impl Segment2 {
    #[inline]
    fn point_at(self, t: f64) -> Vec2 {
        if t <= 0.0 {
            self.a
        } else if t >= 1.0 {
            self.b
        } else {
            self.a.lerp(self.b, t)
        }
    }

    #[inline]
    fn closest_point(self, point: Vec2) -> Vec2 {
        let ab = self.b - self.a;
        let len_sq = ab.length_squared();
        if len_sq == 0.0 {
            return self.a;
        }
        let t = ((point - self.a).dot(ab) / len_sq).clamp(0.0, 1.0);
        self.point_at(t)
    }
}

#[derive(Clone, Copy, Debug)]
struct CapsuleSpec {
    seg: Segment2,
    radius: f64,
    pose: Pose2,
}

#[derive(Clone, Copy, Debug)]
struct RawContact {
    point: Vec2,
    normal: Vec2,
    depth: f64,
    canonical_fallback: bool,
}

impl RawContact {
    #[inline]
    fn flipped(self) -> Self {
        let normal = if self.canonical_fallback { self.normal } else { -self.normal };
        Self { point: self.point, normal, depth: self.depth, canonical_fallback: self.canonical_fallback }
    }

    #[inline]
    fn into_contact(self) -> Contact {
        make_contact(self.point, self.normal, self.depth)
    }
}

#[derive(Clone, Copy, Debug)]
struct LocalBoxContact {
    point: Vec2,
    normal: Vec2,
    depth: f64,
    canonical_fallback: bool,
}

#[derive(Clone, Copy, Debug)]
struct SegmentClosest {
    point_a: Vec2,
    point_b: Vec2,
    dist_sq: f64,
    intersects: bool,
}

#[inline]
fn make_contact(point: Vec2, normal: Vec2, depth: f64) -> Contact {
    let unit_normal = normal.try_normalize().unwrap_or(Vec2::X).canonical_zero();
    let clamped_depth = canonical_f64(depth.max(0.0));
    Contact { point: point.canonical_zero(), normal: unit_normal, depth: clamped_depth }
}

/// Orient a unit vector deterministically with positive X, or positive Y when X is zero.
#[inline]
fn canonical_unit_sign(u: Vec2) -> Vec2 {
    if u.x < 0.0 || (u.x == 0.0 && u.y < 0.0) { (-u).canonical_zero() } else { u.canonical_zero() }
}

/// Canonical unit perpendicular to `dir`, falling back to `Vec2::X` if `dir` is zero.
#[inline]
fn canonical_perp(dir: Vec2) -> Vec2 {
    dir.perp().try_normalize().map_or(Vec2::X, canonical_unit_sign)
}

fn contact_circle_circle(c_a: Vec2, r_a: f64, c_b: Vec2, r_b: f64) -> Option<RawContact> {
    let delta = c_a - c_b;
    let r_sum = r_a + r_b;
    let dist_sq = delta.length_squared();
    if dist_sq > r_sum * r_sum {
        return None;
    }
    let dist = dist_sq.sqrt();
    if dist > 0.0 {
        let normal = (delta / dist).canonical_zero();
        let depth = (r_sum - dist).max(0.0);
        let pa = c_a - normal * r_a;
        let pb = c_b + normal * r_b;
        return Some(RawContact { point: pa.lerp(pb, 0.5), normal, depth, canonical_fallback: false });
    }
    Some(RawContact { point: c_a, normal: Vec2::X, depth: r_sum, canonical_fallback: true })
}

fn contact_circle_box(c_a: Vec2, r_a: f64, obb: Obb) -> Option<RawContact> {
    let local_c = obb.to_local_point(c_a);
    let clamped = local_c.clamp(-obb.half_extents, obb.half_extents);
    let diff = local_c - clamped;
    let dist_sq = diff.length_squared();

    if dist_sq > 0.0 {
        if dist_sq > r_a * r_a {
            return None;
        }
        let dist = dist_sq.sqrt();
        let world_normal = obb.to_world_dir(diff / dist);
        let depth = (r_a - dist).max(0.0);
        let pa = c_a - world_normal * r_a;
        let pb = obb.to_world_point(clamped);
        return Some(RawContact { point: pa.lerp(pb, 0.5), normal: world_normal, depth, canonical_fallback: false });
    }

    // Circle center is inside or on the boundary of the box: push out along the shallowest local face.
    let pen_x = obb.half_extents.x - local_c.x.abs();
    let pen_y = obb.half_extents.y - local_c.y.abs();
    let choose_x = pen_x <= pen_y;
    let (local_normal, depth, tie) = if choose_x {
        if local_c.x < 0.0 {
            (-Vec2::X, pen_x + r_a, false)
        } else if local_c.x > 0.0 {
            (Vec2::X, pen_x + r_a, false)
        } else {
            (Vec2::X, pen_x + r_a, true)
        }
    } else if local_c.y < 0.0 {
        (-Vec2::Y, pen_y + r_a, false)
    } else if local_c.y > 0.0 {
        (Vec2::Y, pen_y + r_a, false)
    } else {
        (Vec2::Y, pen_y + r_a, true)
    };

    let raw_world = obb.to_world_dir(local_normal);
    let flipped = tie && (raw_world.x < 0.0 || (raw_world.x == 0.0 && raw_world.y < 0.0));
    let world_normal = if flipped { -raw_world } else { raw_world };
    let signed_local = if flipped { -local_normal } else { local_normal };
    let face_point = if choose_x {
        Vec2::new(signed_local.x * obb.half_extents.x, local_c.y)
    } else {
        Vec2::new(local_c.x, signed_local.y * obb.half_extents.y)
    };

    let point = if tie && local_c == Vec2::ZERO {
        c_a
    } else {
        let pa = c_a - world_normal * r_a;
        let pb = obb.to_world_point(face_point);
        pa.lerp(pb, 0.5)
    };
    Some(RawContact { point, normal: world_normal, depth, canonical_fallback: tie })
}

fn contact_circle_capsule(c_a: Vec2, r_a: f64, seg_local: Segment2, pose_b: Pose2, r_b: f64) -> Option<RawContact> {
    let local_c = pose_b.inv_transform_point(c_a);
    let local_closest = seg_local.closest_point(local_c);
    let local_delta = local_c - local_closest;
    let dist_sq = local_delta.length_squared();
    let r_sum = r_a + r_b;
    if dist_sq > r_sum * r_sum {
        return None;
    }

    let zero_tol = GEOMETRY_EPSILON * r_sum;
    if dist_sq > zero_tol * zero_tol {
        let dist = dist_sq.sqrt();
        let world_normal = pose_b.transform_vector(local_delta / dist);
        let depth = (r_sum - dist).max(0.0);
        let pa = c_a - world_normal * r_a;
        let pb = pose_b.transform_point(local_closest) + world_normal * r_b;
        return Some(RawContact { point: pa.lerp(pb, 0.5), normal: world_normal, depth, canonical_fallback: false });
    }

    let world_normal = if seg_local.a == seg_local.b {
        Vec2::X
    } else {
        canonical_perp(pose_b.transform_vector(seg_local.b - seg_local.a))
    };
    let point = pose_b.transform_point(local_closest);
    Some(RawContact { point, normal: world_normal, depth: r_sum, canonical_fallback: true })
}

fn contact_box_box(obb_a: Obb, obb_b: Obb) -> Option<RawContact> {
    // Recenter around the midpoint so SAT and edge clipping retain full f64 precision at large coordinates.
    let origin = (obb_a.center() + obb_b.center()) * 0.5;
    let rel_a =
        Obb { pose: Pose2::new(obb_a.center() - origin, obb_a.pose.rotation), half_extents: obb_a.half_extents };
    let rel_b =
        Obb { pose: Pose2::new(obb_b.center() - origin, obb_b.pose.rotation), half_extents: obb_b.half_extents };
    let d = rel_a.center() - rel_b.center();

    let axes = [
        (rel_a.axis_x(), true, true),
        (rel_a.axis_y(), true, false),
        (rel_b.axis_x(), false, true),
        (rel_b.axis_y(), false, false),
    ];

    let mut best_overlap = f64::INFINITY;
    let mut best_normal = Vec2::X;
    let mut best_from_a = true;
    let mut best_axis_is_x = true;
    let mut best_tie = false;

    for (axis, from_a, axis_is_x) in axes {
        let ra = rel_a.project_radius(axis);
        let rb = rel_b.project_radius(axis);
        let proj_d = d.dot(axis);
        let overlap = (ra + rb) - proj_d.abs();
        if overlap < 0.0 {
            return None;
        }
        if overlap < best_overlap {
            best_overlap = overlap;
            best_from_a = from_a;
            best_axis_is_x = axis_is_x;
            if proj_d > 0.0 {
                best_normal = axis;
                best_tie = false;
            } else if proj_d < 0.0 {
                best_normal = -axis;
                best_tie = false;
            } else {
                best_normal = canonical_unit_sign(axis);
                best_tie = true;
            }
        }
    }

    let (ref_obb, inc_obb, ref_normal) =
        if best_from_a { (rel_a, rel_b, -best_normal) } else { (rel_b, rel_a, best_normal) };
    let rel_point = box_box_witness_point(ref_obb, inc_obb, ref_normal, best_axis_is_x);
    Some(RawContact {
        point: origin + rel_point,
        normal: best_normal,
        depth: best_overlap,
        canonical_fallback: best_tie,
    })
}

fn box_box_witness_point(ref_obb: Obb, inc_obb: Obb, ref_normal: Vec2, ref_axis_is_x: bool) -> Vec2 {
    let (ref_half_n, ref_half_t, ref_tangent) = if ref_axis_is_x {
        (ref_obb.half_extents.x, ref_obb.half_extents.y, ref_obb.axis_y())
    } else {
        (ref_obb.half_extents.y, ref_obb.half_extents.x, ref_obb.axis_x())
    };
    let ref_center = ref_obb.center() + ref_normal * ref_half_n;

    let inc_ax = inc_obb.axis_x();
    let inc_ay = inc_obb.axis_y();
    let dot_x = inc_ax.dot(ref_normal);
    let dot_y = inc_ay.dot(ref_normal);
    let (inc_face_center, inc_face_t) = if dot_x.abs() >= dot_y.abs() {
        let face_n = if dot_x > 0.0 { -inc_ax } else { inc_ax };
        (inc_obb.center() + face_n * inc_obb.half_extents.x, inc_ay * inc_obb.half_extents.y)
    } else {
        let face_n = if dot_y > 0.0 { -inc_ay } else { inc_ay };
        (inc_obb.center() + face_n * inc_obb.half_extents.y, inc_ax * inc_obb.half_extents.x)
    };

    let inc_edge = Segment2 { a: inc_face_center - inc_face_t, b: inc_face_center + inc_face_t };
    let clipped = clip_segment_to_halfspace(inc_edge, ref_center, ref_tangent, ref_half_t)
        .and_then(|seg| clip_segment_to_halfspace(seg, ref_center, -ref_tangent, ref_half_t));

    let Some(clipped) = clipped else {
        return inc_obb.support(-ref_normal);
    };

    let sep_a = (clipped.a - ref_center).dot(ref_normal);
    let sep_b = (clipped.b - ref_center).dot(ref_normal);
    let (deepest, pen) = if (sep_a - sep_b).abs() <= GEOMETRY_EPSILON {
        (clipped.a.lerp(clipped.b, 0.5), (-0.5 * (sep_a + sep_b)).max(0.0))
    } else if sep_a < sep_b {
        (clipped.a, (-sep_a).max(0.0))
    } else {
        (clipped.b, (-sep_b).max(0.0))
    };
    deepest + ref_normal * (0.5 * pen)
}

fn clip_segment_to_halfspace(seg: Segment2, plane_point: Vec2, plane_normal: Vec2, limit: f64) -> Option<Segment2> {
    let da = (seg.a - plane_point).dot(plane_normal) - limit;
    let db = (seg.b - plane_point).dot(plane_normal) - limit;
    if da <= 0.0 && db <= 0.0 {
        return Some(seg);
    }
    if da > 0.0 && db > 0.0 {
        return None;
    }
    let denom = da - db;
    let t = (da / denom).clamp(0.0, 1.0);
    let mid = seg.point_at(t);
    if da <= 0.0 { Some(Segment2 { a: seg.a, b: mid }) } else { Some(Segment2 { a: mid, b: seg.b }) }
}

/// Transform a segment into an OBB's local space without intermediate world-coordinate cancellation.
fn segment_in_obb_local(seg_local: Segment2, seg_pose: Pose2, obb: Obb) -> Segment2 {
    let rel_origin = obb.to_local_point(seg_pose.translation);
    let rel_rot = obb.pose.rotation.inverse().mul(seg_pose.rotation);
    Segment2 { a: rel_origin + rel_rot.rotate(seg_local.a), b: rel_origin + rel_rot.rotate(seg_local.b) }
}

fn contact_local_segment_box(seg: Segment2, half: Vec2) -> Option<LocalBoxContact> {
    let min_x = seg.a.x.min(seg.b.x);
    let max_x = seg.a.x.max(seg.b.x);
    let push_x_pos = half.x - min_x;
    let push_x_neg = max_x + half.x;
    if push_x_pos < 0.0 || push_x_neg < 0.0 {
        return None;
    }

    let min_y = seg.a.y.min(seg.b.y);
    let max_y = seg.a.y.max(seg.b.y);
    let push_y_pos = half.y - min_y;
    let push_y_neg = max_y + half.y;
    if push_y_pos < 0.0 || push_y_neg < 0.0 {
        return None;
    }

    let (mut best_normal, mut best_depth, mut best_tie) = if push_x_pos < push_x_neg {
        (Vec2::X, push_x_pos, false)
    } else if push_x_neg < push_x_pos {
        (-Vec2::X, push_x_neg, false)
    } else {
        (Vec2::X, push_x_pos, true)
    };

    let (y_normal, y_depth, y_tie) = if push_y_pos < push_y_neg {
        (Vec2::Y, push_y_pos, false)
    } else if push_y_neg < push_y_pos {
        (-Vec2::Y, push_y_neg, false)
    } else {
        (Vec2::Y, push_y_pos, true)
    };
    if y_depth < best_depth {
        best_normal = y_normal;
        best_depth = y_depth;
        best_tie = y_tie;
    }

    let dir = seg.b - seg.a;
    if let Some(axis_n) = dir.perp().try_normalize() {
        let axis = canonical_unit_sign(axis_n);
        let box_radius = half.x * axis.x.abs() + half.y * axis.y.abs();
        let d0 = seg.a.dot(axis);
        let d1 = seg.b.dot(axis);
        let s_min = d0.min(d1);
        let s_max = d0.max(d1);
        let push_pos = box_radius - s_min;
        let push_neg = s_max + box_radius;
        if push_pos < 0.0 || push_neg < 0.0 {
            return None;
        }
        let (n_dir, n_depth, n_tie) = if push_pos < push_neg {
            (axis, push_pos, false)
        } else if push_neg < push_pos {
            (-axis, push_neg, false)
        } else {
            (axis, push_pos, true)
        };
        if n_depth < best_depth {
            best_normal = n_dir;
            best_depth = n_depth;
            best_tie = n_tie;
        }
    }

    let point = clip_segment_to_local_box(seg, half);
    Some(LocalBoxContact { point, normal: best_normal, depth: best_depth, canonical_fallback: best_tie })
}

fn clip_segment_to_local_box(seg: Segment2, half: Vec2) -> Vec2 {
    let d = seg.b - seg.a;
    let mut t_min = 0.0_f64;
    let mut t_max = 1.0_f64;
    for (p, delta, limit) in [(seg.a.x, d.x, half.x), (seg.a.y, d.y, half.y)] {
        if delta == 0.0 {
            continue;
        }
        let inv = 1.0 / delta;
        let t1 = (-limit - p) * inv;
        let t2 = (limit - p) * inv;
        t_min = t_min.max(t1.min(t2));
        t_max = t_max.min(t1.max(t2));
    }
    let t = (0.5 * (t_min + t_max)).clamp(0.0, 1.0);
    seg.point_at(t)
}

fn closest_points_local_segment_box(seg: Segment2, half: Vec2) -> (Vec2, Vec2, f64) {
    let corners = [
        Vec2::new(half.x, half.y),
        Vec2::new(-half.x, half.y),
        Vec2::new(-half.x, -half.y),
        Vec2::new(half.x, -half.y),
    ];
    let mut candidates = [(Vec2::ZERO, Vec2::ZERO, 0.0_f64); 6];

    let clamped_a = seg.a.clamp(-half, half);
    candidates[0] = (seg.a, clamped_a, seg.a.distance_squared(clamped_a));

    let clamped_b = seg.b.clamp(-half, half);
    candidates[1] = (seg.b, clamped_b, seg.b.distance_squared(clamped_b));

    for (i, corner) in corners.into_iter().enumerate() {
        let on_seg = seg.closest_point(corner);
        candidates[i + 2] = (on_seg, corner, on_seg.distance_squared(corner));
    }

    let mut best = candidates[0];
    for candidate in &candidates[1..] {
        if candidate.2 < best.2 {
            best = *candidate;
        }
    }

    let dir = seg.b - seg.a;
    if dir.length_squared() > 0.0 {
        let tol = GEOMETRY_EPSILON * GEOMETRY_EPSILON * (1.0 + best.2);
        let mut lo_proj = f64::INFINITY;
        let mut hi_proj = f64::NEG_INFINITY;
        let mut lo_pair = (best.0, best.1);
        let mut hi_pair = (best.0, best.1);
        for &(p_seg, p_box, d_sq) in &candidates {
            if d_sq <= best.2 + tol {
                let proj = (p_seg - seg.a).dot(dir);
                if proj < lo_proj {
                    lo_proj = proj;
                    lo_pair = (p_seg, p_box);
                }
                if proj > hi_proj {
                    hi_proj = proj;
                    hi_pair = (p_seg, p_box);
                }
            }
        }
        if hi_proj > lo_proj {
            return (lo_pair.0.lerp(hi_pair.0, 0.5), lo_pair.1.lerp(hi_pair.1, 0.5), best.2);
        }
    }

    best
}

fn local_box_boundary_normal(p: Vec2, half: Vec2) -> Vec2 {
    if p.x.abs() >= half.x && p.y.abs() >= half.y {
        return Vec2::new(p.x.signum(), p.y.signum()).try_normalize().unwrap_or(Vec2::X);
    }
    if half.x - p.x.abs() <= half.y - p.y.abs() {
        if p.x < 0.0 { -Vec2::X } else { Vec2::X }
    } else if p.y < 0.0 {
        -Vec2::Y
    } else {
        Vec2::Y
    }
}

fn contact_segment_box(seg_local: Segment2, seg_pose: Pose2, obb: Obb) -> Option<RawContact> {
    let local_seg = segment_in_obb_local(seg_local, seg_pose, obb);
    if let Some(local) = contact_local_segment_box(local_seg, obb.half_extents) {
        let raw_world = obb.to_world_dir(local.normal);
        let world_normal = if local.canonical_fallback { canonical_unit_sign(raw_world) } else { raw_world };
        return Some(RawContact {
            point: obb.to_world_point(local.point),
            normal: world_normal,
            depth: local.depth,
            canonical_fallback: local.canonical_fallback,
        });
    }

    // Consistent grazing snap for zero-thickness segments within GEOMETRY_EPSILON of the box.
    let (p_seg, p_box, dist_sq) = closest_points_local_segment_box(local_seg, obb.half_extents);
    if dist_sq > GEOMETRY_EPSILON * GEOMETRY_EPSILON {
        return None;
    }
    let local_normal =
        (p_seg - p_box).try_normalize().unwrap_or_else(|| local_box_boundary_normal(p_box, obb.half_extents));
    Some(RawContact {
        point: obb.to_world_point(p_seg.lerp(p_box, 0.5)),
        normal: obb.to_world_dir(local_normal),
        depth: 0.0,
        canonical_fallback: false,
    })
}

fn contact_capsule_box(seg_local: Segment2, radius: f64, cap_pose: Pose2, obb: Obb) -> Option<RawContact> {
    let local_seg = segment_in_obb_local(seg_local, cap_pose, obb);

    // If the core segment intersects the box, exact Minkowski offset MTV equals segment-box SAT + radius.
    if let Some(local) = contact_local_segment_box(local_seg, obb.half_extents) {
        let raw_world = obb.to_world_dir(local.normal);
        let world_normal = if local.canonical_fallback { canonical_unit_sign(raw_world) } else { raw_world };
        return Some(RawContact {
            point: obb.to_world_point(local.point),
            normal: world_normal,
            depth: local.depth + radius,
            canonical_fallback: local.canonical_fallback,
        });
    }

    // Core segment is strictly outside the box: exact closest-point separation against capsule radius.
    let (p_seg, p_box, dist_sq) = closest_points_local_segment_box(local_seg, obb.half_extents);
    if dist_sq > radius * radius {
        return None;
    }

    let delta = p_seg - p_box;
    if let Some(local_normal) = delta.try_normalize() {
        let dist = dist_sq.sqrt();
        let world_normal = obb.to_world_dir(local_normal);
        let depth = (radius - dist).max(0.0);
        let pa = obb.to_world_point(p_seg) - world_normal * radius;
        let pb = obb.to_world_point(p_box);
        return Some(RawContact { point: pa.lerp(pb, 0.5), normal: world_normal, depth, canonical_fallback: false });
    }

    let local_normal = local_box_boundary_normal(p_box, obb.half_extents);
    Some(RawContact {
        point: obb.to_world_point(p_box),
        normal: obb.to_world_dir(local_normal),
        depth: radius,
        canonical_fallback: false,
    })
}

/// Express two posed segments in a shared centered frame for precision at large coordinates.
fn centered_segments(a_local: Segment2, pose_a: Pose2, b_local: Segment2, pose_b: Pose2) -> (Vec2, Segment2, Segment2) {
    let origin = (pose_a.translation + pose_b.translation) * 0.5;
    let offset_a = pose_a.translation - origin;
    let offset_b = pose_b.translation - origin;
    let seg_a =
        Segment2 { a: offset_a + pose_a.rotation.rotate(a_local.a), b: offset_a + pose_a.rotation.rotate(a_local.b) };
    let seg_b =
        Segment2 { a: offset_b + pose_b.rotation.rotate(b_local.a), b: offset_b + pose_b.rotation.rotate(b_local.b) };
    (origin, seg_a, seg_b)
}

fn closest_points_segments(seg_a: Segment2, seg_b: Segment2) -> SegmentClosest {
    let da = seg_a.b - seg_a.a;
    let db = seg_b.b - seg_b.a;
    let len_a_sq = da.length_squared();
    let len_b_sq = db.length_squared();

    if len_a_sq == 0.0 && len_b_sq == 0.0 {
        let dist_sq = seg_a.a.distance_squared(seg_b.a);
        return SegmentClosest { point_a: seg_a.a, point_b: seg_b.a, dist_sq, intersects: dist_sq == 0.0 };
    }
    if len_a_sq == 0.0 {
        let pb = seg_b.closest_point(seg_a.a);
        let dist_sq = seg_a.a.distance_squared(pb);
        return SegmentClosest { point_a: seg_a.a, point_b: pb, dist_sq, intersects: dist_sq == 0.0 };
    }
    if len_b_sq == 0.0 {
        let pa = seg_a.closest_point(seg_b.a);
        let dist_sq = pa.distance_squared(seg_b.a);
        return SegmentClosest { point_a: pa, point_b: seg_b.a, dist_sq, intersects: dist_sq == 0.0 };
    }

    let cross = da.perp_dot(db);
    let parallel = cross * cross <= PARALLEL_EPSILON * PARALLEL_EPSILON * len_a_sq * len_b_sq;

    if cross != 0.0 {
        let r = seg_b.a - seg_a.a;
        let s = r.perp_dot(db) / cross;
        let t = r.perp_dot(da) / cross;
        if (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t) {
            let pa = seg_a.point_at(s);
            let pb = seg_b.point_at(t);
            if !parallel || pa.distance_squared(pb) <= GEOMETRY_EPSILON * GEOMETRY_EPSILON {
                let mid = pa.lerp(pb, 0.5);
                return SegmentClosest { point_a: mid, point_b: mid, dist_sq: 0.0, intersects: true };
            }
        }
    }

    let p_b0 = seg_b.closest_point(seg_a.a);
    let p_b1 = seg_b.closest_point(seg_a.b);
    let p_a0 = seg_a.closest_point(seg_b.a);
    let p_a1 = seg_a.closest_point(seg_b.b);

    let candidates = [
        (seg_a.a, p_b0, seg_a.a.distance_squared(p_b0)),
        (seg_a.b, p_b1, seg_a.b.distance_squared(p_b1)),
        (p_a0, seg_b.a, p_a0.distance_squared(seg_b.a)),
        (p_a1, seg_b.b, p_a1.distance_squared(seg_b.b)),
    ];

    let mut best = candidates[0];
    for candidate in &candidates[1..] {
        if candidate.2 < best.2 {
            best = *candidate;
        }
    }

    if parallel {
        let tol = GEOMETRY_EPSILON * GEOMETRY_EPSILON * (1.0 + best.2);
        let mut lo_proj = f64::INFINITY;
        let mut hi_proj = f64::NEG_INFINITY;
        let mut lo_pair = (best.0, best.1);
        let mut hi_pair = (best.0, best.1);
        for &(pa, pb, d_sq) in &candidates {
            if d_sq <= best.2 + tol {
                let proj = (pa - seg_a.a).dot(da);
                if proj < lo_proj {
                    lo_proj = proj;
                    lo_pair = (pa, pb);
                }
                if proj > hi_proj {
                    hi_proj = proj;
                    hi_pair = (pa, pb);
                }
            }
        }
        if hi_proj > lo_proj {
            let mid_a = lo_pair.0.lerp(hi_pair.0, 0.5);
            let mid_b = lo_pair.1.lerp(hi_pair.1, 0.5);
            return SegmentClosest { point_a: mid_a, point_b: mid_b, dist_sq: best.2, intersects: best.2 == 0.0 };
        }
    }

    SegmentClosest { point_a: best.0, point_b: best.1, dist_sq: best.2, intersects: best.2 == 0.0 }
}

/// Exact 2-axis SAT separation for intersecting or touching segments (parallelogram `seg_a - seg_b`).
///
/// Prefers the normal perpendicular to `seg_b` on exact ties, falling back to `Vec2::X` if both
/// segments are degenerate points.
fn segment_segment_sat(seg_a: Segment2, seg_b: Segment2) -> (Vec2, f64, bool) {
    let da = seg_a.b - seg_a.a;
    let db = seg_b.b - seg_b.a;

    let mut has_axis = false;
    let mut best_normal = Vec2::X;
    let mut best_depth = f64::INFINITY;
    let mut best_tie = true;

    for dir in [db, da] {
        let Some(perp) = dir.perp().try_normalize() else {
            continue;
        };
        let axis = canonical_unit_sign(perp);
        let a0 = seg_a.a.dot(axis);
        let a1 = seg_a.b.dot(axis);
        let b0 = seg_b.a.dot(axis);
        let b1 = seg_b.b.dot(axis);
        let a_min = a0.min(a1);
        let a_max = a0.max(a1);
        let b_min = b0.min(b1);
        let b_max = b0.max(b1);
        let push_pos = (b_max - a_min).max(0.0);
        let push_neg = (a_max - b_min).max(0.0);
        let (normal, depth, tie) = if push_pos < push_neg {
            (axis, push_pos, false)
        } else if push_neg < push_pos {
            (-axis, push_neg, false)
        } else {
            (axis, push_pos, true)
        };
        if !has_axis || depth < best_depth {
            has_axis = true;
            best_normal = normal;
            best_depth = depth;
            best_tie = tie;
        }
    }

    if !has_axis {
        return (Vec2::X, 0.0, true);
    }
    (best_normal, best_depth, best_tie)
}

fn contact_capsule_capsule(cap_a: CapsuleSpec, cap_b: CapsuleSpec) -> Option<RawContact> {
    let (origin, seg_a, seg_b) = centered_segments(cap_a.seg, cap_a.pose, cap_b.seg, cap_b.pose);
    let closest = closest_points_segments(seg_a, seg_b);
    let r_sum = cap_a.radius + cap_b.radius;

    if !closest.intersects && closest.dist_sq > r_sum * r_sum {
        return None;
    }

    let zero_tol = GEOMETRY_EPSILON * r_sum;
    if closest.intersects || closest.dist_sq <= zero_tol * zero_tol {
        let (normal, seg_depth, tie) = segment_segment_sat(seg_a, seg_b);
        let point = origin + closest.point_a.lerp(closest.point_b, 0.5);
        return Some(RawContact { point, normal, depth: seg_depth + r_sum, canonical_fallback: tie });
    }

    let dist = closest.dist_sq.sqrt();
    let normal = ((closest.point_a - closest.point_b) / dist).canonical_zero();
    let depth = (r_sum - dist).max(0.0);
    let pa = closest.point_a - normal * cap_a.radius;
    let pb = closest.point_b + normal * cap_b.radius;
    Some(RawContact { point: origin + pa.lerp(pb, 0.5), normal, depth, canonical_fallback: false })
}

fn contact_segment_segment(a_local: Segment2, pose_a: Pose2, b_local: Segment2, pose_b: Pose2) -> Option<RawContact> {
    let (origin, seg_a, seg_b) = centered_segments(a_local, pose_a, b_local, pose_b);
    let closest = closest_points_segments(seg_a, seg_b);
    if !closest.intersects && closest.dist_sq > GEOMETRY_EPSILON * GEOMETRY_EPSILON {
        return None;
    }
    let (normal, depth, tie) = segment_segment_sat(seg_a, seg_b);
    let point = origin + closest.point_a.lerp(closest.point_b, 0.5);
    Some(RawContact { point, normal, depth, canonical_fallback: tie })
}
