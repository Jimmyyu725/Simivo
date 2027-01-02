//! Multi-point deterministic 2D contact manifold generation for rigid-body solving.
//!
//! Public API frozen by P01; implementation and edge-case tests completed by P03.

use crate::math::canonical_f64;
use crate::{Contact, GEOMETRY_EPSILON, PARALLEL_EPSILON, Pose2, Shape, Vec2, narrowphase};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;

/// Minimum spatial separation between distinct active contact points in a manifold (`1e-9`).
const POINT_DEDUP_EPS: f64 = 1e-9;
/// Squared spatial deduplication threshold (`1e-18`).
const POINT_DEDUP_EPS_SQ: f64 = POINT_DEDUP_EPS * POINT_DEDUP_EPS;
/// Maximum `|sin(tilt)|` (`~14.5 deg`) for a capsule core segment to emit a 2-point flat-face manifold.
const CAPSULE_FLAT_SIN_TOL: f64 = 0.25;
/// Alignment tolerance (`|perp_dot| <= 1e-6`) for snapping an exterior capsule contact onto a box face.
const CAPSULE_FACE_ALIGN_EPS: f64 = 1e-6;

/// One contact point inside a 2D [`ContactManifold`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ManifoldPoint {
    /// World-space contact witness point.
    pub point: Vec2,
    /// Non-negative penetration depth along the manifold normal (`>= 0.0`).
    pub depth: f64,
    /// Stable deterministic feature identifier for canonical contact point ordering.
    pub feature_id: u32,
}

/// Deterministic 1-to-2 point 2D contact manifold between shape A and shape B.
///
/// `normal` is always unit-length pointing from `B` toward `A` (concentric fallback [`Vec2::X`]).
/// Active points are stored in `points[0..point_count as usize]` in ascending `feature_id` order.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ContactManifold {
    pub normal: Vec2,
    pub point_count: u8,
    pub points: [ManifoldPoint; 2],
}

impl ContactManifold {
    #[inline]
    pub fn as_slice(&self) -> &[ManifoldPoint] {
        &self.points[..usize::from(self.point_count).min(2)]
    }

    #[inline]
    pub fn max_depth(&self) -> f64 {
        self.as_slice().iter().map(|p| p.depth).fold(0.0_f64, f64::max)
    }

    /// Average world-space contact witness point across active manifold points.
    #[inline]
    pub fn representative_point(&self) -> Vec2 {
        let pts = self.as_slice();
        match pts.len() {
            0 => Vec2::ZERO,
            1 => pts[0].point,
            _ => ((pts[0].point + pts[1].point) * 0.5).canonical_zero(),
        }
    }
}

/// Compute a deterministic 1-to-2 point 2D contact manifold between `a` at `pose_a` and `b` at `pose_b`.
///
/// Uses Sutherland-Hodgman incident-edge clipping for `Box-Box`, `Box-Segment`, `Box-Capsule`,
/// and parallel `Capsule`/`Segment` contacts so stacked boxes and beams rest stably without wobble.
/// Returns `None` when the shapes do not overlap.
pub fn contact_manifold(a: Shape, pose_a: Pose2, b: Shape, pose_b: Pose2) -> Option<ContactManifold> {
    let raw = match (a, b) {
        (Shape::Circle { .. }, _) | (_, Shape::Circle { .. }) => {
            return narrowphase::contact(a, pose_a, b, pose_b).map(manifold_from_contact);
        }
        (Shape::Box { half_extents: ha }, Shape::Box { half_extents: hb }) => {
            manifold_box_box(Obb { pose: pose_a, half_extents: ha }, Obb { pose: pose_b, half_extents: hb })
        }
        (Shape::Segment { a: sa, b: sb }, Shape::Box { half_extents }) => {
            manifold_segment_box(Segment2 { a: sa, b: sb }, pose_a, Obb { pose: pose_b, half_extents })
        }
        (Shape::Box { half_extents }, Shape::Segment { a: sa, b: sb }) => {
            manifold_segment_box(Segment2 { a: sa, b: sb }, pose_b, Obb { pose: pose_a, half_extents })
                .map(RawManifold::flipped)
        }
        (Shape::Capsule { a: ca, b: cb, radius }, Shape::Box { half_extents }) => {
            manifold_capsule_box(Segment2 { a: ca, b: cb }, radius, pose_a, Obb { pose: pose_b, half_extents })
        }
        (Shape::Box { half_extents }, Shape::Capsule { a: ca, b: cb, radius }) => {
            manifold_capsule_box(Segment2 { a: ca, b: cb }, radius, pose_b, Obb { pose: pose_a, half_extents })
                .map(RawManifold::flipped)
        }
        (Shape::Capsule { a: aa, b: ab, radius: r_a }, Shape::Capsule { a: ba, b: bb, radius: r_b }) => {
            let cap_a = CapsuleSpec { seg: Segment2 { a: aa, b: ab }, radius: r_a, pose: pose_a };
            let cap_b = CapsuleSpec { seg: Segment2 { a: ba, b: bb }, radius: r_b, pose: pose_b };
            manifold_capsule_capsule(cap_a, cap_b)
        }
        (Shape::Capsule { a: aa, b: ab, radius: r_a }, Shape::Segment { a: ba, b: bb }) => {
            let cap_a = CapsuleSpec { seg: Segment2 { a: aa, b: ab }, radius: r_a, pose: pose_a };
            let cap_b = CapsuleSpec { seg: Segment2 { a: ba, b: bb }, radius: 0.0, pose: pose_b };
            manifold_capsule_capsule(cap_a, cap_b)
        }
        (Shape::Segment { a: aa, b: ab }, Shape::Capsule { a: ba, b: bb, radius: r_b }) => {
            let cap_a = CapsuleSpec { seg: Segment2 { a: ba, b: bb }, radius: r_b, pose: pose_b };
            let cap_b = CapsuleSpec { seg: Segment2 { a: aa, b: ab }, radius: 0.0, pose: pose_a };
            manifold_capsule_capsule(cap_a, cap_b).map(RawManifold::flipped)
        }
        (Shape::Segment { a: aa, b: ab }, Shape::Segment { a: ba, b: bb }) => {
            manifold_segment_segment(Segment2 { a: aa, b: ab }, pose_a, Segment2 { a: ba, b: bb }, pose_b)
        }
    };
    raw.map(RawManifold::into_manifold)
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
struct CenteredCapsule {
    seg: Segment2,
    radius: f64,
}

#[derive(Clone, Copy, Debug)]
struct ClippedVertex {
    pos: Vec2,
    clip_tag: u8,
}

#[derive(Clone, Copy, Debug)]
struct BoxFace {
    face_idx: u8,
    center: Vec2,
    normal: Vec2,
    tangent: Vec2,
    half_t: f64,
}

#[derive(Clone, Copy, Debug)]
struct BoxAxisCandidate {
    overlap: f64,
    normal_b_to_a: Vec2,
    from_a: bool,
    axis_is_x: bool,
    ref_half_t: f64,
    ref_half_n: f64,
    tie: bool,
}

#[derive(Clone, Copy, Debug)]
enum LocalBoxSatKind {
    BoxFace(u8),
    SegmentNormal,
}

#[derive(Clone, Copy, Debug)]
struct LocalBoxSat {
    kind: LocalBoxSatKind,
    normal: Vec2,
    depth: f64,
    canonical_fallback: bool,
}

#[derive(Clone, Copy, Debug)]
struct LocalSegmentBoxClosest {
    point_seg: Vec2,
    point_box: Vec2,
    dist_sq: f64,
    span: Option<(Vec2, Vec2)>,
}

#[derive(Clone, Copy, Debug)]
struct SegmentClosest {
    point_a: Vec2,
    point_b: Vec2,
    dist_sq: f64,
    intersects: bool,
}

#[derive(Clone, Copy, Debug)]
struct RawManifold {
    normal: Vec2,
    point_count: u8,
    points: [ManifoldPoint; 2],
    canonical_fallback: bool,
}

impl RawManifold {
    #[inline]
    fn single(point: Vec2, normal: Vec2, depth: f64, feature_id: u32, canonical_fallback: bool) -> Self {
        let p = ManifoldPoint { point: point.canonical_zero(), depth: canonical_f64(depth.max(0.0)), feature_id };
        Self { normal, point_count: 1, points: [p, ManifoldPoint::default()], canonical_fallback }
    }

    #[inline]
    fn from_pair(first: ManifoldPoint, second: ManifoldPoint, normal: Vec2, canonical_fallback: bool) -> Self {
        let p0 = ManifoldPoint {
            point: first.point.canonical_zero(),
            depth: canonical_f64(first.depth.max(0.0)),
            feature_id: first.feature_id,
        };
        let p1 = ManifoldPoint {
            point: second.point.canonical_zero(),
            depth: canonical_f64(second.depth.max(0.0)),
            feature_id: second.feature_id,
        };
        if p0.point.distance_squared(p1.point) <= POINT_DEDUP_EPS_SQ || p0.feature_id == p1.feature_id {
            let keep = keep_deeper_point(p0, p1);
            return Self { normal, point_count: 1, points: [keep, ManifoldPoint::default()], canonical_fallback };
        }
        let ordered = if p0.feature_id < p1.feature_id { [p0, p1] } else { [p1, p0] };
        Self { normal, point_count: 2, points: ordered, canonical_fallback }
    }

    #[inline]
    fn flipped(self) -> Self {
        let normal = if self.canonical_fallback { self.normal } else { -self.normal };
        Self { normal, point_count: self.point_count, points: self.points, canonical_fallback: self.canonical_fallback }
    }

    #[inline]
    fn into_manifold(self) -> ContactManifold {
        let unit_normal = self.normal.try_normalize().unwrap_or(Vec2::X).canonical_zero();
        ContactManifold { normal: unit_normal, point_count: self.point_count, points: self.points }
    }
}

#[inline]
const fn encode_feature_id(ref_face_idx: u8, inc_face_idx: u8, clip_vertex_idx: u8) -> u32 {
    ((ref_face_idx as u32) << 8) | ((inc_face_idx as u32) << 4) | (clip_vertex_idx as u32)
}

#[inline]
fn keep_deeper_point(p0: ManifoldPoint, p1: ManifoldPoint) -> ManifoldPoint {
    match p0.depth.total_cmp(&p1.depth) {
        Ordering::Greater => p0,
        Ordering::Less => p1,
        Ordering::Equal => {
            if p0.feature_id <= p1.feature_id {
                p0
            } else {
                p1
            }
        }
    }
}

#[inline]
fn manifold_from_contact(c: Contact) -> ContactManifold {
    RawManifold::single(c.point, c.normal, c.depth, 0, false).into_manifold()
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

#[inline]
fn cmp_pose_canonical(a: Pose2, b: Pose2) -> Ordering {
    canonical_f64(a.translation.x)
        .total_cmp(&canonical_f64(b.translation.x))
        .then_with(|| canonical_f64(a.translation.y).total_cmp(&canonical_f64(b.translation.y)))
        .then_with(|| canonical_f64(a.rotation.cos()).total_cmp(&canonical_f64(b.rotation.cos())))
        .then_with(|| canonical_f64(a.rotation.sin()).total_cmp(&canonical_f64(b.rotation.sin())))
}

/// Clip segment `[v0, v1]` against halfspace `(p - plane_point) . plane_normal <= limit`.
fn clip_edge_to_halfspace(
    v0: ClippedVertex,
    v1: ClippedVertex,
    plane_point: Vec2,
    plane_normal: Vec2,
    limit: f64,
    clip_tag: u8,
) -> Option<[ClippedVertex; 2]> {
    let d0 = (v0.pos - plane_point).dot(plane_normal) - limit;
    let d1 = (v1.pos - plane_point).dot(plane_normal) - limit;
    if d0 <= GEOMETRY_EPSILON && d1 <= GEOMETRY_EPSILON {
        return Some([v0, v1]);
    }
    if d0 > GEOMETRY_EPSILON && d1 > GEOMETRY_EPSILON {
        return None;
    }
    let denom = d0 - d1;
    let t = if denom == 0.0 { 0.5 } else { (d0 / denom).clamp(0.0, 1.0) };
    let clipped = ClippedVertex { pos: v0.pos.lerp(v1.pos, t), clip_tag };
    if d0 <= GEOMETRY_EPSILON { Some([v0, clipped]) } else { Some([clipped, v1]) }
}

/// 2D Sutherland-Hodgman clipping against the two side planes `|(p - center) . tangent| <= half_t`.
fn clip_edge_to_slab(
    v0: ClippedVertex,
    v1: ClippedVertex,
    center: Vec2,
    tangent: Vec2,
    half_t: f64,
) -> Option<[ClippedVertex; 2]> {
    let [a0, a1] = clip_edge_to_halfspace(v0, v1, center, tangent, half_t, 2)?;
    clip_edge_to_halfspace(a0, a1, center, -tangent, half_t, 3)
}

fn box_face_for_normal(obb: Obb, outward_normal: Vec2, axis_is_x: bool) -> BoxFace {
    let ax = obb.axis_x();
    let ay = obb.axis_y();
    if axis_is_x {
        if outward_normal.dot(ax) >= 0.0 {
            BoxFace {
                face_idx: 0,
                center: obb.center() + ax * obb.half_extents.x,
                normal: ax,
                tangent: ay,
                half_t: obb.half_extents.y,
            }
        } else {
            BoxFace {
                face_idx: 1,
                center: obb.center() - ax * obb.half_extents.x,
                normal: -ax,
                tangent: -ay,
                half_t: obb.half_extents.y,
            }
        }
    } else if outward_normal.dot(ay) >= 0.0 {
        BoxFace {
            face_idx: 2,
            center: obb.center() + ay * obb.half_extents.y,
            normal: ay,
            tangent: -ax,
            half_t: obb.half_extents.x,
        }
    } else {
        BoxFace {
            face_idx: 3,
            center: obb.center() - ay * obb.half_extents.y,
            normal: -ay,
            tangent: ax,
            half_t: obb.half_extents.x,
        }
    }
}

fn local_box_face(half: Vec2, face_idx: u8) -> BoxFace {
    match face_idx {
        0 => BoxFace { face_idx: 0, center: Vec2::new(half.x, 0.0), normal: Vec2::X, tangent: Vec2::Y, half_t: half.y },
        1 => BoxFace {
            face_idx: 1,
            center: Vec2::new(-half.x, 0.0),
            normal: -Vec2::X,
            tangent: -Vec2::Y,
            half_t: half.y,
        },
        2 => {
            BoxFace { face_idx: 2, center: Vec2::new(0.0, half.y), normal: Vec2::Y, tangent: -Vec2::X, half_t: half.x }
        }
        _ => {
            BoxFace { face_idx: 3, center: Vec2::new(0.0, -half.y), normal: -Vec2::Y, tangent: Vec2::X, half_t: half.x }
        }
    }
}

fn box_incident_face(inc_obb: Obb, ref_normal: Vec2) -> (u8, ClippedVertex, ClippedVertex) {
    let ax = inc_obb.axis_x();
    let ay = inc_obb.axis_y();
    let dot_x = ax.dot(ref_normal);
    let dot_y = ay.dot(ref_normal);
    let face = if dot_x.abs() >= dot_y.abs() {
        box_face_for_normal(inc_obb, if dot_x < 0.0 { ax } else { -ax }, true)
    } else {
        box_face_for_normal(inc_obb, if dot_y < 0.0 { ay } else { -ay }, false)
    };
    let span = face.tangent * face.half_t;
    let v0 = ClippedVertex { pos: face.center - span, clip_tag: 0 };
    let v1 = ClippedVertex { pos: face.center + span, clip_tag: 1 };
    (face.face_idx, v0, v1)
}

fn eval_box_sat_axis(
    rel_a: Obb,
    rel_b: Obb,
    d: Vec2,
    axis: Vec2,
    from_a: bool,
    axis_is_x: bool,
) -> Option<BoxAxisCandidate> {
    let ra = rel_a.project_radius(axis);
    let rb = rel_b.project_radius(axis);
    let proj_d = d.dot(axis);
    let overlap = (ra + rb) - proj_d.abs();
    if overlap < 0.0 {
        return None;
    }
    let (normal_b_to_a, tie) = if proj_d > 0.0 {
        (axis, false)
    } else if proj_d < 0.0 {
        (-axis, false)
    } else {
        (canonical_unit_sign(axis), true)
    };
    let owner = if from_a { rel_a } else { rel_b };
    let (ref_half_n, ref_half_t) = if axis_is_x {
        (owner.half_extents.x, owner.half_extents.y)
    } else {
        (owner.half_extents.y, owner.half_extents.x)
    };
    Some(BoxAxisCandidate { overlap, normal_b_to_a, from_a, axis_is_x, ref_half_t, ref_half_n, tie })
}

/// Symmetrically choose the winning reference face between A's best SAT axis and B's best SAT axis.
///
/// Within `GEOMETRY_EPSILON` ties (such as flat stacked boxes), prefers the wider reference face
/// (e.g. a floor beneath a resting box) and then a canonical pose ordering so `(A, B)` and `(B, A)`
/// always select the exact same physical reference face.
fn select_box_reference_axis(
    best_a: BoxAxisCandidate,
    best_b: BoxAxisCandidate,
    pose_a: Pose2,
    pose_b: Pose2,
) -> BoxAxisCandidate {
    let min_overlap = best_a.overlap.min(best_b.overlap);
    let tie_tol = GEOMETRY_EPSILON * (1.0 + min_overlap);
    if best_a.overlap + tie_tol < best_b.overlap {
        return best_a;
    }
    if best_b.overlap + tie_tol < best_a.overlap {
        return best_b;
    }
    if best_a.ref_half_t > best_b.ref_half_t + GEOMETRY_EPSILON {
        return best_a;
    }
    if best_b.ref_half_t > best_a.ref_half_t + GEOMETRY_EPSILON {
        return best_b;
    }
    if best_a.ref_half_n > best_b.ref_half_n + GEOMETRY_EPSILON {
        return best_a;
    }
    if best_b.ref_half_n > best_a.ref_half_n + GEOMETRY_EPSILON {
        return best_b;
    }
    if cmp_pose_canonical(pose_a, pose_b) != Ordering::Less { best_a } else { best_b }
}

fn manifold_box_box(obb_a: Obb, obb_b: Obb) -> Option<RawManifold> {
    // Recenter around the midpoint so SAT and clipping preserve full f64 precision at large coordinates.
    let origin = (obb_a.center() + obb_b.center()) * 0.5;
    let rel_a =
        Obb { pose: Pose2::new(obb_a.center() - origin, obb_a.pose.rotation), half_extents: obb_a.half_extents };
    let rel_b =
        Obb { pose: Pose2::new(obb_b.center() - origin, obb_b.pose.rotation), half_extents: obb_b.half_extents };
    let d = rel_a.center() - rel_b.center();

    let a_x = eval_box_sat_axis(rel_a, rel_b, d, rel_a.axis_x(), true, true)?;
    let a_y = eval_box_sat_axis(rel_a, rel_b, d, rel_a.axis_y(), true, false)?;
    let b_x = eval_box_sat_axis(rel_a, rel_b, d, rel_b.axis_x(), false, true)?;
    let b_y = eval_box_sat_axis(rel_a, rel_b, d, rel_b.axis_y(), false, false)?;

    let best_a = if a_y.overlap < a_x.overlap { a_y } else { a_x };
    let best_b = if b_y.overlap < b_x.overlap { b_y } else { b_x };
    let best = select_box_reference_axis(best_a, best_b, obb_a.pose, obb_b.pose);

    let (ref_obb, inc_obb, ref_normal, ref_owner_offset) =
        if best.from_a { (rel_a, rel_b, -best.normal_b_to_a, 0_u8) } else { (rel_b, rel_a, best.normal_b_to_a, 4_u8) };
    let ref_face = box_face_for_normal(ref_obb, ref_normal, best.axis_is_x);
    let (inc_face_idx, inc_v0, inc_v1) = box_incident_face(inc_obb, ref_face.normal);
    let ref_face_code = ref_owner_offset + ref_face.face_idx;

    let clipped = clip_edge_to_slab(inc_v0, inc_v1, ref_face.center, ref_face.tangent, ref_face.half_t);
    let mut kept = [ManifoldPoint::default(); 2];
    let mut count = 0_usize;

    if let Some([c0, c1]) = clipped {
        for vertex in [c0, c1] {
            let sep = (vertex.pos - ref_face.center).dot(ref_face.normal);
            if sep <= GEOMETRY_EPSILON {
                let depth = canonical_f64((-sep).max(0.0));
                let world_pt = origin + vertex.pos + ref_face.normal * (0.5 * depth);
                kept[count] = ManifoldPoint {
                    point: world_pt.canonical_zero(),
                    depth,
                    feature_id: encode_feature_id(ref_face_code, inc_face_idx, vertex.clip_tag),
                };
                count += 1;
            }
        }
    }

    match count {
        2 => Some(RawManifold::from_pair(kept[0], kept[1], best.normal_b_to_a, best.tie)),
        1 => Some(RawManifold::single(kept[0].point, best.normal_b_to_a, kept[0].depth, kept[0].feature_id, best.tie)),
        _ => {
            let fallback_rel = inc_obb.support(-ref_face.normal) + ref_face.normal * (0.5 * best.overlap);
            Some(RawManifold::single(
                origin + fallback_rel,
                best.normal_b_to_a,
                best.overlap,
                encode_feature_id(ref_face_code, inc_face_idx, 0),
                best.tie,
            ))
        }
    }
}

/// Transform a segment into an OBB's local space without intermediate world-coordinate cancellation.
fn segment_in_obb_local(seg_local: Segment2, seg_pose: Pose2, obb: Obb) -> Segment2 {
    let rel_origin = obb.to_local_point(seg_pose.translation);
    let rel_rot = obb.pose.rotation.inverse().mul(seg_pose.rotation);
    Segment2 { a: rel_origin + rel_rot.rotate(seg_local.a), b: rel_origin + rel_rot.rotate(seg_local.b) }
}

fn local_segment_box_sat(seg: Segment2, half: Vec2) -> Option<LocalBoxSat> {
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

    let mut best = if push_x_pos < push_x_neg {
        LocalBoxSat { kind: LocalBoxSatKind::BoxFace(0), normal: Vec2::X, depth: push_x_pos, canonical_fallback: false }
    } else if push_x_neg < push_x_pos {
        LocalBoxSat {
            kind: LocalBoxSatKind::BoxFace(1),
            normal: -Vec2::X,
            depth: push_x_neg,
            canonical_fallback: false,
        }
    } else {
        LocalBoxSat { kind: LocalBoxSatKind::BoxFace(0), normal: Vec2::X, depth: push_x_pos, canonical_fallback: true }
    };

    let y_cand = if push_y_pos < push_y_neg {
        LocalBoxSat { kind: LocalBoxSatKind::BoxFace(2), normal: Vec2::Y, depth: push_y_pos, canonical_fallback: false }
    } else if push_y_neg < push_y_pos {
        LocalBoxSat {
            kind: LocalBoxSatKind::BoxFace(3),
            normal: -Vec2::Y,
            depth: push_y_neg,
            canonical_fallback: false,
        }
    } else {
        LocalBoxSat { kind: LocalBoxSatKind::BoxFace(2), normal: Vec2::Y, depth: push_y_pos, canonical_fallback: true }
    };
    if y_cand.depth < best.depth {
        best = y_cand;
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
        let n_cand = if push_pos < push_neg {
            LocalBoxSat {
                kind: LocalBoxSatKind::SegmentNormal,
                normal: axis,
                depth: push_pos,
                canonical_fallback: false,
            }
        } else if push_neg < push_pos {
            LocalBoxSat {
                kind: LocalBoxSatKind::SegmentNormal,
                normal: -axis,
                depth: push_neg,
                canonical_fallback: false,
            }
        } else {
            LocalBoxSat {
                kind: LocalBoxSatKind::SegmentNormal,
                normal: axis,
                depth: push_pos,
                canonical_fallback: true,
            }
        };
        if n_cand.depth < best.depth {
            best = n_cand;
        }
    }

    Some(best)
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

fn closest_points_local_segment_box(seg: Segment2, half: Vec2) -> LocalSegmentBoxClosest {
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
    if let Some(unit_dir) = dir.try_normalize() {
        let canon_dir = canonical_unit_sign(unit_dir);
        let tol = GEOMETRY_EPSILON * GEOMETRY_EPSILON * (1.0 + best.2);
        let mut lo_proj = f64::INFINITY;
        let mut hi_proj = f64::NEG_INFINITY;
        let mut lo_pair = (best.0, best.1);
        let mut hi_pair = (best.0, best.1);
        for &(p_seg, p_box, d_sq) in &candidates {
            if d_sq <= best.2 + tol {
                let proj = p_seg.dot(canon_dir);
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
            let lo_mid = lo_pair.0.lerp(lo_pair.1, 0.5);
            let hi_mid = hi_pair.0.lerp(hi_pair.1, 0.5);
            return LocalSegmentBoxClosest {
                point_seg: lo_pair.0.lerp(hi_pair.0, 0.5),
                point_box: lo_pair.1.lerp(hi_pair.1, 0.5),
                dist_sq: best.2,
                span: Some((lo_mid, hi_mid)),
            };
        }
    }

    LocalSegmentBoxClosest { point_seg: best.0, point_box: best.1, dist_sq: best.2, span: None }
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

/// Build a 1-to-2 point clipped manifold for a core segment (radius `0` for `Segment`, `> 0` for `Capsule`)
/// that intersects or touches `obb` according to `sat`.
fn build_local_segment_box_sat_manifold(
    local_seg: Segment2,
    radius: f64,
    obb: Obb,
    sat: LocalBoxSat,
    is_capsule: bool,
) -> RawManifold {
    let raw_world = obb.to_world_dir(sat.normal);
    let flip_local = sat.canonical_fallback && (raw_world.x < 0.0 || (raw_world.x == 0.0 && raw_world.y < 0.0));
    let world_normal = if flip_local { -raw_world } else { raw_world };
    let local_normal = if flip_local { -sat.normal } else { sat.normal };

    let seg_vec = local_seg.b - local_seg.a;
    let seg_len = seg_vec.length();
    if seg_len == 0.0 {
        return RawManifold::single(
            obb.to_world_point(local_seg.a),
            world_normal,
            sat.depth + radius,
            0,
            sat.canonical_fallback,
        );
    }
    let seg_dir = seg_vec / seg_len;

    match sat.kind {
        LocalBoxSatKind::BoxFace(base_face_idx) => {
            let face_idx = if flip_local { base_face_idx ^ 1 } else { base_face_idx };
            let face = local_box_face(obb.half_extents, face_idx);
            let v0 = ClippedVertex { pos: local_seg.a, clip_tag: 0 };
            let v1 = ClippedVertex { pos: local_seg.b, clip_tag: 1 };
            let mut kept = [ManifoldPoint::default(); 2];
            let mut kept_local = [Vec2::ZERO; 2];
            let mut count = 0_usize;

            if let Some([c0, c1]) = clip_edge_to_slab(v0, v1, face.center, face.tangent, face.half_t) {
                for vertex in [c0, c1] {
                    let sep = (vertex.pos - face.center).dot(face.normal);
                    if sep <= radius + GEOMETRY_EPSILON {
                        let depth = canonical_f64((radius - sep).max(0.0));
                        let local_witness = vertex.pos - face.normal * (0.5 * (radius + sep));
                        kept[count] = ManifoldPoint {
                            point: obb.to_world_point(local_witness).canonical_zero(),
                            depth,
                            feature_id: encode_feature_id(face_idx, 0, vertex.clip_tag),
                        };
                        kept_local[count] = vertex.pos;
                        count += 1;
                    }
                }
            }

            if count == 2 {
                let tangent_span = (kept_local[1] - kept_local[0]).dot(face.tangent).abs();
                let steep_capsule = is_capsule && seg_dir.dot(face.normal).abs() > CAPSULE_FLAT_SIN_TOL;
                if tangent_span <= POINT_DEDUP_EPS || steep_capsule {
                    let keep = keep_deeper_point(kept[0], kept[1]);
                    return RawManifold::single(
                        keep.point,
                        world_normal,
                        keep.depth,
                        keep.feature_id,
                        sat.canonical_fallback,
                    );
                }
                return RawManifold::from_pair(kept[0], kept[1], world_normal, sat.canonical_fallback);
            }
            if count == 1 {
                return RawManifold::single(
                    kept[0].point,
                    world_normal,
                    kept[0].depth,
                    kept[0].feature_id,
                    sat.canonical_fallback,
                );
            }
            let fallback_local = clip_segment_to_local_box(local_seg, obb.half_extents);
            RawManifold::single(
                obb.to_world_point(fallback_local),
                world_normal,
                sat.depth + radius,
                encode_feature_id(face_idx, 0, 0),
                sat.canonical_fallback,
            )
        }
        LocalBoxSatKind::SegmentNormal => {
            let seg_ref_normal = -local_normal;
            let seg_mid = local_seg.a.lerp(local_seg.b, 0.5);
            let seg_half_len = 0.5 * seg_len;
            let local_obb = Obb { pose: Pose2::IDENTITY, half_extents: obb.half_extents };
            let (inc_face_idx, inc_v0, inc_v1) = box_incident_face(local_obb, seg_ref_normal);
            let mut kept = [ManifoldPoint::default(); 2];
            let mut kept_local = [Vec2::ZERO; 2];
            let mut count = 0_usize;

            if let Some([c0, c1]) = clip_edge_to_slab(inc_v0, inc_v1, seg_mid, seg_dir, seg_half_len) {
                for vertex in [c0, c1] {
                    let sep = (vertex.pos - seg_mid).dot(seg_ref_normal);
                    if sep <= radius + GEOMETRY_EPSILON {
                        let depth = canonical_f64((radius - sep).max(0.0));
                        let local_witness = vertex.pos + seg_ref_normal * (0.5 * depth);
                        kept[count] = ManifoldPoint {
                            point: obb.to_world_point(local_witness).canonical_zero(),
                            depth,
                            feature_id: encode_feature_id(4, inc_face_idx, vertex.clip_tag),
                        };
                        kept_local[count] = vertex.pos;
                        count += 1;
                    }
                }
            }

            if count == 2 {
                let tangent_span = (kept_local[1] - kept_local[0]).dot(seg_dir).abs();
                let inc_edge = inc_v1.pos - inc_v0.pos;
                let inc_sin_tilt = inc_edge.try_normalize().map_or(1.0, |inc_dir| inc_dir.dot(seg_ref_normal).abs());
                let steep_capsule = is_capsule && inc_sin_tilt > CAPSULE_FLAT_SIN_TOL;
                if tangent_span <= POINT_DEDUP_EPS || steep_capsule {
                    let keep = keep_deeper_point(kept[0], kept[1]);
                    return RawManifold::single(
                        keep.point,
                        world_normal,
                        keep.depth,
                        keep.feature_id,
                        sat.canonical_fallback,
                    );
                }
                return RawManifold::from_pair(kept[0], kept[1], world_normal, sat.canonical_fallback);
            }
            if count == 1 {
                return RawManifold::single(
                    kept[0].point,
                    world_normal,
                    kept[0].depth,
                    kept[0].feature_id,
                    sat.canonical_fallback,
                );
            }
            let fallback_local = clip_segment_to_local_box(local_seg, obb.half_extents);
            RawManifold::single(
                obb.to_world_point(fallback_local),
                world_normal,
                sat.depth + radius,
                encode_feature_id(4, inc_face_idx, 0),
                sat.canonical_fallback,
            )
        }
    }
}

fn manifold_segment_box(seg_local: Segment2, seg_pose: Pose2, obb: Obb) -> Option<RawManifold> {
    let local_seg = segment_in_obb_local(seg_local, seg_pose, obb);
    if let Some(sat) = local_segment_box_sat(local_seg, obb.half_extents) {
        return Some(build_local_segment_box_sat_manifold(local_seg, 0.0, obb, sat, false));
    }

    // Grazing snap for zero-thickness segments within GEOMETRY_EPSILON of the box.
    let closest = closest_points_local_segment_box(local_seg, obb.half_extents);
    if closest.dist_sq > GEOMETRY_EPSILON * GEOMETRY_EPSILON {
        return None;
    }
    let local_normal = (closest.point_seg - closest.point_box)
        .try_normalize()
        .unwrap_or_else(|| local_box_boundary_normal(closest.point_box, obb.half_extents));
    let world_normal = obb.to_world_dir(local_normal);
    if let Some((lo_mid, hi_mid)) = closest.span
        && lo_mid.distance_squared(hi_mid) > POINT_DEDUP_EPS_SQ
    {
        let pt0 = ManifoldPoint { point: obb.to_world_point(lo_mid), depth: 0.0, feature_id: 0 };
        let pt1 = ManifoldPoint { point: obb.to_world_point(hi_mid), depth: 0.0, feature_id: 1 };
        return Some(RawManifold::from_pair(pt0, pt1, world_normal, false));
    }
    let point = obb.to_world_point(closest.point_seg.lerp(closest.point_box, 0.5));
    Some(RawManifold::single(point, world_normal, 0.0, 0, false))
}

fn manifold_capsule_box(seg_local: Segment2, radius: f64, cap_pose: Pose2, obb: Obb) -> Option<RawManifold> {
    let local_seg = segment_in_obb_local(seg_local, cap_pose, obb);
    if let Some(sat) = local_segment_box_sat(local_seg, obb.half_extents) {
        return Some(build_local_segment_box_sat_manifold(local_seg, radius, obb, sat, true));
    }

    let closest = closest_points_local_segment_box(local_seg, obb.half_extents);
    if closest.dist_sq > radius * radius {
        return None;
    }

    let delta = closest.point_seg - closest.point_box;
    let (local_normal, depth, single_point) = if let Some(ln) = delta.try_normalize() {
        let dist = closest.dist_sq.sqrt();
        let wn = obb.to_world_dir(ln);
        let d = (radius - dist).max(0.0);
        let pa = obb.to_world_point(closest.point_seg) - wn * radius;
        let pb = obb.to_world_point(closest.point_box);
        (ln, d, pa.lerp(pb, 0.5))
    } else {
        let ln = local_box_boundary_normal(closest.point_box, obb.half_extents);
        (ln, radius, obb.to_world_point(closest.point_box))
    };

    if let Some(seg_dir) = (local_seg.b - local_seg.a).try_normalize() {
        let face_idx = if local_normal.x.abs() >= local_normal.y.abs() {
            if local_normal.x >= 0.0 { 0 } else { 1 }
        } else if local_normal.y >= 0.0 {
            2
        } else {
            3
        };
        let face = local_box_face(obb.half_extents, face_idx);
        let face_aligned = local_normal.perp_dot(face.normal).abs() <= CAPSULE_FACE_ALIGN_EPS;
        let flat_enough = seg_dir.dot(face.normal).abs() <= CAPSULE_FLAT_SIN_TOL;

        if face_aligned && flat_enough {
            let v0 = ClippedVertex { pos: local_seg.a, clip_tag: 0 };
            let v1 = ClippedVertex { pos: local_seg.b, clip_tag: 1 };
            if let Some([c0, c1]) = clip_edge_to_slab(v0, v1, face.center, face.tangent, face.half_t) {
                let sep0 = (c0.pos - face.center).dot(face.normal);
                let sep1 = (c1.pos - face.center).dot(face.normal);
                let tangent_span = (c1.pos - c0.pos).dot(face.tangent).abs();
                if sep0 <= radius + GEOMETRY_EPSILON
                    && sep1 <= radius + GEOMETRY_EPSILON
                    && tangent_span > POINT_DEDUP_EPS
                {
                    let d0 = canonical_f64((radius - sep0).max(0.0));
                    let d1 = canonical_f64((radius - sep1).max(0.0));
                    let w0 = obb.to_world_point(c0.pos - face.normal * (0.5 * (radius + sep0)));
                    let w1 = obb.to_world_point(c1.pos - face.normal * (0.5 * (radius + sep1)));
                    let pt0 =
                        ManifoldPoint { point: w0, depth: d0, feature_id: encode_feature_id(face_idx, 0, c0.clip_tag) };
                    let pt1 =
                        ManifoldPoint { point: w1, depth: d1, feature_id: encode_feature_id(face_idx, 0, c1.clip_tag) };
                    return Some(RawManifold::from_pair(pt0, pt1, obb.to_world_dir(face.normal), false));
                }
            }
        }
    }

    Some(RawManifold::single(single_point, obb.to_world_dir(local_normal), depth, 0, false))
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

/// Symmetric canonical direction for two parallel non-degenerate segments.
fn canonical_parallel_dir(seg_a: Segment2, seg_b: Segment2) -> Vec2 {
    let da = seg_a.b - seg_a.a;
    let db = seg_b.b - seg_b.a;
    let ua = canonical_unit_sign(da / da.length());
    let ub = canonical_unit_sign(db / db.length());
    (ua + ub).try_normalize().unwrap_or(ua)
}

fn parallel_capsule_manifold(origin: Vec2, a: CenteredCapsule, b: CenteredCapsule) -> Option<RawManifold> {
    let dir = canonical_parallel_dir(a.seg, b.seg);
    let a0 = a.seg.a.dot(dir);
    let a1 = a.seg.b.dot(dir);
    let b0 = b.seg.a.dot(dir);
    let b1 = b.seg.b.dot(dir);
    let lo = a0.min(a1).max(b0.min(b1));
    let hi = a0.max(a1).min(b0.max(b1));
    if hi - lo <= POINT_DEDUP_EPS {
        return None;
    }

    let pa_lo = a.seg.point_at(((lo - a0) / (a1 - a0)).clamp(0.0, 1.0));
    let pb_lo = b.seg.point_at(((lo - b0) / (b1 - b0)).clamp(0.0, 1.0));
    let pa_hi = a.seg.point_at(((hi - a0) / (a1 - a0)).clamp(0.0, 1.0));
    let pb_hi = b.seg.point_at(((hi - b0) / (b1 - b0)).clamp(0.0, 1.0));

    let perp = canonical_perp(dir);
    let signed_gap = 0.5 * ((pa_lo - pb_lo).dot(perp) + (pa_hi - pb_hi).dot(perp));
    let r_sum = a.radius + b.radius;
    let zero_tol = GEOMETRY_EPSILON * r_sum;

    if signed_gap.abs() <= zero_tol {
        let pt0 = ManifoldPoint { point: origin + pa_lo.lerp(pb_lo, 0.5), depth: r_sum, feature_id: 0 };
        let pt1 = ManifoldPoint { point: origin + pa_hi.lerp(pb_hi, 0.5), depth: r_sum, feature_id: 1 };
        return Some(RawManifold::from_pair(pt0, pt1, perp, true));
    }

    let normal = if signed_gap > 0.0 { perp } else { -perp };
    let gap_lo = (pa_lo - pb_lo).dot(normal).abs();
    let gap_hi = (pa_hi - pb_hi).dot(normal).abs();
    let depth_lo = (r_sum - gap_lo).max(0.0);
    let depth_hi = (r_sum - gap_hi).max(0.0);
    let w_lo = origin + (pa_lo - normal * a.radius).lerp(pb_lo + normal * b.radius, 0.5);
    let w_hi = origin + (pa_hi - normal * a.radius).lerp(pb_hi + normal * b.radius, 0.5);
    let pt0 = ManifoldPoint { point: w_lo, depth: depth_lo, feature_id: 0 };
    let pt1 = ManifoldPoint { point: w_hi, depth: depth_hi, feature_id: 1 };
    Some(RawManifold::from_pair(pt0, pt1, normal, false))
}

fn tilted_capsule_manifold(origin: Vec2, a: CenteredCapsule, b: CenteredCapsule, normal: Vec2) -> Option<RawManifold> {
    let da = a.seg.b - a.seg.a;
    let db = b.seg.b - b.seg.a;
    let len_a = da.length();
    let len_b = db.length();
    let dir_a = da / len_a;
    let dir_b = db / len_b;
    let perp_a = normal.dot(dir_a).abs() <= GEOMETRY_EPSILON;
    let perp_b = normal.dot(dir_b).abs() <= GEOMETRY_EPSILON;
    if perp_a == perp_b {
        return None;
    }

    let r_sum = a.radius + b.radius;
    if perp_b {
        if normal.dot(dir_a).abs() > CAPSULE_FLAT_SIN_TOL {
            return None;
        }
        let ref_mid = b.seg.a.lerp(b.seg.b, 0.5);
        let [c0, c1] = clip_edge_to_slab(
            ClippedVertex { pos: a.seg.a, clip_tag: 0 },
            ClippedVertex { pos: a.seg.b, clip_tag: 1 },
            ref_mid,
            dir_b,
            0.5 * len_b,
        )?;
        let sep0 = (c0.pos - b.seg.a).dot(normal);
        let sep1 = (c1.pos - b.seg.a).dot(normal);
        let tangent_span = (c1.pos - c0.pos).dot(dir_b).abs();
        if sep0 > r_sum + GEOMETRY_EPSILON || sep1 > r_sum + GEOMETRY_EPSILON || tangent_span <= POINT_DEDUP_EPS {
            return None;
        }
        let canon = canonical_unit_sign(dir_b);
        let ((lo_pos, lo_sep), (hi_pos, hi_sep)) = if c0.pos.dot(canon) <= c1.pos.dot(canon) {
            ((c0.pos, sep0), (c1.pos, sep1))
        } else {
            ((c1.pos, sep1), (c0.pos, sep0))
        };
        let w0 = origin + lo_pos + normal * (0.5 * (b.radius - a.radius - lo_sep));
        let w1 = origin + hi_pos + normal * (0.5 * (b.radius - a.radius - hi_sep));
        let pt0 = ManifoldPoint { point: w0, depth: (r_sum - lo_sep).max(0.0), feature_id: 0 };
        let pt1 = ManifoldPoint { point: w1, depth: (r_sum - hi_sep).max(0.0), feature_id: 1 };
        return Some(RawManifold::from_pair(pt0, pt1, normal, false));
    }

    if normal.dot(dir_b).abs() > CAPSULE_FLAT_SIN_TOL {
        return None;
    }
    let ref_mid = a.seg.a.lerp(a.seg.b, 0.5);
    let [c0, c1] = clip_edge_to_slab(
        ClippedVertex { pos: b.seg.a, clip_tag: 0 },
        ClippedVertex { pos: b.seg.b, clip_tag: 1 },
        ref_mid,
        dir_a,
        0.5 * len_a,
    )?;
    let sep0 = (a.seg.a - c0.pos).dot(normal);
    let sep1 = (a.seg.a - c1.pos).dot(normal);
    let tangent_span = (c1.pos - c0.pos).dot(dir_a).abs();
    if sep0 > r_sum + GEOMETRY_EPSILON || sep1 > r_sum + GEOMETRY_EPSILON || tangent_span <= POINT_DEDUP_EPS {
        return None;
    }
    let canon = canonical_unit_sign(dir_a);
    let ((lo_pos, lo_sep), (hi_pos, hi_sep)) = if c0.pos.dot(canon) <= c1.pos.dot(canon) {
        ((c0.pos, sep0), (c1.pos, sep1))
    } else {
        ((c1.pos, sep1), (c0.pos, sep0))
    };
    let w0 = origin + lo_pos + normal * (0.5 * (lo_sep + b.radius - a.radius));
    let w1 = origin + hi_pos + normal * (0.5 * (hi_sep + b.radius - a.radius));
    let pt0 = ManifoldPoint { point: w0, depth: (r_sum - lo_sep).max(0.0), feature_id: 0 };
    let pt1 = ManifoldPoint { point: w1, depth: (r_sum - hi_sep).max(0.0), feature_id: 1 };
    Some(RawManifold::from_pair(pt0, pt1, normal, false))
}

fn manifold_capsule_capsule(cap_a: CapsuleSpec, cap_b: CapsuleSpec) -> Option<RawManifold> {
    let (origin, seg_a, seg_b) = centered_segments(cap_a.seg, cap_a.pose, cap_b.seg, cap_b.pose);
    let closest = closest_points_segments(seg_a, seg_b);
    let r_sum = cap_a.radius + cap_b.radius;

    if !closest.intersects && closest.dist_sq > r_sum * r_sum {
        return None;
    }

    let da = seg_a.b - seg_a.a;
    let db = seg_b.b - seg_b.a;
    let len_a_sq = da.length_squared();
    let len_b_sq = db.length_squared();
    let zero_tol = GEOMETRY_EPSILON * r_sum;

    if len_a_sq > 0.0 && len_b_sq > 0.0 {
        let centered_a = CenteredCapsule { seg: seg_a, radius: cap_a.radius };
        let centered_b = CenteredCapsule { seg: seg_b, radius: cap_b.radius };
        let cross = da.perp_dot(db);
        let parallel = cross * cross <= PARALLEL_EPSILON * PARALLEL_EPSILON * len_a_sq * len_b_sq;
        if parallel {
            if let Some(manifold) = parallel_capsule_manifold(origin, centered_a, centered_b) {
                return Some(manifold);
            }
        } else if !closest.intersects && closest.dist_sq > zero_tol * zero_tol {
            let dist = closest.dist_sq.sqrt();
            let normal = ((closest.point_a - closest.point_b) / dist).canonical_zero();
            if let Some(manifold) = tilted_capsule_manifold(origin, centered_a, centered_b, normal) {
                return Some(manifold);
            }
        }
    }

    if closest.intersects || closest.dist_sq <= zero_tol * zero_tol {
        let (normal, seg_depth, tie) = segment_segment_sat(seg_a, seg_b);
        let point = origin + closest.point_a.lerp(closest.point_b, 0.5);
        return Some(RawManifold::single(point, normal, seg_depth + r_sum, 0, tie));
    }

    let dist = closest.dist_sq.sqrt();
    let normal = ((closest.point_a - closest.point_b) / dist).canonical_zero();
    let depth = (r_sum - dist).max(0.0);
    let pa = closest.point_a - normal * cap_a.radius;
    let pb = closest.point_b + normal * cap_b.radius;
    Some(RawManifold::single(origin + pa.lerp(pb, 0.5), normal, depth, 0, false))
}

fn manifold_segment_segment(a_local: Segment2, pose_a: Pose2, b_local: Segment2, pose_b: Pose2) -> Option<RawManifold> {
    let (origin, seg_a, seg_b) = centered_segments(a_local, pose_a, b_local, pose_b);
    let closest = closest_points_segments(seg_a, seg_b);
    if !closest.intersects && closest.dist_sq > GEOMETRY_EPSILON * GEOMETRY_EPSILON {
        return None;
    }

    let da = seg_a.b - seg_a.a;
    let db = seg_b.b - seg_b.a;
    let len_a_sq = da.length_squared();
    let len_b_sq = db.length_squared();
    if len_a_sq > 0.0 && len_b_sq > 0.0 {
        let cross = da.perp_dot(db);
        let parallel = cross * cross <= PARALLEL_EPSILON * PARALLEL_EPSILON * len_a_sq * len_b_sq;
        if parallel {
            let dir = canonical_parallel_dir(seg_a, seg_b);
            let a0 = seg_a.a.dot(dir);
            let a1 = seg_a.b.dot(dir);
            let b0 = seg_b.a.dot(dir);
            let b1 = seg_b.b.dot(dir);
            let lo = a0.min(a1).max(b0.min(b1));
            let hi = a0.max(a1).min(b0.max(b1));
            if hi - lo > POINT_DEDUP_EPS {
                let normal = canonical_perp(dir);
                let pa_lo = seg_a.point_at(((lo - a0) / (a1 - a0)).clamp(0.0, 1.0));
                let pb_lo = seg_b.point_at(((lo - b0) / (b1 - b0)).clamp(0.0, 1.0));
                let pa_hi = seg_a.point_at(((hi - a0) / (a1 - a0)).clamp(0.0, 1.0));
                let pb_hi = seg_b.point_at(((hi - b0) / (b1 - b0)).clamp(0.0, 1.0));
                let pt0 = ManifoldPoint { point: origin + pa_lo.lerp(pb_lo, 0.5), depth: 0.0, feature_id: 0 };
                let pt1 = ManifoldPoint { point: origin + pa_hi.lerp(pb_hi, 0.5), depth: 0.0, feature_id: 1 };
                return Some(RawManifold::from_pair(pt0, pt1, normal, true));
            }
        }
    }

    let (normal, depth, tie) = segment_segment_sat(seg_a, seg_b);
    let point = origin + closest.point_a.lerp(closest.point_b, 0.5);
    Some(RawManifold::single(point, normal, depth, 0, tie))
}
