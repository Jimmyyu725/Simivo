//! Exact deterministic 2D narrowphase queries over [`Shape`] primitives.
//!
//! Implemented by P01 against the frozen `simivo-physics` v1 public signatures.

use crate::{Aabb, Contact, Pose2, Shape, Vec2};

/// Compute the tight world-space [`Aabb`] of `shape` at `pose`.
pub fn shape_aabb(shape: Shape, pose: Pose2) -> Aabb {
    let _ = (shape, pose);
    todo!("P01 narrowphase implementation")
}

/// Closed point containment test (`true` on exact surface boundary and interior).
pub fn contains_point(shape: Shape, pose: Pose2, point: Vec2) -> bool {
    let _ = (shape, pose, point);
    todo!("P01 narrowphase implementation")
}

/// Closest point on or inside `shape` (in world space) to `point`.
pub fn closest_point(shape: Shape, pose: Pose2, point: Vec2) -> Vec2 {
    let _ = (shape, pose, point);
    todo!("P01 narrowphase implementation")
}

/// Closed overlap test between two posed shapes (touching boundaries count as overlapping).
pub fn overlaps(a: Shape, pose_a: Pose2, b: Shape, pose_b: Pose2) -> bool {
    let _ = (a, pose_a, b, pose_b);
    todo!("P01 narrowphase implementation")
}

/// Compute penetration contact between `a` (querier) and `b` (target).
///
/// When overlapping, returns `Some(Contact)` whose `normal` points from `b` toward `a`
/// and whose `depth >= 0.0` separates `a` from `b` along `normal`.
pub fn contact(a: Shape, pose_a: Pose2, b: Shape, pose_b: Pose2) -> Option<Contact> {
    let _ = (a, pose_a, b, pose_b);
    todo!("P01 narrowphase implementation")
}
