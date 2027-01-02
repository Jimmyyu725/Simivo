//! Exact deterministic 2D raycast and linear sweep (shape-cast) solvers.
//!
//! Implemented by P02 against the frozen `simivo-physics` v1 public signatures.

use crate::{InitialOverlapPolicy, Pose2, Ray, Shape, ShapeRayHit, ShapeSweepHit, Vec2};

/// Cast `ray` up to `max_toi >= 0.0` against a posed `shape`.
pub fn raycast_shape(
    ray: Ray,
    max_toi: f64,
    shape: Shape,
    pose: Pose2,
    overlap: InitialOverlapPolicy,
) -> Option<ShapeRayHit> {
    let _ = (ray, max_toi, shape, pose, overlap);
    todo!("P02 raycast implementation")
}

/// Linearly sweep `shape_a` starting at `pose_a` by `motion` against stationary `shape_b` at `pose_b`.
pub fn sweep_shape(
    shape_a: Shape,
    pose_a: Pose2,
    motion: Vec2,
    shape_b: Shape,
    pose_b: Pose2,
    overlap: InitialOverlapPolicy,
) -> Option<ShapeSweepHit> {
    let _ = (shape_a, pose_a, motion, shape_b, pose_b, overlap);
    todo!("P02 sweep implementation")
}
