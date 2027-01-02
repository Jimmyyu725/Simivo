//! Generic kinematic sweep-and-slide motion built on [`crate::CollisionWorld`].
//!
//! Implemented by P02 against the frozen `simivo-physics` v1 public signatures.

use crate::{CollisionWorld, PhysicsError, Pose2, QueryFilter, Shape, SlideConfig, SlideResult, Vec2};

/// Move `shape` from `pose` by `motion`, sliding deterministically along blocking surfaces.
pub fn slide_move(
    world: &CollisionWorld,
    shape: Shape,
    pose: Pose2,
    motion: Vec2,
    filter: QueryFilter,
    config: SlideConfig,
) -> Result<SlideResult, PhysicsError> {
    let _ = (world, shape, pose, motion, filter, config);
    todo!("P02 kinematic slide implementation")
}
