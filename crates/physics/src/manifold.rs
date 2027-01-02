//! Multi-point deterministic 2D contact manifold generation for rigid-body solving.
//!
//! Public API frozen by P01; implementation and edge-case tests completed by P03.

use crate::{Pose2, Shape, Vec2};
use serde::{Deserialize, Serialize};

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
    let _ = (a, pose_a, b, pose_b);
    todo!("implemented by P03")
}
