use crate::{ColliderId, PhysicsError, Pose2, Vec2, math::canonical_f64};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;

/// Policy governing rays and sweeps that already overlap a collider at `toi = 0.0`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum InitialOverlapPolicy {
    /// Report the overlap immediately at `toi = 0.0` with `started_overlapping = true`.
    #[default]
    ReportAtZero,
    /// Ignore colliders already overlapping at `toi = 0.0`.
    Ignore,
}

/// Directed 2D ray with normalized unit direction vector.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Ray {
    origin: Vec2,
    dir: Vec2,
}

impl Ray {
    /// Create a ray from `origin` along `dir` (normalized automatically).
    pub fn new(origin: Vec2, dir: Vec2) -> Result<Self, PhysicsError> {
        if !(origin.is_finite() && dir.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        let unit = dir.try_normalize().ok_or(PhysicsError::InvalidDirection)?;
        Ok(Self { origin: origin.canonical_zero(), dir: unit })
    }

    /// Construct a ray and exact length from `start` to `end`.
    pub fn from_segment(start: Vec2, end: Vec2) -> Result<(Self, f64), PhysicsError> {
        if !(start.is_finite() && end.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        let delta = end - start;
        let len = delta.length();
        if !len.is_finite() || len == 0.0 {
            return Err(PhysicsError::InvalidDirection);
        }
        let ray = Self::new(start, delta)?;
        Ok((ray, len))
    }

    #[inline]
    pub const fn origin(self) -> Vec2 {
        self.origin
    }

    #[inline]
    pub const fn dir(self) -> Vec2 {
        self.dir
    }

    #[inline]
    pub fn point_at(self, toi: f64) -> Vec2 {
        self.origin + self.dir * toi
    }

    pub fn validate(self) -> Result<(), PhysicsError> {
        if !(self.origin.is_finite() && self.dir.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        let len_sq = self.dir.length_squared();
        if (len_sq - 1.0).abs() > 1e-6 {
            return Err(PhysicsError::InvalidDirection);
        }
        Ok(())
    }
}

/// Lightweight hit returned by point, AABB, and shape overlap queries.
///
/// World overlap queries always return hits sorted by ascending `collider`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct OverlapHit {
    pub collider: ColliderId,
    pub user_data: u64,
}

/// Penetration contact between shape A (querier) and shape B (target).
///
/// Translating A by `normal * depth` separates A from B along a minimum-translation axis.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Contact {
    pub point: Vec2,
    pub normal: Vec2,
    pub depth: f64,
}

/// Contact hit returned by [`crate::CollisionWorld::query_contacts`], sorted by ascending `collider`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContactHit {
    pub collider: ColliderId,
    pub user_data: u64,
    pub contact: Contact,
}

/// Interacting overlapping pair returned by [`crate::CollisionWorld::overlapping_pairs`].
///
/// Invariant: `a < b`, and `contact.normal` points from `b` toward `a`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ContactPair {
    pub a: ColliderId,
    pub b: ColliderId,
    pub contact: Contact,
}

/// Narrowphase ray hit against a single shape (without world ID metadata).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ShapeRayHit {
    pub toi: f64,
    pub point: Vec2,
    pub normal: Vec2,
    pub started_overlapping: bool,
}

/// World raycast hit.
///
/// World raycast queries always sort hits by ascending canonical `toi`, tie-broken by ascending `collider`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RayHit {
    pub collider: ColliderId,
    pub user_data: u64,
    pub toi: f64,
    pub point: Vec2,
    pub normal: Vec2,
    pub started_overlapping: bool,
}

/// Narrowphase sweep hit against a single shape (without world ID metadata).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ShapeSweepHit {
    /// Normalized fraction along motion in `[0.0, 1.0]`.
    pub toi: f64,
    /// Travelled world distance (`toi * motion.length()`).
    pub distance: f64,
    pub point: Vec2,
    pub normal: Vec2,
    pub started_overlapping: bool,
}

/// World sweep / shape-cast hit.
///
/// World sweep queries always sort hits by ascending canonical `toi`, tie-broken by ascending `collider`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SweepHit {
    pub collider: ColliderId,
    pub user_data: u64,
    /// Normalized fraction along motion in `[0.0, 1.0]`.
    pub toi: f64,
    /// Travelled world distance (`toi * motion.length()`).
    pub distance: f64,
    pub point: Vec2,
    pub normal: Vec2,
    pub started_overlapping: bool,
}

/// Configuration for generic kinematic sweep-and-slide motion.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SlideConfig {
    /// Maximum slide passes per call (default `4`).
    pub max_iterations: u8,
    /// Small standoff margin kept off surfaces to avoid re-penetration on subsequent sweeps (default `1e-4`).
    pub skin_width: f64,
    /// Remaining motion threshold below which sliding terminates (default `1e-9`).
    pub min_step_epsilon: f64,
}

impl Default for SlideConfig {
    fn default() -> Self {
        Self { max_iterations: 4, skin_width: 1e-4, min_step_epsilon: 1e-9 }
    }
}

impl SlideConfig {
    pub fn validate(self) -> Result<(), PhysicsError> {
        if !(self.skin_width.is_finite() && self.min_step_epsilon.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        if self.max_iterations == 0 || self.skin_width < 0.0 || self.min_step_epsilon < 0.0 {
            return Err(PhysicsError::InvalidSlideConfig);
        }
        Ok(())
    }
}

/// Result of [`crate::kinematic::slide_move`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SlideResult {
    pub pose: Pose2,
    pub moved: Vec2,
    pub hits: Vec<SweepHit>,
    pub blocked: bool,
}

/// Canonical deterministic ordering for [`RayHit`]: ascending `toi`, then ascending `collider`.
#[inline]
pub fn cmp_ray_hits(a: &RayHit, b: &RayHit) -> Ordering {
    canonical_f64(a.toi).total_cmp(&canonical_f64(b.toi)).then_with(|| a.collider.cmp(&b.collider))
}

/// Canonical deterministic ordering for [`SweepHit`]: ascending `toi`, then ascending `collider`.
#[inline]
pub fn cmp_sweep_hits(a: &SweepHit, b: &SweepHit) -> Ordering {
    canonical_f64(a.toi).total_cmp(&canonical_f64(b.toi)).then_with(|| a.collider.cmp(&b.collider))
}
