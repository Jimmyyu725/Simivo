//! Stable math types and floating-origin rebasing helpers for Simivo.
//!
//! Simulation quantities live in a right-handed inertial frame with north along `+Z` and distances
//! in double-precision metres (`f64` / [`DVec3`]). Before handing coordinates to single-precision
//! camera or GPU code (`f32` / [`Vec3`]), subtract a nearby [`FloatingOrigin`] in double precision
//! to preserve local detail up to the precision of the original coordinates.

pub use glam::{
    Affine2, Affine3, Affine3A, BVec2, BVec3, BVec4, DAffine2, DAffine3, DMat2, DMat3, DMat4, DQuat, DVec2, DVec3,
    DVec4, EulerRot, FloatExt, IVec2, IVec3, IVec4, Mat2, Mat3, Mat3A, Mat4, Quat, UVec2, UVec3, UVec4, Vec2,
    Vec2Swizzles, Vec3, Vec3A, Vec3Swizzles, Vec4, Vec4Swizzles, dmat2, dmat3, dmat4, dquat, dvec2, dvec3, dvec4,
    ivec2, ivec3, ivec4, mat2, mat3, mat4, quat, uvec2, uvec3, uvec4, vec2, vec3, vec4,
};

/// Convert a double-precision world position into single-precision coordinates relative to `origin`.
#[inline]
pub fn rebase(world_position: DVec3, origin: DVec3) -> Vec3 {
    (world_position - origin).as_vec3()
}

/// A double-precision local coordinate origin used to rebase large-world positions into `f32`.
///
/// A [`FloatingOrigin`] is always finite. Subtracting it in `f64` before casting to [`Vec3`]
/// preserves local precision even when world coordinates sit at solar-system scales (`1e11` m+).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FloatingOrigin {
    origin: DVec3,
}

impl FloatingOrigin {
    /// The world coordinate origin `(0, 0, 0)`.
    pub const ZERO: Self = Self { origin: DVec3::ZERO };

    /// Create a floating origin at `origin`, returning `None` if any component is non-finite.
    pub fn new(origin: DVec3) -> Option<Self> {
        origin.is_finite().then_some(Self { origin })
    }

    /// Create a floating origin snapped to the nearest multiple of `grid_size` metres along each axis.
    ///
    /// Snapping prevents sub-texel/floating-point jitter from changing the origin on every frame
    /// while keeping rebased coordinates bounded near the observer. Returns `None` if `position`
    /// is non-finite, `grid_size` is not finite and strictly positive, or the snapped result
    /// overflows `f64`.
    pub fn snapped(position: DVec3, grid_size: f64) -> Option<Self> {
        if !(position.is_finite() && grid_size.is_finite() && grid_size > 0.0) {
            return None;
        }
        let scaled = position / grid_size;
        if !scaled.is_finite() {
            return None;
        }
        let snapped = scaled.round() * grid_size;
        Self::new(snapped)
    }

    /// The double-precision world position of this floating origin, in metres.
    #[inline]
    pub const fn position(self) -> DVec3 {
        self.origin
    }

    /// Rebase a world-space point into single-precision coordinates relative to this origin.
    #[inline]
    pub fn rebase(self, world_position: DVec3) -> Vec3 {
        rebase(world_position, self.origin)
    }

    /// Rebase a world-space point into double-precision coordinates relative to this origin.
    #[inline]
    pub fn rebase_dvec3(self, world_position: DVec3) -> DVec3 {
        world_position - self.origin
    }

    /// Convert a local single-precision offset back into double-precision world coordinates.
    #[inline]
    pub fn to_world(self, local_position: Vec3) -> DVec3 {
        self.origin + local_position.as_dvec3()
    }

    /// Euclidean distance in metres between this origin and `world_position`.
    #[inline]
    pub fn distance_to(self, world_position: DVec3) -> f64 {
        (world_position - self.origin).length()
    }

    /// Whether `focus` has moved farther than `threshold` metres from this origin.
    ///
    /// Returns `false` if `focus` is non-finite or `threshold` is non-finite or negative.
    pub fn needs_recenter(self, focus: DVec3, threshold: f64) -> bool {
        if !(focus.is_finite() && threshold.is_finite() && threshold >= 0.0) {
            return false;
        }
        let dist = self.distance_to(focus);
        dist.is_finite() && dist > threshold
    }

    /// Move this origin to `focus` if it has drifted farther than `threshold` metres.
    ///
    /// Returns `true` if the origin was updated.
    pub fn recenter_if_needed(&mut self, focus: DVec3, threshold: f64) -> bool {
        if self.needs_recenter(focus, threshold) {
            self.origin = focus;
            true
        } else {
            false
        }
    }

    /// Move this origin to a grid-snapped position around `focus` if it has drifted farther than
    /// `threshold` metres.
    ///
    /// Returns `true` if the origin was updated.
    pub fn recenter_snapped_if_needed(&mut self, focus: DVec3, threshold: f64, grid_size: f64) -> bool {
        if !self.needs_recenter(focus, threshold) {
            return false;
        }
        let Some(next) = Self::snapped(focus, grid_size) else {
            return false;
        };
        if next == *self {
            return false;
        }
        *self = next;
        true
    }
}
