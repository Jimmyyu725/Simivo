use crate::{ColliderKind, CollisionFilter, PhysicsError, Pose2, Vec2, narrowphase};
use serde::{Deserialize, Serialize};

/// Stable host-assigned 64-bit collider identifier.
///
/// Query tie-breaking and overlap ordering use ascending [`ColliderId`] order,
/// making results independent of insertion order and spatial bucket layout.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct ColliderId(pub u64);

impl ColliderId {
    #[inline]
    pub const fn new(raw: u64) -> Self {
        Self(raw)
    }

    #[inline]
    pub const fn raw(self) -> u64 {
        self.0
    }

    /// Pack a 32-bit generation and 32-bit slot index into one ordered identifier.
    #[inline]
    pub const fn from_parts(generation: u32, index: u32) -> Self {
        Self(((generation as u64) << 32) | (index as u64))
    }

    #[inline]
    pub const fn generation(self) -> u32 {
        (self.0 >> 32) as u32
    }

    #[inline]
    pub const fn index(self) -> u32 {
        self.0 as u32
    }
}

/// Generational collider handle scoped to a specific [`crate::CollisionWorld`] generation.
///
/// Rejects both despawned slot handles (slot reused with bumped `id.generation()`) and
/// cross-reset handles (`world_generation` bumped by [`crate::CollisionWorld::reset`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct ColliderHandle {
    pub world_generation: u64,
    pub id: ColliderId,
}

impl ColliderHandle {
    #[inline]
    pub const fn new(world_generation: u64, id: ColliderId) -> Self {
        Self { world_generation, id }
    }
}

/// Closed 2D axis-aligned bounding box (`min.x <= max.x && min.y <= max.y`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Aabb {
    pub min: Vec2,
    pub max: Vec2,
}

impl Aabb {
    /// Construct a validated AABB. Rejects non-finite or inverted bounds.
    pub fn new(min: Vec2, max: Vec2) -> Result<Self, PhysicsError> {
        if !(min.is_finite() && max.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        if min.x > max.x || min.y > max.y {
            return Err(PhysicsError::InvalidBounds);
        }
        Ok(Self { min: min.canonical_zero(), max: max.canonical_zero() })
    }

    pub fn from_center_half_extents(center: Vec2, half_extents: Vec2) -> Result<Self, PhysicsError> {
        if !(center.is_finite() && half_extents.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        if half_extents.x < 0.0 || half_extents.y < 0.0 {
            return Err(PhysicsError::InvalidBounds);
        }
        let min = center - half_extents;
        let max = center + half_extents;
        Self::new(min, max)
    }

    /// Construct the tight AABB enclosing two arbitrary points.
    pub fn from_points(a: Vec2, b: Vec2) -> Result<Self, PhysicsError> {
        if !(a.is_finite() && b.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        Self::new(a.min(b), a.max(b))
    }

    pub fn validate(self) -> Result<(), PhysicsError> {
        if !(self.min.is_finite() && self.max.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        if self.min.x > self.max.x || self.min.y > self.max.y {
            return Err(PhysicsError::InvalidBounds);
        }
        Ok(())
    }

    #[inline]
    pub fn center(self) -> Vec2 {
        (self.min + self.max) * 0.5
    }

    #[inline]
    pub fn half_extents(self) -> Vec2 {
        (self.max - self.min) * 0.5
    }

    #[inline]
    pub fn size(self) -> Vec2 {
        self.max - self.min
    }

    /// Closed containment test (`min <= p <= max`).
    #[inline]
    pub fn contains_point(self, point: Vec2) -> bool {
        point.x >= self.min.x && point.x <= self.max.x && point.y >= self.min.y && point.y <= self.max.y
    }

    /// Closed intersection test (touching boundaries count as overlapping).
    #[inline]
    pub fn intersects(self, other: Self) -> bool {
        self.min.x <= other.max.x
            && self.max.x >= other.min.x
            && self.min.y <= other.max.y
            && self.max.y >= other.min.y
    }

    #[inline]
    pub fn union(self, other: Self) -> Self {
        Self { min: self.min.min(other.min), max: self.max.max(other.max) }
    }

    #[inline]
    pub fn expand(self, margin: f64) -> Result<Self, PhysicsError> {
        if !margin.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        let delta = Vec2::new(margin, margin);
        Self::new(self.min - delta, self.max + delta)
    }

    #[inline]
    pub fn closest_point(self, point: Vec2) -> Vec2 {
        point.clamp(self.min, self.max)
    }
}

/// Engine-level 2D primitive collision shape in local space.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Shape {
    /// Disk centered at local origin with strictly positive radius.
    Circle { radius: f64 },
    /// Rectangle centered at local origin (oriented bounding box when combined with a rotated [`Pose2`]).
    Box { half_extents: Vec2 },
    /// Swept disk along local segment `a..=b` with strictly positive radius (`a == b` is a circle at `a`).
    Capsule { a: Vec2, b: Vec2, radius: f64 },
    /// Thin non-degenerate line segment from `a` to `b`.
    Segment { a: Vec2, b: Vec2 },
}

impl Shape {
    pub fn circle(radius: f64) -> Result<Self, PhysicsError> {
        let shape = Self::Circle { radius };
        shape.validate()?;
        Ok(shape)
    }

    pub fn box_half_extents(half_extents: Vec2) -> Result<Self, PhysicsError> {
        let shape = Self::Box { half_extents };
        shape.validate()?;
        Ok(shape)
    }

    pub fn rect(width: f64, height: f64) -> Result<Self, PhysicsError> {
        if !(width.is_finite() && height.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        Self::box_half_extents(Vec2::new(width * 0.5, height * 0.5))
    }

    pub fn capsule(a: Vec2, b: Vec2, radius: f64) -> Result<Self, PhysicsError> {
        let shape = Self::Capsule { a, b, radius };
        shape.validate()?;
        Ok(shape)
    }

    pub fn segment(a: Vec2, b: Vec2) -> Result<Self, PhysicsError> {
        let shape = Self::Segment { a, b };
        shape.validate()?;
        Ok(shape)
    }

    pub fn validate(&self) -> Result<(), PhysicsError> {
        match *self {
            Self::Circle { radius } => {
                if !radius.is_finite() {
                    return Err(PhysicsError::NonFiniteValue);
                }
                if radius <= 0.0 {
                    return Err(PhysicsError::InvalidRadius);
                }
            }
            Self::Box { half_extents } => {
                if !half_extents.is_finite() {
                    return Err(PhysicsError::NonFiniteValue);
                }
                if half_extents.x <= 0.0 || half_extents.y <= 0.0 {
                    return Err(PhysicsError::InvalidHalfExtents);
                }
            }
            Self::Capsule { a, b, radius } => {
                if !(a.is_finite() && b.is_finite() && radius.is_finite()) {
                    return Err(PhysicsError::NonFiniteValue);
                }
                if radius <= 0.0 {
                    return Err(PhysicsError::InvalidRadius);
                }
            }
            Self::Segment { a, b } => {
                if !(a.is_finite() && b.is_finite()) {
                    return Err(PhysicsError::NonFiniteValue);
                }
                if a == b {
                    return Err(PhysicsError::DegenerateSegment);
                }
            }
        }
        Ok(())
    }

    /// Tight world-space AABB for this shape at `pose`.
    pub fn aabb(&self, pose: Pose2) -> Aabb {
        narrowphase::shape_aabb(*self, pose)
    }
}

/// Complete collider entry managed by [`crate::CollisionWorld`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Collider {
    pub id: ColliderId,
    pub shape: Shape,
    pub pose: Pose2,
    pub filter: CollisionFilter,
    pub kind: ColliderKind,
    pub enabled: bool,
    pub user_data: u64,
}

impl Collider {
    pub fn solid(id: ColliderId, shape: Shape, pose: Pose2, filter: CollisionFilter) -> Result<Self, PhysicsError> {
        let collider = Self { id, shape, pose, filter, kind: ColliderKind::Solid, enabled: true, user_data: 0 };
        collider.validate()?;
        Ok(collider)
    }

    pub fn sensor(id: ColliderId, shape: Shape, pose: Pose2, filter: CollisionFilter) -> Result<Self, PhysicsError> {
        let collider = Self { id, shape, pose, filter, kind: ColliderKind::Sensor, enabled: true, user_data: 0 };
        collider.validate()?;
        Ok(collider)
    }

    /// Construct a box collider matching the exact extent of a non-degenerate [`Aabb`].
    pub fn from_aabb(
        id: ColliderId,
        aabb: Aabb,
        filter: CollisionFilter,
        kind: ColliderKind,
    ) -> Result<Self, PhysicsError> {
        aabb.validate()?;
        let shape = Shape::box_half_extents(aabb.half_extents())?;
        let pose = Pose2::from_translation(aabb.center());
        let collider = Self { id, shape, pose, filter, kind, enabled: true, user_data: 0 };
        collider.validate()?;
        Ok(collider)
    }

    #[inline]
    pub const fn with_user_data(mut self, user_data: u64) -> Self {
        self.user_data = user_data;
        self
    }

    #[inline]
    pub const fn with_enabled(mut self, enabled: bool) -> Self {
        self.enabled = enabled;
        self
    }

    pub fn validate(&self) -> Result<(), PhysicsError> {
        self.shape.validate()?;
        self.pose.validate()?;
        Ok(())
    }

    #[inline]
    pub fn aabb(&self) -> Aabb {
        self.shape.aabb(self.pose)
    }
}
