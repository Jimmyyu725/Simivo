use crate::{Collider, ColliderHandle, ColliderId, PhysicsError};
use serde::{Deserialize, Serialize};
use std::ops::{BitAnd, BitAndAssign, BitOr, BitOrAssign, BitXor, Not};

/// 64-bit generic collision layer bitmask.
///
/// The engine assigns no game-specific semantics to layer indices; hosts define
/// their own constants (for example terrain walls, actors, projectiles, hazards).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct LayerMask(pub u64);

impl LayerMask {
    pub const NONE: Self = Self(0);
    pub const ALL: Self = Self(u64::MAX);

    #[inline]
    pub const fn from_bits(bits: u64) -> Self {
        Self(bits)
    }

    #[inline]
    pub const fn bits(self) -> u64 {
        self.0
    }

    /// Construct a mask with a single bit set (`0..64`), returning `None` if out of range.
    #[inline]
    pub const fn single(bit: u8) -> Option<Self> {
        if bit < 64 { Some(Self(1_u64 << bit)) } else { None }
    }

    /// Fallible version of [`Self::single`] returning [`PhysicsError::InvalidLayerBit`].
    #[inline]
    pub const fn bit(bit: u8) -> Result<Self, PhysicsError> {
        if bit < 64 { Ok(Self(1_u64 << bit)) } else { Err(PhysicsError::InvalidLayerBit { bit }) }
    }

    #[inline]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    #[inline]
    pub const fn intersects(self, other: Self) -> bool {
        (self.0 & other.0) != 0
    }

    #[inline]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    #[inline]
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    #[inline]
    pub const fn intersection(self, other: Self) -> Self {
        Self(self.0 & other.0)
    }

    #[inline]
    pub const fn without(self, other: Self) -> Self {
        Self(self.0 & !other.0)
    }
}

impl BitOr for LayerMask {
    type Output = Self;
    #[inline]
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

impl BitOrAssign for LayerMask {
    #[inline]
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

impl BitAnd for LayerMask {
    type Output = Self;
    #[inline]
    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

impl BitAndAssign for LayerMask {
    #[inline]
    fn bitand_assign(&mut self, rhs: Self) {
        self.0 &= rhs.0;
    }
}

impl BitXor for LayerMask {
    type Output = Self;
    #[inline]
    fn bitxor(self, rhs: Self) -> Self {
        Self(self.0 ^ rhs.0)
    }
}

impl Not for LayerMask {
    type Output = Self;
    #[inline]
    fn not(self) -> Self {
        Self(!self.0)
    }
}

/// Physical role of a collider in the world.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ColliderKind {
    /// Physical obstacle or body that blocks sweeps, rays, and movement queries by default.
    #[default]
    Solid,
    /// Non-blocking trigger, detection zone, or hazard volume.
    Sensor,
}

/// Per-collider layer membership and pairwise interaction mask.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct CollisionFilter {
    /// Layers this collider belongs to.
    pub membership: LayerMask,
    /// Layers this collider interacts with in pairwise tests.
    pub mask: LayerMask,
}

impl Default for CollisionFilter {
    #[inline]
    fn default() -> Self {
        Self::ALL
    }
}

impl CollisionFilter {
    pub const ALL: Self = Self { membership: LayerMask::ALL, mask: LayerMask::ALL };
    pub const NONE: Self = Self { membership: LayerMask::NONE, mask: LayerMask::NONE };

    #[inline]
    pub const fn new(membership: LayerMask, mask: LayerMask) -> Self {
        Self { membership, mask }
    }

    /// Symmetric pairwise compatibility check: each side must accept the other's membership.
    #[inline]
    pub const fn interacts_with(self, other: Self) -> bool {
        self.membership.intersects(other.mask) && other.membership.intersects(self.mask)
    }
}

/// Filter applied to spatial queries (`query_*`, `raycast_*`, `sweep_*`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct QueryFilter {
    /// Candidate collider `membership` must intersect this mask.
    pub mask: LayerMask,
    /// When `Some(layers)`, candidate collider `mask` must also intersect `layers` (symmetric check).
    pub querier_layers: Option<LayerMask>,
    /// Include [`ColliderKind::Solid`] colliders.
    pub include_solids: bool,
    /// Include [`ColliderKind::Sensor`] colliders.
    pub include_sensors: bool,
    /// Optional collider ID to skip (for example the querying actor itself).
    pub exclude: Option<ColliderId>,
    /// Optional world-generation-scoped handle to skip; stale handles never exclude newly spawned colliders.
    pub exclude_handle: Option<ColliderHandle>,
}

impl Default for QueryFilter {
    #[inline]
    fn default() -> Self {
        Self::ALL
    }
}

impl QueryFilter {
    pub const ALL: Self = Self {
        mask: LayerMask::ALL,
        querier_layers: None,
        include_solids: true,
        include_sensors: true,
        exclude: None,
        exclude_handle: None,
    };

    /// Query only [`ColliderKind::Solid`] colliders matching `mask`.
    #[inline]
    pub const fn solids(mask: LayerMask) -> Self {
        Self {
            mask,
            querier_layers: None,
            include_solids: true,
            include_sensors: false,
            exclude: None,
            exclude_handle: None,
        }
    }

    /// Query only [`ColliderKind::Sensor`] colliders matching `mask`.
    #[inline]
    pub const fn sensors(mask: LayerMask) -> Self {
        Self {
            mask,
            querier_layers: None,
            include_solids: false,
            include_sensors: true,
            exclude: None,
            exclude_handle: None,
        }
    }

    /// Query both solids and sensors matching `mask`.
    #[inline]
    pub const fn with_mask(mask: LayerMask) -> Self {
        Self {
            mask,
            querier_layers: None,
            include_solids: true,
            include_sensors: true,
            exclude: None,
            exclude_handle: None,
        }
    }

    #[inline]
    pub const fn excluding(mut self, id: ColliderId) -> Self {
        self.exclude = Some(id);
        self
    }

    #[inline]
    pub const fn excluding_handle(mut self, handle: ColliderHandle) -> Self {
        self.exclude_handle = Some(handle);
        self
    }

    #[inline]
    pub const fn with_querier_layers(mut self, layers: LayerMask) -> Self {
        self.querier_layers = Some(layers);
        self
    }

    #[inline]
    pub const fn with_solids(mut self, include: bool) -> Self {
        self.include_solids = include;
        self
    }

    #[inline]
    pub const fn with_sensors(mut self, include: bool) -> Self {
        self.include_sensors = include;
        self
    }

    /// Exact predicate used by [`crate::CollisionWorld`] and reference oracles.
    #[inline]
    pub fn matches_in_world(&self, world_generation: u64, collider: &Collider) -> bool {
        if !collider.enabled {
            return false;
        }
        if self.exclude == Some(collider.id) {
            return false;
        }
        if let Some(handle) = self.exclude_handle
            && handle.world_generation == world_generation
            && handle.id == collider.id
        {
            return false;
        }
        match collider.kind {
            ColliderKind::Solid if !self.include_solids => return false,
            ColliderKind::Sensor if !self.include_sensors => return false,
            _ => {}
        }
        if !collider.filter.membership.intersects(self.mask) {
            return false;
        }
        if let Some(querier) = self.querier_layers
            && !collider.filter.mask.intersects(querier)
        {
            return false;
        }
        true
    }

    /// World-generation-agnostic predicate (ignores `exclude_handle`).
    #[inline]
    pub fn matches(&self, collider: &Collider) -> bool {
        if !collider.enabled {
            return false;
        }
        if self.exclude == Some(collider.id) {
            return false;
        }
        match collider.kind {
            ColliderKind::Solid if !self.include_solids => return false,
            ColliderKind::Sensor if !self.include_sensors => return false,
            _ => {}
        }
        if !collider.filter.membership.intersects(self.mask) {
            return false;
        }
        if let Some(querier) = self.querier_layers
            && !collider.filter.mask.intersects(querier)
        {
            return false;
        }
        true
    }
}
