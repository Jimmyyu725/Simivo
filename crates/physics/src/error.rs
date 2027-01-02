use crate::{BodyHandle, BodyId, ColliderHandle, ColliderId};
use serde::{Deserialize, Serialize};
use std::fmt;

/// Specific structural or validation failure while restoring a [`crate::PhysicsSnapshot`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SnapshotErrorKind {
    ZeroWorldGeneration,
    UnsortedOrDuplicateBodyId,
    InvalidBodyState,
    InvalidSlotPool,
    DanglingActiveContact,
    UnsortedOrDuplicateActiveContact,
    DanglingActiveSensor,
    UnsortedOrDuplicateActiveSensor,
    DigestMismatch,
}

/// Validation and query errors returned by [`crate::CollisionWorld`], [`crate::PhysicsWorld`],
/// and geometry constructors.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PhysicsError {
    /// A coordinate, angle, distance, or vector component was `NaN` or infinite.
    NonFiniteValue,
    /// A shape radius was not strictly positive.
    InvalidRadius,
    /// A box half-extent was not strictly positive on both axes.
    InvalidHalfExtents,
    /// A segment had coincident endpoints.
    DegenerateSegment,
    /// An axis-aligned bounding box had `min > max` on either axis.
    InvalidBounds,
    /// A ray or rotation direction vector had zero length.
    InvalidDirection,
    /// A raycast maximum travel distance was negative or non-finite.
    InvalidMaxToi,
    /// A spatial broadphase cell size was not finite and strictly positive.
    InvalidCellSize,
    /// A layer bit index was outside `0..64`.
    InvalidLayerBit { bit: u8 },
    /// Attempted to insert a collider whose [`ColliderId`] already exists in the world.
    DuplicateCollider { id: ColliderId },
    /// Referenced a [`ColliderId`] that does not exist in the world.
    UnknownCollider { id: ColliderId },
    /// Referenced a [`ColliderHandle`] that was despawned or belongs to a prior world generation.
    StaleHandle { handle: ColliderHandle },
    /// World generation counter or generational slot pool exhausted.
    SlotExhausted,
    /// A kinematic slide configuration had zero iterations or negative/non-finite tolerances.
    InvalidSlideConfig,
    /// A dynamic body had invalid mass, inertia, or auto-density shape area.
    InvalidMass,
    /// A surface material had invalid friction, restitution, or density.
    InvalidMaterial,
    /// Linear or angular damping was negative or non-finite.
    InvalidDamping,
    /// Fixed simulation timestep was non-positive or non-finite.
    InvalidTimestep,
    /// Solver configuration had zero iterations or invalid stabilization parameters.
    InvalidSolverConfig,
    /// Attempted to insert a rigid body whose [`BodyId`] already exists in the world.
    DuplicateBody { id: BodyId },
    /// Referenced a [`BodyId`] that does not exist in the world.
    UnknownBody { id: BodyId },
    /// Referenced a [`BodyHandle`] that was despawned or belongs to a prior world generation.
    StaleBodyHandle { handle: BodyHandle },
    /// Snapshot version does not match [`crate::PHYSICS_SNAPSHOT_VERSION`].
    UnsupportedSnapshotVersion { expected: u32, found: u32 },
    /// Snapshot failed structural, referential, or digest validation.
    InvalidSnapshot(SnapshotErrorKind),
}

impl fmt::Display for PhysicsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteValue => f.write_str("physics input contains a non-finite floating-point value"),
            Self::InvalidRadius => f.write_str("shape radius must be finite and strictly positive"),
            Self::InvalidHalfExtents => f.write_str("box half-extents must be finite and strictly positive"),
            Self::DegenerateSegment => f.write_str("segment endpoints must be distinct and finite"),
            Self::InvalidBounds => f.write_str("bounding box minimum must not exceed maximum"),
            Self::InvalidDirection => f.write_str("direction vector must be finite and non-zero"),
            Self::InvalidMaxToi => f.write_str("maximum time of impact must be finite and non-negative"),
            Self::InvalidCellSize => f.write_str("broadphase cell size must be finite and strictly positive"),
            Self::InvalidLayerBit { bit } => write!(f, "collision layer bit {bit} is outside 0..64"),
            Self::DuplicateCollider { id } => write!(f, "collider {} already exists in the world", id.0),
            Self::UnknownCollider { id } => write!(f, "collider {} does not exist in the world", id.0),
            Self::StaleHandle { handle } => write!(
                f,
                "collider handle (world_gen={}, id={}) is stale or despawned",
                handle.world_generation, handle.id.0
            ),
            Self::SlotExhausted => f.write_str("collider slot or world generation counter exhausted"),
            Self::InvalidSlideConfig => f.write_str("kinematic slide configuration is invalid"),
            Self::InvalidMass => f.write_str("rigid body mass or moment of inertia is invalid"),
            Self::InvalidMaterial => f.write_str("physics material parameters are invalid"),
            Self::InvalidDamping => f.write_str("rigid body damping must be finite and non-negative"),
            Self::InvalidTimestep => f.write_str("simulation timestep must be finite and strictly positive"),
            Self::InvalidSolverConfig => f.write_str("rigid body solver configuration is invalid"),
            Self::DuplicateBody { id } => write!(f, "rigid body {} already exists in the world", id.0),
            Self::UnknownBody { id } => write!(f, "rigid body {} does not exist in the world", id.0),
            Self::StaleBodyHandle { handle } => write!(
                f,
                "rigid body handle (world_gen={}, id={}) is stale or despawned",
                handle.world_generation, handle.id.0
            ),
            Self::UnsupportedSnapshotVersion { expected, found } => {
                write!(f, "unsupported physics snapshot version {found}; expected {expected}")
            }
            Self::InvalidSnapshot(kind) => write!(f, "invalid physics snapshot: {kind:?}"),
        }
    }
}

impl std::error::Error for PhysicsError {}
