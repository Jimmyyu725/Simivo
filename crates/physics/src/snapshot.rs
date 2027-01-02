//! Versioned, deterministic save/load snapshot for [`crate::PhysicsWorld`].
//!
//! Public API frozen by P01; implementation and replay tests completed by P06.

use crate::{BodyId, PhysicsError, RigidBody, SolverConfig, Vec2};
use serde::{Deserialize, Serialize};

/// Format version embedded in every [`PhysicsSnapshot`].
pub const PHYSICS_SNAPSHOT_VERSION: u32 = 1;

/// Complete, self-verifying deterministic snapshot of a [`crate::PhysicsWorld`].
///
/// Designed to embed directly into single-player save files (JSON or binary `serde` formats).
/// Preserves exact rigid-body poses, velocities, pending forces, slot pool generations, and
/// active contact/sensor sets so restoring mid-simulation produces zero spurious events and
/// bit-exact identical continuation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PhysicsSnapshot {
    pub version: u32,
    pub world_generation: u64,
    pub tick: u64,
    pub gravity: Vec2,
    pub cell_size: f64,
    pub solver: SolverConfig,
    /// All live bodies sorted strictly by ascending [`BodyId`].
    pub bodies: Vec<RigidBody>,
    /// Per-slot generation counters for [`crate::BodyHandle`] reuse protection.
    pub slot_generations: Vec<u32>,
    /// Free slot indices sorted strictly ascending.
    pub free_slots: Vec<u32>,
    /// Active solid contact pairs `(a < b)` sorted strictly ascending.
    pub active_contacts: Vec<(BodyId, BodyId)>,
    /// Active sensor overlap pairs `(sensor, other)` sorted strictly ascending.
    pub active_sensors: Vec<(BodyId, BodyId)>,
    /// Committed FNV-1a digest verified on restore.
    pub digest: u64,
}

impl PhysicsSnapshot {
    /// Validate version, bounds, ordering, body states, slot pool, active pairs, and digest.
    pub fn validate(&self) -> Result<(), PhysicsError> {
        todo!("implemented by P06")
    }
}
