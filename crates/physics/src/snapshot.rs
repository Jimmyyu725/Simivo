//! Versioned, deterministic save/load snapshot for [`crate::PhysicsWorld`].
//!
//! Public API frozen by P01; implementation and replay tests completed by P06.

use crate::math::{FNV_OFFSET, hash_f64, hash_u64};
use crate::{
    BodyId, BodyType, ColliderKind, CombineRule, PhysicsError, RigidBody, Shape, SnapshotErrorKind, SolverConfig, Vec2,
};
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

/// Borrowed view over physics state shared by [`compute_snapshot_digest`] and
/// [`crate::PhysicsWorld::digest`] so both always produce identical FNV-1a digests.
pub(crate) struct SnapshotDigestView<'a, B, C, S> {
    pub version: u32,
    pub world_generation: u64,
    pub tick: u64,
    pub gravity: Vec2,
    pub cell_size: f64,
    pub solver: SolverConfig,
    pub bodies: B,
    pub slot_generations: &'a [u32],
    pub free_slots: &'a [u32],
    pub active_contacts: C,
    pub active_sensors: S,
}

#[inline]
const fn body_type_tag(body_type: BodyType) -> u64 {
    match body_type {
        BodyType::Static => 0,
        BodyType::Kinematic => 1,
        BodyType::Dynamic => 2,
    }
}

#[inline]
const fn combine_rule_tag(rule: CombineRule) -> u64 {
    match rule {
        CombineRule::Average => 0,
        CombineRule::Min => 1,
        CombineRule::Max => 2,
        CombineRule::Multiply => 3,
    }
}

#[inline]
const fn collider_kind_tag(kind: ColliderKind) -> u64 {
    match kind {
        ColliderKind::Solid => 0,
        ColliderKind::Sensor => 1,
    }
}

fn hash_solver_config(mut hash: u64, solver: SolverConfig) -> u64 {
    hash = hash_u64(hash, u64::from(solver.velocity_iterations));
    hash = hash_u64(hash, u64::from(solver.position_iterations));
    hash = hash_f64(hash, solver.slop);
    hash = hash_f64(hash, solver.baumgarte);
    hash = hash_f64(hash, solver.restitution_threshold);
    hash = hash_f64(hash, solver.max_linear_speed);
    hash = hash_f64(hash, solver.max_angular_speed);
    hash = hash_u64(hash, u64::from(solver.allow_sleep));
    hash = hash_f64(hash, solver.sleep_linear_threshold);
    hash = hash_f64(hash, solver.sleep_angular_threshold);
    hash_f64(hash, solver.sleep_time_threshold)
}

fn hash_shape(mut hash: u64, shape: Shape) -> u64 {
    match shape {
        Shape::Circle { radius } => {
            hash = hash_u64(hash, 0);
            hash_f64(hash, radius)
        }
        Shape::Box { half_extents } => {
            hash = hash_u64(hash, 1);
            hash = hash_f64(hash, half_extents.x);
            hash_f64(hash, half_extents.y)
        }
        Shape::Capsule { a, b, radius } => {
            hash = hash_u64(hash, 2);
            hash = hash_f64(hash, a.x);
            hash = hash_f64(hash, a.y);
            hash = hash_f64(hash, b.x);
            hash = hash_f64(hash, b.y);
            hash_f64(hash, radius)
        }
        Shape::Segment { a, b } => {
            hash = hash_u64(hash, 3);
            hash = hash_f64(hash, a.x);
            hash = hash_f64(hash, a.y);
            hash = hash_f64(hash, b.x);
            hash_f64(hash, b.y)
        }
    }
}

fn hash_body(mut hash: u64, body: &RigidBody) -> u64 {
    hash = hash_u64(hash, body.id.raw());
    hash = hash_u64(hash, body_type_tag(body.body_type));
    hash = hash_shape(hash, body.shape);
    hash = hash_f64(hash, body.pose.translation.x);
    hash = hash_f64(hash, body.pose.translation.y);
    hash = hash_f64(hash, body.pose.rotation.cos());
    hash = hash_f64(hash, body.pose.rotation.sin());
    hash = hash_f64(hash, body.linear_velocity.x);
    hash = hash_f64(hash, body.linear_velocity.y);
    hash = hash_f64(hash, body.angular_velocity);
    hash = hash_f64(hash, body.force.x);
    hash = hash_f64(hash, body.force.y);
    hash = hash_f64(hash, body.torque);
    hash = hash_f64(hash, body.material.friction);
    hash = hash_f64(hash, body.material.static_friction);
    hash = hash_f64(hash, body.material.restitution);
    hash = hash_f64(hash, body.material.density);
    hash = hash_u64(hash, combine_rule_tag(body.material.friction_combine));
    hash = hash_u64(hash, combine_rule_tag(body.material.restitution_combine));
    hash = hash_f64(hash, body.mass.mass);
    hash = hash_f64(hash, body.mass.inv_mass);
    hash = hash_f64(hash, body.mass.inertia);
    hash = hash_f64(hash, body.mass.inv_inertia);
    hash = hash_u64(hash, u64::from(body.mass.lock_rotation));
    hash = hash_f64(hash, body.linear_damping);
    hash = hash_f64(hash, body.angular_damping);
    hash = hash_f64(hash, body.gravity_scale);
    hash = hash_u64(hash, u64::from(body.can_sleep));
    hash = hash_u64(hash, u64::from(body.sleeping));
    hash = hash_f64(hash, body.sleep_timer);
    hash = hash_u64(hash, body.filter.membership.bits());
    hash = hash_u64(hash, body.filter.mask.bits());
    hash = hash_u64(hash, collider_kind_tag(body.kind));
    hash = hash_u64(hash, u64::from(body.enabled));
    hash_u64(hash, body.user_data)
}

/// Compute the deterministic FNV-1a digest over a canonical physics state view.
pub(crate) fn compute_state_digest<'a, B, C, S>(view: SnapshotDigestView<'a, B, C, S>) -> u64
where
    B: ExactSizeIterator<Item = &'a RigidBody>,
    C: ExactSizeIterator<Item = (BodyId, BodyId)>,
    S: ExactSizeIterator<Item = (BodyId, BodyId)>,
{
    let mut hash = hash_u64(FNV_OFFSET, u64::from(view.version));
    hash = hash_u64(hash, view.world_generation);
    hash = hash_u64(hash, view.tick);
    hash = hash_f64(hash, view.gravity.x);
    hash = hash_f64(hash, view.gravity.y);
    hash = hash_f64(hash, view.cell_size);
    hash = hash_solver_config(hash, view.solver);

    hash = hash_u64(hash, view.bodies.len() as u64);
    for body in view.bodies {
        hash = hash_body(hash, body);
    }

    hash = hash_u64(hash, view.slot_generations.len() as u64);
    for &slot_gen in view.slot_generations {
        hash = hash_u64(hash, u64::from(slot_gen));
    }

    hash = hash_u64(hash, view.free_slots.len() as u64);
    for &slot in view.free_slots {
        hash = hash_u64(hash, u64::from(slot));
    }

    hash = hash_u64(hash, view.active_contacts.len() as u64);
    for (a, b) in view.active_contacts {
        hash = hash_u64(hash, a.raw());
        hash = hash_u64(hash, b.raw());
    }

    hash = hash_u64(hash, view.active_sensors.len() as u64);
    for (sensor, other) in view.active_sensors {
        hash = hash_u64(hash, sensor.raw());
        hash = hash_u64(hash, other.raw());
    }

    hash
}

/// Compute the deterministic FNV-1a digest committed inside a [`PhysicsSnapshot`].
pub(crate) fn compute_snapshot_digest(snapshot: &PhysicsSnapshot) -> u64 {
    compute_state_digest(SnapshotDigestView {
        version: snapshot.version,
        world_generation: snapshot.world_generation,
        tick: snapshot.tick,
        gravity: snapshot.gravity,
        cell_size: snapshot.cell_size,
        solver: snapshot.solver,
        bodies: snapshot.bodies.iter(),
        slot_generations: &snapshot.slot_generations,
        free_slots: &snapshot.free_slots,
        active_contacts: snapshot.active_contacts.iter().copied(),
        active_sensors: snapshot.active_sensors.iter().copied(),
    })
}

impl PhysicsSnapshot {
    /// Validate version, bounds, ordering, body states, slot pool, active pairs, and digest.
    pub fn validate(&self) -> Result<(), PhysicsError> {
        if self.version != PHYSICS_SNAPSHOT_VERSION {
            return Err(PhysicsError::UnsupportedSnapshotVersion {
                expected: PHYSICS_SNAPSHOT_VERSION,
                found: self.version,
            });
        }
        if self.world_generation == 0 {
            return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::ZeroWorldGeneration));
        }
        if !self.gravity.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if !self.cell_size.is_finite() || self.cell_size <= 0.0 {
            return Err(PhysicsError::InvalidCellSize);
        }
        self.solver.validate()?;

        let mut prev_id: Option<BodyId> = None;
        for body in &self.bodies {
            if let Some(prev) = prev_id
                && body.id <= prev
            {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateBodyId));
            }
            prev_id = Some(body.id);
            body.validate().map_err(|_| PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState))?;
        }

        if u32::try_from(self.slot_generations.len()).is_err() || self.slot_generations.contains(&0) {
            return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool));
        }
        let mut prev_slot: Option<u32> = None;
        for &slot in &self.free_slots {
            if let Some(prev) = prev_slot
                && slot <= prev
            {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool));
            }
            prev_slot = Some(slot);
            let Some(&slot_gen) = self.slot_generations.get(slot as usize) else {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool));
            };
            let candidate_id = BodyId::from_parts(slot_gen, slot);
            if self.bodies.binary_search_by_key(&candidate_id, |body| body.id).is_ok() {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidSlotPool));
            }
        }

        let mut prev_contact: Option<(BodyId, BodyId)> = None;
        for &(a, b) in &self.active_contacts {
            if a >= b {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateActiveContact));
            }
            if let Some(prev) = prev_contact
                && (a, b) <= prev
            {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateActiveContact));
            }
            prev_contact = Some((a, b));
            let Ok(idx_a) = self.bodies.binary_search_by_key(&a, |body| body.id) else {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveContact));
            };
            let Ok(idx_b) = self.bodies.binary_search_by_key(&b, |body| body.id) else {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveContact));
            };
            let body_a = &self.bodies[idx_a];
            let body_b = &self.bodies[idx_b];
            if !body_a.enabled
                || !body_b.enabled
                || body_a.kind != ColliderKind::Solid
                || body_b.kind != ColliderKind::Solid
            {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveContact));
            }
        }

        let mut prev_sensor: Option<(BodyId, BodyId)> = None;
        for &(sensor, other) in &self.active_sensors {
            if let Some(prev) = prev_sensor
                && (sensor, other) <= prev
            {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::UnsortedOrDuplicateActiveSensor));
            }
            prev_sensor = Some((sensor, other));
            if sensor == other {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveSensor));
            }
            let Ok(idx_s) = self.bodies.binary_search_by_key(&sensor, |body| body.id) else {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveSensor));
            };
            let Ok(idx_o) = self.bodies.binary_search_by_key(&other, |body| body.id) else {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveSensor));
            };
            let body_s = &self.bodies[idx_s];
            let body_o = &self.bodies[idx_o];
            if !body_s.enabled || !body_o.enabled || body_s.kind != ColliderKind::Sensor {
                return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::DanglingActiveSensor));
            }
        }

        if self.digest != compute_snapshot_digest(self) {
            return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::DigestMismatch));
        }

        Ok(())
    }
}
