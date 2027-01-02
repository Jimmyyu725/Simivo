//! Deterministic 2D rigid-body simulation world with spatial queries, events, and save/restore.
//!
//! Public API frozen by P01; implementation and snapshot/replay tests completed by P06.

use crate::{
    Aabb, BodyHandle, BodyId, CollisionFilter, CollisionWorld, ContactHit, DEFAULT_CELL_SIZE, InitialOverlapPolicy,
    OverlapHit, PhysicsError, PhysicsSnapshot, Pose2, QueryFilter, Ray, RayHit, RigidBody, RigidBodyDesc, Shape,
    SlideConfig, SlideResult, SolverConfig, StepReport, SweepHit, Vec2,
};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

/// Default fixed simulation step (20 ms = 50 Hz, aligned with Simivo fixed-step scenes).
pub const DEFAULT_FIXED_DT: f64 = 0.02;

/// Deterministic 2D rigid-body and collision-response world.
///
/// Unifies rigid-body integration, multi-point contact solving, collision/sensor events,
/// read-only [`CollisionWorld`] spatial queries, generational [`BodyHandle`] lifecycle safety,
/// and atomic [`PhysicsSnapshot`] save/restore.
#[derive(Clone, Debug)]
pub struct PhysicsWorld {
    world_generation: u64,
    tick: u64,
    gravity: Vec2,
    solver: SolverConfig,
    bodies: BTreeMap<BodyId, RigidBody>,
    slot_generations: Vec<u32>,
    free_slots: BinaryHeap<Reverse<u32>>,
    active_contacts: BTreeSet<(BodyId, BodyId)>,
    active_sensors: BTreeSet<(BodyId, BodyId)>,
    collision: CollisionWorld,
}

impl Default for PhysicsWorld {
    fn default() -> Self {
        Self::new(Vec2::ZERO, DEFAULT_CELL_SIZE, SolverConfig::default()).expect("default physics world is valid")
    }
}

impl PhysicsWorld {
    pub fn new(gravity: Vec2, cell_size: f64, solver: SolverConfig) -> Result<Self, PhysicsError> {
        if !gravity.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        solver.validate()?;
        let collision = CollisionWorld::new(cell_size)?;
        Ok(Self {
            world_generation: 1,
            tick: 0,
            gravity: gravity.canonical_zero(),
            solver,
            bodies: BTreeMap::new(),
            slot_generations: Vec::new(),
            free_slots: BinaryHeap::new(),
            active_contacts: BTreeSet::new(),
            active_sensors: BTreeSet::new(),
            collision,
        })
    }

    pub fn with_gravity(gravity: Vec2) -> Result<Self, PhysicsError> {
        Self::new(gravity, DEFAULT_CELL_SIZE, SolverConfig::default())
    }

    #[inline]
    pub const fn world_generation(&self) -> u64 {
        self.world_generation
    }

    #[inline]
    pub const fn tick(&self) -> u64 {
        self.tick
    }

    #[inline]
    pub const fn gravity(&self) -> Vec2 {
        self.gravity
    }

    pub fn set_gravity(&mut self, gravity: Vec2) -> Result<(), PhysicsError> {
        if !gravity.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        self.gravity = gravity.canonical_zero();
        Ok(())
    }

    #[inline]
    pub const fn solver_config(&self) -> SolverConfig {
        self.solver
    }

    pub fn set_solver_config(&mut self, solver: SolverConfig) -> Result<(), PhysicsError> {
        solver.validate()?;
        self.solver = solver;
        Ok(())
    }

    #[inline]
    pub fn cell_size(&self) -> f64 {
        self.collision.cell_size()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.bodies.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.bodies.is_empty()
    }

    /// Borrow the synchronized read-only [`CollisionWorld`] backing all rigid bodies.
    #[inline]
    pub fn collision_world(&self) -> &CollisionWorld {
        &self.collision
    }

    /// Iterate all live bodies in ascending [`BodyId`] order.
    pub fn bodies(&self) -> impl Iterator<Item = &RigidBody> {
        self.bodies.values()
    }

    pub fn contains(&self, id: BodyId) -> bool {
        self.bodies.contains_key(&id)
    }

    pub fn body(&self, id: BodyId) -> Option<&RigidBody> {
        self.bodies.get(&id)
    }

    pub fn handle_for(&self, id: BodyId) -> Option<BodyHandle> {
        self.bodies.contains_key(&id).then_some(BodyHandle::new(self.world_generation, id))
    }

    pub fn is_handle_valid(&self, handle: BodyHandle) -> bool {
        handle.world_generation == self.world_generation && self.bodies.contains_key(&handle.id)
    }

    pub fn body_handle(&self, handle: BodyHandle) -> Result<&RigidBody, PhysicsError> {
        if handle.world_generation != self.world_generation {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.bodies.get(&handle.id).ok_or(PhysicsError::StaleBodyHandle { handle })
    }

    /// Remove all bodies and active pairs without advancing [`Self::world_generation`].
    pub fn clear(&mut self) {
        todo!("implemented by P06")
    }

    /// Clear all bodies, reset `tick` to `0`, and increment [`Self::world_generation`],
    /// invalidating all previously issued [`BodyHandle`]s.
    pub fn reset(&mut self) -> Result<u64, PhysicsError> {
        todo!("implemented by P06")
    }

    pub fn spawn_body(&mut self, desc: RigidBodyDesc) -> Result<BodyHandle, PhysicsError> {
        let _ = desc;
        todo!("implemented by P06")
    }

    pub fn insert_body(&mut self, id: BodyId, desc: RigidBodyDesc) -> Result<(), PhysicsError> {
        let _ = (id, desc);
        todo!("implemented by P06")
    }

    pub fn despawn_body(&mut self, handle: BodyHandle) -> Result<RigidBody, PhysicsError> {
        let _ = handle;
        todo!("implemented by P06")
    }

    pub fn remove_body(&mut self, id: BodyId) -> Option<RigidBody> {
        let _ = id;
        todo!("implemented by P06")
    }

    pub fn set_pose(&mut self, id: BodyId, pose: Pose2) -> Result<(), PhysicsError> {
        let _ = (id, pose);
        todo!("implemented by P06")
    }

    pub fn set_pose_handle(&mut self, handle: BodyHandle, pose: Pose2) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_pose(handle.id, pose)
    }

    pub fn set_linear_velocity(&mut self, id: BodyId, velocity: Vec2) -> Result<(), PhysicsError> {
        let _ = (id, velocity);
        todo!("implemented by P06")
    }

    pub fn set_linear_velocity_handle(&mut self, handle: BodyHandle, velocity: Vec2) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_linear_velocity(handle.id, velocity)
    }

    pub fn set_angular_velocity(&mut self, id: BodyId, angular_velocity: f64) -> Result<(), PhysicsError> {
        let _ = (id, angular_velocity);
        todo!("implemented by P06")
    }

    pub fn set_angular_velocity_handle(
        &mut self,
        handle: BodyHandle,
        angular_velocity: f64,
    ) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_angular_velocity(handle.id, angular_velocity)
    }

    /// Drive a kinematic body smoothly toward `target_pose` over `dt`, setting its linear and
    /// angular velocities so dynamic bodies receive consistent pushing impulses during the step.
    pub fn set_kinematic_target(&mut self, id: BodyId, target_pose: Pose2, dt: f64) -> Result<(), PhysicsError> {
        let _ = (id, target_pose, dt);
        todo!("implemented by P06")
    }

    pub fn set_kinematic_target_handle(
        &mut self,
        handle: BodyHandle,
        target_pose: Pose2,
        dt: f64,
    ) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_kinematic_target(handle.id, target_pose, dt)
    }

    pub fn set_filter(&mut self, id: BodyId, filter: CollisionFilter) -> Result<(), PhysicsError> {
        let _ = (id, filter);
        todo!("implemented by P06")
    }

    pub fn set_filter_handle(&mut self, handle: BodyHandle, filter: CollisionFilter) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_filter(handle.id, filter)
    }

    pub fn set_enabled(&mut self, id: BodyId, enabled: bool) -> Result<(), PhysicsError> {
        let _ = (id, enabled);
        todo!("implemented by P06")
    }

    pub fn set_enabled_handle(&mut self, handle: BodyHandle, enabled: bool) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_enabled(handle.id, enabled)
    }

    pub fn wake_body(&mut self, id: BodyId) -> Result<(), PhysicsError> {
        let _ = id;
        todo!("implemented by P06")
    }

    pub fn wake_body_handle(&mut self, handle: BodyHandle) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.wake_body(handle.id)
    }

    pub fn set_sleeping(&mut self, id: BodyId, sleeping: bool) -> Result<(), PhysicsError> {
        let _ = (id, sleeping);
        todo!("implemented by P06")
    }

    pub fn set_sleeping_handle(&mut self, handle: BodyHandle, sleeping: bool) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_sleeping(handle.id, sleeping)
    }

    /// Number of currently active solid contact pairs involving `id`.
    pub fn active_contact_count(&self, id: BodyId) -> usize {
        self.active_contacts.iter().filter(|&&(a, b)| a == id || b == id).count()
    }

    /// Format deterministic CSV trace rows for the current tick matching the cross-architecture
    /// verification schema `step,body_id,px,py,rot,vx,vy,ang_vel,sleeping,contacts,digest`.
    pub fn format_trace_rows(&self) -> String {
        todo!("implemented by P06")
    }

    pub fn apply_force(&mut self, id: BodyId, force: Vec2) -> Result<(), PhysicsError> {
        let _ = (id, force);
        todo!("implemented by P06")
    }

    pub fn apply_force_handle(&mut self, handle: BodyHandle, force: Vec2) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.apply_force(handle.id, force)
    }

    pub fn apply_force_at_point(&mut self, id: BodyId, force: Vec2, world_point: Vec2) -> Result<(), PhysicsError> {
        let _ = (id, force, world_point);
        todo!("implemented by P06")
    }

    pub fn apply_force_at_point_handle(
        &mut self,
        handle: BodyHandle,
        force: Vec2,
        world_point: Vec2,
    ) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.apply_force_at_point(handle.id, force, world_point)
    }

    pub fn apply_torque(&mut self, id: BodyId, torque: f64) -> Result<(), PhysicsError> {
        let _ = (id, torque);
        todo!("implemented by P06")
    }

    pub fn apply_torque_handle(&mut self, handle: BodyHandle, torque: f64) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.apply_torque(handle.id, torque)
    }

    pub fn apply_impulse(&mut self, id: BodyId, impulse: Vec2) -> Result<(), PhysicsError> {
        let _ = (id, impulse);
        todo!("implemented by P06")
    }

    pub fn apply_impulse_handle(&mut self, handle: BodyHandle, impulse: Vec2) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.apply_impulse(handle.id, impulse)
    }

    pub fn apply_impulse_at_point(&mut self, id: BodyId, impulse: Vec2, world_point: Vec2) -> Result<(), PhysicsError> {
        let _ = (id, impulse, world_point);
        todo!("implemented by P06")
    }

    pub fn apply_impulse_at_point_handle(
        &mut self,
        handle: BodyHandle,
        impulse: Vec2,
        world_point: Vec2,
    ) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.apply_impulse_at_point(handle.id, impulse, world_point)
    }

    /// Advance the rigid-body world by one fixed timestep `dt > 0.0`.
    pub fn step(&mut self, dt: f64) -> Result<StepReport, PhysicsError> {
        let _ = dt;
        todo!("implemented by P06")
    }

    /// Advance by one standard Simivo 20 ms (`0.02` s) fixed step.
    pub fn step_fixed(&mut self) -> Result<StepReport, PhysicsError> {
        self.step(DEFAULT_FIXED_DT)
    }

    /// Deterministic FNV-1a digest over all simulation state (independent of insertion history).
    pub fn digest(&self) -> u64 {
        todo!("implemented by P06")
    }

    /// Capture a complete, self-verifying snapshot suitable for deterministic save/load.
    pub fn snapshot(&self) -> PhysicsSnapshot {
        todo!("implemented by P06")
    }

    /// Construct a fresh [`PhysicsWorld`] from a validated [`PhysicsSnapshot`].
    pub fn from_snapshot(snapshot: PhysicsSnapshot) -> Result<Self, PhysicsError> {
        let _ = snapshot;
        todo!("implemented by P06")
    }

    /// Atomically replace this world's state from `snapshot`; on error, `self` is unchanged.
    pub fn restore(&mut self, snapshot: PhysicsSnapshot) -> Result<(), PhysicsError> {
        let next = Self::from_snapshot(snapshot)?;
        *self = next;
        Ok(())
    }

    // --- Read-only spatial query pass-throughs ---

    pub fn query_point(&self, point: Vec2, filter: QueryFilter) -> Result<Vec<OverlapHit>, PhysicsError> {
        self.collision.query_point(point, filter)
    }

    pub fn query_aabb(&self, aabb: Aabb, filter: QueryFilter) -> Result<Vec<OverlapHit>, PhysicsError> {
        self.collision.query_aabb(aabb, filter)
    }

    pub fn query_shape(&self, shape: Shape, pose: Pose2, filter: QueryFilter) -> Result<Vec<OverlapHit>, PhysicsError> {
        self.collision.query_shape(shape, pose, filter)
    }

    pub fn query_contacts(
        &self,
        shape: Shape,
        pose: Pose2,
        filter: QueryFilter,
    ) -> Result<Vec<ContactHit>, PhysicsError> {
        self.collision.query_contacts(shape, pose, filter)
    }

    pub fn raycast_first(
        &self,
        ray: Ray,
        max_toi: f64,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
    ) -> Result<Option<RayHit>, PhysicsError> {
        self.collision.raycast_first(ray, max_toi, filter, overlap)
    }

    pub fn raycast_all(
        &self,
        ray: Ray,
        max_toi: f64,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
    ) -> Result<Vec<RayHit>, PhysicsError> {
        self.collision.raycast_all(ray, max_toi, filter, overlap)
    }

    pub fn sweep_first(
        &self,
        shape: Shape,
        pose: Pose2,
        motion: Vec2,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
    ) -> Result<Option<SweepHit>, PhysicsError> {
        self.collision.sweep_first(shape, pose, motion, filter, overlap)
    }

    pub fn sweep_all(
        &self,
        shape: Shape,
        pose: Pose2,
        motion: Vec2,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
    ) -> Result<Vec<SweepHit>, PhysicsError> {
        self.collision.sweep_all(shape, pose, motion, filter, overlap)
    }

    pub fn slide_move(
        &self,
        shape: Shape,
        pose: Pose2,
        motion: Vec2,
        filter: QueryFilter,
        config: SlideConfig,
    ) -> Result<SlideResult, PhysicsError> {
        crate::slide_move(&self.collision, shape, pose, motion, filter, config)
    }
}
