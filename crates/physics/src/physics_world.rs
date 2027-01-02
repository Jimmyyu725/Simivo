//! Deterministic 2D rigid-body simulation world with spatial queries, events, and save/restore.
//!
//! Public API frozen by P01; implementation and snapshot/replay tests completed by P06.

use crate::math::canonical_f64;
use crate::snapshot::{SnapshotDigestView, compute_snapshot_digest, compute_state_digest};
use crate::solver::SolverContact;
use crate::{
    Aabb, BodyHandle, BodyId, BodyType, ColliderKind, CollisionFilter, CollisionWorld, ContactHit, DEFAULT_CELL_SIZE,
    InitialOverlapPolicy, OverlapHit, PHYSICS_SNAPSHOT_VERSION, PhysicsError, PhysicsSnapshot, Pose2, QueryFilter, Ray,
    RayHit, RigidBody, RigidBodyDesc, Rot2, Shape, SlideConfig, SlideResult, SnapshotErrorKind, SolverConfig,
    StepReport, SweepHit, Vec2,
};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};
use std::fmt::Write as _;

/// Default fixed simulation step (20 ms = 50 Hz, aligned with Simivo fixed-step scenes).
pub const DEFAULT_FIXED_DT: f64 = 0.02;

#[inline]
fn canonical_trace_f64(value: f64) -> f64 {
    if value.abs() < 0.5e-9 { 0.0 } else { canonical_f64(value) }
}

#[inline]
fn poses_bit_equal(a: Pose2, b: Pose2) -> bool {
    a.translation.x.to_bits() == b.translation.x.to_bits()
        && a.translation.y.to_bits() == b.translation.y.to_bits()
        && a.rotation.cos().to_bits() == b.rotation.cos().to_bits()
        && a.rotation.sin().to_bits() == b.rotation.sin().to_bits()
}

#[inline]
fn aabbs_overlap_with_margin(a: Aabb, b: Aabb, margin: f64) -> bool {
    a.min.x <= b.max.x + margin
        && a.max.x + margin >= b.min.x
        && a.min.y <= b.max.y + margin
        && a.max.y + margin >= b.min.y
}

#[inline]
fn is_waking_body(body: &RigidBody) -> bool {
    if !body.enabled {
        return false;
    }
    match body.body_type {
        BodyType::Dynamic => !body.sleeping,
        BodyType::Kinematic => body.linear_velocity != Vec2::ZERO || body.angular_velocity != 0.0,
        BodyType::Static => false,
    }
}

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
        let gravity = gravity.canonical_zero();
        if gravity != self.gravity {
            self.gravity = gravity;
            let mut queue = Vec::new();
            for (&id, body) in &mut self.bodies {
                if body.body_type == BodyType::Dynamic && body.sleeping && body.gravity_scale != 0.0 {
                    body.wake();
                    queue.push(id);
                }
            }
            self.propagate_dynamic_wakes_over_active_contacts(queue, None);
        }
        Ok(())
    }

    #[inline]
    pub const fn solver_config(&self) -> SolverConfig {
        self.solver
    }

    pub fn set_solver_config(&mut self, solver: SolverConfig) -> Result<(), PhysicsError> {
        solver.validate()?;
        self.solver = solver;
        if !solver.allow_sleep {
            for body in self.bodies.values_mut() {
                if body.sleeping {
                    body.wake();
                }
            }
        }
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
        self.tick = 0;
        self.bodies.clear();
        self.slot_generations.clear();
        self.free_slots.clear();
        self.active_contacts.clear();
        self.active_sensors.clear();
        self.collision.clear();
    }

    /// Clear all bodies, reset `tick` to `0`, and increment [`Self::world_generation`],
    /// invalidating all previously issued [`BodyHandle`]s.
    pub fn reset(&mut self) -> Result<u64, PhysicsError> {
        let next = self.world_generation.checked_add(1).ok_or(PhysicsError::SlotExhausted)?;
        let _ = self.collision.reset()?;
        self.world_generation = next;
        self.tick = 0;
        self.bodies.clear();
        self.slot_generations.clear();
        self.free_slots.clear();
        self.active_contacts.clear();
        self.active_sensors.clear();
        Ok(next)
    }

    pub fn spawn_body(&mut self, desc: RigidBodyDesc) -> Result<BodyHandle, PhysicsError> {
        let mut body = RigidBody::from_desc(BodyId(0), desc)?;
        let id = self.allocate_spawn_id()?;
        body.id = id;
        self.collision.insert(body.to_collider())?;
        self.bodies.insert(id, body);
        Ok(BodyHandle::new(self.world_generation, id))
    }

    pub fn insert_body(&mut self, id: BodyId, desc: RigidBodyDesc) -> Result<(), PhysicsError> {
        if self.bodies.contains_key(&id) {
            return Err(PhysicsError::DuplicateBody { id });
        }
        let body = RigidBody::from_desc(id, desc)?;
        self.collision.insert(body.to_collider())?;
        self.reserve_host_id_against_free_slot(id);
        self.bodies.insert(id, body);
        Ok(())
    }

    pub fn despawn_body(&mut self, handle: BodyHandle) -> Result<RigidBody, PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.remove_body(handle.id).ok_or(PhysicsError::StaleBodyHandle { handle })
    }

    pub fn remove_body(&mut self, id: BodyId) -> Option<RigidBody> {
        let removed_aabb = self.bodies.get(&id)?.to_collider().aabb();
        self.wake_sleepers_around(id, removed_aabb);
        self.remove_active_pairs_for(id);
        let body = self.bodies.remove(&id)?;
        let _ = self.collision.remove(id.to_collider_id());
        self.retire_slot(id);
        Some(body)
    }

    pub fn set_pose(&mut self, id: BodyId, pose: Pose2) -> Result<(), PhysicsError> {
        pose.validate()?;
        let rotation = if pose.rotation.cos() == 0.0 || pose.rotation.sin() == 0.0 {
            Rot2::from_cos_sin(canonical_f64(pose.rotation.cos()), canonical_f64(pose.rotation.sin()))?
        } else {
            pose.rotation
        };
        let pose = Pose2::new(pose.translation.canonical_zero(), rotation);
        let old_aabb = self.bodies.get(&id).ok_or(PhysicsError::UnknownBody { id })?.to_collider().aabb();
        self.wake_sleepers_around(id, old_aabb);
        self.collision.set_pose(id.to_collider_id(), pose)?;
        let new_aabb = {
            let body = self.bodies.get_mut(&id).ok_or(PhysicsError::UnknownBody { id })?;
            body.pose = pose;
            if body.body_type == BodyType::Dynamic {
                body.wake();
            }
            body.to_collider().aabb()
        };
        self.wake_sleepers_around(id, new_aabb);
        Ok(())
    }

    pub fn set_pose_handle(&mut self, handle: BodyHandle, pose: Pose2) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_pose(handle.id, pose)
    }

    pub fn set_linear_velocity(&mut self, id: BodyId, velocity: Vec2) -> Result<(), PhysicsError> {
        if !velocity.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        let velocity = velocity.canonical_zero();
        let (body_type, body_aabb) = {
            let body = self.bodies.get_mut(&id).ok_or(PhysicsError::UnknownBody { id })?;
            let body_type = body.body_type;
            match body_type {
                BodyType::Static => {}
                BodyType::Kinematic => {
                    body.linear_velocity = velocity;
                }
                BodyType::Dynamic => {
                    body.linear_velocity = velocity;
                    body.wake();
                }
            }
            (body_type, body.to_collider().aabb())
        };
        if body_type == BodyType::Kinematic && velocity != Vec2::ZERO {
            self.wake_sleepers_around(id, body_aabb);
        }
        Ok(())
    }

    pub fn set_linear_velocity_handle(&mut self, handle: BodyHandle, velocity: Vec2) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_linear_velocity(handle.id, velocity)
    }

    pub fn set_angular_velocity(&mut self, id: BodyId, angular_velocity: f64) -> Result<(), PhysicsError> {
        if !angular_velocity.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        let angular_velocity = canonical_f64(angular_velocity);
        let (body_type, body_aabb) = {
            let body = self.bodies.get_mut(&id).ok_or(PhysicsError::UnknownBody { id })?;
            let body_type = body.body_type;
            match body_type {
                BodyType::Static => {}
                BodyType::Kinematic => {
                    body.angular_velocity = angular_velocity;
                }
                BodyType::Dynamic => {
                    body.angular_velocity = if body.mass.lock_rotation { 0.0 } else { angular_velocity };
                    body.wake();
                }
            }
            (body_type, body.to_collider().aabb())
        };
        if body_type == BodyType::Kinematic && angular_velocity != 0.0 {
            self.wake_sleepers_around(id, body_aabb);
        }
        Ok(())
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
        target_pose.validate()?;
        if !dt.is_finite() || dt <= 0.0 {
            return Err(PhysicsError::InvalidTimestep);
        }
        let (body_type, current_pose, body_aabb) = {
            let body = self.bodies.get(&id).ok_or(PhysicsError::UnknownBody { id })?;
            (body.body_type, body.pose, body.to_collider().aabb())
        };
        let linear_velocity = ((target_pose.translation - current_pose.translation) / dt).canonical_zero();
        let delta_rot = target_pose.rotation.mul(current_pose.rotation.inverse());
        let angular_velocity = canonical_f64(delta_rot.angle_radians() / dt);
        if !linear_velocity.is_finite() || !angular_velocity.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if body_type != BodyType::Static
            && let Some(body) = self.bodies.get_mut(&id)
        {
            body.linear_velocity = linear_velocity;
            body.angular_velocity =
                if body_type == BodyType::Dynamic && body.mass.lock_rotation { 0.0 } else { angular_velocity };
            if body_type == BodyType::Dynamic {
                body.wake();
            }
        }
        if body_type != BodyType::Static && (linear_velocity != Vec2::ZERO || angular_velocity != 0.0) {
            self.wake_sleepers_around(id, body_aabb);
        }
        Ok(())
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
        let (old_filter, body_aabb) = {
            let body = self.bodies.get(&id).ok_or(PhysicsError::UnknownBody { id })?;
            (body.filter, body.to_collider().aabb())
        };
        if old_filter == filter {
            return Ok(());
        }
        self.collision.set_filter(id.to_collider_id(), filter)?;
        if let Some(body) = self.bodies.get_mut(&id) {
            body.filter = filter;
            if body.body_type == BodyType::Dynamic {
                body.wake();
            }
        }
        self.wake_sleepers_around(id, body_aabb);
        Ok(())
    }

    pub fn set_filter_handle(&mut self, handle: BodyHandle, filter: CollisionFilter) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_filter(handle.id, filter)
    }

    pub fn set_enabled(&mut self, id: BodyId, enabled: bool) -> Result<(), PhysicsError> {
        let (was_enabled, body_aabb) = {
            let body = self.bodies.get(&id).ok_or(PhysicsError::UnknownBody { id })?;
            (body.enabled, body.to_collider().aabb())
        };
        if was_enabled == enabled {
            return Ok(());
        }
        if !enabled {
            self.wake_sleepers_around(id, body_aabb);
            self.remove_active_pairs_for(id);
        }
        self.collision.set_enabled(id.to_collider_id(), enabled)?;
        if let Some(body) = self.bodies.get_mut(&id) {
            body.enabled = enabled;
            if enabled && body.body_type == BodyType::Dynamic {
                body.wake();
            }
        }
        if enabled {
            self.wake_sleepers_around(id, body_aabb);
        }
        Ok(())
    }

    pub fn set_enabled_handle(&mut self, handle: BodyHandle, enabled: bool) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.set_enabled(handle.id, enabled)
    }

    pub fn wake_body(&mut self, id: BodyId) -> Result<(), PhysicsError> {
        let body = self.bodies.get_mut(&id).ok_or(PhysicsError::UnknownBody { id })?;
        body.wake();
        Ok(())
    }

    pub fn wake_body_handle(&mut self, handle: BodyHandle) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.wake_body(handle.id)
    }

    pub fn set_sleeping(&mut self, id: BodyId, sleeping: bool) -> Result<(), PhysicsError> {
        let body = self.bodies.get_mut(&id).ok_or(PhysicsError::UnknownBody { id })?;
        if sleeping {
            body.put_to_sleep();
        } else {
            body.wake();
        }
        Ok(())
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
        let world_digest = self.digest();
        let mut out = String::with_capacity(self.bodies.len().saturating_mul(96));
        for body in self.bodies.values() {
            let _ = writeln!(
                out,
                "{},{},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{},{},{world_digest:016x}",
                self.tick,
                body.id.0,
                canonical_trace_f64(body.pose.translation.x),
                canonical_trace_f64(body.pose.translation.y),
                canonical_trace_f64(body.pose.rotation.angle_radians()),
                canonical_trace_f64(body.linear_velocity.x),
                canonical_trace_f64(body.linear_velocity.y),
                canonical_trace_f64(body.angular_velocity),
                u8::from(body.sleeping),
                self.active_contact_count(body.id),
            );
        }
        out
    }

    pub fn apply_force(&mut self, id: BodyId, force: Vec2) -> Result<(), PhysicsError> {
        if !force.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        let body = self.bodies.get_mut(&id).ok_or(PhysicsError::UnknownBody { id })?;
        body.apply_force(force)
    }

    pub fn apply_force_handle(&mut self, handle: BodyHandle, force: Vec2) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.apply_force(handle.id, force)
    }

    pub fn apply_force_at_point(&mut self, id: BodyId, force: Vec2, world_point: Vec2) -> Result<(), PhysicsError> {
        if !(force.is_finite() && world_point.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        let body = self.bodies.get_mut(&id).ok_or(PhysicsError::UnknownBody { id })?;
        body.apply_force_at_point(force, world_point)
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
        if !torque.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        let body = self.bodies.get_mut(&id).ok_or(PhysicsError::UnknownBody { id })?;
        body.apply_torque(torque)
    }

    pub fn apply_torque_handle(&mut self, handle: BodyHandle, torque: f64) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.apply_torque(handle.id, torque)
    }

    pub fn apply_impulse(&mut self, id: BodyId, impulse: Vec2) -> Result<(), PhysicsError> {
        if !impulse.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        let body = self.bodies.get_mut(&id).ok_or(PhysicsError::UnknownBody { id })?;
        body.apply_impulse(impulse)
    }

    pub fn apply_impulse_handle(&mut self, handle: BodyHandle, impulse: Vec2) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleBodyHandle { handle });
        }
        self.apply_impulse(handle.id, impulse)
    }

    pub fn apply_impulse_at_point(&mut self, id: BodyId, impulse: Vec2, world_point: Vec2) -> Result<(), PhysicsError> {
        if !(impulse.is_finite() && world_point.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        let body = self.bodies.get_mut(&id).ok_or(PhysicsError::UnknownBody { id })?;
        body.apply_impulse_at_point(impulse, world_point)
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
        if !dt.is_finite() || dt <= 0.0 {
            return Err(PhysicsError::InvalidTimestep);
        }
        let next_tick = self.tick.checked_add(1).ok_or(PhysicsError::SlotExhausted)?;
        self.tick = next_tick;

        // Phase 1: wake propagation before contact detection.
        self.wake_before_integration();

        // Phase 2: broadphase + narrowphase solid contact detection at current poses,
        // support-loss wake, and contact-island wake propagation (standard semi-implicit Euler
        // ordering so resting bodies experience zero per-step static-friction creep).
        let overlapping = self.collision.overlapping_pairs(false);
        let mut contacts: Vec<SolverContact> = Vec::new();
        for pair in overlapping {
            let a = BodyId::from_collider_id(pair.a);
            let b = BodyId::from_collider_id(pair.b);
            let (Some(body_a), Some(body_b)) = (self.bodies.get(&a), self.bodies.get(&b)) else {
                continue;
            };
            if body_a.body_type == BodyType::Static && body_b.body_type == BodyType::Static {
                continue;
            }
            if let Some(manifold) =
                crate::manifold::contact_manifold(body_a.shape, body_a.pose, body_b.shape, body_b.pose)
            {
                contacts.push(SolverContact { a, b, manifold });
            }
        }

        // Wake any sleeping dynamic body that lost a prior support contact.
        for &(a, b) in &self.active_contacts {
            if contacts.binary_search_by_key(&(a, b), |c| (c.a, c.b)).is_err() {
                if let Some(body_a) = self.bodies.get_mut(&a)
                    && body_a.body_type == BodyType::Dynamic
                    && body_a.sleeping
                {
                    body_a.wake();
                }
                if let Some(body_b) = self.bodies.get_mut(&b)
                    && body_b.body_type == BodyType::Dynamic
                    && body_b.sleeping
                {
                    body_b.wake();
                }
            }
        }

        // Fixed-point wake propagation across detected solid contact islands before integration.
        self.propagate_contact_wakes(&contacts);

        // Phase 3: velocity integration in ascending BodyId order.
        for body in self.bodies.values_mut() {
            body.integrate_velocities(self.gravity, dt, self.solver.max_linear_speed, self.solver.max_angular_speed);
        }

        // Phase 4: sequential impulse velocity solve + defensive speed re-clamp.
        let impulses = crate::solver::solve_velocities(&mut self.bodies, &contacts, self.solver);
        let max_lin = self.solver.max_linear_speed;
        let max_ang = self.solver.max_angular_speed;
        for body in self.bodies.values_mut() {
            if !body.is_awake_dynamic() {
                continue;
            }
            let speed = body.linear_velocity.length();
            if speed > max_lin {
                if speed.is_finite() {
                    let scale = max_lin / speed;
                    body.linear_velocity = (body.linear_velocity * scale).canonical_zero();
                } else {
                    let max_comp = body.linear_velocity.x.abs().max(body.linear_velocity.y.abs());
                    if let Some(dir) = (body.linear_velocity / max_comp).try_normalize() {
                        body.linear_velocity = (dir * max_lin).canonical_zero();
                    }
                }
            } else {
                body.linear_velocity = body.linear_velocity.canonical_zero();
            }
            body.angular_velocity = canonical_f64(body.angular_velocity.clamp(-max_ang, max_ang));
        }

        // Phase 5: pose integration using constraint-solved velocities and broadphase sync.
        for (&id, body) in &mut self.bodies {
            let old_pose = body.pose;
            body.integrate_pose(dt);
            if !poses_bit_equal(old_pose, body.pose) {
                let _ = self.collision.set_pose(id.to_collider_id(), body.pose);
            }
        }

        // Phase 6: positional stabilization and broadphase re-sync.
        crate::solver::solve_positions(&mut self.bodies, &contacts, self.solver);
        for (&id, body) in &self.bodies {
            if !body.is_awake_dynamic() {
                continue;
            }
            let cid = id.to_collider_id();
            let unchanged = self.collision.get(cid).is_some_and(|c| poses_bit_equal(c.pose, body.pose));
            if !unchanged {
                let _ = self.collision.set_pose(cid, body.pose);
            }
        }

        // Phase 7: island-consistent sleep state update.
        self.update_sleep_states(&contacts, dt);

        // Phase 8: post-step sensor overlap detection and canonical collision/sensor event diffing.
        let current_sensors = self.collect_sensor_overlaps();
        let (collision_events, sensor_events) = crate::solver::diff_events(
            &self.bodies,
            &contacts,
            &impulses,
            &current_sensors,
            &mut self.active_contacts,
            &mut self.active_sensors,
        );

        Ok(StepReport {
            tick: self.tick,
            active_contacts: self.active_contacts.len(),
            active_sensors: self.active_sensors.len(),
            collision_events,
            sensor_events,
        })
    }

    /// Advance by one standard Simivo 20 ms (`0.02` s) fixed step.
    pub fn step_fixed(&mut self) -> Result<StepReport, PhysicsError> {
        self.step(DEFAULT_FIXED_DT)
    }

    /// Deterministic FNV-1a digest over all simulation state (independent of insertion history).
    pub fn digest(&self) -> u64 {
        let free_slots = self.sorted_free_slots();
        compute_state_digest(SnapshotDigestView {
            version: PHYSICS_SNAPSHOT_VERSION,
            world_generation: self.world_generation,
            tick: self.tick,
            gravity: self.gravity,
            cell_size: self.cell_size(),
            solver: self.solver,
            bodies: self.bodies.values(),
            slot_generations: &self.slot_generations,
            free_slots: &free_slots,
            active_contacts: self.active_contacts.iter().copied(),
            active_sensors: self.active_sensors.iter().copied(),
        })
    }

    /// Capture a complete, self-verifying snapshot suitable for deterministic save/load.
    pub fn snapshot(&self) -> PhysicsSnapshot {
        let mut snap = PhysicsSnapshot {
            version: PHYSICS_SNAPSHOT_VERSION,
            world_generation: self.world_generation,
            tick: self.tick,
            gravity: self.gravity,
            cell_size: self.cell_size(),
            solver: self.solver,
            bodies: self.bodies.values().copied().collect(),
            slot_generations: self.slot_generations.clone(),
            free_slots: self.sorted_free_slots(),
            active_contacts: self.active_contacts.iter().copied().collect(),
            active_sensors: self.active_sensors.iter().copied().collect(),
            digest: 0,
        };
        snap.digest = compute_snapshot_digest(&snap);
        snap
    }

    /// Construct a fresh [`PhysicsWorld`] from a validated [`PhysicsSnapshot`].
    pub fn from_snapshot(snapshot: PhysicsSnapshot) -> Result<Self, PhysicsError> {
        snapshot.validate()?;
        let mut collision = CollisionWorld::new(snapshot.cell_size)?;
        collision.set_world_generation(snapshot.world_generation);
        let mut bodies = BTreeMap::new();
        for body in snapshot.bodies {
            collision.insert(body.to_collider())?;
            bodies.insert(body.id, body);
        }
        let free_slots: BinaryHeap<Reverse<u32>> = snapshot.free_slots.into_iter().map(Reverse).collect();
        let active_contacts: BTreeSet<(BodyId, BodyId)> = snapshot.active_contacts.into_iter().collect();
        let active_sensors: BTreeSet<(BodyId, BodyId)> = snapshot.active_sensors.into_iter().collect();
        let world = Self {
            world_generation: snapshot.world_generation,
            tick: snapshot.tick,
            gravity: snapshot.gravity.canonical_zero(),
            solver: snapshot.solver,
            bodies,
            slot_generations: snapshot.slot_generations,
            free_slots,
            active_contacts,
            active_sensors,
            collision,
        };
        if world.digest() != snapshot.digest {
            return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::DigestMismatch));
        }
        Ok(world)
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

    // --- Internal slot pool, wake propagation, and island sleeping helpers ---

    #[inline]
    fn wake_margin(&self) -> f64 {
        (self.solver.slop * 4.0).max(0.02)
    }

    fn sorted_free_slots(&self) -> Vec<u32> {
        let mut slots: Vec<u32> = self.free_slots.iter().map(|&Reverse(slot)| slot).collect();
        slots.sort_unstable();
        slots
    }

    fn remove_active_pairs_for(&mut self, id: BodyId) {
        self.active_contacts.retain(|&(a, b)| a != id && b != id);
        self.active_sensors.retain(|&(sensor, other)| sensor != id && other != id);
    }

    fn wake_sleepers_around(&mut self, source_id: BodyId, source_aabb: Aabb) {
        let mut queue: Vec<BodyId> = Vec::new();

        for &(a, b) in &self.active_contacts {
            let other = if a == source_id {
                b
            } else if b == source_id {
                a
            } else {
                continue;
            };
            if let Some(body) = self.bodies.get_mut(&other)
                && body.body_type == BodyType::Dynamic
                && body.sleeping
            {
                body.wake();
                queue.push(other);
            }
        }

        let expanded = source_aabb.expand(self.wake_margin()).unwrap_or(source_aabb);
        if let Ok(hits) = self.collision.query_aabb(expanded, QueryFilter::ALL) {
            for hit in hits {
                let other = BodyId::from_collider_id(hit.collider);
                if other == source_id {
                    continue;
                }
                if let Some(body) = self.bodies.get_mut(&other)
                    && body.body_type == BodyType::Dynamic
                    && body.sleeping
                {
                    body.wake();
                    queue.push(other);
                }
            }
        }

        self.propagate_dynamic_wakes_over_active_contacts(queue, Some(source_id));
    }

    fn propagate_dynamic_wakes_over_active_contacts(&mut self, mut queue: Vec<BodyId>, skip_id: Option<BodyId>) {
        if queue.is_empty() {
            return;
        }
        let mut head = 0;
        while head < queue.len() {
            let curr = queue[head];
            head += 1;
            for &(a, b) in &self.active_contacts {
                let other = if a == curr {
                    b
                } else if b == curr {
                    a
                } else {
                    continue;
                };
                if skip_id == Some(other) {
                    continue;
                }
                if let Some(body) = self.bodies.get_mut(&other)
                    && body.body_type == BodyType::Dynamic
                    && body.sleeping
                {
                    body.wake();
                    queue.push(other);
                }
            }
        }
    }

    fn collect_sensor_overlaps(&self) -> BTreeSet<(BodyId, BodyId)> {
        let mut current_sensors = BTreeSet::new();
        let mut hits = Vec::new();
        for (&sensor_id, sensor_body) in &self.bodies {
            if !sensor_body.enabled || sensor_body.kind != ColliderKind::Sensor {
                continue;
            }
            let filter = QueryFilter {
                mask: sensor_body.filter.mask,
                querier_layers: Some(sensor_body.filter.membership),
                include_solids: true,
                include_sensors: true,
                exclude: Some(sensor_id.to_collider_id()),
                exclude_handle: None,
            };
            if self.collision.query_shape_into(sensor_body.shape, sensor_body.pose, filter, &mut hits).is_ok() {
                for hit in &hits {
                    let other_id = BodyId::from_collider_id(hit.collider);
                    if self.bodies.contains_key(&other_id) {
                        current_sensors.insert((sensor_id, other_id));
                    }
                }
            }
        }
        current_sensors
    }

    fn wake_before_integration(&mut self) {
        if !self.solver.allow_sleep {
            for body in self.bodies.values_mut() {
                if body.sleeping {
                    body.wake();
                }
            }
            return;
        }

        let margin = self.wake_margin();
        let mut queue: Vec<BodyId> = Vec::new();

        for &(a, b) in &self.active_contacts {
            let Some(&body_a) = self.bodies.get(&a) else {
                if let Some(body_b) = self.bodies.get_mut(&b)
                    && body_b.body_type == BodyType::Dynamic
                    && body_b.sleeping
                {
                    body_b.wake();
                    queue.push(b);
                }
                continue;
            };
            let Some(&body_b) = self.bodies.get(&b) else {
                if let Some(body_a_mut) = self.bodies.get_mut(&a)
                    && body_a_mut.body_type == BodyType::Dynamic
                    && body_a_mut.sleeping
                {
                    body_a_mut.wake();
                    queue.push(a);
                }
                continue;
            };

            let a_sleeping = body_a.body_type == BodyType::Dynamic && body_a.sleeping;
            let b_sleeping = body_b.body_type == BodyType::Dynamic && body_b.sleeping;
            if !a_sleeping && !b_sleeping {
                continue;
            }

            let separated = !body_a.enabled
                || !body_b.enabled
                || !body_a.filter.interacts_with(body_b.filter)
                || !aabbs_overlap_with_margin(body_a.to_collider().aabb(), body_b.to_collider().aabb(), margin);

            let a_waking = is_waking_body(&body_a);
            let b_waking = is_waking_body(&body_b);

            if a_sleeping
                && (separated || b_waking)
                && let Some(body_a_mut) = self.bodies.get_mut(&a)
            {
                body_a_mut.wake();
                queue.push(a);
            }
            if b_sleeping
                && (separated || a_waking)
                && let Some(body_b_mut) = self.bodies.get_mut(&b)
            {
                body_b_mut.wake();
                queue.push(b);
            }
        }

        self.propagate_dynamic_wakes_over_active_contacts(queue, None);
    }

    fn propagate_contact_wakes(&mut self, contacts: &[SolverContact]) {
        let mut changed = true;
        while changed {
            changed = false;
            for contact in contacts {
                let a_waking = self.bodies.get(&contact.a).is_some_and(is_waking_body);
                let b_waking = self.bodies.get(&contact.b).is_some_and(is_waking_body);
                if a_waking
                    && !b_waking
                    && let Some(body_b) = self.bodies.get_mut(&contact.b)
                    && body_b.body_type == BodyType::Dynamic
                    && body_b.sleeping
                {
                    body_b.wake();
                    changed = true;
                }
                if b_waking
                    && !a_waking
                    && let Some(body_a) = self.bodies.get_mut(&contact.a)
                    && body_a.body_type == BodyType::Dynamic
                    && body_a.sleeping
                {
                    body_a.wake();
                    changed = true;
                }
            }
        }
    }

    fn update_sleep_states(&mut self, contacts: &[SolverContact], dt: f64) {
        if !self.solver.allow_sleep {
            return;
        }

        let mut has_ready_awake = false;
        for body in self.bodies.values_mut() {
            if !body.is_awake_dynamic() {
                continue;
            }
            if !body.can_sleep {
                body.sleep_timer = 0.0;
                continue;
            }
            let lin_speed = body.linear_velocity.length();
            let ang_speed = body.angular_velocity.abs();
            if lin_speed <= self.solver.sleep_linear_threshold && ang_speed <= self.solver.sleep_angular_threshold {
                body.sleep_timer = (body.sleep_timer + dt).min(self.solver.sleep_time_threshold);
                if body.sleep_timer >= self.solver.sleep_time_threshold {
                    has_ready_awake = true;
                }
            } else {
                body.sleep_timer = 0.0;
            }
        }

        if !has_ready_awake {
            return;
        }

        // Group contacting dynamic bodies into islands (never bridging across Static bodies)
        // so stacked bodies enter sleep together without alternating wake-up livelock.
        let mut adj: BTreeMap<BodyId, Vec<BodyId>> = BTreeMap::new();
        let mut blocked_by_kinematic: BTreeSet<BodyId> = BTreeSet::new();
        for contact in contacts {
            let (Some(body_a), Some(body_b)) = (self.bodies.get(&contact.a), self.bodies.get(&contact.b)) else {
                continue;
            };
            match (body_a.body_type, body_b.body_type) {
                (BodyType::Dynamic, BodyType::Dynamic) => {
                    adj.entry(contact.a).or_default().push(contact.b);
                    adj.entry(contact.b).or_default().push(contact.a);
                }
                (BodyType::Dynamic, BodyType::Kinematic)
                    if body_b.linear_velocity != Vec2::ZERO || body_b.angular_velocity != 0.0 =>
                {
                    blocked_by_kinematic.insert(contact.a);
                }
                (BodyType::Kinematic, BodyType::Dynamic)
                    if body_a.linear_velocity != Vec2::ZERO || body_a.angular_velocity != 0.0 =>
                {
                    blocked_by_kinematic.insert(contact.b);
                }
                _ => {}
            }
        }

        let mut visited: BTreeSet<BodyId> = BTreeSet::new();
        let mut to_sleep: Vec<BodyId> = Vec::new();
        let mut stack: Vec<BodyId> = Vec::new();
        let mut component: Vec<BodyId> = Vec::new();

        for (&start_id, start_body) in &self.bodies {
            if !start_body.is_awake_dynamic() || visited.contains(&start_id) {
                continue;
            }
            component.clear();
            stack.push(start_id);
            visited.insert(start_id);
            let mut island_can_sleep = true;

            while let Some(curr_id) = stack.pop() {
                component.push(curr_id);
                let Some(curr_body) = self.bodies.get(&curr_id) else {
                    continue;
                };
                if blocked_by_kinematic.contains(&curr_id) {
                    island_can_sleep = false;
                }
                if curr_body.is_awake_dynamic()
                    && (!curr_body.can_sleep || curr_body.sleep_timer < self.solver.sleep_time_threshold)
                {
                    island_can_sleep = false;
                }
                if let Some(neighbors) = adj.get(&curr_id) {
                    for &nbr in neighbors {
                        if visited.insert(nbr) {
                            stack.push(nbr);
                        }
                    }
                }
            }

            if island_can_sleep {
                to_sleep.extend_from_slice(&component);
            }
        }

        for id in to_sleep {
            if let Some(body) = self.bodies.get_mut(&id) {
                body.put_to_sleep();
            }
        }
    }

    fn allocate_spawn_id(&mut self) -> Result<BodyId, PhysicsError> {
        while let Some(Reverse(index)) = self.free_slots.pop() {
            let Some(slot_gen) = self.slot_generations.get_mut(index as usize) else {
                continue;
            };
            let mut generation = (*slot_gen).max(1);
            loop {
                let id = BodyId::from_parts(generation, index);
                if !self.bodies.contains_key(&id) {
                    *slot_gen = generation;
                    return Ok(id);
                }
                let Some(next) = generation.checked_add(1) else {
                    *slot_gen = u32::MAX;
                    break;
                };
                generation = next;
            }
        }

        let index = u32::try_from(self.slot_generations.len()).map_err(|_| PhysicsError::SlotExhausted)?;
        let mut generation = 1_u32;
        loop {
            let id = BodyId::from_parts(generation, index);
            if !self.bodies.contains_key(&id) {
                self.slot_generations.push(generation);
                return Ok(id);
            }
            let Some(next) = generation.checked_add(1) else {
                return Err(PhysicsError::SlotExhausted);
            };
            generation = next;
        }
    }

    fn retire_slot(&mut self, id: BodyId) {
        let index = id.index();
        let generation = id.generation();
        if let Some(slot_gen) = self.slot_generations.get_mut(index as usize)
            && *slot_gen == generation
        {
            let mut next = generation;
            while let Some(candidate) = next.checked_add(1) {
                next = candidate;
                if !self.bodies.contains_key(&BodyId::from_parts(next, index)) {
                    *slot_gen = next;
                    self.free_slots.push(Reverse(index));
                    return;
                }
            }
            *slot_gen = u32::MAX;
        }
    }

    fn reserve_host_id_against_free_slot(&mut self, id: BodyId) {
        let index = id.index();
        let generation = id.generation();
        if let Some(slot_gen) = self.slot_generations.get_mut(index as usize)
            && *slot_gen == generation
        {
            let mut next = generation;
            while let Some(candidate) = next.checked_add(1) {
                next = candidate;
                if !self.bodies.contains_key(&BodyId::from_parts(next, index)) {
                    *slot_gen = next;
                    return;
                }
            }
            *slot_gen = u32::MAX;
            let remaining: Vec<Reverse<u32>> = self.free_slots.drain().filter(|&Reverse(slot)| slot != index).collect();
            self.free_slots = BinaryHeap::from(remaining);
        }
    }
}
