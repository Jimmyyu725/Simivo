//! Rigid body definitions, materials, mass properties, sleep state, and force/impulse accumulation.
//!
//! Public API frozen by P01; implementation and dynamics unit tests completed by P04.

use crate::{Collider, ColliderId, ColliderKind, CollisionFilter, PhysicsError, Pose2, Shape, Vec2};
use serde::{Deserialize, Serialize};

/// Stable host-assigned or world-allocated 64-bit rigid body identifier.
///
/// Shares the exact 64-bit key space with [`ColliderId`] so queries on
/// [`crate::PhysicsWorld`] map directly back to rigid bodies.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct BodyId(pub u64);

impl BodyId {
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

    #[inline]
    pub const fn to_collider_id(self) -> ColliderId {
        ColliderId(self.0)
    }

    #[inline]
    pub const fn from_collider_id(id: ColliderId) -> Self {
        Self(id.0)
    }
}

/// Generational rigid body handle scoped to a specific [`crate::PhysicsWorld`] generation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct BodyHandle {
    pub world_generation: u64,
    pub id: BodyId,
}

impl BodyHandle {
    #[inline]
    pub const fn new(world_generation: u64, id: BodyId) -> Self {
        Self { world_generation, id }
    }
}

/// Integration and collision response classification of a rigid body.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BodyType {
    /// Immovable body with zero inverse mass and zero inverse inertia.
    Static,
    /// Host-controlled moving body (infinite effective mass in collisions; pushes dynamic bodies).
    Kinematic,
    /// Fully simulated body responding to gravity, forces, impulses, and contact constraints.
    #[default]
    Dynamic,
}

/// Rule for combining two bodies' friction or restitution coefficients.
///
/// When two contacting materials specify different rules, precedence is
/// `Max > Multiply > Min > Average` so material combining is always commutative.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CombineRule {
    #[default]
    Average,
    Min,
    Max,
    Multiply,
}

impl CombineRule {
    #[inline]
    pub(crate) const fn rank(self) -> u8 {
        match self {
            Self::Average => 0,
            Self::Min => 1,
            Self::Multiply => 2,
            Self::Max => 3,
        }
    }

    #[inline]
    pub const fn resolve(a: Self, b: Self) -> Self {
        if a.rank() >= b.rank() { a } else { b }
    }

    #[inline]
    pub fn combine(self, a: f64, b: f64) -> f64 {
        match self {
            Self::Average => 0.5 * (a + b),
            Self::Min => a.min(b),
            Self::Max => a.max(b),
            Self::Multiply => a * b,
        }
    }
}

/// Surface material controlling kinetic/static friction, restitution (bounce), and default density.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Material {
    /// Kinetic (dynamic) Coulomb friction coefficient (`>= 0.0`).
    pub friction: f64,
    /// Static Coulomb friction coefficient (`>= friction`; defaults equal to `friction`).
    pub static_friction: f64,
    /// Coefficient of restitution in `[0.0, 1.0]`.
    pub restitution: f64,
    /// Mass per unit area (`>= 0.0`; must be `> 0.0` when auto-computing dynamic body mass).
    pub density: f64,
    pub friction_combine: CombineRule,
    pub restitution_combine: CombineRule,
}

impl Default for Material {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl Material {
    pub const DEFAULT: Self = Self {
        friction: 0.5,
        static_friction: 0.5,
        restitution: 0.0,
        density: 1.0,
        friction_combine: CombineRule::Average,
        restitution_combine: CombineRule::Average,
    };

    pub fn new(friction: f64, restitution: f64, density: f64) -> Result<Self, PhysicsError> {
        let mat = Self { friction, static_friction: friction, restitution, density, ..Self::DEFAULT };
        mat.validate()?;
        Ok(mat)
    }

    pub fn with_static_friction(mut self, static_friction: f64) -> Result<Self, PhysicsError> {
        self.static_friction = static_friction;
        self.validate()?;
        Ok(self)
    }

    pub fn with_combine_rules(mut self, friction_combine: CombineRule, restitution_combine: CombineRule) -> Self {
        self.friction_combine = friction_combine;
        self.restitution_combine = restitution_combine;
        self
    }

    pub fn validate(self) -> Result<(), PhysicsError> {
        if !(self.friction.is_finite()
            && self.static_friction.is_finite()
            && self.restitution.is_finite()
            && self.density.is_finite())
        {
            return Err(PhysicsError::NonFiniteValue);
        }
        if self.friction < 0.0
            || self.static_friction < self.friction
            || !(0.0..=1.0).contains(&self.restitution)
            || self.density < 0.0
        {
            return Err(PhysicsError::InvalidMaterial);
        }
        Ok(())
    }

    #[inline]
    pub fn combine_friction(a: Self, b: Self) -> f64 {
        CombineRule::resolve(a.friction_combine, b.friction_combine).combine(a.friction, b.friction)
    }

    #[inline]
    pub fn combine_static_friction(a: Self, b: Self) -> f64 {
        CombineRule::resolve(a.friction_combine, b.friction_combine)
            .combine(a.static_friction, b.static_friction)
            .max(Self::combine_friction(a, b))
    }

    #[inline]
    pub fn combine_restitution(a: Self, b: Self) -> f64 {
        CombineRule::resolve(a.restitution_combine, b.restitution_combine).combine(a.restitution, b.restitution)
    }
}

/// Mass and rotational moment of inertia properties for a 2D rigid body.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MassProperties {
    pub mass: f64,
    pub inv_mass: f64,
    pub inertia: f64,
    pub inv_inertia: f64,
    pub lock_rotation: bool,
}

impl Default for MassProperties {
    fn default() -> Self {
        Self::ZERO
    }
}

impl MassProperties {
    pub const ZERO: Self = Self { mass: 0.0, inv_mass: 0.0, inertia: 0.0, inv_inertia: 0.0, lock_rotation: false };

    /// Compute analytical 2D area mass and rotational inertia from `shape` and `density > 0.0`.
    ///
    /// Rejects [`Shape::Segment`] (zero area); use [`Self::from_mass_and_shape`] or [`Self::custom`]
    /// for dynamic thin segments.
    pub fn from_shape(shape: Shape, density: f64, lock_rotation: bool) -> Result<Self, PhysicsError> {
        let _ = (shape, density, lock_rotation);
        todo!("implemented by P04")
    }

    /// Compute analytical 2D rotational inertia for any [`Shape`] given an explicit `mass > 0.0`.
    pub fn from_mass_and_shape(shape: Shape, mass: f64, lock_rotation: bool) -> Result<Self, PhysicsError> {
        let _ = (shape, mass, lock_rotation);
        todo!("implemented by P04")
    }

    /// Construct explicit custom mass properties (`mass > 0.0`; `inertia > 0.0` unless `lock_rotation`).
    pub fn custom(mass: f64, inertia: f64, lock_rotation: bool) -> Result<Self, PhysicsError> {
        let _ = (mass, inertia, lock_rotation);
        todo!("implemented by P04")
    }

    /// Validate consistency of mass/inertia and inverse fields for `body_type`.
    pub fn validate_for(self, body_type: BodyType) -> Result<(), PhysicsError> {
        let _ = (self, body_type);
        todo!("implemented by P04")
    }
}

/// Construction descriptor for spawning or inserting a [`RigidBody`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RigidBodyDesc {
    pub body_type: BodyType,
    pub shape: Shape,
    pub pose: Pose2,
    pub linear_velocity: Vec2,
    pub angular_velocity: f64,
    pub material: Material,
    pub mass_override: Option<MassProperties>,
    pub lock_rotation: bool,
    pub linear_damping: f64,
    pub angular_damping: f64,
    pub gravity_scale: f64,
    pub can_sleep: bool,
    pub sleeping: bool,
    pub filter: CollisionFilter,
    pub kind: ColliderKind,
    pub enabled: bool,
    pub user_data: u64,
}

impl RigidBodyDesc {
    pub fn dynamic(shape: Shape, pose: Pose2) -> Self {
        Self {
            body_type: BodyType::Dynamic,
            shape,
            pose,
            linear_velocity: Vec2::ZERO,
            angular_velocity: 0.0,
            material: Material::DEFAULT,
            mass_override: None,
            lock_rotation: false,
            linear_damping: 0.0,
            angular_damping: 0.0,
            gravity_scale: 1.0,
            can_sleep: true,
            sleeping: false,
            filter: CollisionFilter::ALL,
            kind: ColliderKind::Solid,
            enabled: true,
            user_data: 0,
        }
    }

    pub fn static_body(shape: Shape, pose: Pose2) -> Self {
        Self { body_type: BodyType::Static, gravity_scale: 0.0, can_sleep: false, ..Self::dynamic(shape, pose) }
    }

    pub fn kinematic(shape: Shape, pose: Pose2) -> Self {
        Self { body_type: BodyType::Kinematic, gravity_scale: 0.0, can_sleep: false, ..Self::dynamic(shape, pose) }
    }

    pub fn sensor(shape: Shape, pose: Pose2) -> Self {
        Self {
            body_type: BodyType::Static,
            kind: ColliderKind::Sensor,
            gravity_scale: 0.0,
            can_sleep: false,
            ..Self::dynamic(shape, pose)
        }
    }

    #[inline]
    pub const fn with_velocity(mut self, linear: Vec2, angular: f64) -> Self {
        self.linear_velocity = linear;
        self.angular_velocity = angular;
        self
    }

    #[inline]
    pub const fn with_material(mut self, material: Material) -> Self {
        self.material = material;
        self
    }

    #[inline]
    pub const fn with_mass_properties(mut self, mass: MassProperties) -> Self {
        self.mass_override = Some(mass);
        self.lock_rotation = mass.lock_rotation;
        self
    }

    #[inline]
    pub const fn with_lock_rotation(mut self, lock: bool) -> Self {
        self.lock_rotation = lock;
        self
    }

    #[inline]
    pub const fn with_damping(mut self, linear: f64, angular: f64) -> Self {
        self.linear_damping = linear;
        self.angular_damping = angular;
        self
    }

    #[inline]
    pub const fn with_gravity_scale(mut self, scale: f64) -> Self {
        self.gravity_scale = scale;
        self
    }

    #[inline]
    pub const fn with_can_sleep(mut self, can_sleep: bool) -> Self {
        self.can_sleep = can_sleep;
        self
    }

    #[inline]
    pub const fn with_sleeping(mut self, sleeping: bool) -> Self {
        self.sleeping = sleeping;
        self
    }

    #[inline]
    pub const fn with_filter(mut self, filter: CollisionFilter) -> Self {
        self.filter = filter;
        self
    }

    #[inline]
    pub const fn with_kind(mut self, kind: ColliderKind) -> Self {
        self.kind = kind;
        self
    }

    #[inline]
    pub const fn with_enabled(mut self, enabled: bool) -> Self {
        self.enabled = enabled;
        self
    }

    #[inline]
    pub const fn with_user_data(mut self, user_data: u64) -> Self {
        self.user_data = user_data;
        self
    }
}

/// Complete live state of a 2D rigid body managed by [`crate::PhysicsWorld`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RigidBody {
    pub id: BodyId,
    pub body_type: BodyType,
    pub shape: Shape,
    pub pose: Pose2,
    pub linear_velocity: Vec2,
    pub angular_velocity: f64,
    pub force: Vec2,
    pub torque: f64,
    pub material: Material,
    pub mass: MassProperties,
    pub linear_damping: f64,
    pub angular_damping: f64,
    pub gravity_scale: f64,
    pub can_sleep: bool,
    pub sleeping: bool,
    /// Accumulated consecutive low-motion seconds toward sleeping (`>= 0.0`).
    pub sleep_timer: f64,
    pub filter: CollisionFilter,
    pub kind: ColliderKind,
    pub enabled: bool,
    pub user_data: u64,
}

impl RigidBody {
    /// Construct and validate a [`RigidBody`] from `id` and `desc`.
    pub fn from_desc(id: BodyId, desc: RigidBodyDesc) -> Result<Self, PhysicsError> {
        let _ = (id, desc);
        todo!("implemented by P04")
    }

    /// Validate all fields of this rigid body (used on construction and snapshot restore).
    pub fn validate(&self) -> Result<(), PhysicsError> {
        todo!("implemented by P04")
    }

    /// Project this rigid body into the corresponding [`Collider`] for spatial queries.
    #[inline]
    pub fn to_collider(&self) -> Collider {
        Collider {
            id: self.id.to_collider_id(),
            shape: self.shape,
            pose: self.pose,
            filter: self.filter,
            kind: self.kind,
            enabled: self.enabled,
            user_data: self.user_data,
        }
    }

    /// Velocity of a world-space point fixed on this body (`v + omega x r`).
    #[inline]
    pub fn velocity_at_point(&self, world_point: Vec2) -> Vec2 {
        let r = world_point - self.pose.translation;
        Vec2::new(
            self.linear_velocity.x - self.angular_velocity * r.y,
            self.linear_velocity.y + self.angular_velocity * r.x,
        )
    }

    /// Accumulate a force applied at the body's center of mass (dynamic bodies only).
    pub fn apply_force(&mut self, force: Vec2) -> Result<(), PhysicsError> {
        let _ = force;
        todo!("implemented by P04")
    }

    /// Accumulate a force applied at a world-space point, inducing both linear force and torque.
    pub fn apply_force_at_point(&mut self, force: Vec2, world_point: Vec2) -> Result<(), PhysicsError> {
        let _ = (force, world_point);
        todo!("implemented by P04")
    }

    /// Accumulate a scalar 2D torque about the body center (dynamic bodies only).
    pub fn apply_torque(&mut self, torque: f64) -> Result<(), PhysicsError> {
        let _ = torque;
        todo!("implemented by P04")
    }

    /// Apply an immediate linear impulse at the body's center of mass (dynamic bodies only).
    pub fn apply_impulse(&mut self, impulse: Vec2) -> Result<(), PhysicsError> {
        let _ = impulse;
        todo!("implemented by P04")
    }

    /// Apply an immediate impulse at a world-space point, changing linear and angular velocities.
    pub fn apply_impulse_at_point(&mut self, impulse: Vec2, world_point: Vec2) -> Result<(), PhysicsError> {
        let _ = (impulse, world_point);
        todo!("implemented by P04")
    }

    /// Zero accumulated force and torque.
    #[inline]
    pub fn clear_forces(&mut self) {
        self.force = Vec2::ZERO;
        self.torque = 0.0;
    }

    /// Wake this body immediately if it is asleep.
    #[inline]
    pub fn wake(&mut self) {
        self.sleeping = false;
        self.sleep_timer = 0.0;
    }

    /// Put a dynamic body to sleep (zeroing residual velocities and forces) if `can_sleep` is enabled.
    #[inline]
    pub fn put_to_sleep(&mut self) {
        if self.body_type == BodyType::Dynamic && self.can_sleep {
            self.sleeping = true;
            self.linear_velocity = Vec2::ZERO;
            self.angular_velocity = 0.0;
            self.force = Vec2::ZERO;
            self.torque = 0.0;
        }
    }

    /// True if this dynamic body is awake and active in dynamics integration.
    #[inline]
    pub const fn is_awake_dynamic(&self) -> bool {
        self.enabled && self.body_type == BodyType::Dynamic && !self.sleeping
    }

    /// Integrate velocities over `dt` (gravity, accumulated forces/torques, damping, speed caps).
    pub(crate) fn integrate_velocities(
        &mut self,
        gravity: Vec2,
        dt: f64,
        max_linear_speed: f64,
        max_angular_speed: f64,
    ) {
        let _ = (gravity, dt, max_linear_speed, max_angular_speed);
        todo!("implemented by P04")
    }

    /// Integrate pose over `dt` using deterministic trigonometry (dynamic and kinematic bodies).
    pub(crate) fn integrate_pose(&mut self, dt: f64) {
        let _ = dt;
        todo!("implemented by P04")
    }
}
