//! Rigid body definitions, materials, mass properties, sleep state, and force/impulse accumulation.
//!
//! Public API frozen by P01; implementation and dynamics unit tests completed by P04.

use crate::math::canonical_f64;
use crate::{
    Collider, ColliderId, ColliderKind, CollisionFilter, PhysicsError, Pose2, Rot2, Shape, SnapshotErrorKind, Vec2,
};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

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

    fn finalize(mass: f64, inertia: f64, lock_rotation: bool) -> Result<Self, PhysicsError> {
        if !mass.is_finite() || mass <= 0.0 {
            return Err(PhysicsError::InvalidMass);
        }
        let inv_mass = 1.0 / mass;
        if !inv_mass.is_finite() || inv_mass <= 0.0 {
            return Err(PhysicsError::InvalidMass);
        }
        let (final_inertia, inv_inertia) = if lock_rotation {
            (0.0, 0.0)
        } else {
            if !inertia.is_finite() || inertia <= 0.0 {
                return Err(PhysicsError::InvalidMass);
            }
            let inv_i = 1.0 / inertia;
            if !inv_i.is_finite() || inv_i <= 0.0 {
                return Err(PhysicsError::InvalidMass);
            }
            (canonical_f64(inertia), canonical_f64(inv_i))
        };
        Ok(Self {
            mass: canonical_f64(mass),
            inv_mass: canonical_f64(inv_mass),
            inertia: final_inertia,
            inv_inertia,
            lock_rotation,
        })
    }

    #[inline]
    fn canonical_zero(self) -> Self {
        Self {
            mass: canonical_f64(self.mass),
            inv_mass: canonical_f64(self.inv_mass),
            inertia: canonical_f64(self.inertia),
            inv_inertia: canonical_f64(self.inv_inertia),
            lock_rotation: self.lock_rotation,
        }
    }

    /// Compute analytical 2D area mass and rotational inertia from `shape` and `density > 0.0`.
    ///
    /// Rejects [`Shape::Segment`] (zero area); use [`Self::from_mass_and_shape`] or [`Self::custom`]
    /// for dynamic thin segments.
    pub fn from_shape(shape: Shape, density: f64, lock_rotation: bool) -> Result<Self, PhysicsError> {
        shape.validate()?;
        if !density.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if density <= 0.0 {
            return Err(PhysicsError::InvalidMass);
        }
        let (mass, inertia) = match shape {
            Shape::Circle { radius } => {
                let r2 = radius * radius;
                let mass = density * (PI * r2);
                let inertia = 0.5 * mass * r2;
                (mass, inertia)
            }
            Shape::Box { half_extents } => {
                let width = 2.0 * half_extents.x;
                let height = 2.0 * half_extents.y;
                let mass = density * (width * height);
                let inertia = mass * (width * width + height * height) / 12.0;
                (mass, inertia)
            }
            Shape::Capsule { a, b, radius } => {
                let len_sq = (b - a).length_squared();
                let len = len_sq.sqrt();
                let center = (a + b) * 0.5;
                let r2 = radius * radius;
                let m_rect = density * (2.0 * radius * len);
                let m_circle = density * (PI * r2);
                let mass = m_rect + m_circle;
                let i_rect = m_rect * (len_sq + 4.0 * r2) / 12.0;
                let i_caps = m_circle * (0.5 * r2 + 0.25 * len_sq + (4.0 * radius * len) / (3.0 * PI));
                let inertia = i_rect + i_caps + mass * center.length_squared();
                (mass, inertia)
            }
            Shape::Segment { .. } => return Err(PhysicsError::InvalidMass),
        };
        Self::finalize(mass, inertia, lock_rotation)
    }

    /// Compute analytical 2D rotational inertia for any [`Shape`] given an explicit `mass > 0.0`.
    pub fn from_mass_and_shape(shape: Shape, mass: f64, lock_rotation: bool) -> Result<Self, PhysicsError> {
        shape.validate()?;
        if !mass.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if mass <= 0.0 {
            return Err(PhysicsError::InvalidMass);
        }
        let inertia = match shape {
            Shape::Circle { radius } => {
                let r2 = radius * radius;
                0.5 * mass * r2
            }
            Shape::Box { half_extents } => {
                let width = 2.0 * half_extents.x;
                let height = 2.0 * half_extents.y;
                mass * (width * width + height * height) / 12.0
            }
            Shape::Capsule { a, b, radius } => {
                let len_sq = (b - a).length_squared();
                let len = len_sq.sqrt();
                let center = (a + b) * 0.5;
                let r2 = radius * radius;
                let denom = 2.0 * len + PI * radius;
                if !denom.is_finite() || denom <= 0.0 {
                    return Err(PhysicsError::InvalidMass);
                }
                let m_rect = mass * (2.0 * len / denom);
                let m_circle = mass * (PI * radius / denom);
                let i_rect = m_rect * (len_sq + 4.0 * r2) / 12.0;
                let i_caps = m_circle * (0.5 * r2 + 0.25 * len_sq + (4.0 * radius * len) / (3.0 * PI));
                i_rect + i_caps + mass * center.length_squared()
            }
            Shape::Segment { a, b } => {
                let len_sq = (b - a).length_squared();
                let center = (a + b) * 0.5;
                mass * len_sq / 12.0 + mass * center.length_squared()
            }
        };
        Self::finalize(mass, inertia, lock_rotation)
    }

    /// Construct explicit custom mass properties (`mass > 0.0`; `inertia > 0.0` unless `lock_rotation`).
    pub fn custom(mass: f64, inertia: f64, lock_rotation: bool) -> Result<Self, PhysicsError> {
        if !(mass.is_finite() && inertia.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        Self::finalize(mass, inertia, lock_rotation)
    }

    /// Validate consistency of mass/inertia and inverse fields for `body_type`.
    pub fn validate_for(self, body_type: BodyType) -> Result<(), PhysicsError> {
        if !(self.mass.is_finite()
            && self.inv_mass.is_finite()
            && self.inertia.is_finite()
            && self.inv_inertia.is_finite())
        {
            return Err(PhysicsError::NonFiniteValue);
        }
        match body_type {
            BodyType::Static | BodyType::Kinematic => {
                if self.mass != 0.0 || self.inv_mass != 0.0 || self.inertia != 0.0 || self.inv_inertia != 0.0 {
                    return Err(PhysicsError::InvalidMass);
                }
            }
            BodyType::Dynamic => {
                if self.mass <= 0.0 || self.inv_mass <= 0.0 {
                    return Err(PhysicsError::InvalidMass);
                }
                let expected = 1.0 / self.mass;
                let tol = 1e-9 * self.inv_mass.max(1.0);
                if !expected.is_finite() || (self.inv_mass - expected).abs() > tol {
                    return Err(PhysicsError::InvalidMass);
                }
                if self.lock_rotation {
                    if self.inertia != 0.0 || self.inv_inertia != 0.0 {
                        return Err(PhysicsError::InvalidMass);
                    }
                } else {
                    if self.inertia <= 0.0 || self.inv_inertia <= 0.0 {
                        return Err(PhysicsError::InvalidMass);
                    }
                    let expected = 1.0 / self.inertia;
                    let tol = 1e-9 * self.inv_inertia.max(1.0);
                    if !expected.is_finite() || (self.inv_inertia - expected).abs() > tol {
                        return Err(PhysicsError::InvalidMass);
                    }
                }
            }
        }
        Ok(())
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
        desc.shape.validate()?;
        desc.pose.validate()?;
        desc.material.validate()?;
        if !(desc.linear_velocity.is_finite()
            && desc.angular_velocity.is_finite()
            && desc.gravity_scale.is_finite()
            && desc.linear_damping.is_finite()
            && desc.angular_damping.is_finite())
        {
            return Err(PhysicsError::NonFiniteValue);
        }
        if desc.linear_damping < 0.0 || desc.angular_damping < 0.0 {
            return Err(PhysicsError::InvalidDamping);
        }

        let (mass, linear_velocity, angular_velocity, can_sleep) = match desc.body_type {
            BodyType::Static => (MassProperties::ZERO, Vec2::ZERO, 0.0, false),
            BodyType::Kinematic => (
                MassProperties::ZERO,
                desc.linear_velocity.canonical_zero(),
                canonical_f64(desc.angular_velocity),
                false,
            ),
            BodyType::Dynamic => {
                let mass = match desc.mass_override {
                    Some(mut override_mass) => {
                        override_mass.validate_for(BodyType::Dynamic)?;
                        if desc.lock_rotation && !override_mass.lock_rotation {
                            override_mass.inertia = 0.0;
                            override_mass.inv_inertia = 0.0;
                            override_mass.lock_rotation = true;
                        }
                        override_mass.canonical_zero()
                    }
                    None => MassProperties::from_shape(desc.shape, desc.material.density, desc.lock_rotation)?,
                };
                (mass, desc.linear_velocity.canonical_zero(), canonical_f64(desc.angular_velocity), desc.can_sleep)
            }
        };

        let mut body = Self {
            id,
            body_type: desc.body_type,
            shape: canonical_shape(desc.shape),
            pose: canonical_pose(desc.pose)?,
            linear_velocity,
            angular_velocity,
            force: Vec2::ZERO,
            torque: 0.0,
            material: canonical_material(desc.material),
            mass,
            linear_damping: canonical_f64(desc.linear_damping),
            angular_damping: canonical_f64(desc.angular_damping),
            gravity_scale: canonical_f64(desc.gravity_scale),
            can_sleep,
            sleeping: false,
            sleep_timer: 0.0,
            filter: desc.filter,
            kind: desc.kind,
            enabled: desc.enabled,
            user_data: desc.user_data,
        };
        if desc.sleeping && body.can_sleep {
            body.put_to_sleep();
        }
        Ok(body)
    }

    /// Validate all fields of this rigid body (used on construction and snapshot restore).
    pub fn validate(&self) -> Result<(), PhysicsError> {
        self.shape.validate()?;
        self.pose.validate()?;
        self.material.validate()?;
        self.mass.validate_for(self.body_type)?;
        if !(self.linear_velocity.is_finite()
            && self.angular_velocity.is_finite()
            && self.force.is_finite()
            && self.torque.is_finite()
            && self.gravity_scale.is_finite()
            && self.linear_damping.is_finite()
            && self.angular_damping.is_finite()
            && self.sleep_timer.is_finite())
        {
            return Err(PhysicsError::NonFiniteValue);
        }
        if self.linear_damping < 0.0 || self.angular_damping < 0.0 {
            return Err(PhysicsError::InvalidDamping);
        }
        let invalid_sleep = self.sleeping && (self.body_type != BodyType::Dynamic || !self.can_sleep);
        if self.sleep_timer < 0.0 || invalid_sleep {
            return Err(PhysicsError::InvalidSnapshot(SnapshotErrorKind::InvalidBodyState));
        }
        Ok(())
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
        if !force.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if self.body_type != BodyType::Dynamic || !self.enabled {
            return Ok(());
        }
        let next_force = (self.force + force).canonical_zero();
        if !next_force.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if force != Vec2::ZERO {
            self.wake();
        }
        self.force = next_force;
        Ok(())
    }

    /// Accumulate a force applied at a world-space point, inducing both linear force and torque.
    pub fn apply_force_at_point(&mut self, force: Vec2, world_point: Vec2) -> Result<(), PhysicsError> {
        if !(force.is_finite() && world_point.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        if self.body_type != BodyType::Dynamic || !self.enabled {
            return Ok(());
        }
        let next_force = (self.force + force).canonical_zero();
        let next_torque = if self.mass.lock_rotation {
            canonical_f64(self.torque)
        } else {
            let r = world_point - self.pose.translation;
            canonical_f64(self.torque + r.perp_dot(force))
        };
        if !(next_force.is_finite() && next_torque.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        if force != Vec2::ZERO {
            self.wake();
        }
        self.force = next_force;
        self.torque = next_torque;
        Ok(())
    }

    /// Accumulate a scalar 2D torque about the body center (dynamic bodies only).
    pub fn apply_torque(&mut self, torque: f64) -> Result<(), PhysicsError> {
        if !torque.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if self.body_type != BodyType::Dynamic || !self.enabled || self.mass.lock_rotation {
            return Ok(());
        }
        let next_torque = canonical_f64(self.torque + torque);
        if !next_torque.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if torque != 0.0 {
            self.wake();
        }
        self.torque = next_torque;
        Ok(())
    }

    /// Apply an immediate linear impulse at the body's center of mass (dynamic bodies only).
    pub fn apply_impulse(&mut self, impulse: Vec2) -> Result<(), PhysicsError> {
        if !impulse.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if self.body_type != BodyType::Dynamic || !self.enabled {
            return Ok(());
        }
        let next_vel = (self.linear_velocity + impulse * self.mass.inv_mass).canonical_zero();
        if !next_vel.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if impulse != Vec2::ZERO {
            self.wake();
        }
        self.linear_velocity = next_vel;
        Ok(())
    }

    /// Apply an immediate impulse at a world-space point, changing linear and angular velocities.
    pub fn apply_impulse_at_point(&mut self, impulse: Vec2, world_point: Vec2) -> Result<(), PhysicsError> {
        if !(impulse.is_finite() && world_point.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        if self.body_type != BodyType::Dynamic || !self.enabled {
            return Ok(());
        }
        let next_lin = (self.linear_velocity + impulse * self.mass.inv_mass).canonical_zero();
        let next_ang = if self.mass.lock_rotation {
            canonical_f64(self.angular_velocity)
        } else {
            let r = world_point - self.pose.translation;
            canonical_f64(self.angular_velocity + r.perp_dot(impulse) * self.mass.inv_inertia)
        };
        if !(next_lin.is_finite() && next_ang.is_finite()) {
            return Err(PhysicsError::NonFiniteValue);
        }
        if impulse != Vec2::ZERO {
            self.wake();
        }
        self.linear_velocity = next_lin;
        self.angular_velocity = next_ang;
        Ok(())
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
        self.enabled && matches!(self.body_type, BodyType::Dynamic) && !self.sleeping
    }

    /// Integrate velocities over `dt` (gravity, accumulated forces/torques, damping, speed caps).
    pub(crate) fn integrate_velocities(
        &mut self,
        gravity: Vec2,
        dt: f64,
        max_linear_speed: f64,
        max_angular_speed: f64,
    ) {
        if !self.is_awake_dynamic() {
            return;
        }
        let accel = gravity * self.gravity_scale + self.force * self.mass.inv_mass;
        self.linear_velocity += accel * dt;
        if self.mass.lock_rotation {
            self.angular_velocity = 0.0;
        } else {
            self.angular_velocity += self.torque * self.mass.inv_inertia * dt;
        }

        let lin_factor = 1.0 / (1.0 + self.linear_damping * dt);
        let ang_factor = 1.0 / (1.0 + self.angular_damping * dt);
        self.linear_velocity *= lin_factor;
        self.angular_velocity *= ang_factor;

        let speed_sq = self.linear_velocity.length_squared();
        let max_speed_sq = max_linear_speed * max_linear_speed;
        if speed_sq > max_speed_sq {
            if speed_sq.is_finite() {
                let speed = speed_sq.sqrt();
                if speed > 0.0 {
                    self.linear_velocity *= max_linear_speed / speed;
                }
            } else {
                let max_comp = self.linear_velocity.x.abs().max(self.linear_velocity.y.abs());
                if let Some(dir) = (self.linear_velocity / max_comp).try_normalize() {
                    self.linear_velocity = dir * max_linear_speed;
                }
            }
        }
        self.angular_velocity = self.angular_velocity.clamp(-max_angular_speed, max_angular_speed);

        self.linear_velocity = self.linear_velocity.canonical_zero();
        self.angular_velocity = canonical_f64(self.angular_velocity);
        self.force = Vec2::ZERO;
        self.torque = 0.0;
    }

    /// Integrate pose over `dt` using deterministic trigonometry (dynamic and kinematic bodies).
    pub(crate) fn integrate_pose(&mut self, dt: f64) {
        if !self.enabled {
            return;
        }
        let can_rotate = match self.body_type {
            BodyType::Static => return,
            BodyType::Kinematic => true,
            BodyType::Dynamic if self.sleeping => return,
            BodyType::Dynamic => !self.mass.lock_rotation,
        };
        self.pose.translation = (self.pose.translation + self.linear_velocity * dt).canonical_zero();
        if can_rotate && self.angular_velocity != 0.0 {
            let delta = self.angular_velocity * dt;
            if let Ok(next_rot) = self.pose.rotation.rotate_delta(delta) {
                self.pose.rotation = next_rot;
            }
        }
    }
}

fn canonical_material(mat: Material) -> Material {
    Material {
        friction: canonical_f64(mat.friction),
        static_friction: canonical_f64(mat.static_friction),
        restitution: canonical_f64(mat.restitution),
        density: canonical_f64(mat.density),
        friction_combine: mat.friction_combine,
        restitution_combine: mat.restitution_combine,
    }
}

fn canonical_shape(shape: Shape) -> Shape {
    match shape {
        Shape::Circle { radius } => Shape::Circle { radius: canonical_f64(radius) },
        Shape::Box { half_extents } => Shape::Box { half_extents: half_extents.canonical_zero() },
        Shape::Capsule { a, b, radius } => {
            Shape::Capsule { a: a.canonical_zero(), b: b.canonical_zero(), radius: canonical_f64(radius) }
        }
        Shape::Segment { a, b } => Shape::Segment { a: a.canonical_zero(), b: b.canonical_zero() },
    }
}

fn canonical_pose(pose: Pose2) -> Result<Pose2, PhysicsError> {
    let rotation = if pose.rotation.cos() == 0.0 || pose.rotation.sin() == 0.0 {
        Rot2::from_cos_sin(canonical_f64(pose.rotation.cos()), canonical_f64(pose.rotation.sin()))?
    } else {
        pose.rotation
    };
    Ok(Pose2::new(pose.translation.canonical_zero(), rotation))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_close(actual: f64, expected: f64, tol: f64) {
        let err = (actual - expected).abs();
        assert!(err <= tol, "expected {expected}, got {actual} (err={err}, tol={tol})");
    }

    #[test]
    fn integrate_free_fall_symplectic_euler() {
        let shape = Shape::circle(1.0).unwrap();
        let desc = RigidBodyDesc::dynamic(shape, Pose2::from_xy(2.0, 10.0));
        let mut body = RigidBody::from_desc(BodyId::new(1), desc).unwrap();
        let gravity = Vec2::new(0.0, -10.0);
        let dt = 0.02;
        let steps = 50_u32;
        for _ in 0..steps {
            body.integrate_velocities(gravity, dt, 1000.0, 50.0);
            body.integrate_pose(dt);
        }
        let n = f64::from(steps);
        let expected_vy = -10.0 * n * dt;
        let expected_y = 10.0 + (-10.0) * dt * dt * n * (n + 1.0) * 0.5;
        assert_close(body.linear_velocity.x, 0.0, 1e-15);
        assert_close(body.linear_velocity.y, expected_vy, 1e-12);
        assert_close(body.pose.translation.x, 2.0, 1e-15);
        assert_close(body.pose.translation.y, expected_y, 1e-12);
        assert_eq!(body.force, Vec2::ZERO);
        assert_eq!(body.torque, 0.0);
    }

    #[test]
    fn integrate_damping_and_speed_clamping() {
        let shape = Shape::box_half_extents(Vec2::new(1.0, 0.5)).unwrap();
        let desc = RigidBodyDesc::dynamic(shape, Pose2::IDENTITY)
            .with_velocity(Vec2::new(12.0, -6.0), 8.0)
            .with_damping(500.0, 200.0);
        let mut body = RigidBody::from_desc(BodyId::new(2), desc).unwrap();
        let dt = 1.0;
        let mut prev_vx = body.linear_velocity.x;
        let mut prev_vy = body.linear_velocity.y;
        let mut prev_ang = body.angular_velocity;
        for _ in 0..20 {
            body.integrate_velocities(Vec2::ZERO, dt, 1000.0, 50.0);
            assert!(body.linear_velocity.x > 0.0 && body.linear_velocity.x < prev_vx);
            assert!(body.linear_velocity.y < 0.0 && body.linear_velocity.y > prev_vy);
            assert!(body.angular_velocity > 0.0 && body.angular_velocity < prev_ang);
            prev_vx = body.linear_velocity.x;
            prev_vy = body.linear_velocity.y;
            prev_ang = body.angular_velocity;
        }

        let fast_desc = RigidBodyDesc::dynamic(shape, Pose2::IDENTITY).with_velocity(Vec2::new(300.0, 400.0), -80.0);
        let mut fast = RigidBody::from_desc(BodyId::new(3), fast_desc).unwrap();
        fast.integrate_velocities(Vec2::ZERO, 0.02, 50.0, 12.0);
        assert_close(fast.linear_velocity.x, 30.0, 1e-12);
        assert_close(fast.linear_velocity.y, 40.0, 1e-12);
        assert_close(fast.angular_velocity, -12.0, 1e-12);

        // Overflow-safe speed clamp when speed_sq overflows f64.
        let huge_desc = RigidBodyDesc::dynamic(shape, Pose2::IDENTITY).with_velocity(Vec2::new(3e200, 4e200), 0.0);
        let mut huge = RigidBody::from_desc(BodyId::new(4), huge_desc).unwrap();
        huge.integrate_velocities(Vec2::ZERO, 0.02, 50.0, 12.0);
        assert_close(huge.linear_velocity.x, 30.0, 1e-11);
        assert_close(huge.linear_velocity.y, 40.0, 1e-11);
    }

    #[test]
    fn integrate_guards_static_kinematic_sleeping_locked_and_disabled() {
        let shape = Shape::circle(0.5).unwrap();
        let static_desc = RigidBodyDesc::static_body(shape, Pose2::from_xy(1.0, 2.0));
        let mut static_body = RigidBody::from_desc(BodyId::new(10), static_desc).unwrap();
        static_body.integrate_velocities(Vec2::new(0.0, -9.81), 0.1, 100.0, 10.0);
        static_body.integrate_pose(0.1);
        assert_eq!(static_body.pose, Pose2::from_xy(1.0, 2.0));
        assert_eq!(static_body.linear_velocity, Vec2::ZERO);

        let kin_desc = RigidBodyDesc::kinematic(shape, Pose2::IDENTITY)
            .with_velocity(Vec2::new(3.0, -4.0), 0.5)
            .with_damping(10.0, 10.0);
        let mut kin = RigidBody::from_desc(BodyId::new(11), kin_desc).unwrap();
        kin.integrate_velocities(Vec2::new(0.0, -9.81), 0.2, 1.0, 0.1);
        assert_eq!(kin.linear_velocity, Vec2::new(3.0, -4.0));
        assert_eq!(kin.angular_velocity, 0.5);
        kin.integrate_pose(0.2);
        assert_close(kin.pose.translation.x, 0.6, 1e-12);
        assert_close(kin.pose.translation.y, -0.8, 1e-12);
        assert_close(kin.pose.rotation.angle_radians(), 0.1, 1e-12);

        let locked_desc = RigidBodyDesc::dynamic(shape, Pose2::IDENTITY)
            .with_lock_rotation(true)
            .with_velocity(Vec2::new(1.0, 0.0), 5.0);
        let mut locked = RigidBody::from_desc(BodyId::new(12), locked_desc).unwrap();
        locked.integrate_velocities(Vec2::ZERO, 0.1, 100.0, 10.0);
        assert_eq!(locked.angular_velocity, 0.0);
        locked.integrate_pose(0.1);
        assert_eq!(locked.pose.rotation, Rot2::IDENTITY);
        assert_close(locked.pose.translation.x, 0.1, 1e-12);

        let sleep_desc = RigidBodyDesc::dynamic(shape, Pose2::from_xy(5.0, 5.0)).with_sleeping(true);
        let mut sleeping = RigidBody::from_desc(BodyId::new(13), sleep_desc).unwrap();
        sleeping.integrate_velocities(Vec2::new(0.0, -9.81), 0.1, 100.0, 10.0);
        sleeping.integrate_pose(0.1);
        assert_eq!(sleeping.pose, Pose2::from_xy(5.0, 5.0));
        assert_eq!(sleeping.linear_velocity, Vec2::ZERO);

        let disabled_desc = RigidBodyDesc::dynamic(shape, Pose2::from_xy(7.0, 8.0))
            .with_velocity(Vec2::new(2.0, 3.0), 1.0)
            .with_enabled(false);
        let mut disabled = RigidBody::from_desc(BodyId::new(14), disabled_desc).unwrap();
        disabled.integrate_velocities(Vec2::new(0.0, -9.81), 0.1, 100.0, 10.0);
        disabled.integrate_pose(0.1);
        assert_eq!(disabled.pose, Pose2::from_xy(7.0, 8.0));
        assert_eq!(disabled.linear_velocity, Vec2::new(2.0, 3.0));
    }
}
