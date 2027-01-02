//! Deterministic Sequential Impulse contact solver and collision/sensor event tracking.
//!
//! Public API frozen by P01; implementation and solver tests completed by P05.

use crate::{BodyId, ContactManifold, PhysicsError, RigidBody, Vec2};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// Tuning parameters for the deterministic 2D sequential-impulse rigid-body solver.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SolverConfig {
    /// Projected Gauss-Seidel velocity constraint iterations per step (default `10`).
    pub velocity_iterations: u8,
    /// Nonlinear positional stabilization iterations per step (default `4`).
    pub position_iterations: u8,
    /// Penetration allowance ignored by positional correction to prevent resting jitter (default `0.005`).
    pub slop: f64,
    /// Fraction of excess penetration corrected per position iteration in `(0.0, 1.0]` (default `0.2`).
    pub baumgarte: f64,
    /// Minimum normal closing speed required before restitution bounce activates (default `1.0`).
    pub restitution_threshold: f64,
    /// Maximum linear speed clamp (`> 0.0`, default `1000.0`).
    pub max_linear_speed: f64,
    /// Maximum angular speed clamp in rad/s (`> 0.0`, default `50.0`).
    pub max_angular_speed: f64,
    /// Enable automatic resting body sleep (default `true`).
    pub allow_sleep: bool,
    /// Linear speed threshold below which a body accumulates sleep time (default `0.05`).
    pub sleep_linear_threshold: f64,
    /// Angular speed threshold (rad/s) below which a body accumulates sleep time (default `0.05`).
    pub sleep_angular_threshold: f64,
    /// Continuous quiescent duration in seconds before entering sleep (default `0.5`).
    pub sleep_time_threshold: f64,
}

impl Default for SolverConfig {
    fn default() -> Self {
        Self {
            velocity_iterations: 10,
            position_iterations: 4,
            slop: 0.005,
            baumgarte: 0.2,
            restitution_threshold: 1.0,
            max_linear_speed: 1000.0,
            max_angular_speed: 50.0,
            allow_sleep: true,
            sleep_linear_threshold: 0.05,
            sleep_angular_threshold: 0.05,
            sleep_time_threshold: 0.5,
        }
    }
}

impl SolverConfig {
    pub fn validate(self) -> Result<(), PhysicsError> {
        if !(self.slop.is_finite()
            && self.baumgarte.is_finite()
            && self.restitution_threshold.is_finite()
            && self.max_linear_speed.is_finite()
            && self.max_angular_speed.is_finite()
            && self.sleep_linear_threshold.is_finite()
            && self.sleep_angular_threshold.is_finite()
            && self.sleep_time_threshold.is_finite())
        {
            return Err(PhysicsError::NonFiniteValue);
        }
        if self.velocity_iterations == 0
            || self.position_iterations == 0
            || self.slop < 0.0
            || self.baumgarte <= 0.0
            || self.baumgarte > 1.0
            || self.restitution_threshold < 0.0
            || self.max_linear_speed <= 0.0
            || self.max_angular_speed <= 0.0
            || self.sleep_linear_threshold < 0.0
            || self.sleep_angular_threshold < 0.0
            || self.sleep_time_threshold <= 0.0
        {
            return Err(PhysicsError::InvalidSolverConfig);
        }
        Ok(())
    }
}

/// Lifecycle stage of a solid-solid collision pair across fixed steps.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum CollisionEventKind {
    Started,
    Persisted,
    Ended,
}

/// Deterministic solid-solid collision event emitted by [`crate::PhysicsWorld::step`].
///
/// Always ordered canonically by ascending `(a, b)` with `a < b`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CollisionEvent {
    pub kind: CollisionEventKind,
    pub a: BodyId,
    pub b: BodyId,
    pub user_data_a: u64,
    pub user_data_b: u64,
    /// Unit contact normal pointing from `b` toward `a` (`Vec2::ZERO` for `Ended`).
    pub normal: Vec2,
    /// Representative world contact point (`Vec2::ZERO` for `Ended`).
    pub point: Vec2,
    /// Maximum manifold penetration depth (`0.0` for `Ended`).
    pub max_depth: f64,
    /// Total non-negative normal impulse applied during this step (`0.0` for `Ended`).
    pub total_normal_impulse: f64,
    /// Total absolute tangential friction impulse applied during this step (`0.0` for `Ended`).
    pub total_tangent_impulse: f64,
}

/// Lifecycle stage of a sensor overlap pair across fixed steps.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum SensorEventKind {
    Entered,
    Persisted,
    Exited,
}

/// Deterministic sensor overlap event emitted by [`crate::PhysicsWorld::step`].
///
/// Always ordered canonically by ascending `(sensor, other)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SensorEvent {
    pub kind: SensorEventKind,
    pub sensor: BodyId,
    pub other: BodyId,
    pub sensor_user_data: u64,
    pub other_user_data: u64,
}

/// Summary returned by one [`crate::PhysicsWorld::step`] call.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct StepReport {
    pub tick: u64,
    pub active_contacts: usize,
    pub active_sensors: usize,
    pub collision_events: Vec<CollisionEvent>,
    pub sensor_events: Vec<SensorEvent>,
}

/// Internal contact constraint input passed from [`crate::PhysicsWorld`] to the solver.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SolverContact {
    pub a: BodyId,
    pub b: BodyId,
    pub manifold: ContactManifold,
}

/// Internal impulse summary per solved contact pair `(a < b)`.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct SolvedImpulse {
    pub total_normal_impulse: f64,
    pub total_tangent_impulse: f64,
}

/// Solve velocity constraints (normal impulse, restitution, Coulomb friction) deterministically
/// in canonical pair order, returning applied impulse totals per pair.
pub(crate) fn solve_velocities(
    bodies: &mut BTreeMap<BodyId, RigidBody>,
    contacts: &[SolverContact],
    config: SolverConfig,
) -> Vec<SolvedImpulse> {
    let _ = (bodies, contacts, config);
    todo!("implemented by P05")
}

/// Run iterative positional stabilization to eliminate remaining overlap without adding velocity.
pub(crate) fn solve_positions(
    bodies: &mut BTreeMap<BodyId, RigidBody>,
    contacts: &[SolverContact],
    config: SolverConfig,
) {
    let _ = (bodies, contacts, config);
    todo!("implemented by P05")
}

/// Compute canonical [`CollisionEvent`] and [`SensorEvent`] diffs against prior active sets,
/// updating `active_contacts` and `active_sensors` in place.
pub(crate) fn diff_events(
    bodies: &BTreeMap<BodyId, RigidBody>,
    contacts: &[SolverContact],
    impulses: &[SolvedImpulse],
    current_sensors: &BTreeSet<(BodyId, BodyId)>,
    active_contacts: &mut BTreeSet<(BodyId, BodyId)>,
    active_sensors: &mut BTreeSet<(BodyId, BodyId)>,
) -> (Vec<CollisionEvent>, Vec<SensorEvent>) {
    let _ = (bodies, contacts, impulses, current_sensors, active_contacts, active_sensors);
    todo!("implemented by P05")
}
