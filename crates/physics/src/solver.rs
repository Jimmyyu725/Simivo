//! Deterministic Sequential Impulse contact solver and collision/sensor event tracking.
//!
//! Public API frozen by P01; implementation and solver tests completed by P05.

use crate::math::canonical_f64;
use crate::{BodyId, ContactManifold, Material, PhysicsError, Pose2, RigidBody, Shape, Vec2};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// Maximum linear positional correction applied per contact per position iteration.
const MAX_POSITION_CORRECTION: f64 = 0.2;

/// Maximum angular positional correction (radians) applied per body per contact per position iteration.
const MAX_ANGULAR_CORRECTION: f64 = 0.2;

/// Over-relaxation factor used on intermediate velocity passes for resting multi-contact stacks.
///
/// Projected SOR with `omega in (1.0, 2.0)` is globally convergent for symmetric positive
/// semi-definite contact matrices and cuts multi-tier stack residual velocity without
/// warm-starting; the final velocity pass always runs with `omega = 1.0`.
const STACK_RELAXATION_OMEGA: f64 = 1.5;

/// Relative determinant threshold below which a 2x2 contact block is treated as rank-deficient.
const BLOCK_DET_EPSILON: f64 = 1e-12;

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

#[derive(Clone, Copy)]
struct SolverBody {
    id: BodyId,
    linear_velocity: Vec2,
    angular_velocity: f64,
    inv_mass: f64,
    inv_inertia: f64,
}

#[derive(Clone, Copy, Default)]
struct PointConstraint {
    r_a: Vec2,
    r_b: Vec2,
    rn_a: f64,
    rn_b: f64,
    mass_n: f64,
    mass_t: f64,
    velocity_bias: f64,
    acc_jn: f64,
    acc_jt: f64,
}

#[derive(Clone, Copy)]
struct ContactConstraint {
    contact_index: usize,
    body_a: usize,
    body_b: usize,
    normal: Vec2,
    tangent: Vec2,
    mu_k: f64,
    mu_s: f64,
    has_restitution_bias: bool,
    k00: f64,
    k11: f64,
    k01: f64,
    point_count: usize,
    points: [PointConstraint; 2],
}

#[derive(Clone, Copy)]
struct PositionBody {
    shape: Shape,
    pose: Pose2,
    inv_mass: f64,
    inv_inertia: f64,
}

#[inline]
fn effective_inv_mass_inertia(body: &RigidBody) -> (f64, f64) {
    if body.is_awake_dynamic() {
        let inv_i = if body.mass.lock_rotation { 0.0 } else { body.mass.inv_inertia };
        (body.mass.inv_mass, inv_i)
    } else {
        (0.0, 0.0)
    }
}

#[inline]
fn relative_velocity(va: Vec2, wa: f64, ra: Vec2, vb: Vec2, wb: f64, rb: Vec2) -> Vec2 {
    Vec2::new((va.x - wa * ra.y) - (vb.x - wb * rb.y), (va.y + wa * ra.x) - (vb.y + wb * rb.x))
}

/// Solve the 2x2 symmetric positive semi-definite LCP:
/// `K * x - rhs >= 0`, `x >= 0`, `x^T * (K * x - rhs) == 0`.
#[inline]
fn solve_2x2_lcp(k00: f64, k11: f64, k01: f64, rhs0: f64, rhs1: f64) -> (f64, f64) {
    let det = k00 * k11 - k01 * k01;
    let tol0 = BLOCK_DET_EPSILON * rhs0.abs().max(1.0);
    let tol1 = BLOCK_DET_EPSILON * rhs1.abs().max(1.0);

    if det > BLOCK_DET_EPSILON * k00 * k11 {
        let x0 = (k11 * rhs0 - k01 * rhs1) / det;
        let x1 = (k00 * rhs1 - k01 * rhs0) / det;
        if x0 >= 0.0 && x1 >= 0.0 {
            return (x0, x1);
        }
        if k00 > 0.0 {
            let t0 = rhs0 / k00;
            if t0 >= 0.0 && k01 * t0 >= rhs1 - tol1 {
                return (t0, 0.0);
            }
        }
        if k11 > 0.0 {
            let t1 = rhs1 / k11;
            if t1 >= 0.0 && k01 * t1 >= rhs0 - tol0 {
                return (0.0, t1);
            }
        }
        if rhs0 <= tol0 && rhs1 <= tol1 {
            return (0.0, 0.0);
        }
        if rhs0 >= rhs1 && k00 > 0.0 {
            return ((rhs0 / k00).max(0.0), 0.0);
        }
        if k11 > 0.0 {
            return (0.0, (rhs1 / k11).max(0.0));
        }
        return (0.0, 0.0);
    }

    if rhs0 <= 0.0 && rhs1 <= 0.0 {
        return (0.0, 0.0);
    }
    let rhs_scale = rhs0.abs().max(rhs1.abs()).max(1.0);
    let k_scale = k00.max(k11);
    if (rhs0 - rhs1).abs() <= BLOCK_DET_EPSILON * rhs_scale && (k00 - k11).abs() <= BLOCK_DET_EPSILON * k_scale {
        let denom = k00 + k01;
        if denom > 0.0 {
            let half = (rhs0 / denom).max(0.0);
            return (half, half);
        }
    }
    if k00 > 0.0 && rhs0 >= rhs1 {
        return ((rhs0 / k00).max(0.0), 0.0);
    }
    if k11 > 0.0 {
        return (0.0, (rhs1 / k11).max(0.0));
    }
    (0.0, 0.0)
}

fn intern_solver_body(
    body_indices: &mut BTreeMap<BodyId, usize>,
    solver_bodies: &mut Vec<SolverBody>,
    body: &RigidBody,
    inv_mass: f64,
    inv_inertia: f64,
) -> usize {
    *body_indices.entry(body.id).or_insert_with(|| {
        let idx = solver_bodies.len();
        solver_bodies.push(SolverBody {
            id: body.id,
            linear_velocity: body.linear_velocity,
            angular_velocity: body.angular_velocity,
            inv_mass,
            inv_inertia,
        });
        idx
    })
}

fn solve_contact_normal(constraint: &mut ContactConstraint, bodies: &mut [SolverBody], omega: f64) {
    let ba = bodies[constraint.body_a];
    let bb = bodies[constraint.body_b];
    let mut va = ba.linear_velocity;
    let mut wa = ba.angular_velocity;
    let mut vb = bb.linear_velocity;
    let mut wb = bb.angular_velocity;
    let inv_m_a = ba.inv_mass;
    let inv_i_a = ba.inv_inertia;
    let inv_m_b = bb.inv_mass;
    let inv_i_b = bb.inv_inertia;
    let normal = constraint.normal;

    if constraint.point_count == 2 {
        let p0 = constraint.points[0];
        let p1 = constraint.points[1];
        let vn0 = relative_velocity(va, wa, p0.r_a, vb, wb, p0.r_b).dot(normal);
        let vn1 = relative_velocity(va, wa, p1.r_a, vb, wb, p1.r_b).dot(normal);

        let rhs0 = constraint.k00 * p0.acc_jn + constraint.k01 * p1.acc_jn + omega * (p0.velocity_bias - vn0);
        let rhs1 = constraint.k01 * p0.acc_jn + constraint.k11 * p1.acc_jn + omega * (p1.velocity_bias - vn1);
        let (new_jn0, new_jn1) = solve_2x2_lcp(constraint.k00, constraint.k11, constraint.k01, rhs0, rhs1);

        let applied0 = new_jn0 - p0.acc_jn;
        let applied1 = new_jn1 - p1.acc_jn;
        constraint.points[0].acc_jn = new_jn0;
        constraint.points[1].acc_jn = new_jn1;

        let imp0 = normal * applied0;
        let imp1 = normal * applied1;
        let total_imp = imp0 + imp1;
        va += total_imp * inv_m_a;
        wa += (p0.r_a.perp_dot(imp0) + p1.r_a.perp_dot(imp1)) * inv_i_a;
        vb -= total_imp * inv_m_b;
        wb -= (p0.r_b.perp_dot(imp0) + p1.r_b.perp_dot(imp1)) * inv_i_b;
    } else {
        for pt in &mut constraint.points[..constraint.point_count] {
            if pt.mass_n == 0.0 {
                continue;
            }
            let v_rel = relative_velocity(va, wa, pt.r_a, vb, wb, pt.r_b);
            let vn = v_rel.dot(normal);
            let delta_jn = pt.mass_n * omega * (pt.velocity_bias - vn);
            let old_jn = pt.acc_jn;
            let new_jn = (old_jn + delta_jn).max(0.0);
            let applied_jn = new_jn - old_jn;
            pt.acc_jn = new_jn;

            let impulse = normal * applied_jn;
            va += impulse * inv_m_a;
            wa += pt.r_a.perp_dot(impulse) * inv_i_a;
            vb -= impulse * inv_m_b;
            wb -= pt.r_b.perp_dot(impulse) * inv_i_b;
        }
    }

    bodies[constraint.body_a].linear_velocity = va;
    bodies[constraint.body_a].angular_velocity = wa;
    bodies[constraint.body_b].linear_velocity = vb;
    bodies[constraint.body_b].angular_velocity = wb;
}

fn solve_contact_friction(constraint: &mut ContactConstraint, bodies: &mut [SolverBody]) {
    if constraint.mu_s == 0.0 && constraint.mu_k == 0.0 {
        return;
    }
    let ba = bodies[constraint.body_a];
    let bb = bodies[constraint.body_b];
    let mut va = ba.linear_velocity;
    let mut wa = ba.angular_velocity;
    let mut vb = bb.linear_velocity;
    let mut wb = bb.angular_velocity;
    let inv_m_a = ba.inv_mass;
    let inv_i_a = ba.inv_inertia;
    let inv_m_b = bb.inv_mass;
    let inv_i_b = bb.inv_inertia;
    let tangent = constraint.tangent;
    let mu_s = constraint.mu_s;
    let mu_k = constraint.mu_k;

    for pt in &mut constraint.points[..constraint.point_count] {
        if pt.mass_t == 0.0 {
            continue;
        }
        let v_rel = relative_velocity(va, wa, pt.r_a, vb, wb, pt.r_b);
        let vt = v_rel.dot(tangent);
        let delta_jt = -pt.mass_t * vt;
        let trial_jt = pt.acc_jt + delta_jt;
        let max_static = mu_s * pt.acc_jn;
        let max_kinetic = mu_k * pt.acc_jn;
        let clamped_jt = if trial_jt.abs() <= max_static {
            trial_jt
        } else if max_kinetic == 0.0 {
            0.0
        } else {
            trial_jt.signum() * max_kinetic
        };
        let applied_jt = clamped_jt - pt.acc_jt;
        pt.acc_jt = clamped_jt;

        let impulse = tangent * applied_jt;
        va += impulse * inv_m_a;
        wa += pt.r_a.perp_dot(impulse) * inv_i_a;
        vb -= impulse * inv_m_b;
        wb -= pt.r_b.perp_dot(impulse) * inv_i_b;
    }

    bodies[constraint.body_a].linear_velocity = va;
    bodies[constraint.body_a].angular_velocity = wa;
    bodies[constraint.body_b].linear_velocity = vb;
    bodies[constraint.body_b].angular_velocity = wb;
}

#[inline]
fn apply_position_delta(body: &mut RigidBody, delta_pos: Vec2, delta_angle: f64) {
    body.pose.translation = (body.pose.translation + delta_pos).canonical_zero();
    if delta_angle != 0.0
        && let Ok(rot) = body.pose.rotation.rotate_delta(delta_angle)
    {
        body.pose.rotation = rot;
    }
}

/// Solve velocity constraints (normal impulse, restitution, Coulomb friction) deterministically
/// in canonical pair order, returning applied impulse totals per pair.
pub(crate) fn solve_velocities(
    bodies: &mut BTreeMap<BodyId, RigidBody>,
    contacts: &[SolverContact],
    config: SolverConfig,
) -> Vec<SolvedImpulse> {
    if contacts.is_empty() {
        return Vec::new();
    }

    let mut impulses = vec![SolvedImpulse::default(); contacts.len()];
    let mut body_indices: BTreeMap<BodyId, usize> = BTreeMap::new();
    let mut solver_bodies: Vec<SolverBody> = Vec::new();
    let mut constraints: Vec<ContactConstraint> = Vec::with_capacity(contacts.len());

    for (contact_index, contact) in contacts.iter().enumerate() {
        if contact.a == contact.b {
            continue;
        }
        let manifold_points = contact.manifold.as_slice();
        if manifold_points.is_empty() {
            continue;
        }
        let (Some(body_a), Some(body_b)) = (bodies.get(&contact.a), bodies.get(&contact.b)) else {
            continue;
        };
        let (inv_m_a, inv_i_a) = effective_inv_mass_inertia(body_a);
        let (inv_m_b, inv_i_b) = effective_inv_mass_inertia(body_b);
        if inv_m_a + inv_m_b + inv_i_a + inv_i_b == 0.0 {
            continue;
        }

        let idx_a = intern_solver_body(&mut body_indices, &mut solver_bodies, body_a, inv_m_a, inv_i_a);
        let idx_b = intern_solver_body(&mut body_indices, &mut solver_bodies, body_b, inv_m_b, inv_i_b);

        let normal = contact.manifold.normal;
        let tangent = normal.perp();
        let mu_k = Material::combine_friction(body_a.material, body_b.material);
        let mu_s = Material::combine_static_friction(body_a.material, body_b.material);
        let restitution = Material::combine_restitution(body_a.material, body_b.material);

        let mut points = [PointConstraint::default(); 2];
        let mut has_restitution_bias = false;
        for (slot, pt) in points.iter_mut().zip(manifold_points.iter()) {
            let r_a = pt.point - body_a.pose.translation;
            let r_b = pt.point - body_b.pose.translation;
            let rn_a = r_a.perp_dot(normal);
            let rn_b = r_b.perp_dot(normal);
            let k_n = inv_m_a + inv_m_b + rn_a * rn_a * inv_i_a + rn_b * rn_b * inv_i_b;
            let mass_n = if k_n > 0.0 { 1.0 / k_n } else { 0.0 };

            let rt_a = r_a.perp_dot(tangent);
            let rt_b = r_b.perp_dot(tangent);
            let k_t = inv_m_a + inv_m_b + rt_a * rt_a * inv_i_a + rt_b * rt_b * inv_i_b;
            let mass_t = if k_t > 0.0 { 1.0 / k_t } else { 0.0 };

            let v_rel0 = body_a.velocity_at_point(pt.point) - body_b.velocity_at_point(pt.point);
            let vn0 = v_rel0.dot(normal);
            let velocity_bias = if restitution > 0.0 && vn0 < -config.restitution_threshold {
                has_restitution_bias = true;
                -restitution * vn0
            } else {
                0.0
            };

            *slot = PointConstraint { r_a, r_b, rn_a, rn_b, mass_n, mass_t, velocity_bias, acc_jn: 0.0, acc_jt: 0.0 };
        }

        let point_count = manifold_points.len();
        let (k00, k11, k01) = if point_count == 2 {
            let p0 = &points[0];
            let p1 = &points[1];
            (
                inv_m_a + inv_m_b + p0.rn_a * p0.rn_a * inv_i_a + p0.rn_b * p0.rn_b * inv_i_b,
                inv_m_a + inv_m_b + p1.rn_a * p1.rn_a * inv_i_a + p1.rn_b * p1.rn_b * inv_i_b,
                inv_m_a + inv_m_b + p0.rn_a * p1.rn_a * inv_i_a + p0.rn_b * p1.rn_b * inv_i_b,
            )
        } else {
            (0.0, 0.0, 0.0)
        };

        constraints.push(ContactConstraint {
            contact_index,
            body_a: idx_a,
            body_b: idx_b,
            normal,
            tangent,
            mu_k,
            mu_s,
            has_restitution_bias,
            k00,
            k11,
            k01,
            point_count,
            points,
        });
    }

    if constraints.is_empty() {
        return impulses;
    }

    let iters = usize::from(config.velocity_iterations);
    let allow_relaxation = constraints.len() > 1;
    for iter in 0..iters {
        let use_relaxation = allow_relaxation && iter + 1 < iters;
        for constraint in &mut constraints {
            let omega = if use_relaxation && !constraint.has_restitution_bias { STACK_RELAXATION_OMEGA } else { 1.0 };
            solve_contact_normal(constraint, &mut solver_bodies, omega);
        }
        for constraint in &mut constraints {
            solve_contact_friction(constraint, &mut solver_bodies);
        }
    }

    for sb in &solver_bodies {
        if sb.inv_mass == 0.0 && sb.inv_inertia == 0.0 {
            continue;
        }
        if let Some(body) = bodies.get_mut(&sb.id) {
            body.linear_velocity = sb.linear_velocity.canonical_zero();
            body.angular_velocity = canonical_f64(sb.angular_velocity);
        }
    }

    for constraint in &constraints {
        let mut sum_jn = 0.0;
        let mut sum_abs_jt = 0.0;
        for pt in &constraint.points[..constraint.point_count] {
            sum_jn += pt.acc_jn;
            sum_abs_jt += pt.acc_jt.abs();
        }
        impulses[constraint.contact_index] = SolvedImpulse {
            total_normal_impulse: canonical_f64(sum_jn),
            total_tangent_impulse: canonical_f64(sum_abs_jt),
        };
    }

    impulses
}

/// Run iterative positional stabilization to eliminate remaining overlap without adding velocity.
pub(crate) fn solve_positions(
    bodies: &mut BTreeMap<BodyId, RigidBody>,
    contacts: &[SolverContact],
    config: SolverConfig,
) {
    if contacts.is_empty() {
        return;
    }

    let iters = usize::from(config.position_iterations);
    for _ in 0..iters {
        for contact in contacts {
            if contact.a == contact.b {
                continue;
            }
            let (body_a, body_b) = {
                let (Some(a), Some(b)) = (bodies.get(&contact.a), bodies.get(&contact.b)) else {
                    continue;
                };
                let (inv_m_a, inv_i_a) = effective_inv_mass_inertia(a);
                let (inv_m_b, inv_i_b) = effective_inv_mass_inertia(b);
                (
                    PositionBody { shape: a.shape, pose: a.pose, inv_mass: inv_m_a, inv_inertia: inv_i_a },
                    PositionBody { shape: b.shape, pose: b.pose, inv_mass: inv_m_b, inv_inertia: inv_i_b },
                )
            };
            if body_a.inv_mass + body_b.inv_mass == 0.0 {
                continue;
            }

            let Some(manifold) =
                crate::manifold::contact_manifold(body_a.shape, body_a.pose, body_b.shape, body_b.pose)
            else {
                continue;
            };
            let pts = manifold.as_slice();
            if pts.is_empty() {
                continue;
            }

            let normal = manifold.normal;
            let (delta_pos_a, dtheta_a, delta_pos_b, dtheta_b) = if pts.len() == 2 {
                let c0 = (config.baumgarte * (pts[0].depth - config.slop)).clamp(0.0, MAX_POSITION_CORRECTION);
                let c1 = (config.baumgarte * (pts[1].depth - config.slop)).clamp(0.0, MAX_POSITION_CORRECTION);
                if c0 == 0.0 && c1 == 0.0 {
                    continue;
                }
                let ra0 = pts[0].point - body_a.pose.translation;
                let rb0 = pts[0].point - body_b.pose.translation;
                let ra1 = pts[1].point - body_a.pose.translation;
                let rb1 = pts[1].point - body_b.pose.translation;
                let rna0 = ra0.perp_dot(normal);
                let rnb0 = rb0.perp_dot(normal);
                let rna1 = ra1.perp_dot(normal);
                let rnb1 = rb1.perp_dot(normal);

                let inv_m_sum = body_a.inv_mass + body_b.inv_mass;
                let k00 = inv_m_sum + rna0 * rna0 * body_a.inv_inertia + rnb0 * rnb0 * body_b.inv_inertia;
                let k11 = inv_m_sum + rna1 * rna1 * body_a.inv_inertia + rnb1 * rnb1 * body_b.inv_inertia;
                let k01 = inv_m_sum + rna0 * rna1 * body_a.inv_inertia + rnb0 * rnb1 * body_b.inv_inertia;
                let (l0, l1) = solve_2x2_lcp(k00, k11, k01, c0, c1);
                let total_l = l0 + l1;
                let dta = ((rna0 * l0 + rna1 * l1) * body_a.inv_inertia)
                    .clamp(-MAX_ANGULAR_CORRECTION, MAX_ANGULAR_CORRECTION);
                let dtb = (-(rnb0 * l0 + rnb1 * l1) * body_b.inv_inertia)
                    .clamp(-MAX_ANGULAR_CORRECTION, MAX_ANGULAR_CORRECTION);
                (normal * (total_l * body_a.inv_mass), dta, -normal * (total_l * body_b.inv_mass), dtb)
            } else {
                let c0 = (config.baumgarte * (pts[0].depth - config.slop)).clamp(0.0, MAX_POSITION_CORRECTION);
                if c0 == 0.0 {
                    continue;
                }
                let ra0 = pts[0].point - body_a.pose.translation;
                let rb0 = pts[0].point - body_b.pose.translation;
                let rna0 = ra0.perp_dot(normal);
                let rnb0 = rb0.perp_dot(normal);
                let k00 = body_a.inv_mass
                    + body_b.inv_mass
                    + rna0 * rna0 * body_a.inv_inertia
                    + rnb0 * rnb0 * body_b.inv_inertia;
                let l0 = if k00 > 0.0 { c0 / k00 } else { 0.0 };
                let dta = (rna0 * l0 * body_a.inv_inertia).clamp(-MAX_ANGULAR_CORRECTION, MAX_ANGULAR_CORRECTION);
                let dtb = (-rnb0 * l0 * body_b.inv_inertia).clamp(-MAX_ANGULAR_CORRECTION, MAX_ANGULAR_CORRECTION);
                (normal * (l0 * body_a.inv_mass), dta, -normal * (l0 * body_b.inv_mass), dtb)
            };

            if body_a.inv_mass > 0.0
                && let Some(target_a) = bodies.get_mut(&contact.a)
            {
                apply_position_delta(target_a, delta_pos_a, dtheta_a);
            }
            if body_b.inv_mass > 0.0
                && let Some(target_b) = bodies.get_mut(&contact.b)
            {
                apply_position_delta(target_b, delta_pos_b, dtheta_b);
            }
        }
    }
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
    let mut next_contacts = BTreeSet::new();
    let mut collision_events = Vec::with_capacity(contacts.len());

    for (idx, contact) in contacts.iter().enumerate() {
        let pair = (contact.a, contact.b);
        next_contacts.insert(pair);
        let impulse = impulses.get(idx).copied().unwrap_or_default();
        let kind =
            if active_contacts.contains(&pair) { CollisionEventKind::Persisted } else { CollisionEventKind::Started };
        collision_events.push(CollisionEvent {
            kind,
            a: contact.a,
            b: contact.b,
            user_data_a: bodies.get(&contact.a).map_or(0, |body| body.user_data),
            user_data_b: bodies.get(&contact.b).map_or(0, |body| body.user_data),
            normal: contact.manifold.normal.canonical_zero(),
            point: contact.manifold.representative_point().canonical_zero(),
            max_depth: canonical_f64(contact.manifold.max_depth()),
            total_normal_impulse: canonical_f64(impulse.total_normal_impulse),
            total_tangent_impulse: canonical_f64(impulse.total_tangent_impulse),
        });
    }

    for &(a, b) in active_contacts.iter() {
        if !next_contacts.contains(&(a, b)) {
            collision_events.push(CollisionEvent {
                kind: CollisionEventKind::Ended,
                a,
                b,
                user_data_a: bodies.get(&a).map_or(0, |body| body.user_data),
                user_data_b: bodies.get(&b).map_or(0, |body| body.user_data),
                normal: Vec2::ZERO,
                point: Vec2::ZERO,
                max_depth: 0.0,
                total_normal_impulse: 0.0,
                total_tangent_impulse: 0.0,
            });
        }
    }

    collision_events.sort_by_key(|event| (event.a, event.b, event.kind));
    *active_contacts = next_contacts;

    let mut sensor_events = Vec::with_capacity(current_sensors.len());
    for &(sensor, other) in current_sensors {
        let kind = if active_sensors.contains(&(sensor, other)) {
            SensorEventKind::Persisted
        } else {
            SensorEventKind::Entered
        };
        sensor_events.push(SensorEvent {
            kind,
            sensor,
            other,
            sensor_user_data: bodies.get(&sensor).map_or(0, |body| body.user_data),
            other_user_data: bodies.get(&other).map_or(0, |body| body.user_data),
        });
    }

    for &(sensor, other) in active_sensors.iter() {
        if !current_sensors.contains(&(sensor, other)) {
            sensor_events.push(SensorEvent {
                kind: SensorEventKind::Exited,
                sensor,
                other,
                sensor_user_data: bodies.get(&sensor).map_or(0, |body| body.user_data),
                other_user_data: bodies.get(&other).map_or(0, |body| body.user_data),
            });
        }
    }

    sensor_events.sort_by_key(|event| (event.sensor, event.other, event.kind));
    active_sensors.clone_from(current_sensors);

    (collision_events, sensor_events)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BodyType, ColliderKind, CollisionFilter, ManifoldPoint, MassProperties};

    fn make_body(
        id: u64,
        body_type: BodyType,
        pose: Pose2,
        vel: Vec2,
        mass: MassProperties,
        material: Material,
    ) -> RigidBody {
        RigidBody {
            id: BodyId::new(id),
            body_type,
            shape: Shape::Circle { radius: 0.5 },
            pose,
            linear_velocity: vel,
            angular_velocity: 0.0,
            force: Vec2::ZERO,
            torque: 0.0,
            material,
            mass,
            linear_damping: 0.0,
            angular_damping: 0.0,
            gravity_scale: 1.0,
            can_sleep: true,
            sleeping: false,
            sleep_timer: 0.0,
            filter: CollisionFilter::ALL,
            kind: ColliderKind::Solid,
            enabled: true,
            user_data: id * 10,
        }
    }

    fn dyn_mass(mass: f64, inertia: f64) -> MassProperties {
        MassProperties { mass, inv_mass: 1.0 / mass, inertia, inv_inertia: 1.0 / inertia, lock_rotation: false }
    }

    fn single_point_manifold(normal: Vec2, point: Vec2, depth: f64) -> ContactManifold {
        ContactManifold {
            normal,
            point_count: 1,
            points: [ManifoldPoint { point, depth, feature_id: 0 }, ManifoldPoint::default()],
        }
    }

    #[test]
    fn solve_velocities_elastic_pair_conserves_momentum_and_energy() {
        let mat = Material::new(0.0, 1.0, 1.0).unwrap();
        let mut bodies = BTreeMap::new();
        bodies.insert(
            BodyId::new(1),
            make_body(1, BodyType::Dynamic, Pose2::from_xy(0.5, 0.0), Vec2::new(-6.0, 0.0), dyn_mass(2.0, 1.0), mat),
        );
        bodies.insert(
            BodyId::new(2),
            make_body(2, BodyType::Dynamic, Pose2::from_xy(-0.5, 0.0), Vec2::new(4.0, 0.0), dyn_mass(3.0, 1.5), mat),
        );

        let contacts = [SolverContact {
            a: BodyId::new(1),
            b: BodyId::new(2),
            manifold: single_point_manifold(Vec2::X, Vec2::ZERO, 0.0),
        }];
        let config = SolverConfig { restitution_threshold: 0.0, ..SolverConfig::default() };
        let impulses = solve_velocities(&mut bodies, &contacts, config);

        let va = bodies[&BodyId::new(1)].linear_velocity.x;
        let vb = bodies[&BodyId::new(2)].linear_velocity.x;
        assert!((2.0 * va + 3.0 * vb - (2.0 * -6.0 + 3.0 * 4.0)).abs() < 1e-12);
        assert!((0.5 * 2.0 * va * va + 0.5 * 3.0 * vb * vb - (0.5 * 2.0 * 36.0 + 0.5 * 3.0 * 16.0)).abs() < 1e-12);
        assert!((impulses[0].total_normal_impulse - 24.0).abs() < 1e-12);
        assert_eq!(impulses[0].total_tangent_impulse, 0.0);
    }

    #[test]
    fn solve_velocities_distinguishes_static_and_kinetic_friction() {
        let mat = Material::new(0.2, 0.0, 1.0).unwrap().with_static_friction(0.8).unwrap();
        let locked_mass =
            MassProperties { mass: 1.0, inv_mass: 1.0, inertia: 0.0, inv_inertia: 0.0, lock_rotation: true };
        let config = SolverConfig { restitution_threshold: 0.0, ..SolverConfig::default() };

        // Normal closing speed = 1.0 -> normal impulse = 1.0 -> max_static = 0.8, max_kinetic = 0.2.
        // Tangential speed 0.5 <= 0.8 sticks completely to 0.0.
        let mut stick_bodies = BTreeMap::new();
        stick_bodies.insert(
            BodyId::new(1),
            make_body(1, BodyType::Dynamic, Pose2::from_xy(0.0, 0.5), Vec2::new(0.5, -1.0), locked_mass, mat),
        );
        stick_bodies.insert(
            BodyId::new(2),
            make_body(2, BodyType::Static, Pose2::from_xy(0.0, -0.5), Vec2::ZERO, MassProperties::ZERO, mat),
        );
        let contacts = [SolverContact {
            a: BodyId::new(1),
            b: BodyId::new(2),
            manifold: single_point_manifold(Vec2::Y, Vec2::ZERO, 0.0),
        }];
        let stick_imp = solve_velocities(&mut stick_bodies, &contacts, config);
        assert!(stick_bodies[&BodyId::new(1)].linear_velocity.x.abs() < 1e-12);
        assert!((stick_imp[0].total_tangent_impulse - 0.5).abs() < 1e-12);

        // Tangential speed 1.0 > 0.8 breaks static friction and clamps to kinetic = 0.2.
        let mut slip_bodies = BTreeMap::new();
        slip_bodies.insert(
            BodyId::new(1),
            make_body(1, BodyType::Dynamic, Pose2::from_xy(0.0, 0.5), Vec2::new(1.0, -1.0), locked_mass, mat),
        );
        slip_bodies.insert(
            BodyId::new(2),
            make_body(2, BodyType::Static, Pose2::from_xy(0.0, -0.5), Vec2::ZERO, MassProperties::ZERO, mat),
        );
        let slip_imp = solve_velocities(&mut slip_bodies, &contacts, config);
        assert!((slip_bodies[&BodyId::new(1)].linear_velocity.x - 0.8).abs() < 1e-12);
        assert!((slip_imp[0].total_tangent_impulse - 0.2).abs() < 1e-12);
    }

    #[test]
    fn solve_velocities_kinematic_body_pushes_dynamic_body_and_skips_inactive_pairs() {
        let mat = Material::new(0.0, 0.0, 1.0).unwrap();
        let mut bodies = BTreeMap::new();
        let kin = make_body(
            1,
            BodyType::Kinematic,
            Pose2::from_xy(-0.5, 0.0),
            Vec2::new(5.0, 0.0),
            MassProperties::ZERO,
            mat,
        );
        bodies.insert(BodyId::new(1), kin);
        bodies.insert(
            BodyId::new(2),
            make_body(2, BodyType::Dynamic, Pose2::from_xy(0.5, 0.0), Vec2::ZERO, dyn_mass(2.0, 1.0), mat),
        );
        let mut sleeper =
            make_body(3, BodyType::Dynamic, Pose2::from_xy(5.0, 0.0), Vec2::ZERO, dyn_mass(2.0, 1.0), mat);
        sleeper.sleeping = true;
        bodies.insert(BodyId::new(3), sleeper);
        bodies.insert(
            BodyId::new(4),
            make_body(4, BodyType::Static, Pose2::from_xy(6.0, 0.0), Vec2::ZERO, MassProperties::ZERO, mat),
        );

        let contacts = [
            SolverContact {
                a: BodyId::new(1),
                b: BodyId::new(2),
                manifold: single_point_manifold(-Vec2::X, Vec2::ZERO, 0.0),
            },
            SolverContact {
                a: BodyId::new(3),
                b: BodyId::new(4),
                manifold: single_point_manifold(-Vec2::X, Vec2::new(5.5, 0.0), 0.0),
            },
        ];
        let impulses = solve_velocities(&mut bodies, &contacts, SolverConfig::default());

        assert_eq!(bodies[&BodyId::new(1)].linear_velocity, Vec2::new(5.0, 0.0));
        assert!((bodies[&BodyId::new(2)].linear_velocity.x - 5.0).abs() < 1e-12);
        assert!((impulses[0].total_normal_impulse - 10.0).abs() < 1e-12);
        assert_eq!(impulses[1].total_normal_impulse, 0.0);
        assert_eq!(impulses[1].total_tangent_impulse, 0.0);
    }

    #[test]
    fn solve_2x2_lcp_handles_spd_and_rank_deficient_blocks() {
        let (x0, x1) = solve_2x2_lcp(2.5, 2.5, -0.5, 1.0, 1.0);
        assert!((x0 - 0.5).abs() < 1e-12);
        assert!((x1 - 0.5).abs() < 1e-12);

        let (d0, d1) = solve_2x2_lcp(1.0, 1.0, 1.0, 2.0, 2.0);
        assert!((d0 - 1.0).abs() < 1e-12);
        assert!((d1 - 1.0).abs() < 1e-12);

        let (z0, z1) = solve_2x2_lcp(2.5, 2.5, -0.5, -1.0, -2.0);
        assert_eq!((z0, z1), (0.0, 0.0));
    }

    #[test]
    fn diff_events_emits_canonical_started_persisted_ended_and_sensor_events() {
        let mat = Material::DEFAULT;
        let mut bodies = BTreeMap::new();
        for id in [1_u64, 2, 3, 4] {
            bodies.insert(
                BodyId::new(id),
                make_body(id, BodyType::Dynamic, Pose2::IDENTITY, Vec2::ZERO, dyn_mass(1.0, 1.0), mat),
            );
        }

        let mut active_contacts = BTreeSet::new();
        let mut active_sensors = BTreeSet::new();

        let c12 = SolverContact {
            a: BodyId::new(1),
            b: BodyId::new(2),
            manifold: single_point_manifold(Vec2::Y, Vec2::new(0.0, 0.5), 0.01),
        };
        let c23 = SolverContact {
            a: BodyId::new(2),
            b: BodyId::new(3),
            manifold: single_point_manifold(Vec2::X, Vec2::new(1.0, 0.0), 0.02),
        };
        let imp1 = [
            SolvedImpulse { total_normal_impulse: 3.0, total_tangent_impulse: 0.5 },
            SolvedImpulse { total_normal_impulse: 4.0, total_tangent_impulse: 0.0 },
        ];
        let sensors1 = BTreeSet::from([(BodyId::new(4), BodyId::new(1))]);

        let (ce1, se1) = diff_events(&bodies, &[c12, c23], &imp1, &sensors1, &mut active_contacts, &mut active_sensors);
        assert_eq!(ce1.len(), 2);
        assert_eq!(ce1[0].kind, CollisionEventKind::Started);
        assert_eq!((ce1[0].a, ce1[0].b), (BodyId::new(1), BodyId::new(2)));
        assert_eq!((ce1[0].user_data_a, ce1[0].user_data_b), (10, 20));
        assert_eq!(ce1[1].kind, CollisionEventKind::Started);
        assert_eq!(se1.len(), 1);
        assert_eq!(se1[0].kind, SensorEventKind::Entered);

        let imp2 = [SolvedImpulse { total_normal_impulse: 2.0, total_tangent_impulse: 0.1 }];
        let sensors2 = BTreeSet::from([(BodyId::new(4), BodyId::new(1)), (BodyId::new(4), BodyId::new(2))]);
        let (ce2, se2) = diff_events(&bodies, &[c23], &imp2, &sensors2, &mut active_contacts, &mut active_sensors);
        assert_eq!(ce2.len(), 2);
        assert_eq!((ce2[0].a, ce2[0].b, ce2[0].kind), (BodyId::new(1), BodyId::new(2), CollisionEventKind::Ended));
        assert_eq!(ce2[0].normal, Vec2::ZERO);
        assert_eq!(ce2[0].total_normal_impulse, 0.0);
        assert_eq!((ce2[1].a, ce2[1].b, ce2[1].kind), (BodyId::new(2), BodyId::new(3), CollisionEventKind::Persisted));
        assert_eq!(se2.len(), 2);
        assert_eq!(
            (se2[0].sensor, se2[0].other, se2[0].kind),
            (BodyId::new(4), BodyId::new(1), SensorEventKind::Persisted)
        );
        assert_eq!(
            (se2[1].sensor, se2[1].other, se2[1].kind),
            (BodyId::new(4), BodyId::new(2), SensorEventKind::Entered)
        );

        let empty_sensors = BTreeSet::new();
        let (ce3, se3) = diff_events(&bodies, &[], &[], &empty_sensors, &mut active_contacts, &mut active_sensors);
        assert_eq!(ce3.len(), 1);
        assert_eq!((ce3[0].a, ce3[0].b, ce3[0].kind), (BodyId::new(2), BodyId::new(3), CollisionEventKind::Ended));
        assert_eq!(se3.len(), 2);
        assert_eq!(se3[0].kind, SensorEventKind::Exited);
        assert_eq!(se3[1].kind, SensorEventKind::Exited);
        assert!(active_contacts.is_empty());
        assert!(active_sensors.is_empty());
    }

    #[test]
    fn solve_velocities_two_point_flat_bounce_preserves_zero_spin() {
        let mat = Material::new(0.0, 1.0, 1.0).unwrap();
        let mut bodies = BTreeMap::new();
        let box_body = make_body(
            1,
            BodyType::Dynamic,
            Pose2::from_xy(0.0, 0.5),
            Vec2::new(0.0, -10.0),
            dyn_mass(1.0, 1.0 / 6.0),
            mat,
        );
        bodies.insert(BodyId::new(1), box_body);
        bodies.insert(
            BodyId::new(2),
            make_body(2, BodyType::Static, Pose2::from_xy(0.0, -0.5), Vec2::ZERO, MassProperties::ZERO, mat),
        );
        let manifold = ContactManifold {
            normal: Vec2::Y,
            point_count: 2,
            points: [
                ManifoldPoint { point: Vec2::new(-0.5, 0.0), depth: 0.0, feature_id: 0 },
                ManifoldPoint { point: Vec2::new(0.5, 0.0), depth: 0.0, feature_id: 1 },
            ],
        };
        let contacts = [SolverContact { a: BodyId::new(1), b: BodyId::new(2), manifold }];
        let config = SolverConfig { restitution_threshold: 0.0, ..SolverConfig::default() };
        let impulses = solve_velocities(&mut bodies, &contacts, config);

        let body = bodies[&BodyId::new(1)];
        assert!((body.linear_velocity.y - 10.0).abs() < 1e-12);
        assert!(body.linear_velocity.x.abs() < 1e-12);
        assert!(body.angular_velocity.abs() < 1e-12);
        assert!((impulses[0].total_normal_impulse - 20.0).abs() < 1e-12);
    }
}
