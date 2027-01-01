//! Two-body orbital mechanics: low-level solvers from `simivo-orbit` and validated native wrappers.
//!
//! All existing `simivo_orbit` items remain available directly in this module. For application
//! code, [`Orbit`], [`OrbitState`], [`Maneuver`], [`Transfer`], and [`EscapeTrajectory`] provide
//! input validation, typed errors, and ergonomic composition without duplicating any solver math.

use crate::math::DVec3;
use std::error::Error;
use std::fmt;

pub use simivo_orbit::*;

/// Relative tolerance used when checking that two orbits share the same central gravitational
/// parameter.
const MU_REL_TOL: f64 = 1e-12;

/// Minimum allowable denominator `1 + e * cos(nu)` on hyperbolic orbits, matching
/// [`Conic::time_at_true_anomaly`].
const ASYMPTOTE_MARGIN: f64 = 1e-12;

/// Errors returned by the validated native orbital API.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum OrbitError {
    /// Central gravitational parameter `mu` must be finite and strictly positive.
    InvalidGravity(f64),
    /// Position vector must be finite, non-zero, and have a finite Euclidean norm.
    InvalidPosition,
    /// Velocity or delta-v vector must be finite and have a finite squared norm.
    InvalidVelocity,
    /// Simulation time or epoch must be finite.
    InvalidTime(f64),
    /// Time of flight must be finite and strictly positive.
    InvalidDuration(f64),
    /// Time interval bounds must be finite and ordered as required by the operation.
    InvalidTimeRange { start: f64, end: f64 },
    /// Radius or sphere-of-influence distance must be finite and strictly positive.
    InvalidRadius(f64),
    /// Periapsis must be positive and less than or equal to apoapsis, with both finite.
    InvalidApsides { periapsis: f64, apoapsis: f64 },
    /// Inclination must be finite and lie in `[0.0, 180.0]` degrees.
    InvalidInclination(f64),
    /// Classical orbital elements are non-finite, inconsistent, parabolic (`ecc == 1`), or
    /// numerically degenerate.
    InvalidElements,
    /// Reference direction (such as orbital north or hyperbolic excess velocity) must be finite
    /// and non-zero.
    InvalidDirection,
    /// Sample count must be at least 2 and fit in the solver’s buffers.
    InvalidSampleCount(usize),
    /// Two orbits passed to a transfer or encounter operation do not share the same central `mu`.
    MismatchedGravity { expected: f64, actual: f64 },
    /// True anomaly is non-finite or lies on or beyond the asymptote of an open orbit.
    UnreachableTrueAnomaly(f64),
    /// State construction or evaluation produced a non-finite or unrepresentable conic.
    DegenerateState,
    /// The Lambert solver found no direct transfer for the requested geometry and duration.
    NoTransferSolution,
    /// No hyperbolic escape solution exists (for example, `position` is collinear with
    /// `excess_velocity`).
    NoEscapeSolution,
}

impl fmt::Display for OrbitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidGravity(mu) => write!(f, "invalid gravitational parameter mu={mu} (must be finite and > 0)"),
            Self::InvalidPosition => write!(f, "invalid position vector (must be finite, non-zero, and representable)"),
            Self::InvalidVelocity => write!(f, "invalid velocity or delta-v vector (must be finite and representable)"),
            Self::InvalidTime(t) => write!(f, "invalid time {t} (must be finite)"),
            Self::InvalidDuration(dt) => write!(f, "invalid time of flight {dt} (must be finite and > 0)"),
            Self::InvalidTimeRange { start, end } => {
                write!(f, "invalid time range [{start}, {end}]")
            }
            Self::InvalidRadius(r) => write!(f, "invalid radius {r} (must be finite and > 0)"),
            Self::InvalidApsides { periapsis, apoapsis } => {
                write!(f, "invalid apsides: periapsis={periapsis}, apoapsis={apoapsis}")
            }
            Self::InvalidInclination(inc) => {
                write!(f, "invalid inclination {inc} deg (must be finite and in [0, 180])")
            }
            Self::InvalidElements => {
                write!(f, "invalid orbital elements (must be finite with consistent sma and eccentricity != 1)")
            }
            Self::InvalidDirection => write!(f, "invalid direction vector (must be finite and non-zero)"),
            Self::InvalidSampleCount(n) => {
                write!(f, "invalid sample count {n} (expected at least two samples that fit in memory)")
            }
            Self::MismatchedGravity { expected, actual } => {
                write!(f, "mismatched central gravitational parameter: expected {expected}, got {actual}")
            }
            Self::UnreachableTrueAnomaly(nu) => {
                write!(f, "true anomaly {nu} rad is non-finite or beyond the hyperbolic asymptote")
            }
            Self::DegenerateState => write!(f, "orbital state is numerically degenerate or non-finite"),
            Self::NoTransferSolution => write!(f, "no direct Lambert transfer exists for the given endpoints and time"),
            Self::NoEscapeSolution => write!(f, "no hyperbolic escape trajectory exists for the given geometry"),
        }
    }
}

impl Error for OrbitError {}

fn validate_mu(mu: f64) -> Result<f64, OrbitError> {
    if mu.is_finite() && mu > 0.0 { Ok(mu) } else { Err(OrbitError::InvalidGravity(mu)) }
}

fn validate_position(position: DVec3) -> Result<DVec3, OrbitError> {
    let len = position.length();
    if position.is_finite() && len.is_finite() && len > 0.0 { Ok(position) } else { Err(OrbitError::InvalidPosition) }
}

fn validate_velocity(velocity: DVec3) -> Result<DVec3, OrbitError> {
    if velocity.is_finite() && velocity.length_squared().is_finite() {
        Ok(velocity)
    } else {
        Err(OrbitError::InvalidVelocity)
    }
}

fn validate_time(time: f64) -> Result<f64, OrbitError> {
    if time.is_finite() { Ok(time) } else { Err(OrbitError::InvalidTime(time)) }
}

fn validate_radius(radius: f64) -> Result<f64, OrbitError> {
    if radius.is_finite() && radius > 0.0 { Ok(radius) } else { Err(OrbitError::InvalidRadius(radius)) }
}

fn validate_inclination(inclination_deg: f64) -> Result<f64, OrbitError> {
    if inclination_deg.is_finite() && (0.0..=180.0).contains(&inclination_deg) {
        Ok(inclination_deg)
    } else {
        Err(OrbitError::InvalidInclination(inclination_deg))
    }
}

fn validate_direction(direction: DVec3) -> Result<DVec3, OrbitError> {
    let len = direction.length();
    if direction.is_finite() && len.is_finite() && len > 0.0 {
        Ok(direction)
    } else {
        Err(OrbitError::InvalidDirection)
    }
}

fn validate_same_mu(expected: f64, actual: f64) -> Result<(), OrbitError> {
    if (expected - actual).abs() <= MU_REL_TOL * expected.abs().max(actual.abs()) {
        Ok(())
    } else {
        Err(OrbitError::MismatchedGravity { expected, actual })
    }
}

/// An instantaneous orbital state vector at a simulation timestamp, in SI units (seconds, metres,
/// metres per second).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrbitState {
    pub time: f64,
    pub position: DVec3,
    pub velocity: DVec3,
}

impl OrbitState {
    /// Construct a validated orbital state snapshot.
    pub fn new(time: f64, position: DVec3, velocity: DVec3) -> Result<Self, OrbitError> {
        Ok(Self {
            time: validate_time(time)?,
            position: validate_position(position)?,
            velocity: validate_velocity(velocity)?,
        })
    }

    /// Distance from the central body in metres.
    #[inline]
    pub fn radius(&self) -> f64 {
        self.position.length()
    }

    /// Speed magnitude in metres per second.
    #[inline]
    pub fn speed(&self) -> f64 {
        self.velocity.length()
    }

    /// Radial velocity component (positive moving outward, negative moving inward), in m/s.
    #[inline]
    pub fn radial_speed(&self) -> f64 {
        self.position.normalize_or_zero().dot(self.velocity)
    }

    /// Specific angular momentum vector `r × v`, in m²/s.
    #[inline]
    pub fn specific_angular_momentum(&self) -> DVec3 {
        self.position.cross(self.velocity)
    }

    /// Specific orbital energy `v² / 2 - mu / |r|`, in J/kg.
    pub fn specific_energy(&self, mu: f64) -> Result<f64, OrbitError> {
        let mu = validate_mu(mu)?;
        let r = self.radius();
        if !(r.is_finite() && r > 0.0) {
            return Err(OrbitError::InvalidPosition);
        }
        let energy = 0.5 * self.velocity.length_squared() - mu / r;
        if energy.is_finite() { Ok(energy) } else { Err(OrbitError::DegenerateState) }
    }

    /// Local `(radial, normal, prograde)` burn basis at this state.
    #[inline]
    pub fn burn_axes(&self) -> BurnAxes {
        BurnAxes::at(self.position, self.velocity)
    }

    /// Relative position and velocity of `self` with respect to `reference`.
    #[inline]
    pub fn relative_to(&self, reference: &Self) -> (DVec3, DVec3) {
        (self.position - reference.position, self.velocity - reference.velocity)
    }

    /// Euclidean separation in metres between two states.
    #[inline]
    pub fn distance_to(&self, other: &Self) -> f64 {
        (self.position - other.position).length()
    }
}

/// An impulsive velocity change (`delta-v`) applied at an instant along an orbit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Maneuver {
    /// Impulsive burn given in local `(radial, normal, prograde)` components, in m/s.
    Local { radial: f64, normal: f64, prograde: f64 },
    /// Impulsive burn given directly in inertial world coordinates, in m/s.
    Inertial(DVec3),
}

impl Maneuver {
    /// Construct a pure prograde burn, in m/s.
    #[inline]
    pub const fn prograde(dv: f64) -> Self {
        Self::Local { radial: 0.0, normal: 0.0, prograde: dv }
    }

    /// Construct a pure retrograde burn (`-dv` along prograde), in m/s.
    #[inline]
    pub const fn retrograde(dv: f64) -> Self {
        Self::Local { radial: 0.0, normal: 0.0, prograde: -dv }
    }

    /// Construct a pure orbit-normal burn, in m/s.
    #[inline]
    pub const fn normal(dv: f64) -> Self {
        Self::Local { radial: 0.0, normal: dv, prograde: 0.0 }
    }

    /// Construct a pure outward radial burn, in m/s.
    #[inline]
    pub const fn radial(dv: f64) -> Self {
        Self::Local { radial: dv, normal: 0.0, prograde: 0.0 }
    }

    /// Construct a burn from `(radial, normal, prograde)` local components, in m/s.
    #[inline]
    pub const fn local(radial: f64, normal: f64, prograde: f64) -> Self {
        Self::Local { radial, normal, prograde }
    }

    /// Construct a burn from an inertial delta-v vector, in m/s.
    #[inline]
    pub const fn inertial(delta_v: DVec3) -> Self {
        Self::Inertial(delta_v)
    }

    /// Resolve this maneuver into an inertial delta-v vector at `state`.
    pub fn delta_v_for(&self, state: &OrbitState) -> Result<DVec3, OrbitError> {
        let dv = match *self {
            Self::Local { radial, normal, prograde } => {
                let components = validate_velocity(DVec3::new(radial, normal, prograde))?;
                let axes = state.burn_axes();
                if axes.prograde == DVec3::ZERO && components != DVec3::ZERO {
                    return Err(OrbitError::DegenerateState);
                }
                axes.vector(components)
            }
            Self::Inertial(delta_v) => validate_velocity(delta_v)?,
        };
        validate_velocity(dv)
    }

    /// Total delta-v magnitude in m/s.
    #[inline]
    pub fn magnitude(&self) -> f64 {
        match *self {
            Self::Local { radial, normal, prograde } => DVec3::new(radial, normal, prograde).length(),
            Self::Inertial(delta_v) => delta_v.length(),
        }
    }
}

/// A validated two-body Keplerian orbit wrapping [`Conic`].
///
/// Every `Orbit` enforces finite parameters, positive central gravity `mu`, and consistent conic
/// geometry. All propagation and solver operations delegate directly to `simivo-orbit`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Orbit {
    conic: Conic,
}

impl Orbit {
    /// Construct an orbit from a central gravitational parameter `mu` (m³/s²), position `r` (m),
    /// velocity `v` (m/s), and `epoch` (s).
    pub fn from_state(mu: f64, position: DVec3, velocity: DVec3, epoch: f64) -> Result<Self, OrbitError> {
        let mu = validate_mu(mu)?;
        let position = validate_position(position)?;
        let velocity = validate_velocity(velocity)?;
        let epoch = validate_time(epoch)?;
        let conic = Conic::from_state(mu, position, velocity, epoch).ok_or(OrbitError::DegenerateState)?;
        let orbit = Self { conic };
        let _ = orbit.state(epoch)?;
        Ok(orbit)
    }

    /// Construct an orbit from a central gravitational parameter `mu` and an [`OrbitState`].
    pub fn from_orbit_state(mu: f64, state: OrbitState) -> Result<Self, OrbitError> {
        Self::from_state(mu, state.position, state.velocity, state.time)
    }

    /// Construct an orbit from validated classical Keplerian [`Elements`].
    ///
    /// Rejects non-finite values, negative eccentricity, exact parabolas (`ecc == 1.0`, which have
    /// infinite semi-major axis), inclination outside `[0, 180]` degrees, and sign mismatches
    /// between `sma` and `ecc`. Use [`Orbit::from_state`] for parabolic trajectories.
    pub fn from_elements(mu: f64, elements: &Elements) -> Result<Self, OrbitError> {
        let mu = validate_mu(mu)?;
        validate_inclination(elements.inc_deg)?;
        let finite = elements.sma.is_finite()
            && elements.ecc.is_finite()
            && elements.lan_deg.is_finite()
            && elements.argpe_deg.is_finite()
            && elements.mean.is_finite()
            && elements.epoch.is_finite();
        if !finite || elements.sma == 0.0 || elements.ecc < 0.0 || elements.ecc == 1.0 {
            return Err(OrbitError::InvalidElements);
        }
        let sign_consistent = (elements.ecc < 1.0 && elements.sma > 0.0) || (elements.ecc > 1.0 && elements.sma < 0.0);
        if !sign_consistent {
            return Err(OrbitError::InvalidElements);
        }
        let conic = Conic::from_elements(mu, elements);
        let periapsis = conic.periapsis();
        let mean_motion = conic.mean_motion();
        if !(periapsis.is_finite()
            && periapsis > 0.0
            && mean_motion.is_finite()
            && mean_motion > 0.0
            && conic.p.is_finite()
            && conic.q.is_finite()
            && conic.w.is_finite())
        {
            return Err(OrbitError::InvalidElements);
        }
        let orbit = Self { conic };
        let _ = orbit.state(elements.epoch).map_err(|_| OrbitError::InvalidElements)?;
        Ok(orbit)
    }

    /// Wrap an existing low-level [`Conic`] after verifying its numerical invariants.
    pub fn from_conic(conic: Conic) -> Result<Self, OrbitError> {
        validate_mu(conic.mu)?;
        let finite = conic.a.is_finite()
            && conic.a != 0.0
            && conic.e.is_finite()
            && conic.e >= 0.0
            && conic.m0.is_finite()
            && conic.t0.is_finite()
            && conic.p.is_finite()
            && conic.q.is_finite()
            && conic.w.is_finite();
        let sign_consistent = (conic.e < 1.0 && conic.a > 0.0) || (conic.e >= 1.0 && conic.a < 0.0);
        let unit_axes = (conic.p.length() - 1.0).abs() < 1e-6
            && (conic.q.length() - 1.0).abs() < 1e-6
            && (conic.w.length() - 1.0).abs() < 1e-6
            && conic.p.dot(conic.q).abs() < 1e-5
            && conic.p.cross(conic.q).dot(conic.w) > 0.999;
        if !(finite && sign_consistent && unit_axes) {
            return Err(OrbitError::DegenerateState);
        }
        let orbit = Self { conic };
        let _ = orbit.state(conic.t0)?;
        Ok(orbit)
    }

    /// Construct a circular orbit of given `radius` (m) and `inclination_deg` (0°..=180°) starting
    /// on the `+X` axis at `epoch`.
    pub fn circular(mu: f64, radius: f64, inclination_deg: f64, epoch: f64) -> Result<Self, OrbitError> {
        let mu = validate_mu(mu)?;
        let radius = validate_radius(radius)?;
        let inc = validate_inclination(inclination_deg)?.to_radians();
        let epoch = validate_time(epoch)?;
        let speed = circular_speed(mu, radius);
        if !(speed.is_finite() && speed > 0.0) {
            return Err(OrbitError::DegenerateState);
        }
        let (sin_i, cos_i) = inc.sin_cos();
        Self::from_state(mu, DVec3::new(radius, 0.0, 0.0), DVec3::new(0.0, speed * cos_i, speed * sin_i), epoch)
    }

    /// Construct a closed elliptic (or circular) orbit from its `periapsis` and `apoapsis` radii
    /// (both measured from the body centre, in metres), starting at periapsis on the `+X` axis at
    /// `epoch`.
    pub fn from_apsides(
        mu: f64,
        periapsis: f64,
        apoapsis: f64,
        inclination_deg: f64,
        epoch: f64,
    ) -> Result<Self, OrbitError> {
        let mu = validate_mu(mu)?;
        if !(periapsis.is_finite() && apoapsis.is_finite() && periapsis > 0.0 && apoapsis >= periapsis) {
            return Err(OrbitError::InvalidApsides { periapsis, apoapsis });
        }
        let inc = validate_inclination(inclination_deg)?.to_radians();
        let epoch = validate_time(epoch)?;
        let sum = periapsis + apoapsis;
        if !sum.is_finite() {
            return Err(OrbitError::InvalidApsides { periapsis, apoapsis });
        }
        let speed_sq = mu * (2.0 / periapsis - 2.0 / sum);
        if !(speed_sq.is_finite() && speed_sq > 0.0) {
            return Err(OrbitError::DegenerateState);
        }
        let speed = speed_sq.sqrt();
        let (sin_i, cos_i) = inc.sin_cos();
        Self::from_state(mu, DVec3::new(periapsis, 0.0, 0.0), DVec3::new(0.0, speed * cos_i, speed * sin_i), epoch)
    }

    /// Borrow the underlying low-level [`Conic`].
    #[inline]
    pub const fn conic(&self) -> &Conic {
        &self.conic
    }

    /// Unwrap the underlying low-level [`Conic`].
    #[inline]
    pub const fn into_conic(self) -> Conic {
        self.conic
    }

    /// Classical Keplerian elements (angles in degrees).
    #[inline]
    pub fn elements(&self) -> Elements {
        self.conic.elements()
    }

    /// Central gravitational parameter `mu`, in m³/s².
    #[inline]
    pub const fn mu(&self) -> f64 {
        self.conic.mu
    }

    /// Reference epoch `t0`, in seconds.
    #[inline]
    pub const fn epoch(&self) -> f64 {
        self.conic.t0
    }

    /// Semi-major axis `a` in metres (positive for closed ellipses, negative for open hyperbolas).
    #[inline]
    pub const fn semi_major_axis(&self) -> f64 {
        self.conic.a
    }

    /// Eccentricity `e` (dimensionless).
    #[inline]
    pub const fn eccentricity(&self) -> f64 {
        self.conic.e
    }

    /// Inclination in degrees in `[0, 180]`.
    #[inline]
    pub fn inclination_deg(&self) -> f64 {
        self.conic.inclination_deg()
    }

    /// Mean motion in rad/s.
    #[inline]
    pub fn mean_motion(&self) -> f64 {
        self.conic.mean_motion()
    }

    /// Whether this orbit is gravitationally bound (`e < 1`).
    #[inline]
    pub fn is_closed(&self) -> bool {
        self.conic.is_closed()
    }

    /// Periapsis radius from the central body's centre, in metres.
    #[inline]
    pub fn periapsis(&self) -> f64 {
        self.conic.periapsis()
    }

    /// Apoapsis radius from the central body's centre, in metres, or `None` for open trajectories.
    #[inline]
    pub fn apoapsis(&self) -> Option<f64> {
        self.is_closed().then(|| self.conic.apoapsis()).filter(|r| r.is_finite())
    }

    /// Orbital period in seconds, or `None` for open trajectories.
    #[inline]
    pub fn period(&self) -> Option<f64> {
        self.is_closed().then(|| self.conic.period()).filter(|p| p.is_finite())
    }

    /// Specific orbital energy in J/kg, computed at the reference epoch so near-parabolic
    /// trajectories keep full accuracy.
    pub fn specific_energy(&self) -> f64 {
        let (r, v) = self.conic.state(self.conic.t0);
        0.5 * v.length_squared() - self.conic.mu / r.length()
    }

    /// Propagate position and velocity to simulation `time` (seconds).
    pub fn state(&self, time: f64) -> Result<OrbitState, OrbitError> {
        let time = validate_time(time)?;
        let (position, velocity) = self.conic.state(time);
        if !(position.is_finite()
            && velocity.is_finite()
            && position.length().is_finite()
            && velocity.length_squared().is_finite())
        {
            return Err(OrbitError::DegenerateState);
        }
        Ok(OrbitState { time, position, velocity })
    }

    /// Propagate position to simulation `time` (seconds).
    pub fn position(&self, time: f64) -> Result<DVec3, OrbitError> {
        Ok(self.state(time)?.position)
    }

    /// Propagate velocity to simulation `time` (seconds).
    pub fn velocity(&self, time: f64) -> Result<DVec3, OrbitError> {
        Ok(self.state(time)?.velocity)
    }

    /// True anomaly in radians in `(-pi, pi]` at simulation `time`.
    pub fn true_anomaly(&self, time: f64) -> Result<f64, OrbitError> {
        let state = self.state(time)?;
        let nu = state.position.dot(self.conic.q).atan2(state.position.dot(self.conic.p));
        if nu.is_finite() { Ok(nu) } else { Err(OrbitError::DegenerateState) }
    }

    /// Position in metres at true anomaly `nu` (radians).
    ///
    /// Rejects non-finite angles and angles at or beyond the asymptote of an open trajectory.
    pub fn position_at_true_anomaly(&self, nu: f64) -> Result<DVec3, OrbitError> {
        if !nu.is_finite() {
            return Err(OrbitError::UnreachableTrueAnomaly(nu));
        }
        if !self.is_closed() && 1.0 + self.conic.e * nu.cos() <= ASYMPTOTE_MARGIN {
            return Err(OrbitError::UnreachableTrueAnomaly(nu));
        }
        let pos = self.conic.at_true_anomaly(nu);
        if pos.is_finite() { Ok(pos) } else { Err(OrbitError::UnreachableTrueAnomaly(nu)) }
    }

    /// First simulation time at or after `after` when true anomaly equals `nu` (radians).
    pub fn time_at_true_anomaly(&self, nu: f64, after: f64) -> Result<Option<f64>, OrbitError> {
        if !nu.is_finite() {
            return Err(OrbitError::UnreachableTrueAnomaly(nu));
        }
        let after = validate_time(after)?;
        Ok(self.conic.time_at_true_anomaly(nu, after).filter(|t| t.is_finite()))
    }

    /// First periapsis passage at or after `after` (or the unique passage on an open trajectory).
    pub fn time_of_periapsis(&self, after: f64) -> Result<f64, OrbitError> {
        let after = validate_time(after)?;
        let t = self.conic.time_of_periapsis(after);
        if t.is_finite() { Ok(t) } else { Err(OrbitError::DegenerateState) }
    }

    /// First apoapsis passage at or after `after`, or `None` on an open trajectory.
    pub fn time_of_apoapsis(&self, after: f64) -> Result<Option<f64>, OrbitError> {
        let after = validate_time(after)?;
        Ok(self.conic.time_of_apoapsis(after).filter(|t| t.is_finite()))
    }

    /// First time at or after `after` when orbital radius increases through `radius` (metres).
    pub fn time_rising_through(&self, radius: f64, after: f64) -> Result<Option<f64>, OrbitError> {
        let radius = validate_radius(radius)?;
        let after = validate_time(after)?;
        Ok(self.conic.time_rising_through(radius, after).filter(|t| t.is_finite()))
    }

    /// First time at or after `after` when orbital radius decreases through `radius` (metres).
    pub fn time_falling_through(&self, radius: f64, after: f64) -> Result<Option<f64>, OrbitError> {
        let radius = validate_radius(radius)?;
        let after = validate_time(after)?;
        Ok(self.conic.time_falling_through(radius, after).filter(|t| t.is_finite()))
    }

    /// Sample `samples` evenly spaced states across `[start, end]` inclusive.
    pub fn sample_interval(&self, start: f64, end: f64, samples: usize) -> Result<Vec<OrbitState>, OrbitError> {
        if !(start.is_finite() && end.is_finite() && start <= end) {
            return Err(OrbitError::InvalidTimeRange { start, end });
        }
        if samples < 2 {
            return Err(OrbitError::InvalidSampleCount(samples));
        }
        let span = end - start;
        if !span.is_finite() {
            return Err(OrbitError::InvalidTimeRange { start, end });
        }
        let denom = (samples - 1) as f64;
        let mut out = Vec::new();
        out.try_reserve_exact(samples).map_err(|_| OrbitError::InvalidSampleCount(samples))?;
        for i in 0..samples {
            let t = if i + 1 == samples { end } else { start + span * (i as f64 / denom) };
            out.push(self.state(t)?);
        }
        Ok(out)
    }

    /// Apply an impulsive [`Maneuver`] at `time` and return the resulting post-burn orbit.
    pub fn apply_maneuver(&self, time: f64, maneuver: Maneuver) -> Result<Self, OrbitError> {
        let state = self.state(time)?;
        let dv = maneuver.delta_v_for(&state)?;
        Self::from_state(self.mu(), state.position, state.velocity + dv, time)
    }

    /// Solve a direct Lambert transfer from `self` at `departure_time` to `target` at
    /// `arrival_time`, oriented around `north`.
    pub fn transfer_to(
        &self,
        target: &Self,
        departure_time: f64,
        arrival_time: f64,
        north: DVec3,
    ) -> Result<Transfer, OrbitError> {
        Transfer::between_orbits(self, target, departure_time, arrival_time, north)
    }

    /// Compute the hyperbolic escape trajectory leaving this orbit at `time` with asymptotic
    /// velocity `excess_velocity` (m/s).
    pub fn escape(&self, time: f64, excess_velocity: DVec3) -> Result<EscapeTrajectory, OrbitError> {
        EscapeTrajectory::from_orbit(self, time, excess_velocity)
    }

    /// Find the first time in `[start, end)` when `self` enters `target`'s sphere of influence of
    /// radius `soi_radius` while closing in.
    ///
    /// Delegates to [`first_entry`]. If its search budget is exhausted, [`Entry::NotBefore`]
    /// reports how far the search progressed, not necessarily the end of the requested range.
    pub fn first_entry(&self, target: &Self, soi_radius: f64, start: f64, end: f64) -> Result<Entry, OrbitError> {
        validate_same_mu(self.mu(), target.mu())?;
        let soi_radius = validate_radius(soi_radius)?;
        if !(start < end && (end - start).is_finite()) {
            return Err(OrbitError::InvalidTimeRange { start, end });
        }
        Ok(first_entry(&self.conic, &target.conic, soi_radius, start, end))
    }

    /// Search `[start, end]` with `samples` coarse steps for an encounter with `target` (of
    /// gravitational parameter `target_mu` and SOI radius `soi_radius`), delegating to
    /// [`find_encounter`].
    pub fn find_encounter(
        &self,
        target: &Self,
        target_mu: f64,
        soi_radius: f64,
        start: f64,
        end: f64,
        samples: usize,
    ) -> Result<Encounter, OrbitError> {
        validate_same_mu(self.mu(), target.mu())?;
        let target_mu = validate_mu(target_mu)?;
        let soi_radius = validate_radius(soi_radius)?;
        if !(start < end && (end - start).is_finite()) {
            return Err(OrbitError::InvalidTimeRange { start, end });
        }
        // The coarse scan includes both endpoints and multiplies the span by
        // each integer index before dividing by the number of intervals.
        if samples < 2 || std::alloc::Layout::array::<f64>(samples.saturating_add(1)).is_err() {
            return Err(OrbitError::InvalidSampleCount(samples));
        }
        if !((end - start) * samples as f64).is_finite() {
            return Err(OrbitError::InvalidTimeRange { start, end });
        }
        Ok(find_encounter(&self.conic, &target.conic, target_mu, soi_radius, start, end, samples))
    }
}

impl TryFrom<Conic> for Orbit {
    type Error = OrbitError;

    fn try_from(conic: Conic) -> Result<Self, Self::Error> {
        Self::from_conic(conic)
    }
}

impl From<Orbit> for Conic {
    fn from(orbit: Orbit) -> Self {
        orbit.conic
    }
}

impl AsRef<Conic> for Orbit {
    fn as_ref(&self) -> &Conic {
        &self.conic
    }
}

/// A solved direct (sub-revolution) Lambert transfer trajectory.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transfer {
    pub orbit: Orbit,
    pub departure_time: f64,
    pub arrival_time: f64,
    pub departure_velocity: DVec3,
    pub arrival_velocity: DVec3,
    /// Required inertial departure impulse when solved from a departure orbit.
    pub departure_delta_v: Option<DVec3>,
    /// Required inertial arrival impulse to match the target orbit's velocity.
    pub arrival_delta_v: Option<DVec3>,
}

impl Transfer {
    /// Solve a direct transfer from `start` to `target` in `time_of_flight` seconds around `north`.
    pub fn direct(
        mu: f64,
        start: DVec3,
        target: DVec3,
        time_of_flight: f64,
        epoch: f64,
        north: DVec3,
    ) -> Result<Self, OrbitError> {
        let mu = validate_mu(mu)?;
        let start = validate_position(start)?;
        let target = validate_position(target)?;
        if !(time_of_flight.is_finite() && time_of_flight > 0.0) {
            return Err(OrbitError::InvalidDuration(time_of_flight));
        }
        let epoch = validate_time(epoch)?;
        let arrival_time = epoch + time_of_flight;
        if !arrival_time.is_finite() || arrival_time <= epoch {
            return Err(OrbitError::InvalidTime(arrival_time));
        }
        let north = validate_direction(north)?;
        let (v1, v2) = lambert(mu, start, target, time_of_flight, north).ok_or(OrbitError::NoTransferSolution)?;
        let orbit = Orbit::from_state(mu, start, v1, epoch)?;
        Ok(Self {
            orbit,
            departure_time: epoch,
            arrival_time,
            departure_velocity: v1,
            arrival_velocity: v2,
            departure_delta_v: None,
            arrival_delta_v: None,
        })
    }

    /// Solve a direct transfer departing `departure` at `departure_time` and arriving at `target`
    /// at `arrival_time`, computing both departure and arrival delta-v vectors.
    pub fn between_orbits(
        departure: &Orbit,
        target: &Orbit,
        departure_time: f64,
        arrival_time: f64,
        north: DVec3,
    ) -> Result<Self, OrbitError> {
        validate_same_mu(departure.mu(), target.mu())?;
        if !(departure_time.is_finite() && arrival_time.is_finite() && departure_time < arrival_time) {
            return Err(OrbitError::InvalidTimeRange { start: departure_time, end: arrival_time });
        }
        let dep = departure.state(departure_time)?;
        let arr = target.state(arrival_time)?;
        let tof = arrival_time - departure_time;
        let mut transfer = Self::direct(departure.mu(), dep.position, arr.position, tof, departure_time, north)?;
        transfer.departure_delta_v = Some(transfer.departure_velocity - dep.velocity);
        transfer.arrival_delta_v = Some(arr.velocity - transfer.arrival_velocity);
        Ok(transfer)
    }

    /// Transfer duration in seconds.
    #[inline]
    pub fn time_of_flight(&self) -> f64 {
        self.arrival_time - self.departure_time
    }

    /// Magnitude of the departure burn in m/s, if computed against a departure orbit.
    #[inline]
    pub fn departure_burn_speed(&self) -> Option<f64> {
        self.departure_delta_v.map(DVec3::length)
    }

    /// Magnitude of the arrival burn in m/s, if computed against a target orbit.
    #[inline]
    pub fn arrival_burn_speed(&self) -> Option<f64> {
        self.arrival_delta_v.map(DVec3::length)
    }

    /// Sum of departure and arrival burn magnitudes in m/s, if both are present.
    #[inline]
    pub fn total_delta_v(&self) -> Option<f64> {
        Some(self.departure_burn_speed()? + self.arrival_burn_speed()?)
    }
}

/// A solved hyperbolic escape trajectory with a specified asymptotic excess velocity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EscapeTrajectory {
    pub orbit: Orbit,
    pub departure_time: f64,
    pub departure_velocity: DVec3,
    pub excess_velocity: DVec3,
    pub eccentricity: f64,
    /// Required inertial escape burn when solved from an existing orbit.
    pub delta_v: Option<DVec3>,
}

impl EscapeTrajectory {
    /// Solve the hyperbolic escape trajectory leaving `position` at `epoch` with asymptotic
    /// velocity `excess_velocity`.
    pub fn from_position(mu: f64, position: DVec3, excess_velocity: DVec3, epoch: f64) -> Result<Self, OrbitError> {
        let mu = validate_mu(mu)?;
        let position = validate_position(position)?;
        let excess_velocity = validate_direction(excess_velocity)?;
        let epoch = validate_time(epoch)?;
        let (departure_velocity, eccentricity) =
            escape_velocity(mu, position, excess_velocity).ok_or(OrbitError::NoEscapeSolution)?;
        let orbit = Orbit::from_state(mu, position, departure_velocity, epoch)?;
        Ok(Self { orbit, departure_time: epoch, departure_velocity, excess_velocity, eccentricity, delta_v: None })
    }

    /// Solve the hyperbolic escape trajectory departing `orbit` at `time` with asymptotic velocity
    /// `excess_velocity`, computing the required inertial burn.
    pub fn from_orbit(orbit: &Orbit, time: f64, excess_velocity: DVec3) -> Result<Self, OrbitError> {
        let state = orbit.state(time)?;
        let mut escape = Self::from_position(orbit.mu(), state.position, excess_velocity, time)?;
        escape.delta_v = Some(escape.departure_velocity - state.velocity);
        Ok(escape)
    }

    /// Magnitude of the required escape burn in m/s, if computed against an initial orbit.
    #[inline]
    pub fn burn_speed(&self) -> Option<f64> {
        self.delta_v.map(DVec3::length)
    }
}
