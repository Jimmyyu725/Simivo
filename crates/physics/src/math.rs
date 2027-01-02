use crate::PhysicsError;
use serde::{Deserialize, Serialize};
use std::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign};

/// FNV-1a 64-bit offset basis for deterministic state digests.
pub(crate) const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
/// FNV-1a 64-bit prime multiplier.
pub(crate) const FNV_PRIME: u64 = 0x0100_0000_01b3;

/// Normalize `-0.0` to `+0.0` so signed zeroes never alter orderings or digests.
#[inline]
pub(crate) fn canonical_f64(value: f64) -> f64 {
    if value == 0.0 { 0.0 } else { value }
}

/// Mix a `u64` into an FNV-1a digest.
#[inline]
pub(crate) fn hash_u64(hash: u64, value: u64) -> u64 {
    (hash ^ value).wrapping_mul(FNV_PRIME)
}

/// Mix a canonicalized `f64` bit pattern into an FNV-1a digest.
#[inline]
pub(crate) fn hash_f64(hash: u64, value: f64) -> u64 {
    hash_u64(hash, canonical_f64(value).to_bits())
}

/// Pure IEEE-754 deterministic `(sin, cos)` avoiding platform `libm` ULP drift across
/// arm64 and x86_64. Uses range reduction onto `[-pi/4, pi/4]` and degree-15/16 Horner
/// polynomials (accurate to `< 1e-15` with zero FMA instructions).
pub(crate) fn det_sin_cos(radians: f64) -> (f64, f64) {
    use std::f64::consts::{FRAC_2_PI, FRAC_PI_2, TAU};

    const SIN_COEFFS: [f64; 8] = [
        -1.0 / 1_307_674_368_000.0,
        1.0 / 6_227_020_800.0,
        -1.0 / 39_916_800.0,
        1.0 / 362_880.0,
        -1.0 / 5_040.0,
        1.0 / 120.0,
        -1.0 / 6.0,
        1.0,
    ];
    const COS_COEFFS: [f64; 9] = [
        1.0 / 20_922_789_888_000.0,
        -1.0 / 87_178_291_200.0,
        1.0 / 479_001_600.0,
        -1.0 / 3_628_800.0,
        1.0 / 40_320.0,
        -1.0 / 720.0,
        1.0 / 24.0,
        -0.5,
        1.0,
    ];

    let r = if radians.abs() > 1.0e9 { radians % TAU } else { radians };
    let q_f = (r * FRAC_2_PI).round();
    let x = r - q_f * FRAC_PI_2;
    let x2 = x * x;

    let mut s_poly = 0.0;
    for &coeff in &SIN_COEFFS {
        s_poly = s_poly * x2 + coeff;
    }
    let s = x * s_poly;

    let mut c = 0.0;
    for &coeff in &COS_COEFFS {
        c = c * x2 + coeff;
    }

    let quad = (q_f as i64).rem_euclid(4);
    let (sin, cos) = match quad {
        0 => (s, c),
        1 => (c, -s),
        2 => (-s, -c),
        _ => (-c, s),
    };
    (canonical_f64(sin), canonical_f64(cos))
}

/// Pure IEEE-754 deterministic `atan2(y, x)` in `(-pi, pi]` avoiding platform `libm` drift.
///
/// Reduces `|z| <= 1` onto `|u| <= tan(pi/8) = sqrt(2) - 1` via `atan(z) = pi/4 + atan((z-1)/(z+1))`,
/// then evaluates a degree-23 odd Taylor polynomial accurate to `< 1e-15`.
pub(crate) fn det_atan2(y: f64, x: f64) -> f64 {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    fn atan_unit(z: f64) -> f64 {
        const TAN_PI_8: f64 = 0.414_213_562_373_095_05;
        const ATAN_COEFFS: [f64; 12] = [
            -1.0 / 23.0,
            1.0 / 21.0,
            -1.0 / 19.0,
            1.0 / 17.0,
            -1.0 / 15.0,
            1.0 / 13.0,
            -1.0 / 11.0,
            1.0 / 9.0,
            -1.0 / 7.0,
            1.0 / 5.0,
            -1.0 / 3.0,
            1.0,
        ];
        let (u, offset) = if z > TAN_PI_8 { ((z - 1.0) / (z + 1.0), FRAC_PI_4) } else { (z, 0.0) };
        let u2 = u * u;
        let mut poly = 0.0;
        for &coeff in &ATAN_COEFFS {
            poly = poly * u2 + coeff;
        }
        offset + u * poly
    }

    if x == 0.0 && y == 0.0 {
        return 0.0;
    }
    let ax = x.abs();
    let ay = y.abs();
    let base = if ay <= ax { atan_unit(ay / ax) } else { FRAC_PI_2 - atan_unit(ax / ay) };
    let angle = match (x >= 0.0, y >= 0.0) {
        (true, true) => base,
        (false, true) => PI - base,
        (false, false) => -(PI - base),
        (true, false) => -base,
    };
    canonical_f64(angle)
}

/// Double-precision 2D vector in host-defined world units.
///
/// Using `f64` represents all `i32` grid coordinates losslessly while preserving
/// discriminant precision in raycast and sweep queries.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

impl Vec2 {
    pub const ZERO: Self = Self { x: 0.0, y: 0.0 };
    pub const X: Self = Self { x: 1.0, y: 0.0 };
    pub const Y: Self = Self { x: 0.0, y: 1.0 };

    #[inline]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    #[inline]
    pub fn from_f32_array(xy: [f32; 2]) -> Self {
        Self { x: f64::from(xy[0]), y: f64::from(xy[1]) }
    }

    #[inline]
    pub fn to_f32_array(self) -> [f32; 2] {
        [self.x as f32, self.y as f32]
    }

    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }

    #[inline]
    pub fn canonical_zero(self) -> Self {
        Self { x: canonical_f64(self.x), y: canonical_f64(self.y) }
    }

    #[inline]
    pub fn dot(self, rhs: Self) -> f64 {
        self.x * rhs.x + self.y * rhs.y
    }

    /// 2D scalar cross product (`self.x * rhs.y - self.y * rhs.x`).
    #[inline]
    pub fn perp_dot(self, rhs: Self) -> f64 {
        self.x * rhs.y - self.y * rhs.x
    }

    /// Counter-clockwise quarter-turn perpendicular `(-y, x)`.
    #[inline]
    pub fn perp(self) -> Self {
        Self { x: -self.y, y: self.x }
    }

    #[inline]
    pub fn length_squared(self) -> f64 {
        self.dot(self)
    }

    #[inline]
    pub fn length(self) -> f64 {
        self.length_squared().sqrt()
    }

    #[inline]
    pub fn distance_squared(self, rhs: Self) -> f64 {
        (self - rhs).length_squared()
    }

    #[inline]
    pub fn distance(self, rhs: Self) -> f64 {
        (self - rhs).length()
    }

    /// Return a unit vector in the same direction, or `None` if zero or non-finite.
    #[inline]
    pub fn try_normalize(self) -> Option<Self> {
        if !self.is_finite() {
            return None;
        }
        let len = self.length();
        if !len.is_finite() || len == 0.0 {
            return None;
        }
        let inv = 1.0 / len;
        let out = Self { x: self.x * inv, y: self.y * inv };
        out.is_finite().then_some(out.canonical_zero())
    }

    #[inline]
    pub fn abs(self) -> Self {
        Self { x: self.x.abs(), y: self.y.abs() }
    }

    #[inline]
    pub fn min(self, rhs: Self) -> Self {
        Self { x: self.x.min(rhs.x), y: self.y.min(rhs.y) }
    }

    #[inline]
    pub fn max(self, rhs: Self) -> Self {
        Self { x: self.x.max(rhs.x), y: self.y.max(rhs.y) }
    }

    #[inline]
    pub fn clamp(self, min: Self, max: Self) -> Self {
        Self { x: self.x.clamp(min.x, max.x), y: self.y.clamp(min.y, max.y) }
    }

    #[inline]
    pub fn lerp(self, rhs: Self, t: f64) -> Self {
        Self { x: self.x + (rhs.x - self.x) * t, y: self.y + (rhs.y - self.y) * t }
    }
}

impl From<[f64; 2]> for Vec2 {
    #[inline]
    fn from([x, y]: [f64; 2]) -> Self {
        Self { x, y }
    }
}

impl From<Vec2> for [f64; 2] {
    #[inline]
    fn from(v: Vec2) -> Self {
        [v.x, v.y]
    }
}

impl From<[f32; 2]> for Vec2 {
    #[inline]
    fn from(xy: [f32; 2]) -> Self {
        Self::from_f32_array(xy)
    }
}

impl From<(f64, f64)> for Vec2 {
    #[inline]
    fn from((x, y): (f64, f64)) -> Self {
        Self { x, y }
    }
}

impl From<Vec2> for (f64, f64) {
    #[inline]
    fn from(v: Vec2) -> Self {
        (v.x, v.y)
    }
}

impl Add for Vec2 {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self { x: self.x + rhs.x, y: self.y + rhs.y }
    }
}

impl AddAssign for Vec2 {
    #[inline]
    fn add_assign(&mut self, rhs: Self) {
        self.x += rhs.x;
        self.y += rhs.y;
    }
}

impl Sub for Vec2 {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self { x: self.x - rhs.x, y: self.y - rhs.y }
    }
}

impl SubAssign for Vec2 {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) {
        self.x -= rhs.x;
        self.y -= rhs.y;
    }
}

impl Mul<f64> for Vec2 {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: f64) -> Self {
        Self { x: self.x * rhs, y: self.y * rhs }
    }
}

impl Mul<Vec2> for f64 {
    type Output = Vec2;
    #[inline]
    fn mul(self, rhs: Vec2) -> Vec2 {
        Vec2 { x: self * rhs.x, y: self * rhs.y }
    }
}

impl MulAssign<f64> for Vec2 {
    #[inline]
    fn mul_assign(&mut self, rhs: f64) {
        self.x *= rhs;
        self.y *= rhs;
    }
}

impl Div<f64> for Vec2 {
    type Output = Self;
    #[inline]
    fn div(self, rhs: f64) -> Self {
        Self { x: self.x / rhs, y: self.y / rhs }
    }
}

impl DivAssign<f64> for Vec2 {
    #[inline]
    fn div_assign(&mut self, rhs: f64) {
        self.x /= rhs;
        self.y /= rhs;
    }
}

impl Neg for Vec2 {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        Self { x: -self.x, y: -self.y }
    }
}

/// Unit-length 2D rotation represented explicitly as `(cos, sin)`.
///
/// Storing `(cos, sin)` directly lets deterministic simulations avoid transcendental
/// functions during collision queries.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Rot2 {
    cos: f64,
    sin: f64,
}

impl Default for Rot2 {
    #[inline]
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Rot2 {
    pub const IDENTITY: Self = Self { cos: 1.0, sin: 0.0 };
    pub const QUARTER_TURN: Self = Self { cos: 0.0, sin: 1.0 };
    pub const HALF_TURN: Self = Self { cos: -1.0, sin: 0.0 };
    pub const THREE_QUARTER_TURN: Self = Self { cos: 0.0, sin: -1.0 };

    /// Construct a rotation from an explicit direction vector `(cos, sin)`, normalizing it.
    pub fn from_cos_sin(cos: f64, sin: f64) -> Result<Self, PhysicsError> {
        let dir = Vec2::new(cos, sin);
        if !dir.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        let unit = dir.try_normalize().ok_or(PhysicsError::InvalidDirection)?;
        Ok(Self { cos: unit.x, sin: unit.y })
    }

    /// Construct a rotation from an angle in radians using deterministic IEEE-754 trigonometry.
    pub fn from_radians(radians: f64) -> Result<Self, PhysicsError> {
        if !radians.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        let (sin, cos) = det_sin_cos(radians);
        Self::from_cos_sin(cos, sin)
    }

    /// Advance this rotation deterministically by `delta_radians`.
    pub fn rotate_delta(self, delta_radians: f64) -> Result<Self, PhysicsError> {
        if !delta_radians.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if delta_radians == 0.0 {
            return Ok(self);
        }
        let delta = Self::from_radians(delta_radians)?;
        Ok(self.mul(delta))
    }

    #[inline]
    pub const fn cos(self) -> f64 {
        self.cos
    }

    #[inline]
    pub const fn sin(self) -> f64 {
        self.sin
    }

    /// Deterministic rotation angle in radians in `(-pi, pi]` (zero platform `libm` dependency).
    #[inline]
    pub fn angle_radians(self) -> f64 {
        det_atan2(self.sin, self.cos)
    }

    /// Validate that this rotation is finite and unit length within tight tolerance.
    #[inline]
    pub fn is_valid(self) -> bool {
        if !(self.cos.is_finite() && self.sin.is_finite()) {
            return false;
        }
        let len_sq = self.cos * self.cos + self.sin * self.sin;
        (len_sq - 1.0).abs() <= 1e-6
    }

    /// True if this rotation is exactly the identity transform.
    #[inline]
    pub fn is_identity(self) -> bool {
        self.cos == 1.0 && self.sin == 0.0
    }

    #[inline]
    pub fn rotate(self, v: Vec2) -> Vec2 {
        Vec2 { x: self.cos * v.x - self.sin * v.y, y: self.sin * v.x + self.cos * v.y }
    }

    #[inline]
    pub fn inv_rotate(self, v: Vec2) -> Vec2 {
        Vec2 { x: self.cos * v.x + self.sin * v.y, y: -self.sin * v.x + self.cos * v.y }
    }

    #[inline]
    pub fn inverse(self) -> Self {
        Self { cos: self.cos, sin: canonical_f64(-self.sin) }
    }

    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn mul(self, rhs: Self) -> Self {
        let cos = self.cos * rhs.cos - self.sin * rhs.sin;
        let sin = self.sin * rhs.cos + self.cos * rhs.sin;
        // Re-normalize to prevent drift across repeated compositions.
        Vec2::new(cos, sin).try_normalize().map_or(Self::IDENTITY, |u| Self { cos: u.x, sin: u.y })
    }
}

/// Rigid 2D transform (translation and unit rotation).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose2 {
    pub translation: Vec2,
    pub rotation: Rot2,
}

impl Pose2 {
    pub const IDENTITY: Self = Self { translation: Vec2::ZERO, rotation: Rot2::IDENTITY };

    #[inline]
    pub const fn new(translation: Vec2, rotation: Rot2) -> Self {
        Self { translation, rotation }
    }

    #[inline]
    pub const fn from_translation(translation: Vec2) -> Self {
        Self { translation, rotation: Rot2::IDENTITY }
    }

    #[inline]
    pub const fn from_xy(x: f64, y: f64) -> Self {
        Self::from_translation(Vec2::new(x, y))
    }

    pub fn from_xy_radians(x: f64, y: f64, radians: f64) -> Result<Self, PhysicsError> {
        let translation = Vec2::new(x, y);
        if !translation.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        Ok(Self { translation, rotation: Rot2::from_radians(radians)? })
    }

    pub fn validate(self) -> Result<(), PhysicsError> {
        if !self.translation.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        if !self.rotation.is_valid() {
            return Err(PhysicsError::InvalidDirection);
        }
        Ok(())
    }

    #[inline]
    pub fn transform_point(self, local: Vec2) -> Vec2 {
        self.translation + self.rotation.rotate(local)
    }

    #[inline]
    pub fn inv_transform_point(self, world: Vec2) -> Vec2 {
        self.rotation.inv_rotate(world - self.translation)
    }

    #[inline]
    pub fn transform_vector(self, local: Vec2) -> Vec2 {
        self.rotation.rotate(local)
    }

    #[inline]
    pub fn inv_transform_vector(self, world: Vec2) -> Vec2 {
        self.rotation.inv_rotate(world)
    }

    #[inline]
    pub fn inverse(self) -> Self {
        let rotation = self.rotation.inverse();
        Self { translation: rotation.rotate(-self.translation), rotation }
    }

    #[inline]
    #[allow(clippy::should_implement_trait)]
    pub fn mul(self, rhs: Self) -> Self {
        Self { translation: self.transform_point(rhs.translation), rotation: self.rotation.mul(rhs.rotation) }
    }
}
