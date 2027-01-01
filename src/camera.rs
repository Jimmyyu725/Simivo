//! Large-world cameras: low-level `simivo-camera` primitives and validated native wrappers.
//!
//! All existing `simivo_camera` items ([`Camera`], [`Lens`], [`View`], and [`view`]) remain
//! available here. For application code, [`CameraRig`] and [`CameraFrame`] build orthonormal camera
//! bases in double precision, enforce bounds aligned with [`View::new`], unify screen projection
//! and frustum culling under one frame snapshot, and bridge cleanly to planetary terrain and
//! optional Bevy views.

use crate::math::{DQuat, DVec3, FloatingOrigin, Mat4, UVec2, Vec2, Vec3};
use crate::orbit::OrbitState;
use std::error::Error;
use std::fmt;

pub use simivo_camera::*;

/// Minimum vertical field of view in radians, matching `simivo_camera::View::new`.
pub const MIN_VERTICAL_FOV: f32 = 1e-4;

/// Maximum vertical field of view in radians, matching `simivo_camera::View::new`.
pub const MAX_VERTICAL_FOV: f32 = 3.0;

/// Minimum near clipping plane distance in metres, matching `simivo_camera::View::new`.
pub const MIN_NEAR: f32 = 1e-4;

/// Default vertical field of view (60 degrees in radians).
pub const DEFAULT_VERTICAL_FOV: f32 = std::f32::consts::FRAC_PI_3;

/// Default near clipping plane distance in metres.
pub const DEFAULT_NEAR: f32 = 0.1;

/// Maximum absolute elevation angle (radians) for [`CameraRig::orbiting`], keeping clear of polar
/// gimbal degeneracy.
pub const MAX_ORBIT_ELEVATION: f64 = std::f64::consts::FRAC_PI_2 - 1e-4;

/// Minimum sine of the angle between `forward` and `up` accepted as non-collinear.
const MIN_AXIS_CROSS: f64 = 1e-6;

/// Errors returned by the validated native camera API.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum CameraError {
    /// Eye or target position is non-finite.
    InvalidPosition,
    /// Eye and target coincide or their separation cannot be normalized.
    CoincidentTarget,
    /// Forward or up direction is non-finite or zero.
    InvalidDirection,
    /// Forward and up directions are collinear.
    CollinearAxes,
    /// Vertical field of view is non-finite or outside `[MIN_VERTICAL_FOV, MAX_VERTICAL_FOV]`.
    InvalidFov(f32),
    /// Near plane distance is non-finite or smaller than `MIN_NEAR`.
    InvalidNear(f32),
    /// Viewport dimensions must both be non-zero.
    InvalidViewport([u32; 2]),
    /// Simulation clock timestamp must be finite.
    InvalidClock(f64),
    /// Floating origin must be finite.
    InvalidOrigin,
    /// Distance or physical span is non-finite or outside its valid sign range.
    InvalidDistance(f64),
    /// Spherical camera angle is non-finite or elevation exceeds `±MAX_ORBIT_ELEVATION`.
    InvalidAngle(f64),
    /// Screen-space pixel coordinate must be finite.
    InvalidPixel(Vec2),
    /// Offset or predicted displacement vector must be finite (and non-zero where required).
    InvalidOffset,
    /// Body orientation quaternion must be finite and unit-length.
    InvalidRotation,
}

impl fmt::Display for CameraError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidPosition => write!(f, "camera eye or target position must be finite"),
            Self::CoincidentTarget => write!(f, "camera eye and target coincide"),
            Self::InvalidDirection => write!(f, "camera direction vector must be finite and non-zero"),
            Self::CollinearAxes => write!(f, "camera forward and up vectors are collinear"),
            Self::InvalidFov(fov) => {
                write!(f, "invalid vertical FOV {fov} rad (must be in [{MIN_VERTICAL_FOV}, {MAX_VERTICAL_FOV}])")
            }
            Self::InvalidNear(near) => {
                write!(f, "invalid near plane {near} m (must be finite and >= {MIN_NEAR})")
            }
            Self::InvalidViewport([w, h]) => {
                write!(f, "invalid viewport [{w}, {h}] (width and height must be non-zero)")
            }
            Self::InvalidClock(clock) => write!(f, "invalid simulation clock {clock} (must be finite)"),
            Self::InvalidOrigin => write!(f, "floating origin must be finite"),
            Self::InvalidDistance(d) => write!(f, "invalid distance {d}"),
            Self::InvalidAngle(a) => write!(f, "invalid camera angle {a} rad"),
            Self::InvalidPixel(p) => write!(f, "invalid screen pixel ({}, {}) (must be finite)", p.x, p.y),
            Self::InvalidOffset => write!(f, "invalid offset or displacement vector"),
            Self::InvalidRotation => write!(f, "body rotation quaternion must be finite and normalized"),
        }
    }
}

impl Error for CameraError {}

fn validate_fov(radians: f32) -> Result<f32, CameraError> {
    if radians.is_finite() && (MIN_VERTICAL_FOV..=MAX_VERTICAL_FOV).contains(&radians) {
        Ok(radians)
    } else {
        Err(CameraError::InvalidFov(radians))
    }
}

fn validate_near(metres: f32) -> Result<f32, CameraError> {
    if metres.is_finite() && metres >= MIN_NEAR { Ok(metres) } else { Err(CameraError::InvalidNear(metres)) }
}

/// Build an orthonormal `(forward, up)` pair in `f64` before rounding to `Vec3`, so distant
/// targets and near-parallel vectors are validated accurately without `f32` cancellation.
fn orthonormal_basis(forward: DVec3, up: DVec3) -> Result<(Vec3, Vec3), CameraError> {
    if !(forward.is_finite() && up.is_finite()) {
        return Err(CameraError::InvalidDirection);
    }
    let f_len = forward.length();
    let u_len = up.length();
    if !(f_len.is_finite() && f_len > 0.0 && u_len.is_finite() && u_len > 0.0) {
        return Err(CameraError::InvalidDirection);
    }
    let f = forward / f_len;
    let u_hint = up / u_len;
    let right = f.cross(u_hint);
    let r_len = right.length();
    if !(r_len.is_finite() && r_len > MIN_AXIS_CROSS) {
        return Err(CameraError::CollinearAxes);
    }
    let r = right / r_len;
    let ortho_up = r.cross(f);
    let f32_f = f.as_vec3().normalize();
    let f32_r = f32_f.cross(ortho_up.as_vec3()).normalize();
    let f32_u = f32_r.cross(f32_f).normalize();
    if !(f32_f.is_finite() && f32_r.is_finite() && f32_u.is_finite()) {
        return Err(CameraError::CollinearAxes);
    }
    Ok((f32_f, f32_u))
}

/// A validated large-world camera pose and optics configuration.
///
/// The eye position and [`FloatingOrigin`] are stored in double-precision metres. Orientation
/// vectors are orthonormalized in double precision so looking from `1e11` m at an object metres
/// away preserves full pointing accuracy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraRig {
    eye: DVec3,
    forward: Vec3,
    up: Vec3,
    vertical_fov: f32,
    near: f32,
    origin: FloatingOrigin,
}

impl CameraRig {
    /// Place a camera at `eye` looking at `target` with hint vector `up`.
    ///
    /// The look direction `target - eye` is computed in double precision before normalization.
    /// The default [`FloatingOrigin`] is placed at `eye`.
    pub fn look_at(eye: DVec3, target: DVec3, up: DVec3) -> Result<Self, CameraError> {
        if !(eye.is_finite() && target.is_finite()) {
            return Err(CameraError::InvalidPosition);
        }
        let delta = target - eye;
        let len = delta.length();
        if !(delta.is_finite() && len.is_finite() && len > 0.0) {
            return Err(CameraError::CoincidentTarget);
        }
        let (forward, up) = orthonormal_basis(delta, up)?;
        let origin = FloatingOrigin::new(eye).ok_or(CameraError::InvalidPosition)?;
        Ok(Self { eye, forward, up, vertical_fov: DEFAULT_VERTICAL_FOV, near: DEFAULT_NEAR, origin })
    }

    /// Place a camera at `eye` with explicit `forward` and `up` direction hints.
    pub fn from_axes(eye: DVec3, forward: DVec3, up: DVec3) -> Result<Self, CameraError> {
        if !eye.is_finite() {
            return Err(CameraError::InvalidPosition);
        }
        let (forward, up) = orthonormal_basis(forward, up)?;
        let origin = FloatingOrigin::new(eye).ok_or(CameraError::InvalidPosition)?;
        Ok(Self { eye, forward, up, vertical_fov: DEFAULT_VERTICAL_FOV, near: DEFAULT_NEAR, origin })
    }

    /// Place a spherical orbit camera at `distance` metres from `target`, looking inward toward
    /// `target` in Simivo's right-handed `+Z` north frame.
    ///
    /// `azimuth_rad` is measured counterclockwise from `+X` toward `+Y`; `elevation_rad` is measured
    /// from the equatorial XY plane toward `+Z` and must satisfy
    /// `|elevation_rad| <= MAX_ORBIT_ELEVATION`.
    pub fn orbiting(target: DVec3, distance: f64, azimuth_rad: f64, elevation_rad: f64) -> Result<Self, CameraError> {
        if !target.is_finite() {
            return Err(CameraError::InvalidPosition);
        }
        if !(distance.is_finite() && distance > 0.0) {
            return Err(CameraError::InvalidDistance(distance));
        }
        if !azimuth_rad.is_finite() {
            return Err(CameraError::InvalidAngle(azimuth_rad));
        }
        if !(elevation_rad.is_finite() && elevation_rad.abs() <= MAX_ORBIT_ELEVATION) {
            return Err(CameraError::InvalidAngle(elevation_rad));
        }
        let (sin_el, cos_el) = elevation_rad.sin_cos();
        let (sin_az, cos_az) = azimuth_rad.sin_cos();
        let eye = target + DVec3::new(cos_el * cos_az, cos_el * sin_az, sin_el) * distance;
        Self::look_at(eye, target, DVec3::Z)
    }

    /// Upgrade a low-level [`Camera`] into a validated [`CameraRig`].
    pub fn from_camera(camera: &Camera) -> Result<Self, CameraError> {
        Self::from_axes(camera.pos, camera.forward.as_dvec3(), camera.up.as_dvec3())?
            .with_vertical_fov(camera.fov)?
            .with_near(camera.near)
    }

    /// Place a camera at an orbiting observer's position looking toward `target`.
    pub fn tracking(observer: &OrbitState, target: DVec3, up: DVec3) -> Result<Self, CameraError> {
        Self::look_at(observer.position, target, up)
    }

    /// Place a nadir-pointing camera at `observer` looking toward `body_center`.
    ///
    /// Aligns `up` with `+Z` (north) away from the poles and automatically falls back to the
    /// observer's prograde direction (or `+X` on a radial trajectory) during polar passes so the
    /// view never collapses at ±90° latitude.
    pub fn nadir(observer: &OrbitState, body_center: DVec3) -> Result<Self, CameraError> {
        if !(observer.position.is_finite() && body_center.is_finite()) {
            return Err(CameraError::InvalidPosition);
        }
        let look = body_center - observer.position;
        let len = look.length();
        if !(look.is_finite() && len.is_finite() && len > 0.0) {
            return Err(CameraError::CoincidentTarget);
        }
        let dir = look / len;
        let up = if dir.cross(DVec3::Z).length() > MIN_AXIS_CROSS {
            DVec3::Z
        } else {
            let axes = observer.burn_axes();
            if axes.prograde.is_finite() && dir.cross(axes.prograde).length() > MIN_AXIS_CROSS {
                axes.prograde
            } else if dir.cross(DVec3::X).length() > MIN_AXIS_CROSS {
                DVec3::X
            } else {
                DVec3::Y
            }
        };
        Self::look_at(observer.position, body_center, up)
    }

    /// Place a chase camera offset from an orbiting craft in its own `(radial, normal, prograde)`
    /// [`BurnAxes`](crate::orbit::BurnAxes) frame, looking back at the craft.
    ///
    /// `local_offset_rnp` uses metres along `(radial, normal, prograde)` — for example
    /// `DVec3::new(10.0, 0.0, -50.0)` places the camera 10 m outward and 50 m behind the craft.
    /// Uses `radial` as the horizon-level up hint and automatically falls back to `normal` when
    /// viewing straight along the radial axis.
    pub fn chasing(target: &OrbitState, local_offset_rnp: DVec3) -> Result<Self, CameraError> {
        if !(target.position.is_finite() && target.velocity.is_finite()) {
            return Err(CameraError::InvalidPosition);
        }
        if !(local_offset_rnp.is_finite() && local_offset_rnp.length().is_finite() && local_offset_rnp.length() > 0.0) {
            return Err(CameraError::InvalidOffset);
        }
        let axes = target.burn_axes();
        if axes.prograde == DVec3::ZERO {
            return Err(CameraError::InvalidDirection);
        }
        let offset = axes.vector(local_offset_rnp);
        let offset_len = offset.length();
        if !(offset.is_finite() && offset_len.is_finite() && offset_len > 0.0) {
            return Err(CameraError::InvalidOffset);
        }
        let eye = target.position + offset;
        let look_dir = -offset / offset_len;
        let up = if look_dir.cross(axes.radial).length() > MIN_AXIS_CROSS { axes.radial } else { axes.normal };
        Self::look_at(eye, target.position, up)
    }

    /// Set the vertical field of view in radians.
    pub fn with_vertical_fov(mut self, radians: f32) -> Result<Self, CameraError> {
        self.vertical_fov = validate_fov(radians)?;
        Ok(self)
    }

    /// Set the vertical field of view in degrees.
    pub fn with_vertical_fov_deg(self, degrees: f32) -> Result<Self, CameraError> {
        if !degrees.is_finite() {
            return Err(CameraError::InvalidFov(degrees));
        }
        self.with_vertical_fov(degrees.to_radians())
    }

    /// Set the near clipping plane distance in metres.
    pub fn with_near(mut self, metres: f32) -> Result<Self, CameraError> {
        self.near = validate_near(metres)?;
        Ok(self)
    }

    /// Set the [`FloatingOrigin`] used by frames produced from this rig.
    #[inline]
    pub const fn with_origin(mut self, origin: FloatingOrigin) -> Self {
        self.origin = origin;
        self
    }

    /// Set the floating origin from a double-precision world coordinate.
    pub fn with_floating_origin(mut self, origin: DVec3) -> Result<Self, CameraError> {
        self.origin = FloatingOrigin::new(origin).ok_or(CameraError::InvalidOrigin)?;
        Ok(self)
    }

    /// Recenter this rig's [`FloatingOrigin`] onto the camera's current eye position.
    #[inline]
    pub fn recentered(mut self) -> Self {
        self.origin = FloatingOrigin::new(self.eye).unwrap_or(FloatingOrigin::ZERO);
        self
    }

    /// Camera eye position in double-precision world metres.
    #[inline]
    pub const fn eye(&self) -> DVec3 {
        self.eye
    }

    /// Unit forward look direction.
    #[inline]
    pub const fn forward(&self) -> Vec3 {
        self.forward
    }

    /// Unit right direction (`forward × up`).
    #[inline]
    pub fn right(&self) -> Vec3 {
        self.forward.cross(self.up).normalize()
    }

    /// Unit up direction, perpendicular to `forward`.
    #[inline]
    pub const fn up(&self) -> Vec3 {
        self.up
    }

    /// Vertical field of view in radians.
    #[inline]
    pub const fn vertical_fov(&self) -> f32 {
        self.vertical_fov
    }

    /// Near clipping plane distance in metres.
    #[inline]
    pub const fn near(&self) -> f32 {
        self.near
    }

    /// Active floating origin for rebasing world coordinates into `f32`.
    #[inline]
    pub const fn origin(&self) -> FloatingOrigin {
        self.origin
    }

    /// Convert to the low-level [`Camera`] struct.
    #[inline]
    pub const fn raw_camera(&self) -> Camera {
        Camera { pos: self.eye, forward: self.forward, up: self.up, fov: self.vertical_fov, near: self.near }
    }

    /// Build a validated, immutable [`CameraFrame`] for a viewport `[width, height]` and
    /// simulation `clock` (seconds).
    pub fn frame(&self, viewport: [u32; 2], clock: f64) -> Result<CameraFrame, CameraError> {
        if viewport[0] == 0 || viewport[1] == 0 {
            return Err(CameraError::InvalidViewport(viewport));
        }
        if !clock.is_finite() {
            return Err(CameraError::InvalidClock(clock));
        }
        let camera = self.raw_camera();
        let view = View::new(&camera, viewport, clock);
        let lens = Lens { camera, size: Vec2::new(viewport[0] as f32, viewport[1] as f32) };
        Ok(CameraFrame { camera, view, lens, origin: self.origin })
    }
}

/// Screen-space projection of a double-precision world point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProjectedPoint {
    /// Coordinates in pixels/points measured from the top-left corner `(0, 0)` to `(width, height)`.
    pub screen: Vec2,
    /// Distance along the camera's forward axis in metres (strictly greater than `near`).
    pub depth: f64,
    /// Normalized device coordinates: `x` in `[-1, 1]` left-to-right, `y` in `[-1, 1]`
    /// bottom-to-top, matching [`View::clip`].
    pub ndc: Vec2,
    /// Reverse-Z infinite-far clip depth (`near / depth`), matching [`View::clip`].
    pub clip_depth: f32,
    /// Whether `screen` lies within `[0, viewport.x] × [0, viewport.y]`.
    pub in_viewport: bool,
}

/// A double-precision picking ray starting at a camera eye position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldRay {
    pub origin: DVec3,
    pub direction: Vec3,
}

impl WorldRay {
    /// Point along this ray at signed `distance` metres from `origin`, evaluated in `f64`.
    pub fn point_at(&self, distance: f64) -> Option<DVec3> {
        if !distance.is_finite() {
            return None;
        }
        let point = self.origin + self.direction.as_dvec3() * distance;
        point.is_finite().then_some(point)
    }

    /// Closest approach of `point` to this ray, computed in `f64`.
    ///
    /// Returns `Some((along_distance, perpendicular_distance))` where `along_distance` is the signed
    /// distance along the ray direction and `perpendicular_distance` is the Euclidean miss distance
    /// in metres.
    pub fn closest_approach_to(&self, point: DVec3) -> Option<(f64, f64)> {
        if !point.is_finite() {
            return None;
        }
        let delta = point - self.origin;
        let dir = self.direction.as_dvec3();
        let along = delta.dot(dir);
        let closest = self.origin + dir * along;
        let miss = (point - closest).length();
        (along.is_finite() && miss.is_finite()).then_some((along, miss))
    }
}

/// An immutable, validated camera frame uniting [`View`], [`Lens`], and [`FloatingOrigin`].
///
/// Every world-space query on `CameraFrame` accepts double-precision [`DVec3`] coordinates and
/// handles eye-relative or floating-origin rebasing internally so callers cannot accidentally mix
/// world and relative spaces.
#[derive(Clone, Copy, Debug)]
pub struct CameraFrame {
    camera: Camera,
    view: View,
    lens: Lens,
    origin: FloatingOrigin,
}

impl CameraFrame {
    /// Borrow the underlying [`View`] for direct rendering or terrain interop.
    #[inline]
    pub const fn view(&self) -> &View {
        &self.view
    }

    /// Copy the synchronized [`Lens`] for direct marker/picking interop.
    #[inline]
    pub const fn lens(&self) -> Lens {
        self.lens
    }

    /// Copy the underlying low-level [`Camera`].
    #[inline]
    pub const fn raw_camera(&self) -> Camera {
        self.camera
    }

    /// Camera eye position in double-precision world metres.
    #[inline]
    pub const fn eye(&self) -> DVec3 {
        self.view.eye
    }

    /// Active floating origin for this frame.
    #[inline]
    pub const fn origin(&self) -> FloatingOrigin {
        self.origin
    }

    /// Orthonormal camera forward unit vector.
    #[inline]
    pub const fn forward(&self) -> Vec3 {
        self.view.forward
    }

    /// Orthonormal camera right unit vector.
    #[inline]
    pub const fn right(&self) -> Vec3 {
        self.view.right
    }

    /// Orthonormal camera up unit vector.
    #[inline]
    pub const fn up(&self) -> Vec3 {
        self.view.up
    }

    /// Viewport dimensions in pixels.
    #[inline]
    pub const fn viewport(&self) -> UVec2 {
        self.view.size
    }

    /// Aspect ratio (`width / height`).
    #[inline]
    pub fn aspect_ratio(&self) -> f32 {
        self.view.size.x as f32 / self.view.size.y as f32
    }

    /// Vertical field of view in radians.
    #[inline]
    pub const fn vertical_fov(&self) -> f32 {
        self.camera.fov
    }

    /// Near clipping plane distance in metres.
    #[inline]
    pub const fn near(&self) -> f32 {
        self.view.near
    }

    /// Eye-relative to clip-space reverse-Z infinite-far projection matrix.
    #[inline]
    pub const fn clip_from_eye(&self) -> Mat4 {
        self.view.clip
    }

    /// Wrapped simulation clock in seconds (`[0, CLOCK_WRAP)`).
    #[inline]
    pub const fn clock(&self) -> f32 {
        self.view.clock
    }

    /// Convert a world-space point into eye-relative single-precision metres.
    #[inline]
    pub fn relative(&self, world_position: DVec3) -> Vec3 {
        self.view.relative(world_position)
    }

    /// Convert a world-space point into single-precision metres relative to this frame's
    /// [`FloatingOrigin`].
    #[inline]
    pub fn rebase(&self, world_position: DVec3) -> Vec3 {
        self.origin.rebase(world_position)
    }

    /// Camera eye position in the frame's [`FloatingOrigin`] single-precision coordinates.
    #[inline]
    pub fn camera_in_origin_frame(&self) -> Vec3 {
        self.origin.rebase(self.view.eye)
    }

    /// Project a double-precision world coordinate onto the viewport.
    ///
    /// Returns `None` if `world_position` is non-finite or lies on or behind the near plane.
    pub fn project(&self, world_position: DVec3) -> Option<ProjectedPoint> {
        if !world_position.is_finite() {
            return None;
        }
        let (screen, depth) = self.lens.project(world_position)?;
        let w = self.lens.size.x;
        let h = self.lens.size.y;
        let ndc = Vec2::new((2.0 * screen.x / w) - 1.0, 1.0 - (2.0 * screen.y / h));
        let clip_depth = (f64::from(self.view.near) / depth) as f32;
        if !(screen.is_finite() && depth.is_finite() && ndc.is_finite() && clip_depth.is_finite()) {
            return None;
        }
        let in_viewport = screen.x >= 0.0 && screen.x <= w && screen.y >= 0.0 && screen.y <= h;
        Some(ProjectedPoint { screen, depth, ndc, clip_depth, in_viewport })
    }

    /// Project an [`OrbitState`]'s position onto the viewport.
    #[inline]
    pub fn project_state(&self, state: &OrbitState) -> Option<ProjectedPoint> {
        self.project(state.position)
    }

    /// Cast a world-space picking ray through `pixel` (measured from top-left).
    pub fn ray(&self, pixel: Vec2) -> Result<WorldRay, CameraError> {
        if !pixel.is_finite() {
            return Err(CameraError::InvalidPixel(pixel));
        }
        let direction = self.lens.ray(pixel);
        if !direction.is_finite() {
            return Err(CameraError::InvalidPixel(pixel));
        }
        Ok(WorldRay { origin: self.view.eye, direction })
    }

    /// Whether any part of a world-space bounding sphere intersects the view frustum.
    ///
    /// Returns `false` if `world_centre` is non-finite or `radius` is non-finite or negative.
    pub fn sees_sphere(&self, world_centre: DVec3, radius: f32) -> bool {
        if !(world_centre.is_finite() && radius.is_finite() && radius >= 0.0) {
            return false;
        }
        let rel = self.view.relative(world_centre);
        rel.is_finite() && self.view.sees(rel, radius)
    }

    /// Conservative normalized screen-space bounding rectangle `[left, top, right, bottom]` of a
    /// world-space sphere, in shares of the viewport.
    ///
    /// Returns `None` if `world_centre` is non-finite or `radius` is non-finite or negative.
    pub fn sphere_screen_area(&self, world_centre: DVec3, radius: f32) -> Option<[f32; 4]> {
        if !(world_centre.is_finite() && radius.is_finite() && radius >= 0.0) {
            return None;
        }
        let rel = self.view.relative(world_centre);
        rel.is_finite().then(|| self.view.area(rel, radius))
    }

    /// Share of the viewport's height subtended by a visible world-space sphere (`0.0` if out of
    /// sight or invalid).
    pub fn sphere_height_share(&self, world_centre: DVec3, radius: f32) -> f32 {
        if !(world_centre.is_finite() && radius.is_finite() && radius >= 0.0) {
            return 0.0;
        }
        self.view.share(world_centre, radius)
    }

    /// Physical metres covered by one vertical pixel at `distance` metres along the view axis.
    pub fn metres_per_pixel(&self, distance: f32) -> Result<f32, CameraError> {
        if !(distance.is_finite() && distance >= 0.0) {
            return Err(CameraError::InvalidDistance(f64::from(distance)));
        }
        Ok(self.view.metres_per_pixel(distance))
    }

    /// Screen pixels/points covered by a span of `metres` at `distance` metres along the view axis.
    pub fn pixel_span(&self, metres: f64, distance: f64) -> Result<f32, CameraError> {
        if !(metres.is_finite() && metres >= 0.0) {
            return Err(CameraError::InvalidDistance(metres));
        }
        if !(distance.is_finite() && distance > 0.0) {
            return Err(CameraError::InvalidDistance(distance));
        }
        let span = self.lens.points(metres, distance);
        if span.is_finite() { Ok(span) } else { Err(CameraError::InvalidDistance(distance)) }
    }

    /// Build a planetary terrain LOD [`simivo_planet::tree::Eye`] in a rotating planet's frame.
    ///
    /// `body_center` is the planet's centre in the same world frame as this camera, `body_rotation`
    /// rotates from planet-local axes into world axes, and `ahead` is the predicted world-space
    /// camera displacement for prefetching.
    pub fn to_planet_eye(
        &self,
        world: u8,
        body_center: DVec3,
        body_rotation: DQuat,
        ahead: DVec3,
    ) -> Result<simivo_planet::tree::Eye, CameraError> {
        if !body_center.is_finite() {
            return Err(CameraError::InvalidPosition);
        }
        if !(body_rotation.is_finite() && body_rotation.is_normalized()) {
            return Err(CameraError::InvalidRotation);
        }
        if !ahead.is_finite() {
            return Err(CameraError::InvalidOffset);
        }
        let offset = self.view.eye - body_center;
        if !offset.is_finite() {
            return Err(CameraError::InvalidPosition);
        }
        Ok(simivo_planet::tree::Eye::new(world, offset, ahead, body_rotation, &self.view))
    }

    /// Convert this frame into a [`simivo_bevy::PlanetView`] resource using this frame's
    /// [`FloatingOrigin`] and predicted displacement `ahead` (metres).
    #[cfg(feature = "bevy")]
    pub fn to_planet_view(&self, ahead: DVec3) -> Result<simivo_bevy::PlanetView, CameraError> {
        if !ahead.is_finite() {
            return Err(CameraError::InvalidOffset);
        }
        Ok(simivo_bevy::PlanetView::from_view(&self.view, self.origin.position(), ahead))
    }
}
