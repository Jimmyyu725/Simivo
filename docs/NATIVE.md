# Simivo Native API

Start with the [module map](#module-map) for the public paths exposed by the
[`simivo` crate](../src/lib.rs). The worked examples below focus on orbits,
camera projection, picking and floating origins. For a fixed-step example,
see [composing a simulation](ARCHITECTURE.md#compose-a-simulation).

## Goals and Scope

- **Single dependency**: `simivo::prelude::*` imports a selection of common
  types, not every API. Use `simivo::physics`, `simivo::ai` and `simivo::media`
  directly. The [prelude](../src/prelude.rs) uses `glam` vectors; the 2D
  physics module has its own `Vec2`.

- **No duplicated solvers**: high-level types validate inputs and compose existing algorithms from
  `simivo-orbit` (`Conic`, `BurnAxes`, `lambert`, `escape_velocity`, `first_entry`,
  `find_encounter`) and `simivo-camera` (`Camera`, `Lens`, `View`).
- **Feature flags**: orbit and camera calculations do not need Bevy or `wgpu`.
  `bevy` (default) adds the planet runtime and Bevy adapters. `gpu` adds the
  GPU API. `render` enables both and the render graph.

- **Scheduling**: [fixed-step modules](ARCHITECTURE.md) live in `simivo::core` and are
  re-exported in the prelude. If you also import the Bevy prelude, use
  `use simivo::core::Schedule as SimulationSchedule;` to distinguish the two schedules.

## Orbit and Camera Conventions

- **Inertial frame**: right-handed Cartesian coordinates with north along `+Z`.
- **Units**: SI throughout — metres (`m`), seconds (`s`), metres per second (`m/s`), and
  gravitational parameter `mu` in `m^3/s^2`. Angles are radians unless named `*_deg`.
- **Double-precision world, single-precision render**: orbital states, camera eyes, and
  `FloatingOrigin` coordinates use `f64` (`DVec3`). Subtract a nearby `FloatingOrigin` (or use
  eye-relative coordinates) before converting to `f32` (`Vec3`) for GPU or rendering transforms.
- **Clip space**: reverse-Z with infinite far plane (`depth = near / z`), where `1.0` lies on the
  near plane and `0.0` lies at infinity, matching `simivo::camera::View::clip`.

## Module Map

| Module | Contents |
| --- | --- |
| `simivo::prelude` | Selected scheduling, spatial, navigation, traffic, scene, save, math, orbit, camera and terrain types; planet runtime with `bevy` |
| `simivo::core` | Standard-library-only scheduler: `Schedule`, `Module`, `Tick`, `ScheduleError`, `AdvanceReport` |
| `simivo::spatial`, `simivo::traffic` | [Point and route queries, single-lane traffic](SCALE.md) |
| `simivo::navigation` | [Grid paths, flow fields and local avoidance](NAVIGATION_API.md) |
| `simivo::physics` | [`CollisionWorld` for queries, `PhysicsWorld` for rigid-body simulation](../crates/physics/README.md) |
| `simivo::ai` | [Perception, memory, events, decisions, state machines and behavior trees](../crates/ai/README.md) |
| `simivo::scene`, `simivo::save` | [Scene transitions, scoped handles, versioned saves and migrations](SCENE_SAVE_API.md) |
| `simivo::media` | [Assets, animation and audio mixing](../crates/media/README.md) |
| `simivo::math` | Stable `glam` vector/matrix/quaternion re-exports (`DVec3`, `Vec3`, `Mat4`, `DQuat`, etc.), `rebase`, and `FloatingOrigin` |
| `simivo::orbit` | All low-level `simivo-orbit` items plus validated `Orbit`, `OrbitState`, `Maneuver`, `Transfer`, `EscapeTrajectory`, `OrbitError` |
| `simivo::camera` | All low-level `simivo-camera` items plus validated `CameraRig`, `CameraFrame`, `ProjectedPoint`, `WorldRay`, `CameraError` |
| `simivo::planet` | Cubed-sphere terrain streaming (`Globe`, `Relief`, `Skin`, `Stone`, `cube`, `tree`, `folds`, `noise`) |
| `simivo::runtime` | [Headless planet streaming](ADAPTER.md) via `PlanetRuntime` and `CameraFrame` (default features) |
| `simivo::bevy` | Optional (`feature = "bevy"`) [Bevy integration](../BEVY.md#host-integration): `PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` |
| `simivo::gpu` | Optional (`feature = "gpu"`) headless wgpu device, RGBA8 readback, and GPU pass `Clock` |

## Quick Start

Add `simivo` without Bevy or wgpu for headless simulation and camera calculations:

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }
```

```rust
use simivo::prelude::*;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mu = 6.084e12;
    let parking = Orbit::circular(mu, 900_000.0, 0.0, 0.0)?;
    let moon = Orbit::circular(mu, 1.44e7, 2.5, 0.0)?;

    // Solve a direct Lambert transfer and apply the departure impulse.
    let transfer = parking.transfer_to(&moon, 0.0, 32_000.0, DVec3::Z)?;
    let dep_dv = transfer.departure_delta_v.unwrap();
    let flown = parking.apply_maneuver(0.0, Maneuver::inertial(dep_dv))?;

    // Detect sphere-of-influence entry with adaptive steps.
    let entry = flown.first_entry(&moon, 2.64e6, 0.0, 60_000.0)?;
    assert!(matches!(entry, Entry::At(_)));

    // Observe the spacecraft from a chase camera with a grid-snapped floating origin.
    let ship = flown.state(12_000.0)?;
    let origin = FloatingOrigin::snapped(ship.position, 1024.0).unwrap();
    let frame = CameraRig::chasing(&ship, dvec3(15.0, 0.0, -60.0))?
        .with_vertical_fov_deg(55.0)?
        .with_origin(origin)
        .frame([1280, 720], ship.time)?;

    if let Some(projected) = frame.project_state(&ship) {
        let ray = frame.ray(projected.screen)?;
        let (_along, miss_m) = ray.closest_approach_to(ship.position).unwrap();
        assert!(miss_m < 1e-3);
    }
    Ok(())
}
```

## High-Level API Summary

### `simivo::math`

- Re-exports single-precision (`Vec2`, `Vec3`, `Vec3A`, `Vec4`, `Mat2`, `Mat3`, `Mat3A`, `Mat4`,
  `Quat`, `Affine2`, `Affine3`, `Affine3A`), double-precision (`DVec2`, `DVec3`, `DVec4`, `DMat2`,
  `DMat3`, `DMat4`, `DQuat`, `DAffine2`, `DAffine3`), integer/bool vectors, swizzles, `EulerRot`,
  and shorthand constructors (`dvec3`, `vec3`, `vec2`, etc.).
- `rebase(world_position, origin) -> Vec3`: subtracts in `f64` before casting to `f32`.
- `FloatingOrigin`: always-finite origin supporting `new`, `snapped`, `rebase`, `rebase_dvec3`,
  `to_world`, `distance_to`, `needs_recenter`, `recenter_if_needed`, and
  `recenter_snapped_if_needed`.

### `simivo::orbit`

- `Orbit`: validated wrapper around `Conic`.
  - Constructors: `from_state`, `from_orbit_state`, `from_elements`, `from_conic` (`TryFrom<Conic>`),
    `circular`, `from_apsides`.
  - Inspection: `conic`, `into_conic`, `elements`, `mu`, `epoch`, `semi_major_axis`, `eccentricity`,
    `inclination_deg`, `mean_motion`, `is_closed`, `periapsis`, `apoapsis -> Option<f64>`,
    `period -> Option<f64>`, `specific_energy`.
  - Propagation & geometry: `state`, `position`, `velocity`, `true_anomaly`,
    `position_at_true_anomaly`, `time_at_true_anomaly`, `time_of_periapsis`, `time_of_apoapsis`,
    `time_rising_through`, `time_falling_through`, `sample_interval`.
  - Mission planning: `apply_maneuver`, `transfer_to`, `escape`, `first_entry`, `find_encounter`.
- `OrbitState`: `{ time, position, velocity }` with `radius`, `speed`, `radial_speed`,
  `specific_angular_momentum`, `specific_energy`, `burn_axes`, `relative_to`, `distance_to`.
- `Maneuver`: `Local { radial, normal, prograde }` or `Inertial(DVec3)` with constructors
  `prograde`, `retrograde`, `normal`, `radial`, `local`, `inertial`.
- `Transfer`: solved Lambert trajectory (`direct`, `between_orbits`) with departure/arrival
  velocities, optional delta-v vectors, `time_of_flight`, `departure_burn_speed`,
  `arrival_burn_speed`, `total_delta_v`.
- `EscapeTrajectory`: solved hyperbolic escape (`from_position`, `from_orbit`) with asymptotic
  excess velocity, eccentricity, and optional `burn_speed`.

### `simivo::camera`

- `CameraRig`: validated pose and optics builder with double-precision `eye` and `FloatingOrigin`.
  - Constructors: `look_at`, `from_axes`, `orbiting`, `from_camera`, `tracking`, `nadir`
    (polar-pass safe), `chasing` (in spacecraft `(radial, normal, prograde)` frame).
  - Optics & origin: `with_vertical_fov`, `with_vertical_fov_deg`, `with_near`, `with_origin`,
    `with_floating_origin`, `recentered`.
  - Snapshot: `frame([width, height], clock) -> Result<CameraFrame, CameraError>`.
- `CameraFrame`: immutable frame binding synchronized `View`, `Lens`, and `FloatingOrigin`.
  - Transforms: `relative`, `rebase`, `camera_in_origin_frame`, `clip_from_eye`.
  - Projection & picking: `project -> Option<ProjectedPoint>`, `project_state`,
    `ray -> Result<WorldRay, CameraError>`.
  - Visibility & scale (all accepting world-space `DVec3`): `sees_sphere`, `sphere_screen_area`,
    `sphere_height_share`, `metres_per_pixel`, `pixel_span`.
  - Interop bridges: `view`, `lens`, `raw_camera`, `to_planet_eye` (for `simivo::planet::tree::Eye`),
    and `to_planet_view` (when `feature = "bevy"` is enabled).

## Validation and Boundary Contract

Validated constructors and fallible queries check these inputs. Low-level functions and public
state fields remain available to callers who need to supply their own data:

| Domain | Enforced Invariants |
| --- | --- |
| Gravity & geometry | `mu > 0` finite; non-zero finite positions; finite squared velocity norms; matching `mu` (1e-12 rel tol) across two-orbit operations |
| Classical elements | Finite fields; `ecc >= 0` and `ecc != 1` (use `Orbit::from_state` for parabolas); `sma > 0` iff `ecc < 1`; `inc_deg` in `[0, 180]` |
| Open-orbit queries | `apoapsis()` and `period()` return `None`; `position_at_true_anomaly` rejects angles at/past the asymptote (`1 + e cos(nu) <= 1e-12`); extreme hyperbolic time overflow returns `OrbitError::DegenerateState` |
| Camera optics | `vertical_fov` in `[1e-4, 3.0]` rad and `near >= 1e-4` m (aligned with `View::new` so `View::clip` and `Lens::project` always agree); non-zero viewport dimensions; finite clock |
| Camera orientation | Look direction and Gram-Schmidt orthonormalization run in `f64`; rejects coincident eye/target and collinear `forward`/`up`; `orbiting` limits `abs(elevation) <= pi/2 - 1e-4`; `nadir` falls back from `+Z` over poles |
| Floating origin | `FloatingOrigin` is always finite; `snapped` rejects `grid_size <= 0`, non-finite values, and division/rounding overflow |

## Running the Native Example and Tests

Without Bevy or wgpu:

```sh
cargo run --no-default-features --example native
cargo test --no-default-features --test native_api
cargo test --no-default-features --doc
```

With default features (including the `CameraFrame::to_planet_view` Bevy bridge test):

```sh
cargo test --test native_api
```
