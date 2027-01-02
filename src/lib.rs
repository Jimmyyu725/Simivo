//! Simivo Engine: fixed-step simulation, orbital mechanics, large-world cameras and planetary terrain.
//!
//! The simulation modules work without a window or GPU. Start from [`prelude`] and [`math`] for a
//! single-dependency native workflow that does not require importing `glam` or Bevy directly.
//! With the default `bevy` feature, `runtime::PlanetRuntime` owns its private app.
//! Enable `render` for the Bevy render graph, timestamp recording and readback helpers.
//!
//! ```
//! use simivo::orbit::eccentric_anomaly;
//! let mean = 1.25;
//! assert!((eccentric_anomaly(mean, 0.0) - mean).abs() < 1e-12);
//! ```
//!
//! High-level validated orbit and camera workflow using only `simivo`:
//!
//! ```
//! use simivo::prelude::*;
//!
//! let orbit = Orbit::circular(6.084e12, 900_000.0, 0.0, 0.0).unwrap();
//! let observer = orbit.state(0.0).unwrap();
//! let frame = CameraRig::nadir(&observer, DVec3::ZERO)
//!     .unwrap()
//!     .frame([1280, 720], observer.time)
//!     .unwrap();
//! let centre = frame.project(DVec3::ZERO).unwrap();
//! assert!(centre.in_viewport);
//! assert!((centre.depth - 900_000.0).abs() < 1e-3);
//! ```

#![forbid(unsafe_code)]

pub mod camera;
pub mod math;
pub mod orbit;
pub mod prelude;
#[cfg(feature = "bevy")]
pub mod runtime;

pub use simivo_ai as ai;
#[cfg(feature = "bevy")]
pub use simivo_bevy as bevy;
pub use simivo_core as core;
#[cfg(feature = "gpu")]
pub use simivo_gpu as gpu;
pub use simivo_media as media;
pub use simivo_navigation as navigation;
pub use simivo_physics as physics;
pub use simivo_planet as planet;
pub use simivo_save as save;
pub use simivo_scene as scene;
pub use simivo_spatial as spatial;
pub use simivo_traffic as traffic;

// Keep the user-facing examples executable without adding guides to the public API.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
mod readme {}

#[cfg(doctest)]
#[doc = include_str!("../docs/ARCHITECTURE.md")]
mod architecture {}

#[cfg(doctest)]
#[doc = include_str!("../docs/NATIVE.md")]
mod native_guide {}

#[cfg(all(doctest, feature = "bevy"))]
#[doc = include_str!("../docs/ADAPTER.md")]
mod adapter_guide {}
