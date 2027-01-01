//! Simivo Engine: fixed-step simulation, orbital mechanics, large-world cameras and planetary terrain.
//!
//! The simulation modules work without a window or GPU. Enable `render` for
//! the Bevy render graph, timestamp recording and readback helpers.
//!
//! ```
//! use simivo::orbit::eccentric_anomaly;
//! let mean = 1.25;
//! assert!((eccentric_anomaly(mean, 0.0) - mean).abs() < 1e-12);
//! ```

#![forbid(unsafe_code)]

#[cfg(feature = "bevy")]
pub use simivo_bevy as bevy;
pub use simivo_camera as camera;
pub use simivo_core as core;
#[cfg(feature = "gpu")]
pub use simivo_gpu as gpu;
pub use simivo_orbit as orbit;
pub use simivo_planet as planet;
