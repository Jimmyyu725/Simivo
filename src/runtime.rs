//! Windowless terrain streaming. The default `bevy` feature supplies the backend;
//! a host only needs a surface and planet-local camera frames.
//!
//! Call [`PlanetRuntime::update`] once per picture, after the fixed-step simulation.
//! Use [`PlanetRuntime::settle`] instead when a tool needs a complete set of tiles.

use crate::camera::CameraFrame;
use crate::math::DVec3;
pub use simivo_bevy::{
    PlanetConfig, PlanetError, PlanetFrame, PlanetRuntime, PlanetSea, PlanetStats, PlanetWorkers, TerrainTile,
};

/// Preserve the host's floating origin instead of silently moving it to the camera.
impl From<&CameraFrame> for PlanetFrame {
    fn from(frame: &CameraFrame) -> Self {
        Self { view: *frame.view(), origin: frame.origin().position(), ahead: DVec3::ZERO }
    }
}

impl From<CameraFrame> for PlanetFrame {
    fn from(frame: CameraFrame) -> Self {
        Self::from(&frame)
    }
}
