//! Headless wgpu rendering, indirect rectangle batches, readback and asynchronous pass timings.
pub mod headless;
pub mod indirect;
pub mod timing;
pub use headless::Headless;
pub use indirect::{IndirectRenderer, PackedMarker, RectInstance, visible_indices};
pub use timing::Clock;

/// Readback operates on encoded RGBA8 bytes without colour conversion.
pub const OUT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
