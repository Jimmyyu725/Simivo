//! Fixed-step sandbox state. The window and input adapter live in the binary.

pub type XY = [f32; 2];
pub const MAP: f32 = 2048.0;
pub mod world;
pub use world::{Unit, World};
