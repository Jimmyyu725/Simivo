//! Deterministic scene registration, lifecycle transitions, and generational handle isolation.
//!
//! This crate is pure simulation (depends only on `serde` and `std`), forbids `unsafe`,
//! reads no wall clock, and binds neither windowing, audio, GPU, nor Bevy types.
//! Optional embedded Bevy state/scene integration lives in `simivo-bevy`.

#![forbid(unsafe_code)]

mod handle;
mod manager;
mod queue;
mod registry;
mod types;

pub use handle::HandleTable;
pub use manager::{SceneInstance, SceneManager};
pub use queue::SceneQueue;
pub use registry::SceneRegistry;
pub use types::{
    EntityGen, EntitySlot, MAX_SCENE_ID_LEN, SCENE_API_VERSION, SceneDescriptor, SceneError, SceneEvent,
    SceneEventKind, SceneGeneration, SceneHandle, SceneId, SceneLifecycleState, SceneTransitionKind, ScopedHandle,
};
