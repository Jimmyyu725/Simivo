use crate::{SceneError, SceneGeneration, SceneHandle, SceneId};
use std::collections::VecDeque;

/// Bounded, generation-scoped FIFO queue for pending scene commands, bus messages, or callbacks.
///
/// Any item stamped with a stale [`SceneGeneration`] is deterministically rejected on push or
/// discarded on drain, preventing pre-switch events from leaking into a new scene.
#[derive(Clone, Debug)]
pub struct SceneQueue<T> {
    scene_gen: SceneGeneration,
    max_entries: usize,
    entries: VecDeque<T>,
    discarded_stale_total: u64,
}

impl<T> SceneQueue<T> {
    pub fn new(scene_gen: SceneGeneration, max_entries: usize) -> Result<Self, SceneError> {
        if !scene_gen.is_valid() {
            return Err(SceneError::InvalidGeneration { generation: scene_gen });
        }
        Ok(Self { scene_gen, max_entries: max_entries.max(1), entries: VecDeque::new(), discarded_stale_total: 0 })
    }

    pub const fn scene_generation(&self) -> SceneGeneration {
        self.scene_gen
    }

    pub const fn capacity(&self) -> usize {
        self.max_entries
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub const fn discarded_stale_total(&self) -> u64 {
        self.discarded_stale_total
    }

    /// Push an item only if `scene_gen` matches the currently bound generation.
    pub fn push_for_generation(&mut self, scene_gen: SceneGeneration, item: T) -> Result<(), SceneError> {
        let _ = (scene_gen, item);
        todo!("implemented by E01")
    }

    /// Push an item only if `handle` matches both `expected_scene_id` and the bound generation.
    pub fn push_for_handle(
        &mut self,
        handle: &SceneHandle,
        expected_scene_id: &SceneId,
        item: T,
    ) -> Result<(), SceneError> {
        let _ = (handle, expected_scene_id, item);
        todo!("implemented by E01")
    }

    /// Drain queued items if `active_gen` matches the bound generation; otherwise discard all stale
    /// queued items, record them in `discarded_stale_total`, and return an empty vector.
    pub fn drain_for_generation(&mut self, active_gen: SceneGeneration) -> Vec<T> {
        let _ = active_gen;
        todo!("implemented by E01")
    }

    /// Drop every queued item from the previous generation and rebind to a strictly newer generation.
    /// Returns the number of stale entries discarded.
    pub fn reset_for_generation(&mut self, next_gen: SceneGeneration) -> Result<usize, SceneError> {
        let _ = next_gen;
        todo!("implemented by E01")
    }
}
