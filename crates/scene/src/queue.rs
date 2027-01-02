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
        if scene_gen != self.scene_gen {
            self.discarded_stale_total = self.discarded_stale_total.saturating_add(1);
            return Err(SceneError::StaleSceneHandle { expected: self.scene_gen, found: scene_gen });
        }
        if self.entries.len() >= self.max_entries {
            return Err(SceneError::QueueCapacityExceeded { max_entries: self.max_entries });
        }
        self.entries.push_back(item);
        Ok(())
    }

    /// Push an item only if `handle` matches both `expected_scene_id` and the bound generation.
    pub fn push_for_handle(
        &mut self,
        handle: &SceneHandle,
        expected_scene_id: &SceneId,
        item: T,
    ) -> Result<(), SceneError> {
        if handle.generation != self.scene_gen {
            self.discarded_stale_total = self.discarded_stale_total.saturating_add(1);
            return Err(SceneError::StaleSceneHandle { expected: self.scene_gen, found: handle.generation });
        }
        if handle.id != *expected_scene_id {
            return Err(SceneError::SceneIdMismatch { expected: expected_scene_id.clone(), found: handle.id.clone() });
        }
        if self.entries.len() >= self.max_entries {
            return Err(SceneError::QueueCapacityExceeded { max_entries: self.max_entries });
        }
        self.entries.push_back(item);
        Ok(())
    }

    /// Drain queued items if `active_gen` matches the bound generation; otherwise discard all stale
    /// queued items, record them in `discarded_stale_total`, and return an empty vector.
    pub fn drain_for_generation(&mut self, active_gen: SceneGeneration) -> Vec<T> {
        if active_gen == self.scene_gen {
            return self.entries.drain(..).collect();
        }
        let dropped = self.entries.len() as u64;
        self.discarded_stale_total = self.discarded_stale_total.saturating_add(dropped);
        self.entries.clear();
        Vec::new()
    }

    /// Drop every queued item from the previous generation and rebind to a strictly newer generation.
    /// Returns the number of stale entries discarded.
    pub fn reset_for_generation(&mut self, next_gen: SceneGeneration) -> Result<usize, SceneError> {
        if !next_gen.is_valid() || next_gen <= self.scene_gen {
            return Err(SceneError::InvalidGeneration { generation: next_gen });
        }
        let dropped = self.entries.len();
        self.discarded_stale_total = self.discarded_stale_total.saturating_add(dropped as u64);
        self.entries.clear();
        self.scene_gen = next_gen;
        Ok(dropped)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn new_validates_generation_and_clamps_capacity() {
        assert_eq!(
            SceneQueue::<u32>::new(SceneGeneration::INVALID, 4).unwrap_err(),
            SceneError::InvalidGeneration { generation: SceneGeneration::INVALID }
        );
        let queue = SceneQueue::<u32>::new(SceneGeneration::new(1), 0).expect("valid queue");
        assert_eq!(queue.scene_generation(), SceneGeneration::new(1));
        assert_eq!(queue.capacity(), 1);
        assert!(queue.is_empty());
        assert_eq!(queue.discarded_stale_total(), 0);
    }

    #[test]
    fn push_and_drain_preserves_fifo_order_and_capacity() {
        let sg = SceneGeneration::new(2);
        let mut queue = SceneQueue::new(sg, 3).expect("valid queue");

        queue.push_for_generation(sg, 10u32).expect("push 1");
        queue.push_for_generation(sg, 20u32).expect("push 2");
        queue.push_for_generation(sg, 30u32).expect("push 3");
        assert_eq!(queue.len(), 3);
        assert!(!queue.is_empty());

        assert_eq!(queue.push_for_generation(sg, 40u32), Err(SceneError::QueueCapacityExceeded { max_entries: 3 }));
        assert_eq!(queue.discarded_stale_total(), 0);

        let drained = queue.drain_for_generation(sg);
        assert_eq!(drained, vec![10, 20, 30]);
        assert!(queue.is_empty());
        assert_eq!(queue.discarded_stale_total(), 0);
    }

    #[test]
    fn stale_generation_push_rejected_and_counted_even_when_full() {
        let sg = SceneGeneration::new(3);
        let mut queue = SceneQueue::new(sg, 1).expect("valid queue");
        queue.push_for_generation(sg, "live").expect("fill queue");

        assert_eq!(
            queue.push_for_generation(SceneGeneration::new(2), "old"),
            Err(SceneError::StaleSceneHandle { expected: sg, found: SceneGeneration::new(2) })
        );
        assert_eq!(
            queue.push_for_generation(SceneGeneration::INVALID, "invalid"),
            Err(SceneError::StaleSceneHandle { expected: sg, found: SceneGeneration::INVALID })
        );
        assert_eq!(queue.discarded_stale_total(), 2);
        assert_eq!(queue.drain_for_generation(sg), vec!["live"]);
    }

    #[test]
    fn push_for_handle_checks_generation_then_id_then_capacity() {
        let sg = SceneGeneration::new(5);
        let expected_id = SceneId::new("scene_a").expect("id");
        let other_id = SceneId::new("scene_b").expect("id");
        let mut queue = SceneQueue::new(sg, 1).expect("valid queue");

        // Stale generation takes precedence over scene ID mismatch and increments discarded counter.
        let stale_wrong_id = SceneHandle { id: other_id.clone(), generation: SceneGeneration::new(4) };
        assert_eq!(
            queue.push_for_handle(&stale_wrong_id, &expected_id, 1u32),
            Err(SceneError::StaleSceneHandle { expected: sg, found: SceneGeneration::new(4) })
        );
        assert_eq!(queue.discarded_stale_total(), 1);

        // Matching generation with wrong scene ID returns SceneIdMismatch without touching stale counter.
        let wrong_id = SceneHandle { id: other_id.clone(), generation: sg };
        assert_eq!(
            queue.push_for_handle(&wrong_id, &expected_id, 2u32),
            Err(SceneError::SceneIdMismatch { expected: expected_id.clone(), found: other_id })
        );
        assert_eq!(queue.discarded_stale_total(), 1);

        // Valid handle succeeds up to capacity, then returns QueueCapacityExceeded.
        let valid_handle = SceneHandle { id: expected_id.clone(), generation: sg };
        queue.push_for_handle(&valid_handle, &expected_id, 3u32).expect("valid push");
        assert_eq!(
            queue.push_for_handle(&valid_handle, &expected_id, 4u32),
            Err(SceneError::QueueCapacityExceeded { max_entries: 1 })
        );
        assert_eq!(queue.drain_for_generation(sg), vec![3]);
    }

    #[test]
    fn drain_for_mismatched_generation_discards_pending_entries() {
        let sg = SceneGeneration::new(2);
        let mut queue = SceneQueue::new(sg, 4).expect("valid queue");
        queue.push_for_generation(sg, 1u32).expect("push 1");
        queue.push_for_generation(sg, 2u32).expect("push 2");

        let drained = queue.drain_for_generation(SceneGeneration::new(3));
        assert!(drained.is_empty());
        assert!(queue.is_empty());
        assert_eq!(queue.discarded_stale_total(), 2);

        // Draining again while empty does not double-count.
        assert!(queue.drain_for_generation(SceneGeneration::new(4)).is_empty());
        assert_eq!(queue.discarded_stale_total(), 2);
    }

    #[test]
    fn reset_for_generation_drops_old_items_and_rebinds_strictly_forward() {
        let sg = SceneGeneration::new(2);
        let mut queue = SceneQueue::new(sg, 4).expect("valid queue");
        queue.push_for_generation(sg, "a").expect("push a");
        queue.push_for_generation(sg, "b").expect("push b");

        for bad in [SceneGeneration::INVALID, SceneGeneration::new(1), SceneGeneration::new(2)] {
            assert_eq!(queue.reset_for_generation(bad), Err(SceneError::InvalidGeneration { generation: bad }));
            assert_eq!(queue.len(), 2);
            assert_eq!(queue.discarded_stale_total(), 0);
        }

        let next_gen = SceneGeneration::new(6);
        assert_eq!(queue.reset_for_generation(next_gen), Ok(2));
        assert_eq!(queue.scene_generation(), next_gen);
        assert!(queue.is_empty());
        assert_eq!(queue.discarded_stale_total(), 2);

        assert_eq!(
            queue.push_for_generation(sg, "late"),
            Err(SceneError::StaleSceneHandle { expected: next_gen, found: sg })
        );
        assert_eq!(queue.discarded_stale_total(), 3);

        queue.push_for_generation(next_gen, "fresh").expect("push fresh");
        assert_eq!(queue.drain_for_generation(next_gen), vec!["fresh"]);
    }
}
