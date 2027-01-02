use crate::{EntityGen, EntitySlot, SceneError, SceneGeneration, ScopedHandle};
use std::collections::BTreeSet;

#[derive(Clone, Debug)]
struct SlotEntry<T> {
    generation: EntityGen,
    value: Option<T>,
}

/// Generational arena bound to one [`SceneGeneration`].
/// Any handle from an earlier scene generation or a recycled slot is rejected deterministically.
#[derive(Clone, Debug)]
pub struct HandleTable<T> {
    scene_gen: SceneGeneration,
    slots: Vec<SlotEntry<T>>,
    free: BTreeSet<u32>,
    live_count: usize,
}

impl<T> HandleTable<T> {
    pub fn new(scene_gen: SceneGeneration) -> Result<Self, SceneError> {
        if !scene_gen.is_valid() {
            return Err(SceneError::InvalidGeneration { generation: scene_gen });
        }
        Ok(Self { scene_gen, slots: Vec::new(), free: BTreeSet::new(), live_count: 0 })
    }

    pub const fn scene_generation(&self) -> SceneGeneration {
        self.scene_gen
    }

    pub const fn len(&self) -> usize {
        self.live_count
    }

    pub const fn is_empty(&self) -> bool {
        self.live_count == 0
    }

    /// Allocate a new handle in the lowest free slot (or append a new slot).
    pub fn insert(&mut self, value: T) -> Result<ScopedHandle, SceneError> {
        if let Some(slot_idx) = self.free.pop_first() {
            let entry = &mut self.slots[slot_idx as usize];
            debug_assert!(entry.value.is_none());
            entry.value = Some(value);
            self.live_count += 1;
            return Ok(ScopedHandle::new(self.scene_gen, EntitySlot(slot_idx), entry.generation));
        }
        if self.slots.len() >= u32::MAX as usize {
            return Err(SceneError::EntityCapacityExceeded);
        }
        let slot = EntitySlot(self.slots.len() as u32);
        let entity_gen = EntityGen(1);
        self.slots.push(SlotEntry { generation: entity_gen, value: Some(value) });
        self.live_count += 1;
        Ok(ScopedHandle::new(self.scene_gen, slot, entity_gen))
    }

    /// Validate `handle` against both `scene_gen` and slot `entity_gen`, returning a shared reference.
    pub fn get(&self, handle: ScopedHandle) -> Result<&T, SceneError> {
        if handle.scene_gen != self.scene_gen {
            return Err(SceneError::StaleSceneHandle { expected: self.scene_gen, found: handle.scene_gen });
        }
        let Some(entry) = self.slots.get(handle.slot.0 as usize) else {
            return Err(SceneError::EntitySlotOutOfBounds { slot: handle.slot, len: self.slots.len() });
        };
        let expected_gen = entry.generation;
        match (&entry.value, expected_gen == handle.entity_gen) {
            (Some(value), true) => Ok(value),
            _ => Err(SceneError::StaleEntityHandle { slot: handle.slot, expected_gen, found_gen: handle.entity_gen }),
        }
    }

    /// Validate `handle` against both `scene_gen` and slot `entity_gen`, returning a mutable reference.
    pub fn get_mut(&mut self, handle: ScopedHandle) -> Result<&mut T, SceneError> {
        if handle.scene_gen != self.scene_gen {
            return Err(SceneError::StaleSceneHandle { expected: self.scene_gen, found: handle.scene_gen });
        }
        let len = self.slots.len();
        let Some(entry) = self.slots.get_mut(handle.slot.0 as usize) else {
            return Err(SceneError::EntitySlotOutOfBounds { slot: handle.slot, len });
        };
        let expected_gen = entry.generation;
        match (&mut entry.value, expected_gen == handle.entity_gen) {
            (Some(value), true) => Ok(value),
            _ => Err(SceneError::StaleEntityHandle { slot: handle.slot, expected_gen, found_gen: handle.entity_gen }),
        }
    }

    /// Remove and return the value if `handle` is live, bumping slot generation so old handles fail.
    pub fn remove(&mut self, handle: ScopedHandle) -> Result<T, SceneError> {
        if handle.scene_gen != self.scene_gen {
            return Err(SceneError::StaleSceneHandle { expected: self.scene_gen, found: handle.scene_gen });
        }
        let len = self.slots.len();
        let Some(entry) = self.slots.get_mut(handle.slot.0 as usize) else {
            return Err(SceneError::EntitySlotOutOfBounds { slot: handle.slot, len });
        };
        let expected_gen = entry.generation;
        if expected_gen != handle.entity_gen {
            return Err(SceneError::StaleEntityHandle {
                slot: handle.slot,
                expected_gen,
                found_gen: handle.entity_gen,
            });
        }
        let Some(value) = entry.value.take() else {
            return Err(SceneError::StaleEntityHandle {
                slot: handle.slot,
                expected_gen,
                found_gen: handle.entity_gen,
            });
        };
        self.live_count -= 1;
        if let Some(next_gen) = entry.generation.0.checked_add(1) {
            entry.generation = EntityGen(next_gen);
            self.free.insert(handle.slot.0);
        }
        Ok(value)
    }

    /// Clear all entries and rebind the table to a strictly newer scene generation.
    pub fn reset_for_generation(&mut self, next_gen: SceneGeneration) -> Result<(), SceneError> {
        if !next_gen.is_valid() || next_gen <= self.scene_gen {
            return Err(SceneError::InvalidGeneration { generation: next_gen });
        }
        self.slots.clear();
        self.free.clear();
        self.live_count = 0;
        self.scene_gen = next_gen;
        Ok(())
    }

    /// Deterministic iteration in ascending [`EntitySlot`] order.
    pub fn iter(&self) -> impl Iterator<Item = (ScopedHandle, &T)> {
        let sg = self.scene_gen;
        self.slots.iter().enumerate().filter_map(move |(idx, entry)| {
            entry.value.as_ref().map(|v| (ScopedHandle::new(sg, EntitySlot(idx as u32), entry.generation), v))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn new_rejects_invalid_generation() {
        assert_eq!(
            HandleTable::<u32>::new(SceneGeneration::INVALID).unwrap_err(),
            SceneError::InvalidGeneration { generation: SceneGeneration::INVALID }
        );
        let table = HandleTable::<u32>::new(SceneGeneration::new(1)).expect("valid generation");
        assert_eq!(table.scene_generation(), SceneGeneration::new(1));
        assert!(table.is_empty());
        assert_eq!(table.len(), 0);
    }

    #[test]
    fn insert_get_mut_and_ordered_iter() {
        let sg = SceneGeneration::new(4);
        let mut table = HandleTable::new(sg).expect("valid table");
        let h0 = table.insert(10u32).expect("insert 0");
        let h1 = table.insert(20u32).expect("insert 1");
        let h2 = table.insert(30u32).expect("insert 2");

        assert_eq!(h0, ScopedHandle::new(sg, EntitySlot(0), EntityGen(1)));
        assert_eq!(h1, ScopedHandle::new(sg, EntitySlot(1), EntityGen(1)));
        assert_eq!(h2, ScopedHandle::new(sg, EntitySlot(2), EntityGen(1)));
        assert_eq!(table.len(), 3);
        assert!(!table.is_empty());
        assert_eq!(table.get(h1), Ok(&20));

        *table.get_mut(h1).expect("mut borrow") = 25;
        assert_eq!(table.get(h1), Ok(&25));

        let items: Vec<(ScopedHandle, u32)> = table.iter().map(|(h, &v)| (h, v)).collect();
        assert_eq!(items, vec![(h0, 10), (h1, 25), (h2, 30)]);
    }

    #[test]
    fn remove_reuses_lowest_free_slot_and_rejects_stale_handles() {
        let sg = SceneGeneration::new(2);
        let mut table = HandleTable::new(sg).expect("valid table");
        let h0 = table.insert("zero").expect("insert 0");
        let h1 = table.insert("one").expect("insert 1");
        let h2 = table.insert("two").expect("insert 2");

        assert_eq!(table.remove(h2), Ok("two"));
        assert_eq!(table.remove(h0), Ok("zero"));
        assert_eq!(table.len(), 1);

        let stale_err =
            SceneError::StaleEntityHandle { slot: EntitySlot(0), expected_gen: EntityGen(2), found_gen: EntityGen(1) };
        assert_eq!(table.get(h0), Err(stale_err.clone()));
        assert_eq!(table.get_mut(h0), Err(stale_err.clone()));
        assert_eq!(table.remove(h0), Err(stale_err));

        // Wrong entity generation against a live slot must fail without removing the live entry.
        let wrong_gen_h1 = ScopedHandle::new(sg, EntitySlot(1), EntityGen(99));
        assert_eq!(
            table.remove(wrong_gen_h1),
            Err(SceneError::StaleEntityHandle {
                slot: EntitySlot(1),
                expected_gen: EntityGen(1),
                found_gen: EntityGen(99),
            })
        );
        assert_eq!(table.get(h1), Ok(&"one"));

        // Reuse lowest free slot (0), then slot 2, then append slot 3.
        let h0_reused = table.insert("zero-v2").expect("reuse 0");
        let h2_reused = table.insert("two-v2").expect("reuse 2");
        let h3 = table.insert("three").expect("append 3");
        assert_eq!(h0_reused, ScopedHandle::new(sg, EntitySlot(0), EntityGen(2)));
        assert_eq!(h2_reused, ScopedHandle::new(sg, EntitySlot(2), EntityGen(2)));
        assert_eq!(h3, ScopedHandle::new(sg, EntitySlot(3), EntityGen(1)));
        assert_eq!(table.len(), 4);

        // Old handle for slot 0 remains rejected even after slot 0 is re-populated.
        assert_eq!(
            table.get(h0),
            Err(SceneError::StaleEntityHandle {
                slot: EntitySlot(0),
                expected_gen: EntityGen(2),
                found_gen: EntityGen(1),
            })
        );

        let ordered: Vec<(u32, &str)> = table.iter().map(|(h, &v)| (h.slot.0, v)).collect();
        assert_eq!(ordered, vec![(0, "zero-v2"), (1, "one"), (2, "two-v2"), (3, "three")]);
    }

    #[test]
    fn rejects_stale_scene_gen_before_bounds_check() {
        let sg = SceneGeneration::new(3);
        let mut table = HandleTable::new(sg).expect("valid table");
        let _h0 = table.insert(7u32).expect("insert");

        let stale_scene = ScopedHandle::new(SceneGeneration::new(1), EntitySlot(99), EntityGen(1));
        let expected_stale =
            SceneError::StaleSceneHandle { expected: SceneGeneration::new(3), found: SceneGeneration::new(1) };
        assert_eq!(table.get(stale_scene), Err(expected_stale.clone()));
        assert_eq!(table.get_mut(stale_scene), Err(expected_stale.clone()));
        assert_eq!(table.remove(stale_scene), Err(expected_stale));

        let oob = ScopedHandle::new(sg, EntitySlot(1), EntityGen(1));
        let expected_oob = SceneError::EntitySlotOutOfBounds { slot: EntitySlot(1), len: 1 };
        assert_eq!(table.get(oob), Err(expected_oob.clone()));
        assert_eq!(table.get_mut(oob), Err(expected_oob.clone()));
        assert_eq!(table.remove(oob), Err(expected_oob));
    }

    #[test]
    fn reset_for_generation_clears_and_requires_strictly_newer_gen() {
        let mut table = HandleTable::new(SceneGeneration::new(2)).expect("valid table");
        let old_h = table.insert(42u32).expect("insert");

        for invalid in [SceneGeneration::INVALID, SceneGeneration::new(1), SceneGeneration::new(2)] {
            assert_eq!(table.reset_for_generation(invalid), Err(SceneError::InvalidGeneration { generation: invalid }));
            assert_eq!(table.len(), 1);
            assert_eq!(table.get(old_h), Ok(&42));
        }

        table.reset_for_generation(SceneGeneration::new(5)).expect("strictly newer");
        assert_eq!(table.scene_generation(), SceneGeneration::new(5));
        assert!(table.is_empty());
        assert_eq!(
            table.get(old_h),
            Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(5), found: SceneGeneration::new(2) })
        );

        let new_h = table.insert(99u32).expect("fresh insert");
        assert_eq!(new_h, ScopedHandle::new(SceneGeneration::new(5), EntitySlot(0), EntityGen(1)));
        assert_eq!(table.get(new_h), Ok(&99));
    }

    #[test]
    fn retires_slot_permanently_at_max_entity_generation() {
        let sg = SceneGeneration::new(1);
        let mut table = HandleTable::new(sg).expect("valid table");
        let _initial = table.insert(100u32).expect("insert 0");
        table.slots[0].generation = EntityGen(u32::MAX);

        let max_handle = ScopedHandle::new(sg, EntitySlot(0), EntityGen(u32::MAX));
        assert_eq!(table.remove(max_handle), Ok(100));
        assert!(table.is_empty());
        assert!(table.free.is_empty());

        let retired_err = SceneError::StaleEntityHandle {
            slot: EntitySlot(0),
            expected_gen: EntityGen(u32::MAX),
            found_gen: EntityGen(u32::MAX),
        };
        assert_eq!(table.get(max_handle), Err(retired_err.clone()));
        assert_eq!(table.get_mut(max_handle), Err(retired_err.clone()));
        assert_eq!(table.remove(max_handle), Err(retired_err));

        let next_handle = table.insert(200u32).expect("append new slot");
        assert_eq!(next_handle, ScopedHandle::new(sg, EntitySlot(1), EntityGen(1)));
        assert_eq!(table.get(next_handle), Ok(&200));
    }
}
