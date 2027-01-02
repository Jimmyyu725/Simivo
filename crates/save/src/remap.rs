use crate::SaveError;
use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, BTreeSet};

/// Deterministic bijective entity ID remap table used when restoring saved snapshots into a live world.
/// Rejects duplicate source IDs, duplicate target IDs, and dangling entity references.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct EntityRemapTable {
    forward: BTreeMap<u64, u64>,
    used_targets: BTreeSet<u64>,
}

impl EntityRemapTable {
    pub fn new() -> Self {
        Self::default()
    }

    /// Construct a validated bijective remap table from `(old_id, new_id)` pairs.
    pub fn from_pairs(pairs: impl IntoIterator<Item = (u64, u64)>) -> Result<Self, SaveError> {
        let mut table = Self::new();
        for (old_id, new_id) in pairs {
            table.insert(old_id, new_id)?;
        }
        Ok(table)
    }

    /// Record one `old_id -> new_id` mapping. Fails if either side was already mapped.
    pub fn insert(&mut self, old_id: u64, new_id: u64) -> Result<(), SaveError> {
        match self.forward.entry(old_id) {
            Entry::Occupied(_) => Err(SaveError::DuplicateOldEntityId { old_id }),
            Entry::Vacant(slot) => {
                if !self.used_targets.insert(new_id) {
                    return Err(SaveError::DuplicateNewEntityId { new_id });
                }
                slot.insert(new_id);
                Ok(())
            }
        }
    }

    /// Resolve a saved `old_id` to its new live ID, or return [`SaveError::DanglingEntityRef`].
    pub fn resolve(&self, old_id: u64) -> Result<u64, SaveError> {
        self.forward.get(&old_id).copied().ok_or(SaveError::DanglingEntityRef { old_id })
    }

    /// Resolve an optional entity reference.
    pub fn resolve_opt(&self, old_id: Option<u64>) -> Result<Option<u64>, SaveError> {
        old_id.map(|id| self.resolve(id)).transpose()
    }

    /// Resolve every element of `old_ids` in order, failing atomically on the first dangling ID.
    pub fn resolve_slice(&self, old_ids: &[u64]) -> Result<Vec<u64>, SaveError> {
        let mut resolved = Vec::with_capacity(old_ids.len());
        for &old_id in old_ids {
            resolved.push(self.resolve(old_id)?);
        }
        Ok(resolved)
    }

    pub fn contains_old(&self, old_id: u64) -> bool {
        self.forward.contains_key(&old_id)
    }

    pub fn len(&self) -> usize {
        self.forward.len()
    }

    pub fn is_empty(&self) -> bool {
        self.forward.is_empty()
    }

    /// Iterate `(old_id, new_id)` in deterministic ascending `old_id` order.
    pub fn iter(&self) -> impl Iterator<Item = (u64, u64)> + '_ {
        self.forward.iter().map(|(&old_id, &new_id)| (old_id, new_id))
    }
}

/// Trait implemented by saved components, orders, or queues holding entity references.
pub trait RemapEntities {
    fn remap_entities(&mut self, table: &EntityRemapTable) -> Result<(), SaveError>;
}

/// Clone `value` and remap all entity references atomically, leaving `value` untouched on error.
pub fn remap_checked<T: Clone + RemapEntities>(value: &T, table: &EntityRemapTable) -> Result<T, SaveError> {
    let mut cloned = value.clone();
    cloned.remap_entities(table)?;
    Ok(cloned)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone, Debug, PartialEq, Eq)]
    struct SquadOrder {
        leader: u64,
        target: Option<u64>,
        members: Vec<u64>,
    }

    impl RemapEntities for SquadOrder {
        fn remap_entities(&mut self, table: &EntityRemapTable) -> Result<(), SaveError> {
            self.leader = table.resolve(self.leader)?;
            self.target = table.resolve_opt(self.target)?;
            self.members = table.resolve_slice(&self.members)?;
            Ok(())
        }
    }

    #[test]
    fn bijective_from_pairs_and_deterministic_iteration() {
        let table = EntityRemapTable::from_pairs([(30, 300), (10, 100), (20, 200)]).expect("valid pairs");
        assert_eq!(table.len(), 3);
        assert!(!table.is_empty());
        assert!(table.contains_old(10));
        assert!(!table.contains_old(99));

        let ordered: Vec<(u64, u64)> = table.iter().collect();
        assert_eq!(ordered, vec![(10, 100), (20, 200), (30, 300)]);

        assert_eq!(table.resolve(20), Ok(200));
        assert_eq!(table.resolve_opt(Some(10)), Ok(Some(100)));
        assert_eq!(table.resolve_opt(None), Ok(None));
        assert_eq!(table.resolve_slice(&[30, 10, 20]), Ok(vec![300, 100, 200]));
        assert_eq!(table.resolve_slice(&[]), Ok(Vec::new()));
    }

    #[test]
    fn allows_identity_and_swapped_entity_ids() {
        let table = EntityRemapTable::from_pairs([(1, 2), (2, 1), (3, 3)]).expect("bijective swap");
        assert_eq!(table.resolve(1), Ok(2));
        assert_eq!(table.resolve(2), Ok(1));
        assert_eq!(table.resolve(3), Ok(3));
    }

    #[test]
    fn rejects_duplicate_old_and_new_ids_atomically() {
        let mut table = EntityRemapTable::new();
        assert!(table.is_empty());
        table.insert(1, 10).expect("first insert");
        table.insert(2, 20).expect("second insert");

        assert_eq!(table.insert(1, 30), Err(SaveError::DuplicateOldEntityId { old_id: 1 }));
        assert_eq!(table.len(), 2);
        // Target 30 must not have been reserved by the failed insert above.
        table.insert(3, 30).expect("unused target stays available");

        assert_eq!(table.insert(4, 20), Err(SaveError::DuplicateNewEntityId { new_id: 20 }));
        assert!(!table.contains_old(4));
        assert_eq!(table.len(), 3);
        // Old ID 4 must not have been inserted by the failed insert above.
        table.insert(4, 40).expect("uninserted old id stays available");

        // Duplicate old ID takes precedence when both sides collide.
        assert_eq!(table.insert(1, 10), Err(SaveError::DuplicateOldEntityId { old_id: 1 }));

        assert_eq!(
            EntityRemapTable::from_pairs([(1, 10), (1, 20)]),
            Err(SaveError::DuplicateOldEntityId { old_id: 1 })
        );
        assert_eq!(
            EntityRemapTable::from_pairs([(1, 10), (2, 10)]),
            Err(SaveError::DuplicateNewEntityId { new_id: 10 })
        );
    }

    #[test]
    fn rejects_dangling_references_across_resolvers() {
        let table = EntityRemapTable::from_pairs([(1, 100), (2, 200)]).expect("valid pairs");
        assert_eq!(table.resolve(99), Err(SaveError::DanglingEntityRef { old_id: 99 }));
        assert_eq!(table.resolve_opt(Some(99)), Err(SaveError::DanglingEntityRef { old_id: 99 }));
        assert_eq!(table.resolve_slice(&[1, 77, 88]), Err(SaveError::DanglingEntityRef { old_id: 77 }));
    }

    #[test]
    fn remap_checked_is_atomic_on_error() {
        let table = EntityRemapTable::from_pairs([(1, 101), (2, 202), (3, 303)]).expect("valid pairs");

        let valid = SquadOrder { leader: 1, target: Some(3), members: vec![1, 2] };
        let remapped = remap_checked(&valid, &table).expect("valid remap");
        assert_eq!(remapped, SquadOrder { leader: 101, target: Some(303), members: vec![101, 202] });
        assert_eq!(valid, SquadOrder { leader: 1, target: Some(3), members: vec![1, 2] });

        let dangling = SquadOrder { leader: 1, target: Some(2), members: vec![1, 999, 3] };
        let original = dangling.clone();
        assert_eq!(remap_checked(&dangling, &table), Err(SaveError::DanglingEntityRef { old_id: 999 }));
        assert_eq!(dangling, original);
    }
}
