use crate::SaveError;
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
        let _ = pairs;
        todo!("implemented by E03")
    }

    /// Record one `old_id -> new_id` mapping. Fails if either side was already mapped.
    pub fn insert(&mut self, old_id: u64, new_id: u64) -> Result<(), SaveError> {
        let _ = (old_id, new_id);
        todo!("implemented by E03")
    }

    /// Resolve a saved `old_id` to its new live ID, or return [`SaveError::DanglingEntityRef`].
    pub fn resolve(&self, old_id: u64) -> Result<u64, SaveError> {
        let _ = old_id;
        todo!("implemented by E03")
    }

    /// Resolve an optional entity reference.
    pub fn resolve_opt(&self, old_id: Option<u64>) -> Result<Option<u64>, SaveError> {
        let _ = old_id;
        todo!("implemented by E03")
    }

    /// Resolve every element of `old_ids` in order, failing atomically on the first dangling ID.
    pub fn resolve_slice(&self, old_ids: &[u64]) -> Result<Vec<u64>, SaveError> {
        let _ = old_ids;
        todo!("implemented by E03")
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
