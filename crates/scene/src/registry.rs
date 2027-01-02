use crate::{SceneDescriptor, SceneError, SceneGeneration, SceneId};
use std::collections::BTreeMap;

type SceneFactory<S> = Box<dyn Fn(SceneGeneration) -> Result<S, String> + Send + Sync>;

struct RegisteredEntry<S> {
    descriptor: SceneDescriptor,
    factory: SceneFactory<S>,
}

/// Deterministic registry mapping [`SceneId`] to metadata and scene constructors.
pub struct SceneRegistry<S> {
    entries: BTreeMap<SceneId, RegisteredEntry<S>>,
}

impl<S> Default for SceneRegistry<S> {
    fn default() -> Self {
        Self::new()
    }
}

impl<S> SceneRegistry<S> {
    pub fn new() -> Self {
        Self { entries: BTreeMap::new() }
    }

    /// Register a new scene descriptor and factory. Rejects duplicate IDs.
    pub fn register<F>(&mut self, descriptor: SceneDescriptor, factory: F) -> Result<(), SceneError>
    where
        F: Fn(SceneGeneration) -> Result<S, String> + Send + Sync + 'static,
    {
        let _ = (descriptor, factory);
        todo!("implemented by E01")
    }

    pub fn contains(&self, id: &SceneId) -> bool {
        self.entries.contains_key(id)
    }

    pub fn descriptor(&self, id: &SceneId) -> Option<&SceneDescriptor> {
        self.entries.get(id).map(|e| &e.descriptor)
    }

    /// Registered scene IDs in deterministic ascending order.
    pub fn ids(&self) -> Vec<SceneId> {
        self.entries.keys().cloned().collect()
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Construct a fresh scene instance for `id` stamped with `generation`.
    pub fn instantiate(&self, id: &SceneId, generation: SceneGeneration) -> Result<S, SceneError> {
        let _ = (id, generation);
        todo!("implemented by E01")
    }
}
