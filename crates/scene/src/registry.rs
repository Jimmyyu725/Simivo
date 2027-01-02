use crate::{SceneDescriptor, SceneError, SceneGeneration, SceneId};
use std::collections::BTreeMap;
use std::collections::btree_map::Entry;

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
        match self.entries.entry(descriptor.id.clone()) {
            Entry::Occupied(_) => Err(SceneError::DuplicateSceneId { id: descriptor.id }),
            Entry::Vacant(slot) => {
                slot.insert(RegisteredEntry { descriptor, factory: Box::new(factory) });
                Ok(())
            }
        }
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
        if !generation.is_valid() {
            return Err(SceneError::InvalidGeneration { generation });
        }
        let Some(entry) = self.entries.get(id) else {
            return Err(SceneError::UnknownScene { id: id.clone() });
        };
        (entry.factory)(generation).map_err(|reason| SceneError::FactoryFailed { id: id.clone(), reason })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn descriptor(id: &str, title: &str, supports_save: bool) -> SceneDescriptor {
        SceneDescriptor {
            id: SceneId::new(id).expect("valid id"),
            title: title.to_string(),
            schema_id: format!("simivo.test.{id}"),
            schema_version: 1,
            supports_save,
        }
    }

    #[test]
    fn register_and_list_in_deterministic_order() {
        let mut registry: SceneRegistry<u64> = SceneRegistry::new();
        assert!(registry.is_empty());
        assert_eq!(registry.len(), 0);

        registry.register(descriptor("zeta", "Zeta", true), |g| Ok(g.raw())).expect("register zeta");
        registry.register(descriptor("alpha", "Alpha", false), |g| Ok(g.raw())).expect("register alpha");
        registry.register(descriptor("mid/stage", "Mid", true), |g| Ok(g.raw())).expect("register mid");

        assert!(!registry.is_empty());
        assert_eq!(registry.len(), 3);

        let id_alpha = SceneId::new("alpha").expect("id");
        let id_mid = SceneId::new("mid/stage").expect("id");
        let id_zeta = SceneId::new("zeta").expect("id");
        assert!(registry.contains(&id_alpha));
        assert_eq!(registry.descriptor(&id_alpha).map(|d| d.title.as_str()), Some("Alpha"));
        assert_eq!(registry.ids(), vec![id_alpha, id_mid, id_zeta]);
    }

    #[test]
    fn duplicate_registration_rejected_without_overwriting() {
        let mut registry: SceneRegistry<&'static str> = SceneRegistry::new();
        let id = SceneId::new("primary").expect("id");

        registry.register(descriptor("primary", "Original", true), |_| Ok("original")).expect("first register");
        let dup_err =
            registry.register(descriptor("primary", "Replacement", false), |_| Ok("replacement")).unwrap_err();
        assert_eq!(dup_err, SceneError::DuplicateSceneId { id: id.clone() });

        assert_eq!(registry.len(), 1);
        assert_eq!(registry.descriptor(&id).map(|d| d.title.as_str()), Some("Original"));
        assert_eq!(registry.instantiate(&id, SceneGeneration::new(1)), Ok("original"));
    }

    #[test]
    fn instantiate_validates_generation_lookup_and_factory_errors() {
        let mut registry: SceneRegistry<(u64, &'static str)> = SceneRegistry::new();
        let ok_id = SceneId::new("ok_scene").expect("id");
        let fail_id = SceneId::new("fail_scene").expect("id");
        let missing_id = SceneId::new("missing").expect("id");

        registry.register(descriptor("ok_scene", "Ok", true), |g| Ok((g.raw(), "ready"))).expect("register ok");
        registry
            .register(descriptor("fail_scene", "Fail", true), |_| Err("init failed".to_string()))
            .expect("register fail");

        assert_eq!(registry.instantiate(&ok_id, SceneGeneration::new(7)), Ok((7, "ready")));
        assert_eq!(
            registry.instantiate(&ok_id, SceneGeneration::INVALID),
            Err(SceneError::InvalidGeneration { generation: SceneGeneration::INVALID })
        );
        assert_eq!(
            registry.instantiate(&missing_id, SceneGeneration::INVALID),
            Err(SceneError::InvalidGeneration { generation: SceneGeneration::INVALID })
        );
        assert_eq!(
            registry.instantiate(&missing_id, SceneGeneration::new(2)),
            Err(SceneError::UnknownScene { id: missing_id })
        );
        assert_eq!(
            registry.instantiate(&fail_id, SceneGeneration::new(3)),
            Err(SceneError::FactoryFailed { id: fail_id, reason: "init failed".to_string() })
        );
    }
}
