use crate::SaveError;
use serde_json::Value;
use std::collections::BTreeMap;

type MigrationFn = Box<dyn Fn(Value) -> Result<Value, String> + Send + Sync>;

/// Deterministic registry of sequential schema migration steps (`v -> v + 1`).
#[derive(Default)]
pub struct MigrationRegistry {
    steps: BTreeMap<(String, u32), MigrationFn>,
}

impl MigrationRegistry {
    pub fn new() -> Self {
        Self { steps: BTreeMap::new() }
    }

    /// Register a single forward migration step for `schema_id` from `from_version` to `to_version`.
    /// Requires `from_version >= 1` and `to_version == from_version + 1`; rejects duplicates.
    pub fn register_step<F>(
        &mut self,
        schema_id: impl Into<String>,
        from_version: u32,
        to_version: u32,
        step: F,
    ) -> Result<(), SaveError>
    where
        F: Fn(Value) -> Result<Value, String> + Send + Sync + 'static,
    {
        let _ = (schema_id, from_version, to_version, step);
        todo!("implemented by E02")
    }

    pub fn has_step(&self, schema_id: &str, from_version: u32) -> bool {
        self.steps.contains_key(&(schema_id.to_string(), from_version))
    }

    /// Apply registered steps in order from `from_version` to `target_version`.
    pub fn migrate(
        &self,
        schema_id: &str,
        from_version: u32,
        target_version: u32,
        payload: Value,
    ) -> Result<Value, SaveError> {
        let _ = (schema_id, from_version, target_version, payload);
        todo!("implemented by E02")
    }
}
