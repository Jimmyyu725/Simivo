use crate::SaveError;
use serde_json::Value;
use std::collections::BTreeMap;
use std::collections::btree_map::Entry;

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
        let schema_id = schema_id.into();
        if schema_id.is_empty() {
            return Err(SaveError::InvalidMeta("migration schema_id must not be empty"));
        }
        if from_version == 0 || from_version.checked_add(1) != Some(to_version) {
            return Err(SaveError::InvalidMigrationStep { schema: schema_id, from_version, to_version });
        }
        match self.steps.entry((schema_id, from_version)) {
            Entry::Occupied(entry) => {
                Err(SaveError::DuplicateMigration { schema: entry.key().0.clone(), from_version })
            }
            Entry::Vacant(slot) => {
                slot.insert(Box::new(step));
                Ok(())
            }
        }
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
        if from_version == 0 || from_version > target_version {
            return Err(SaveError::UnsupportedSchemaVersion {
                schema: schema_id.to_string(),
                expected: target_version,
                found: from_version,
            });
        }
        if from_version == target_version {
            return Ok(payload);
        }

        let mut current = payload;
        for cur in from_version..target_version {
            let next = cur + 1;
            let Some(step) = self.steps.get(&(schema_id.to_string(), cur)) else {
                return Err(SaveError::MigrationMissing {
                    schema: schema_id.to_string(),
                    from_version: cur,
                    target_version,
                });
            };
            current = step(current).map_err(|detail| SaveError::MigrationFailed {
                schema: schema_id.to_string(),
                from_version: cur,
                to_version: next,
                detail,
            })?;
        }
        Ok(current)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn register_rejects_invalid_steps_and_duplicates() {
        let mut reg = MigrationRegistry::new();

        assert!(matches!(reg.register_step("", 1, 2, Ok), Err(SaveError::InvalidMeta(_))));
        assert_eq!(
            reg.register_step("simivo.a", 0, 1, Ok),
            Err(SaveError::InvalidMigrationStep { schema: "simivo.a".to_string(), from_version: 0, to_version: 1 })
        );
        assert_eq!(
            reg.register_step("simivo.a", 1, 3, Ok),
            Err(SaveError::InvalidMigrationStep { schema: "simivo.a".to_string(), from_version: 1, to_version: 3 })
        );
        assert_eq!(
            reg.register_step("simivo.a", 2, 2, Ok),
            Err(SaveError::InvalidMigrationStep { schema: "simivo.a".to_string(), from_version: 2, to_version: 2 })
        );
        assert_eq!(
            reg.register_step("simivo.a", 3, 2, Ok),
            Err(SaveError::InvalidMigrationStep { schema: "simivo.a".to_string(), from_version: 3, to_version: 2 })
        );
        assert_eq!(
            reg.register_step("simivo.a", u32::MAX, u32::MAX, Ok),
            Err(SaveError::InvalidMigrationStep {
                schema: "simivo.a".to_string(),
                from_version: u32::MAX,
                to_version: u32::MAX,
            })
        );

        reg.register_step("simivo.a", 1, 2, Ok).expect("register first");
        assert!(reg.has_step("simivo.a", 1));
        assert!(!reg.has_step("simivo.b", 1));
        assert_eq!(
            reg.register_step("simivo.a", 1, 2, Ok),
            Err(SaveError::DuplicateMigration { schema: "simivo.a".to_string(), from_version: 1 })
        );
        reg.register_step("simivo.b", 1, 2, Ok).expect("register other schema");
        assert!(reg.has_step("simivo.b", 1));
    }

    #[test]
    fn migrate_runs_sequential_steps_and_handles_noop() {
        let mut reg = MigrationRegistry::new();
        reg.register_step("simivo.rts", 1, 2, |mut v| {
            let obj = v.as_object_mut().ok_or_else(|| "root must be object".to_string())?;
            obj.insert("v2_added".to_string(), json!(true));
            obj.insert("history".to_string(), json!([1, 2]));
            Ok(v)
        })
        .expect("v1->v2");
        reg.register_step("simivo.rts", 2, 3, |mut v| {
            let obj = v.as_object_mut().ok_or_else(|| "root must be object".to_string())?;
            let hist =
                obj.get_mut("history").and_then(Value::as_array_mut).ok_or_else(|| "missing history".to_string())?;
            hist.push(json!(3));
            obj.insert("v3_tier".to_string(), json!(42));
            Ok(v)
        })
        .expect("v2->v3");

        let input = json!({ "tick": 100 });
        assert_eq!(reg.migrate("simivo.rts", 2, 2, input.clone()).expect("noop"), input);

        let migrated = reg.migrate("simivo.rts", 1, 3, input).expect("migrate v1->v3");
        assert_eq!(migrated, json!({ "tick": 100, "v2_added": true, "history": [1, 2, 3], "v3_tier": 42 }));
    }

    #[test]
    fn migrate_rejects_invalid_versions_gaps_and_step_failures() {
        let mut reg = MigrationRegistry::new();
        reg.register_step("simivo.evac", 1, 2, Ok).expect("v1->v2");
        reg.register_step("simivo.evac", 2, 3, |_| Err("corrupt shelter index".to_string())).expect("v2->v3");

        assert_eq!(
            reg.migrate("simivo.evac", 0, 0, json!({})),
            Err(SaveError::UnsupportedSchemaVersion { schema: "simivo.evac".to_string(), expected: 0, found: 0 })
        );
        assert_eq!(
            reg.migrate("simivo.evac", 0, 1, json!({})),
            Err(SaveError::UnsupportedSchemaVersion { schema: "simivo.evac".to_string(), expected: 1, found: 0 })
        );
        assert_eq!(
            reg.migrate("simivo.evac", 3, 2, json!({})),
            Err(SaveError::UnsupportedSchemaVersion { schema: "simivo.evac".to_string(), expected: 2, found: 3 })
        );
        assert_eq!(
            reg.migrate("simivo.evac", 1, 3, json!({})),
            Err(SaveError::MigrationFailed {
                schema: "simivo.evac".to_string(),
                from_version: 2,
                to_version: 3,
                detail: "corrupt shelter index".to_string(),
            })
        );

        let mut gapped = MigrationRegistry::new();
        gapped.register_step("simivo.evac", 1, 2, Ok).expect("v1->v2");
        assert_eq!(
            gapped.migrate("simivo.evac", 1, 3, json!({})),
            Err(SaveError::MigrationMissing { schema: "simivo.evac".to_string(), from_version: 2, target_version: 3 })
        );
    }
}
