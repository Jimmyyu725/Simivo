use crate::{LoadedSave, MigrationRegistry, SaveError, SaveMeta};
use serde::Serialize;
use serde::de::DeserializeOwned;
use std::path::Path;

/// Receipt returned after an atomic save file write completes and flushes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SaveReceipt {
    pub bytes_written: usize,
    pub envelope_sha256: String,
    pub payload_sha256: String,
}

/// Write `bytes` atomically to `path` via a sibling temporary file, `sync_all`, and rename.
/// On failure, any pre-existing file at `path` remains unmodified and temporary files are removed.
pub fn write_save_atomic(path: &Path, bytes: &[u8]) -> Result<SaveReceipt, SaveError> {
    let _ = (path, bytes);
    todo!("implemented by E02")
}

/// Read a save file into memory with an upfront size limit to prevent unbounded allocations.
pub fn read_save_file(path: &Path, max_bytes: usize) -> Result<Vec<u8>, SaveError> {
    let _ = (path, max_bytes);
    todo!("implemented by E02")
}

/// Encode `meta` and `payload` and write the resulting save envelope atomically to `path`.
pub fn save_to_file<T: Serialize>(path: &Path, meta: &SaveMeta, payload: &T) -> Result<SaveReceipt, SaveError> {
    let _ = (path, meta, payload);
    todo!("implemented by E02")
}

/// Read, verify, optionally migrate, and deserialize a save file from `path`.
pub fn load_from_file<T: DeserializeOwned>(
    path: &Path,
    expected_schema_id: &str,
    expected_schema_version: u32,
    expected_rules_version: Option<&str>,
    migrations: Option<&MigrationRegistry>,
    max_bytes: usize,
) -> Result<LoadedSave<T>, SaveError> {
    let _ = (path, expected_schema_id, expected_schema_version, expected_rules_version, migrations, max_bytes);
    todo!("implemented by E02")
}
