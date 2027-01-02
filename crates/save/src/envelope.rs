use crate::{MigrationRegistry, SaveError};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use serde_json::Value;

/// Public API contract version for `simivo-save`.
pub const SAVE_API_VERSION: u32 = 1;

/// Binary save envelope framing version.
pub const SAVE_ENVELOPE_VERSION: u32 = 1;

/// Fixed 16-byte ASCII file magic header.
pub const SAVE_MAGIC: &[u8; 16] = b"SIMIVO-SAVE/0001";

/// Default maximum save size accepted by decoders (64 MiB).
pub const DEFAULT_MAX_SAVE_BYTES: usize = 64 * 1024 * 1024;

/// Caller-supplied metadata stamped into the save envelope header.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SaveMeta {
    pub schema_id: String,
    pub schema_version: u32,
    pub rules_version: String,
    pub scene_id: String,
    pub world_generation: u64,
    pub saved_tick: u64,
    pub step_ns: u64,
    pub seed: u64,
}

/// Verified header stored inside every save envelope.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SaveHeader {
    pub magic: String,
    pub envelope_version: u32,
    pub schema_id: String,
    pub schema_version: u32,
    pub rules_version: String,
    pub scene_id: String,
    pub world_generation: u64,
    pub saved_tick: u64,
    pub step_ns: u64,
    pub seed: u64,
    pub payload_bytes: usize,
    pub payload_sha256: String,
}

/// Integrity-verified save archive prior to schema migration or typed deserialization.
#[derive(Clone, Debug, PartialEq)]
pub struct RawSave {
    pub header: SaveHeader,
    pub payload: Value,
}

/// Integrity-verified, optionally migrated, strongly typed save archive.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LoadedSave<T> {
    pub header: SaveHeader,
    pub migrated_from: Option<u32>,
    pub payload: T,
}

/// Compute raw 32-byte RFC 6234 SHA-256 digest using pure safe Rust std.
pub fn sha256_bytes(data: &[u8]) -> [u8; 32] {
    let _ = data;
    todo!("implemented by E02")
}

/// Compute lowercase 64-character hexadecimal SHA-256 digest.
pub fn sha256_hex(data: &[u8]) -> String {
    let _ = data;
    todo!("implemented by E02")
}

/// Encode `meta` and `payload` into the framed, double-checksummed binary save envelope:
/// `[16-byte SAVE_MAGIC][u32 LE envelope_version][u32 LE header_len][header UTF-8 JSON][payload UTF-8 JSON][32-byte envelope SHA-256]`.
pub fn encode_save<T: Serialize>(meta: &SaveMeta, payload: &T) -> Result<Vec<u8>, SaveError> {
    let _ = (meta, payload);
    todo!("implemented by E02")
}

/// Decode and integrity-verify a raw save envelope without schema migration or typed deserialization.
/// Rejects oversized input, invalid magic, unsupported envelope version, truncation, trailing bytes,
/// envelope/payload SHA-256 mismatch, malformed header/payload JSON, and `null` root payloads.
pub fn decode_save_raw(bytes: &[u8], max_bytes: usize) -> Result<RawSave, SaveError> {
    let _ = (bytes, max_bytes);
    todo!("implemented by E02")
}

/// Decode, integrity-verify, validate schema/rules versions, run optional sequential migrations,
/// and deserialize a strongly typed save payload.
pub fn decode_save<T: DeserializeOwned>(
    bytes: &[u8],
    expected_schema_id: &str,
    expected_schema_version: u32,
    expected_rules_version: Option<&str>,
    migrations: Option<&MigrationRegistry>,
    max_bytes: usize,
) -> Result<LoadedSave<T>, SaveError> {
    let _ = (bytes, expected_schema_id, expected_schema_version, expected_rules_version, migrations, max_bytes);
    todo!("implemented by E02")
}
