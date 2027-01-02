//! Versioned, checksummed, atomic single-player save/load for Simivo.
//!
//! Pure simulation (`serde`, `serde_json`, `std` only), `#![forbid(unsafe_code)]`,
//! no wall-clock reads, no non-deterministic hash iteration, and no game-specific rules.

#![forbid(unsafe_code)]

mod envelope;
mod error;
mod migration;
mod remap;
mod runtime;
mod storage;

pub use envelope::{
    DEFAULT_MAX_SAVE_BYTES, LoadedSave, RawSave, SAVE_API_VERSION, SAVE_ENVELOPE_VERSION, SAVE_MAGIC, SaveHeader,
    SaveMeta, decode_save, decode_save_raw, encode_save, sha256_bytes, sha256_hex,
};
pub use error::SaveError;
pub use migration::MigrationRegistry;
pub use remap::{EntityRemapTable, RemapEntities, remap_checked};
pub use runtime::{
    CommandQueueState, DelayedEvent, DelayedEventQueue, DeterministicRng, QueuedCommand, RngState, SimClockState,
};
pub use storage::{SaveReceipt, load_from_file, read_save_file, save_to_file, write_save_atomic};
