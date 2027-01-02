//! Embedded Bevy scene-state and reflected world-serialization bridge for Simivo.
//!
//! Reuses the single vendored `bevy_state`, `bevy_scene`, and `bevy_world_serialization` crates
//! while wrapping serialized `DynamicWorld` payloads inside `simivo-save`'s versioned,
//! SHA-256 checksummed, fail-closed save envelope. Pure simulation builds (`--no-default-features`)
//! never pull this module.

use bevy_app::{App, Plugin};
use bevy_ecs::entity::{Entity, EntityHashMap};
use bevy_ecs::prelude::{Resource, World};
use bevy_state::state::States;
use serde::{Deserialize, Serialize};
use simivo_save::{MigrationRegistry, SaveError, SaveHeader, SaveMeta};
use simivo_scene::SceneHandle;
use std::fmt;

/// High-level Bevy state machine mirroring Simivo's scene lifecycle without pulling rendering or audio.
#[derive(States, Default, Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SimivoSceneState {
    #[default]
    Unloaded,
    Active,
    Paused,
}

/// Bevy resource tracking the active Simivo [`SceneHandle`].
#[derive(Resource, Default, Clone, Debug, PartialEq, Eq)]
pub struct ActiveSceneMeta {
    pub handle: Option<SceneHandle>,
}

/// Plugin installing vendored `bevy_state::app::StatesPlugin` (if absent), [`SimivoSceneState`],
/// [`ActiveSceneMeta`], and `bevy_world_serialization::WorldSerializationPlugin` (when `AssetPlugin` is present).
#[derive(Default)]
pub struct SimivoScenePlugin;

impl Plugin for SimivoScenePlugin {
    fn build(&self, app: &mut App) {
        let _ = app;
        todo!("implemented by E04")
    }
}

/// Versioned payload stored inside a `simivo-save` envelope for a reflected Bevy `DynamicWorld`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BevyWorldSnapshot {
    pub format: String,
    pub world_ron: String,
}

/// Errors produced when snapshotting or restoring a reflected Bevy [`World`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BevySaveError {
    MissingTypeRegistry,
    Save(SaveError),
    SerializeRon(String),
    DeserializeRon(String),
    ApplyWorld(String),
}

impl fmt::Display for BevySaveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingTypeRegistry => f.write_str("Bevy World is missing AppTypeRegistry resource"),
            Self::Save(err) => write!(f, "save envelope error: {err}"),
            Self::SerializeRon(detail) => write!(f, "Bevy DynamicWorld RON serialize failed: {detail}"),
            Self::DeserializeRon(detail) => write!(f, "Bevy DynamicWorld RON deserialize failed: {detail}"),
            Self::ApplyWorld(detail) => write!(f, "Bevy DynamicWorld restore failed: {detail}"),
        }
    }
}

impl std::error::Error for BevySaveError {}

impl From<SaveError> for BevySaveError {
    fn from(value: SaveError) -> Self {
        Self::Save(value)
    }
}

/// Snapshot reflected entities and resources from `world` via `bevy_world_serialization::DynamicWorld`
/// and encode them into a checksummed `simivo-save` binary envelope.
pub fn snapshot_bevy_world(world: &World, meta: &SaveMeta) -> Result<Vec<u8>, BevySaveError> {
    let _ = (world, meta);
    todo!("implemented by E04")
}

/// Decode, integrity-check, deserialize, and atomically restore a reflected Bevy [`DynamicWorld`]
/// into `world`. Any corrupt envelope, checksum mismatch, version error, or invalid RON fails
/// before modifying `world`.
pub fn restore_bevy_world(
    world: &mut World,
    bytes: &[u8],
    expected_schema_id: &str,
    expected_schema_version: u32,
    expected_rules_version: Option<&str>,
    migrations: Option<&MigrationRegistry>,
    max_bytes: usize,
) -> Result<(SaveHeader, EntityHashMap<Entity>), BevySaveError> {
    let _ = (world, bytes, expected_schema_id, expected_schema_version, expected_rules_version, migrations, max_bytes);
    todo!("implemented by E04")
}
