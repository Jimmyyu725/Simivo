//! Embedded Bevy scene-state and reflected world-serialization bridge for Simivo.
//!
//! Reuses the single vendored `bevy_state`, `bevy_scene`, and `bevy_world_serialization` crates
//! while wrapping serialized `DynamicWorld` payloads inside `simivo-save`'s versioned,
//! SHA-256 checksummed, fail-closed save envelope. Pure simulation builds (`--no-default-features`)
//! never pull this module.

use bevy_app::{App, Plugin};
use bevy_asset::{AssetPath, AssetPlugin, AssetServer, LoadFromPath, UntypedHandle};
use bevy_ecs::entity::{Entity, EntityHashMap};
use bevy_ecs::prelude::{Resource, World};
use bevy_ecs::reflect::{AppTypeRegistry, ReflectComponent, ReflectFromWorld, ReflectResource};
use bevy_reflect::std_traits::ReflectDefault;
use bevy_reflect::{PartialReflect, ReflectFromReflect, TypeRegistration, TypeRegistry};
use bevy_state::app::{AppExtStates, StatesPlugin};
use bevy_state::state::States;
use bevy_world_serialization::serde::WorldDeserializer;
use bevy_world_serialization::{DynamicWorld, WorldSerializationPlugin};
use serde::de::DeserializeSeed;
use serde::{Deserialize, Serialize};
use simivo_save::{MigrationRegistry, SaveError, SaveHeader, SaveMeta};
use simivo_scene::SceneHandle;
use std::any::TypeId;
use std::fmt;

const BEVY_WORLD_FORMAT: &str = "bevy-dynamic-world-ron/1";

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
        if !app.is_plugin_added::<StatesPlugin>() {
            app.add_plugins(StatesPlugin);
        }
        app.init_state::<SimivoSceneState>().init_resource::<ActiveSceneMeta>();
        if app.is_plugin_added::<AssetPlugin>() && !app.is_plugin_added::<WorldSerializationPlugin>() {
            app.add_plugins(WorldSerializationPlugin);
        }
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

/// Fallback [`LoadFromPath`] used during headless restoration when no [`AssetServer`] is installed.
struct HeadlessNoAssetLoader;

impl LoadFromPath for HeadlessNoAssetLoader {
    fn load_from_path_erased(&mut self, type_id: TypeId, _path: AssetPath<'static>) -> UntypedHandle {
        UntypedHandle::default_for_type(type_id)
    }
}

fn deserialize_dynamic_world(
    world_ron: &str,
    registry: &TypeRegistry,
    mut asset_server: Option<AssetServer>,
) -> Result<DynamicWorld, BevySaveError> {
    let mut deserializer =
        ron::de::Deserializer::from_str(world_ron).map_err(|err| BevySaveError::DeserializeRon(err.to_string()))?;
    let mut headless_loader = HeadlessNoAssetLoader;
    let load_from_path: &mut dyn LoadFromPath = match asset_server.as_mut() {
        Some(server) => server,
        None => &mut headless_loader,
    };
    let world_deserializer = WorldDeserializer { type_registry: registry, load_from_path };
    let dynamic_world = world_deserializer
        .deserialize(&mut deserializer)
        .map_err(|err| BevySaveError::DeserializeRon(deserializer.span_error(err).to_string()))?;
    deserializer.end().map_err(|err| BevySaveError::DeserializeRon(deserializer.span_error(err).to_string()))?;
    Ok(dynamic_world)
}

fn validate_constructible(
    value: &dyn PartialReflect,
    registration: &TypeRegistration,
    type_path: &str,
) -> Result<(), BevySaveError> {
    let has_from_reflect = registration
        .data::<ReflectFromReflect>()
        .is_some_and(|from_reflect| value.try_as_reflect().is_some() || from_reflect.from_reflect(value).is_some());
    let has_fallback =
        registration.data::<ReflectDefault>().is_some() || registration.data::<ReflectFromWorld>().is_some();
    if !has_from_reflect && !has_fallback {
        return Err(BevySaveError::ApplyWorld(format!(
            "type `{type_path}` cannot be constructed via FromReflect, Default, or FromWorld"
        )));
    }
    Ok(())
}

fn validate_dynamic_world(dynamic_world: &DynamicWorld, registry: &TypeRegistry) -> Result<(), BevySaveError> {
    for dynamic_entity in &dynamic_world.entities {
        for component in &dynamic_entity.components {
            let type_info = component.get_represented_type_info().ok_or_else(|| {
                BevySaveError::ApplyWorld(format!(
                    "dynamic component `{}` has no represented type",
                    component.reflect_type_path()
                ))
            })?;
            let registration = registry.get(type_info.type_id()).ok_or_else(|| {
                BevySaveError::ApplyWorld(format!(
                    "component `{}` is not registered in AppTypeRegistry",
                    type_info.type_path()
                ))
            })?;
            if registration.data::<ReflectComponent>().is_none() {
                return Err(BevySaveError::ApplyWorld(format!(
                    "component `{}` is missing ReflectComponent registration",
                    type_info.type_path()
                )));
            }
            validate_constructible(component.as_partial_reflect(), registration, type_info.type_path())?;
        }
    }

    for resource in &dynamic_world.resources {
        let type_info = resource.get_represented_type_info().ok_or_else(|| {
            BevySaveError::ApplyWorld(format!(
                "dynamic resource `{}` has no represented type",
                resource.reflect_type_path()
            ))
        })?;
        let registration = registry.get(type_info.type_id()).ok_or_else(|| {
            BevySaveError::ApplyWorld(format!(
                "resource `{}` is not registered in AppTypeRegistry",
                type_info.type_path()
            ))
        })?;
        if registration.data::<ReflectResource>().is_none() || registration.data::<ReflectComponent>().is_none() {
            return Err(BevySaveError::ApplyWorld(format!(
                "resource `{}` is missing ReflectResource registration",
                type_info.type_path()
            )));
        }
        validate_constructible(resource.as_partial_reflect(), registration, type_info.type_path())?;
    }

    Ok(())
}

/// Snapshot reflected entities and resources from `world` via `bevy_world_serialization::DynamicWorld`
/// and encode them into a checksummed `simivo-save` binary envelope.
pub fn snapshot_bevy_world(world: &World, meta: &SaveMeta) -> Result<Vec<u8>, BevySaveError> {
    let type_registry = world.get_resource::<AppTypeRegistry>().ok_or(BevySaveError::MissingTypeRegistry)?;
    let registry = type_registry.read();
    let dynamic_world = DynamicWorld::from_world_with(world, &registry);
    let world_ron = dynamic_world.serialize(&registry).map_err(|err| BevySaveError::SerializeRon(err.to_string()))?;
    let snapshot = BevyWorldSnapshot { format: BEVY_WORLD_FORMAT.to_string(), world_ron };
    simivo_save::encode_save(meta, &snapshot).map_err(BevySaveError::from)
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
    let loaded = simivo_save::decode_save::<BevyWorldSnapshot>(
        bytes,
        expected_schema_id,
        expected_schema_version,
        expected_rules_version,
        migrations,
        max_bytes,
    )?;

    if loaded.payload.format != BEVY_WORLD_FORMAT {
        return Err(BevySaveError::DeserializeRon(format!(
            "unsupported Bevy snapshot format: {}",
            loaded.payload.format
        )));
    }

    let type_registry = world.get_resource::<AppTypeRegistry>().ok_or(BevySaveError::MissingTypeRegistry)?.clone();
    let asset_server = world.get_resource::<AssetServer>().cloned();
    let registry = type_registry.read();

    let dynamic_world = deserialize_dynamic_world(&loaded.payload.world_ron, &registry, asset_server)?;
    validate_dynamic_world(&dynamic_world, &registry)?;

    let mut entity_map = EntityHashMap::default();
    dynamic_world
        .write_to_world_with(world, &mut entity_map, &registry)
        .map_err(|err| BevySaveError::ApplyWorld(err.to_string()))?;

    Ok((loaded.header, entity_map))
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy_asset::{Asset, Handle, ReflectAsset};
    use bevy_ecs::component::Component;
    use bevy_ecs::entity::MapEntities;
    use bevy_ecs::reflect::ReflectMapEntities;
    use bevy_reflect::{Reflect, TypePath};
    use bevy_state::state::{NextState, State};
    use bevy_state::state_scoped::DespawnOnExit;
    use simivo_save::DEFAULT_MAX_SAVE_BYTES;
    use simivo_scene::{SceneGeneration, SceneId};

    #[derive(Component, Reflect, Clone, Debug, PartialEq, Eq)]
    #[reflect(Component)]
    struct UnitStats {
        name: String,
        hp: u32,
    }

    #[derive(Component, Reflect, MapEntities, Clone, Debug, PartialEq, Eq)]
    #[reflect(Component, MapEntities)]
    struct FollowTarget {
        #[entities]
        target: Entity,
        range: u32,
    }

    #[derive(Resource, Reflect, MapEntities, Clone, Debug, PartialEq, Eq)]
    #[reflect(Resource, MapEntities)]
    struct SquadRoster {
        wave: u32,
        #[entities]
        commander: Entity,
        #[entities]
        members: Vec<Entity>,
    }

    #[derive(Component, Reflect, Clone, Debug, PartialEq, Eq)]
    #[reflect(Component)]
    struct ExtraComponent(u32);

    #[derive(Reflect, Clone, Debug, PartialEq, Eq)]
    struct NonComponentPayload {
        code: u32,
    }

    #[derive(Asset, Reflect)]
    #[reflect(Asset)]
    struct DummyAsset;

    #[derive(Component, Reflect, Clone, Debug, PartialEq, Eq)]
    #[reflect(Component)]
    struct DummyAssetRef(Handle<DummyAsset>);

    #[derive(Component, Debug, PartialEq, Eq)]
    struct SentinelTag(u64);

    #[derive(Resource, Debug, PartialEq, Eq)]
    struct SentinelState {
        label: String,
        counter: u64,
    }

    fn test_meta(schema_version: u32, rules_version: &str) -> SaveMeta {
        SaveMeta {
            schema_id: "simivo.bevy.scene_save_test".to_string(),
            schema_version,
            rules_version: rules_version.to_string(),
            scene_id: "skirmish_zone".to_string(),
            world_generation: 3,
            saved_tick: 120,
            step_ns: 16_666_667,
            seed: 9001,
        }
    }

    fn world_with_base_registry() -> World {
        let mut world = World::new();
        let registry = AppTypeRegistry::default();
        {
            let mut write = registry.write();
            write.register::<Entity>();
            write.register::<UnitStats>();
            write.register::<FollowTarget>();
            write.register::<SquadRoster>();
        }
        world.insert_resource(registry);
        world
    }

    #[test]
    fn scene_plugin_transitions_and_despawns_scoped_entities() {
        let mut app = App::new();
        app.add_plugins(SimivoScenePlugin);
        app.update();

        assert!(app.is_plugin_added::<StatesPlugin>());
        assert!(!app.is_plugin_added::<WorldSerializationPlugin>());
        assert_eq!(*app.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Unloaded);
        assert_eq!(app.world().resource::<ActiveSceneMeta>().handle, None);

        let handle = SceneHandle {
            id: SceneId::new("alpha_zone").expect("valid scene id"),
            generation: SceneGeneration::new(1),
        };
        app.world_mut().resource_mut::<ActiveSceneMeta>().handle = Some(handle.clone());
        assert_eq!(app.world().resource::<ActiveSceneMeta>().handle, Some(handle));

        app.world_mut().resource_mut::<NextState<SimivoSceneState>>().set(SimivoSceneState::Active);
        app.update();
        assert_eq!(*app.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Active);

        let active_scoped = app
            .world_mut()
            .spawn((UnitStats { name: "scout".to_string(), hp: 40 }, DespawnOnExit(SimivoSceneState::Active)))
            .id();
        let persistent = app.world_mut().spawn(UnitStats { name: "anchor".to_string(), hp: 100 }).id();
        assert!(app.world().get_entity(active_scoped).is_ok());
        assert!(app.world().get_entity(persistent).is_ok());

        app.world_mut().resource_mut::<NextState<SimivoSceneState>>().set(SimivoSceneState::Paused);
        app.update();
        assert_eq!(*app.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Paused);
        assert!(app.world().get_entity(active_scoped).is_err());
        assert!(app.world().get_entity(persistent).is_ok());

        let paused_scoped = app.world_mut().spawn(DespawnOnExit(SimivoSceneState::Paused)).id();
        app.world_mut().resource_mut::<NextState<SimivoSceneState>>().set(SimivoSceneState::Unloaded);
        app.update();
        assert_eq!(*app.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Unloaded);
        assert!(app.world().get_entity(paused_scoped).is_err());
        assert!(app.world().get_entity(persistent).is_ok());
    }

    #[test]
    fn scene_plugin_coexists_with_states_and_installs_world_serialization_when_assets_present() {
        let mut with_states = App::new();
        with_states.add_plugins(StatesPlugin).add_plugins(SimivoScenePlugin);
        with_states.update();
        assert_eq!(*with_states.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Unloaded);
        assert!(!with_states.is_plugin_added::<WorldSerializationPlugin>());

        let mut with_assets = App::new();
        with_assets
            .add_plugins(AssetPlugin { watch_for_changes_override: Some(false), ..Default::default() })
            .add_plugins(SimivoScenePlugin);
        with_assets.update();
        assert!(with_assets.is_plugin_added::<StatesPlugin>());
        assert!(with_assets.is_plugin_added::<WorldSerializationPlugin>());
        assert_eq!(*with_assets.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Unloaded);
    }

    #[test]
    fn snapshot_and_restore_roundtrip_remaps_entities_and_resources() {
        let meta = test_meta(1, "rules-v1");
        let mut source = world_with_base_registry();
        let leader = source.spawn(UnitStats { name: "leader".to_string(), hp: 150 }).id();
        let escort = source
            .spawn((UnitStats { name: "escort".to_string(), hp: 80 }, FollowTarget { target: leader, range: 12 }))
            .id();
        source.insert_resource(SquadRoster { wave: 4, commander: leader, members: vec![leader, escort] });

        let bytes = snapshot_bevy_world(&source, &meta).expect("snapshot should encode");

        let mut target = world_with_base_registry();
        let existing_a = target.spawn(SentinelTag(10)).id();
        let existing_b = target.spawn(SentinelTag(20)).id();
        let existing_c = target.spawn(SentinelTag(30)).id();

        let (header, entity_map) = restore_bevy_world(
            &mut target,
            &bytes,
            &meta.schema_id,
            meta.schema_version,
            Some(&meta.rules_version),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect("restore should succeed");

        assert_eq!(header.schema_id, meta.schema_id);
        assert_eq!(header.schema_version, meta.schema_version);
        assert_eq!(header.rules_version, meta.rules_version);
        assert_eq!(header.scene_id, meta.scene_id);
        assert_eq!(header.world_generation, meta.world_generation);
        assert_eq!(header.saved_tick, meta.saved_tick);
        assert_eq!(header.step_ns, meta.step_ns);
        assert_eq!(header.seed, meta.seed);

        let &new_leader = entity_map.get(&leader).expect("leader entity should be remapped");
        let &new_escort = entity_map.get(&escort).expect("escort entity should be remapped");
        assert_ne!(new_leader, leader);
        assert_ne!(new_escort, escort);
        assert_ne!(new_leader, new_escort);

        assert_eq!(target.get::<UnitStats>(new_leader), Some(&UnitStats { name: "leader".to_string(), hp: 150 }));
        assert_eq!(target.get::<UnitStats>(new_escort), Some(&UnitStats { name: "escort".to_string(), hp: 80 }));
        assert_eq!(target.get::<FollowTarget>(new_escort), Some(&FollowTarget { target: new_leader, range: 12 }));
        assert_eq!(
            target.resource::<SquadRoster>(),
            &SquadRoster { wave: 4, commander: new_leader, members: vec![new_leader, new_escort] }
        );

        assert_eq!(target.get::<SentinelTag>(existing_a), Some(&SentinelTag(10)));
        assert_eq!(target.get::<SentinelTag>(existing_b), Some(&SentinelTag(20)));
        assert_eq!(target.get::<SentinelTag>(existing_c), Some(&SentinelTag(30)));
    }

    #[test]
    fn restore_headless_path_asset_handle_uses_default_handle() {
        let meta = test_meta(1, "rules-v1");
        let mut target = World::new();
        let registry = AppTypeRegistry::default();
        {
            let mut write = registry.write();
            write.register::<DummyAsset>();
            write.register::<Handle<DummyAsset>>();
            write.register::<DummyAssetRef>();
        }
        target.insert_resource(registry);

        let world_ron = format!(
            "(\n  resources: {{}},\n  entities: {{\n    \"0v0\": (\n      components: {{\n        \"{asset_ref_path}\": (Path(\"textures/icon.png\")),\n      }},\n    ),\n  }},\n)",
            asset_ref_path = DummyAssetRef::type_path(),
        );
        let snapshot = BevyWorldSnapshot { format: BEVY_WORLD_FORMAT.to_string(), world_ron };
        let bytes = simivo_save::encode_save(&meta, &snapshot).expect("encode snapshot");

        let (_header, entity_map) = restore_bevy_world(
            &mut target,
            &bytes,
            &meta.schema_id,
            meta.schema_version,
            Some(&meta.rules_version),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect("headless path handle restore should succeed");

        assert_eq!(entity_map.len(), 1);
        let restored = *entity_map.values().next().expect("one entity restored");
        assert_eq!(target.get::<DummyAssetRef>(restored), Some(&DummyAssetRef(Handle::default())));
    }

    fn assert_target_untouched(world: &mut World, sentinel: Entity, initial_spawned: u32, initial_len: u32) {
        assert_eq!(world.entities().count_spawned(), initial_spawned);
        assert_eq!(world.entities().len(), initial_len);
        assert_eq!(world.get::<SentinelTag>(sentinel), Some(&SentinelTag(42)));
        assert_eq!(world.get::<UnitStats>(sentinel), Some(&UnitStats { name: "keep".to_string(), hp: 999 }));
        assert_eq!(world.query::<&UnitStats>().iter(world).count(), 1);
        assert_eq!(world.resource::<SentinelState>(), &SentinelState { label: "intact".to_string(), counter: 77 });
        assert_eq!(
            world.resource::<SquadRoster>(),
            &SquadRoster { wave: 1, commander: sentinel, members: vec![sentinel] }
        );
    }

    #[test]
    fn restore_fails_closed_and_leaves_target_world_untouched() {
        let meta_v1 = test_meta(1, "rules-v1");
        let meta_v2 = test_meta(2, "rules-v1");

        let mut source = world_with_base_registry();
        source.spawn(UnitStats { name: "incoming".to_string(), hp: 50 });
        let valid_v1_bytes = snapshot_bevy_world(&source, &meta_v1).expect("encode v1 snapshot");
        let future_v2_bytes = snapshot_bevy_world(&source, &meta_v2).expect("encode v2 snapshot");

        let mut source_extra = world_with_base_registry();
        source_extra.resource::<AppTypeRegistry>().write().register::<ExtraComponent>();
        source_extra.spawn(UnitStats { name: "ok_unit".to_string(), hp: 25 });
        source_extra.spawn(ExtraComponent(7));
        let unregistered_comp_bytes = snapshot_bevy_world(&source_extra, &meta_v1).expect("encode extra snapshot");

        let mut target = world_with_base_registry();
        target.resource::<AppTypeRegistry>().write().register::<NonComponentPayload>();
        let sentinel = target.spawn((SentinelTag(42), UnitStats { name: "keep".to_string(), hp: 999 })).id();
        target.insert_resource(SentinelState { label: "intact".to_string(), counter: 77 });
        target.insert_resource(SquadRoster { wave: 1, commander: sentinel, members: vec![sentinel] });
        let initial_spawned = target.entities().count_spawned();
        let initial_len = target.entities().len();

        // 1. Corrupt envelope checksum.
        let mut corrupt_bytes = valid_v1_bytes.clone();
        *corrupt_bytes.last_mut().expect("non-empty save bytes") ^= 0xFF;
        let err = restore_bevy_world(
            &mut target,
            &corrupt_bytes,
            &meta_v1.schema_id,
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("corrupt checksum must fail");
        assert!(
            matches!(err, BevySaveError::Save(SaveError::EnvelopeChecksumMismatch { .. })),
            "unexpected err: {err}"
        );
        assert_target_untouched(&mut target, sentinel, initial_spawned, initial_len);

        // 2. Wrong rules_version.
        let err = restore_bevy_world(
            &mut target,
            &valid_v1_bytes,
            &meta_v1.schema_id,
            1,
            Some("rules-v2"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("wrong rules_version must fail");
        assert!(matches!(err, BevySaveError::Save(SaveError::RulesVersionMismatch { .. })), "unexpected err: {err}");
        assert_target_untouched(&mut target, sentinel, initial_spawned, initial_len);

        // 3. Future schema_version.
        let err = restore_bevy_world(
            &mut target,
            &future_v2_bytes,
            &meta_v1.schema_id,
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("future schema_version must fail");
        assert!(
            matches!(err, BevySaveError::Save(SaveError::UnsupportedSchemaVersion { .. })),
            "unexpected err: {err}"
        );
        assert_target_untouched(&mut target, sentinel, initial_spawned, initial_len);

        // 4. Unsupported Bevy snapshot format.
        let bad_format = BevyWorldSnapshot {
            format: "bevy-dynamic-world-ron/99".to_string(),
            world_ron: "(resources: {}, entities: {})".to_string(),
        };
        let bad_format_bytes = simivo_save::encode_save(&meta_v1, &bad_format).expect("encode bad format");
        let err = restore_bevy_world(
            &mut target,
            &bad_format_bytes,
            &meta_v1.schema_id,
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("unsupported format must fail");
        assert!(matches!(err, BevySaveError::DeserializeRon(_)), "unexpected err: {err}");
        assert_target_untouched(&mut target, sentinel, initial_spawned, initial_len);

        // 5. Malformed RON.
        let malformed = BevyWorldSnapshot {
            format: BEVY_WORLD_FORMAT.to_string(),
            world_ron: "(resources: {}, entities: {".to_string(),
        };
        let malformed_bytes = simivo_save::encode_save(&meta_v1, &malformed).expect("encode malformed RON");
        let err = restore_bevy_world(
            &mut target,
            &malformed_bytes,
            &meta_v1.schema_id,
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("malformed RON must fail");
        assert!(matches!(err, BevySaveError::DeserializeRon(_)), "unexpected err: {err}");
        assert_target_untouched(&mut target, sentinel, initial_spawned, initial_len);

        // 6. Trailing RON tokens.
        let trailing = BevyWorldSnapshot {
            format: BEVY_WORLD_FORMAT.to_string(),
            world_ron: "(resources: {}, entities: {}) trailing_tokens".to_string(),
        };
        let trailing_bytes = simivo_save::encode_save(&meta_v1, &trailing).expect("encode trailing RON");
        let err = restore_bevy_world(
            &mut target,
            &trailing_bytes,
            &meta_v1.schema_id,
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("trailing RON tokens must fail");
        assert!(matches!(err, BevySaveError::DeserializeRon(_)), "unexpected err: {err}");
        assert_target_untouched(&mut target, sentinel, initial_spawned, initial_len);

        // 7. Unregistered component type (missing from target AppTypeRegistry).
        let err = restore_bevy_world(
            &mut target,
            &unregistered_comp_bytes,
            &meta_v1.schema_id,
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("unregistered component must fail");
        assert!(matches!(err, BevySaveError::DeserializeRon(_)), "unexpected err: {err}");
        assert_target_untouched(&mut target, sentinel, initial_spawned, initial_len);

        // 8. Registered type missing ReflectComponent (atomic pre-flight check before spawning any entity).
        let missing_reflect_comp = BevyWorldSnapshot {
            format: BEVY_WORLD_FORMAT.to_string(),
            world_ron: format!(
                "(\n  resources: {{}},\n  entities: {{\n    \"0v0\": (\n      components: {{\n        \"{unit_path}\": (\n          name: \"should_not_spawn\",\n          hp: 10,\n        ),\n      }},\n    ),\n    \"1v0\": (\n      components: {{\n        \"{plain_path}\": (\n          code: 99,\n        ),\n      }},\n    ),\n  }},\n)",
                unit_path = UnitStats::type_path(),
                plain_path = NonComponentPayload::type_path(),
            ),
        };
        let missing_reflect_comp_bytes =
            simivo_save::encode_save(&meta_v1, &missing_reflect_comp).expect("encode non-component RON");
        let err = restore_bevy_world(
            &mut target,
            &missing_reflect_comp_bytes,
            &meta_v1.schema_id,
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("type without ReflectComponent must fail atomically");
        assert!(matches!(err, BevySaveError::ApplyWorld(_)), "unexpected err: {err}");
        assert_target_untouched(&mut target, sentinel, initial_spawned, initial_len);

        // 9. Registered Component placed in resources (missing ReflectResource; atomic pre-flight check).
        let missing_reflect_res = BevyWorldSnapshot {
            format: BEVY_WORLD_FORMAT.to_string(),
            world_ron: format!(
                "(\n  resources: {{\n    \"{unit_path}\": (\n      name: \"not_a_resource\",\n      hp: 1,\n    ),\n  }},\n  entities: {{\n    \"0v0\": (\n      components: {{\n        \"{unit_path}\": (\n          name: \"should_not_spawn\",\n          hp: 10,\n        ),\n      }},\n    ),\n  }},\n)",
                unit_path = UnitStats::type_path(),
            ),
        };
        let missing_reflect_res_bytes =
            simivo_save::encode_save(&meta_v1, &missing_reflect_res).expect("encode non-resource RON");
        let err = restore_bevy_world(
            &mut target,
            &missing_reflect_res_bytes,
            &meta_v1.schema_id,
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("resource without ReflectResource must fail atomically");
        assert!(matches!(err, BevySaveError::ApplyWorld(_)), "unexpected err: {err}");
        assert_target_untouched(&mut target, sentinel, initial_spawned, initial_len);

        // 10. Missing AppTypeRegistry on snapshot and restore.
        let mut bare_world = World::new();
        assert_eq!(snapshot_bevy_world(&bare_world, &meta_v1), Err(BevySaveError::MissingTypeRegistry));
        let err = restore_bevy_world(
            &mut bare_world,
            &valid_v1_bytes,
            &meta_v1.schema_id,
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("missing AppTypeRegistry must fail");
        assert_eq!(err, BevySaveError::MissingTypeRegistry);
    }
}
