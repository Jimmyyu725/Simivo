#![forbid(unsafe_code)]

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use simivo_save::{
    CommandQueueState, DEFAULT_MAX_SAVE_BYTES, DelayedEventQueue, DeterministicRng, EntityRemapTable,
    MigrationRegistry, RemapEntities, RngState, SAVE_API_VERSION, SAVE_ENVELOPE_VERSION, SAVE_MAGIC, SaveError,
    SaveHeader, SaveMeta, SimClockState, decode_save, decode_save_raw, encode_save, load_from_file, read_save_file,
    remap_checked, save_to_file, sha256_bytes, sha256_hex, write_save_atomic,
};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

const STEP_NS: u64 = 20_000_000;
const TEST_SCHEMA: &str = "simivo.test.dispatch-world";
const TEST_RULES: &str = "dispatch-rules-v1";
const TEST_SCENE: &str = "warehouse-dispatch";
const MIG_SCHEMA: &str = "simivo.test.relay-record";

static NEXT_TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(prefix: &str) -> Self {
        let base = std::env::temp_dir();
        let pid = std::process::id();
        loop {
            let seq = NEXT_TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
            let candidate = base.join(format!("simivo-save-test-{prefix}-{pid}-{seq}"));
            match fs::create_dir(&candidate) {
                Ok(()) => return Self { path: candidate },
                Err(err) if err.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(err) => panic!("failed to create temp test dir {}: {err}", candidate.display()),
            }
        }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn fnv1a_update(mut hash: u64, bytes: &[u8]) -> u64 {
    for &byte in bytes {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01B3);
    }
    hash
}

fn fnv1a_u64(hash: u64, value: u64) -> u64 {
    fnv1a_update(hash, &value.to_le_bytes())
}

fn fnv1a_i32(hash: u64, value: i32) -> u64 {
    fnv1a_update(hash, &value.to_le_bytes())
}

fn fnv1a_u32(hash: u64, value: u32) -> u64 {
    fnv1a_update(hash, &value.to_le_bytes())
}

fn fnv1a_u16(hash: u64, value: u16) -> u64 {
    fnv1a_update(hash, &value.to_le_bytes())
}

fn find_subslice(haystack: &[u8], needle: &[u8]) -> usize {
    haystack
        .windows(needle.len())
        .position(|window| window == needle)
        .expect("expected marker substring in serialized envelope")
}

fn recompute_envelope_footer(archive: &mut [u8]) {
    let body_end = archive.len() - 32;
    let digest = sha256_bytes(&archive[..body_end]);
    archive[body_end..].copy_from_slice(&digest);
}

fn forge_valid_envelope(meta: &SaveMeta, raw_payload_json: &[u8]) -> Vec<u8> {
    let header = SaveHeader {
        magic: String::from_utf8_lossy(SAVE_MAGIC).into_owned(),
        envelope_version: SAVE_ENVELOPE_VERSION,
        schema_id: meta.schema_id.clone(),
        schema_version: meta.schema_version,
        rules_version: meta.rules_version.clone(),
        scene_id: meta.scene_id.clone(),
        world_generation: meta.world_generation,
        saved_tick: meta.saved_tick,
        step_ns: meta.step_ns,
        seed: meta.seed,
        payload_bytes: raw_payload_json.len(),
        payload_sha256: sha256_hex(raw_payload_json),
    };
    let header_bytes = serde_json::to_vec(&header).expect("serialize forged SaveHeader");
    let header_len = u32::try_from(header_bytes.len()).expect("header length fits u32");
    let mut out = Vec::with_capacity(24 + header_bytes.len() + raw_payload_json.len() + 32);
    out.extend_from_slice(SAVE_MAGIC);
    out.extend_from_slice(&SAVE_ENVELOPE_VERSION.to_le_bytes());
    out.extend_from_slice(&header_len.to_le_bytes());
    out.extend_from_slice(&header_bytes);
    out.extend_from_slice(raw_payload_json);
    let footer = sha256_bytes(&out);
    out.extend_from_slice(&footer);
    out
}

fn sample_meta(schema_id: &str, schema_version: u32, saved_tick: u64, seed: u64) -> SaveMeta {
    SaveMeta {
        schema_id: schema_id.to_string(),
        schema_version,
        rules_version: TEST_RULES.to_string(),
        scene_id: TEST_SCENE.to_string(),
        world_generation: 1,
        saved_tick,
        step_ns: STEP_NS,
        seed,
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct StrictManifestPayload {
    manifest_tag: String,
    depot_code: u64,
    checkpoints: Vec<u32>,
    active_flag: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct StrictManifestPayloadV2 {
    manifest_tag: String,
    depot_code: u64,
    checkpoints: Vec<u32>,
    active_flag: bool,
    upgraded_tier: u32,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct DispatchEntity {
    id: u64,
    sector_x: i32,
    sector_y: i32,
    load_units: u32,
    assigned_target: Option<u64>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct DispatchCommand {
    entity_id: u64,
    target_entity: Option<u64>,
    delta_x: i32,
    delta_y: i32,
}

impl RemapEntities for DispatchCommand {
    fn remap_entities(&mut self, table: &EntityRemapTable) -> Result<(), SaveError> {
        self.entity_id = table.resolve(self.entity_id)?;
        self.target_entity = table.resolve_opt(self.target_entity)?;
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct DispatchEvent {
    entity_id: u64,
    code: u32,
    cargo_delta: i32,
}

impl RemapEntities for DispatchEvent {
    fn remap_entities(&mut self, table: &EntityRemapTable) -> Result<(), SaveError> {
        self.entity_id = table.resolve(self.entity_id)?;
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct EmittedRecord {
    tick: u64,
    kind: u8,
    seq: u64,
    priority: u16,
    entity_id: u64,
    value: i32,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct MockWorldSnapshot {
    manifest_tag: String,
    clock: SimClockState,
    rng: RngState,
    commands: CommandQueueState<DispatchCommand>,
    events: DelayedEventQueue<DispatchEvent>,
    entities: Vec<DispatchEntity>,
    emitted_count: u64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct MockWorld {
    manifest_tag: String,
    clock: SimClockState,
    rng: DeterministicRng,
    commands: CommandQueueState<DispatchCommand>,
    events: DelayedEventQueue<DispatchEvent>,
    entities: BTreeMap<u64, DispatchEntity>,
    emitted_count: u64,
}

impl MockWorld {
    fn new(seed: u64, world_generation: u64) -> Self {
        let mut entities = BTreeMap::new();
        entities
            .insert(1, DispatchEntity { id: 1, sector_x: 10, sector_y: 20, load_units: 12, assigned_target: Some(2) });
        entities
            .insert(2, DispatchEntity { id: 2, sector_x: 30, sector_y: 15, load_units: 8, assigned_target: Some(3) });
        entities.insert(3, DispatchEntity { id: 3, sector_x: -5, sector_y: 40, load_units: 19, assigned_target: None });
        entities
            .insert(4, DispatchEntity { id: 4, sector_x: 22, sector_y: -12, load_units: 5, assigned_target: Some(1) });
        Self {
            manifest_tag: "cargo-manifest-alpha".to_string(),
            clock: SimClockState::new(STEP_NS, world_generation).expect("valid initial clock"),
            rng: DeterministicRng::from_seed(seed),
            commands: CommandQueueState::new(world_generation, 256).expect("valid command queue"),
            events: DelayedEventQueue::new(world_generation, 256).expect("valid delayed event queue"),
            entities,
            emitted_count: 0,
        }
    }

    fn snapshot(&self) -> MockWorldSnapshot {
        MockWorldSnapshot {
            manifest_tag: self.manifest_tag.clone(),
            clock: self.clock,
            rng: self.rng.snapshot(),
            commands: self.commands.clone(),
            events: self.events.clone(),
            entities: self.entities.values().cloned().collect(),
            emitted_count: self.emitted_count,
        }
    }

    fn digest(&self) -> u64 {
        let mut hash = 0xCBF2_9CE4_8422_2325_u64;
        hash = fnv1a_update(hash, self.manifest_tag.as_bytes());
        hash = fnv1a_u64(hash, self.clock.digest());
        hash = fnv1a_u64(hash, self.clock.step_ns);
        hash = fnv1a_u64(hash, self.clock.tick);
        hash = fnv1a_u64(hash, self.clock.accumulator_ns);
        hash = fnv1a_u64(hash, self.clock.world_generation);
        hash = fnv1a_u64(hash, self.rng.digest());
        let rng_snap = self.rng.snapshot();
        hash = fnv1a_u64(hash, rng_snap.state);
        hash = fnv1a_u64(hash, rng_snap.draws);
        hash = fnv1a_u64(hash, self.emitted_count);
        hash = fnv1a_u64(hash, self.entities.len() as u64);
        for entity in self.entities.values() {
            hash = fnv1a_u64(hash, entity.id);
            hash = fnv1a_i32(hash, entity.sector_x);
            hash = fnv1a_i32(hash, entity.sector_y);
            hash = fnv1a_u32(hash, entity.load_units);
            match entity.assigned_target {
                Some(target) => {
                    hash = fnv1a_update(hash, &[1]);
                    hash = fnv1a_u64(hash, target);
                }
                None => {
                    hash = fnv1a_update(hash, &[0]);
                }
            }
        }
        hash = fnv1a_u64(hash, self.commands.world_generation());
        hash = fnv1a_u64(hash, self.commands.next_seq());
        for cmd in self.commands.entries() {
            hash = fnv1a_u64(hash, cmd.seq);
            hash = fnv1a_u64(hash, cmd.execute_tick);
            hash = fnv1a_u64(hash, cmd.generation);
            hash = fnv1a_u64(hash, cmd.payload.entity_id);
            hash = fnv1a_i32(hash, cmd.payload.delta_x);
            hash = fnv1a_i32(hash, cmd.payload.delta_y);
        }
        hash = fnv1a_u64(hash, self.events.world_generation());
        hash = fnv1a_u64(hash, self.events.next_seq());
        for ev in self.events.entries() {
            hash = fnv1a_u64(hash, ev.seq);
            hash = fnv1a_u64(hash, ev.deliver_tick);
            hash = fnv1a_u16(hash, ev.priority);
            hash = fnv1a_u64(hash, ev.generation);
            hash = fnv1a_u64(hash, ev.payload.entity_id);
            hash = fnv1a_u32(hash, ev.payload.code);
            hash = fnv1a_i32(hash, ev.payload.cargo_delta);
        }
        hash
    }

    fn step_tick(&mut self) -> (u64, u64, Vec<EmittedRecord>) {
        let tick = self.clock.step_once().expect("clock tick advance");
        let world_gen = self.clock.world_generation;
        let mut emitted = Vec::new();

        // Deterministic per-tick RNG movement & cargo update across entities in BTreeMap order.
        let ids: Vec<u64> = self.entities.keys().copied().collect();
        for id in ids {
            let drift_x = self.rng.next_range_u64(5) as i32 - 2;
            let drift_y = (self.rng.next_u32() % 5) as i32 - 2;
            let bonus = self.rng.next_range_u64(3) as u32;
            let entity = self.entities.get_mut(&id).expect("entity exists");
            entity.sector_x += drift_x;
            entity.sector_y += drift_y;
            entity.load_units = entity.load_units.saturating_add(bonus);
        }

        // Drain due commands in exact (execute_tick, seq) order.
        for queued in self.commands.drain_due(tick) {
            if let Some(entity) = self.entities.get_mut(&queued.payload.entity_id) {
                entity.sector_x += queued.payload.delta_x;
                entity.sector_y += queued.payload.delta_y;
                entity.assigned_target = queued.payload.target_entity;
            }
            self.emitted_count += 1;
            emitted.push(EmittedRecord {
                tick,
                kind: 1,
                seq: queued.seq,
                priority: 0,
                entity_id: queued.payload.entity_id,
                value: queued.payload.delta_x + queued.payload.delta_y,
            });
        }

        // Drain due delayed events in exact (deliver_tick, Reverse(priority), seq) order.
        for delayed in self.events.drain_due(tick) {
            if let Some(entity) = self.entities.get_mut(&delayed.payload.entity_id) {
                if delayed.payload.cargo_delta >= 0 {
                    entity.load_units = entity.load_units.saturating_add(delayed.payload.cargo_delta as u32);
                } else {
                    entity.load_units = entity.load_units.saturating_sub(delayed.payload.cargo_delta.unsigned_abs());
                }
            }
            self.emitted_count += 1;
            emitted.push(EmittedRecord {
                tick,
                kind: 2,
                seq: delayed.seq,
                priority: delayed.priority,
                entity_id: delayed.payload.entity_id,
                value: delayed.payload.cargo_delta,
            });
        }

        // Dynamic mid-run scheduling that crosses T_snap = 60 and continues after T_snap.
        if tick == 45 {
            self.events
                .schedule(72, 40, world_gen, DispatchEvent { entity_id: 2, code: 450, cargo_delta: 7 })
                .expect("schedule dynamic event across snap");
        }
        if tick == 72 {
            self.commands
                .enqueue(
                    95,
                    world_gen,
                    DispatchCommand { entity_id: 3, target_entity: Some(4), delta_x: 6, delta_y: -3 },
                )
                .expect("enqueue dynamic command post-snap");
        }

        let digest = self.digest();
        (tick, digest, emitted)
    }
}

fn try_load_into(
    live_world: &mut MockWorld,
    bytes: &[u8],
    expected_schema_version: u32,
    expected_rules_version: Option<&str>,
    migrations: Option<&MigrationRegistry>,
    max_bytes: usize,
) -> Result<(), SaveError> {
    let loaded = decode_save::<MockWorldSnapshot>(
        bytes,
        TEST_SCHEMA,
        expected_schema_version,
        expected_rules_version,
        migrations,
        max_bytes,
    )?;
    let snap = loaded.payload;
    snap.clock.validate()?;
    snap.commands.validate(snap.clock.tick)?;
    snap.events.validate(snap.clock.tick)?;

    let mut table = EntityRemapTable::new();
    for entity in &snap.entities {
        table.insert(entity.id, entity.id)?;
    }
    let mut entities = BTreeMap::new();
    for entity in snap.entities {
        let new_id = table.resolve(entity.id)?;
        let assigned_target = table.resolve_opt(entity.assigned_target)?;
        entities.insert(new_id, DispatchEntity { id: new_id, assigned_target, ..entity });
    }
    let commands = remap_checked(&snap.commands, &table)?;
    let events = remap_checked(&snap.events, &table)?;

    let restored = MockWorld {
        manifest_tag: snap.manifest_tag,
        clock: snap.clock,
        rng: DeterministicRng::from_snapshot(snap.rng),
        commands,
        events,
        entities,
        emitted_count: snap.emitted_count,
    };
    *live_world = restored;
    Ok(())
}

#[test]
fn adversarial_corruption_matrix_rejects_every_tampered_save() {
    assert_eq!(SAVE_API_VERSION, 1);

    let meta = sample_meta(TEST_SCHEMA, 1, 60, 0x2027_0102);
    let payload = StrictManifestPayload {
        manifest_tag: "cargo-manifest-alpha".to_string(),
        depot_code: 9001,
        checkpoints: vec![101, 202, 303, 404, 505, 606, 707, 808],
        active_flag: true,
    };
    let valid = encode_save(&meta, &payload).expect("encode valid archive");

    // Baseline round-trip sanity check.
    let baseline =
        decode_save::<StrictManifestPayload>(&valid, TEST_SCHEMA, 1, Some(TEST_RULES), None, DEFAULT_MAX_SAVE_BYTES)
            .expect("valid archive must decode");
    assert_eq!(baseline.payload, payload);
    assert_eq!(baseline.migrated_from, None);

    let header_len = u32::from_le_bytes(valid[20..24].try_into().expect("header_len bytes")) as usize;
    let header_start = 24;
    let header_end = header_start + header_len;
    let payload_start = header_end;
    let payload_end = valid.len() - 32;
    let payload_len = payload_end - payload_start;
    assert!(header_len > 32);
    assert!(payload_len > 64);

    // 1. Wrong magic -> InvalidMagic
    let mut bad_magic = valid.clone();
    bad_magic[0..16].copy_from_slice(b"WRONG-MAGIC/9999");
    recompute_envelope_footer(&mut bad_magic);
    let err = decode_save::<StrictManifestPayload>(
        &bad_magic,
        TEST_SCHEMA,
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("wrong magic must fail");
    assert!(matches!(err, SaveError::InvalidMagic { .. }), "expected InvalidMagic, got {err:?}");

    // 2. Unsupported envelope version -> UnsupportedEnvelopeVersion
    let mut bad_env_ver = valid.clone();
    bad_env_ver[16..20].copy_from_slice(&99_u32.to_le_bytes());
    recompute_envelope_footer(&mut bad_env_ver);
    let err = decode_save::<StrictManifestPayload>(
        &bad_env_ver,
        TEST_SCHEMA,
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("unsupported envelope version must fail");
    assert_eq!(err, SaveError::UnsupportedEnvelopeVersion { expected: SAVE_ENVELOPE_VERSION, found: 99 });

    // 3. Truncated at magic / prefix / header / payload / checksum footer -> Truncated
    let truncation_points = [
        ("magic", 8_usize),
        ("prefix", 20_usize),
        ("header", header_start + header_len / 2),
        ("payload", payload_start + payload_len / 2),
        ("checksum_footer", valid.len() - 16),
    ];
    for (label, cut) in truncation_points {
        let err = decode_save::<StrictManifestPayload>(
            &valid[..cut],
            TEST_SCHEMA,
            1,
            Some(TEST_RULES),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect_err("truncated archive must fail");
        assert!(matches!(err, SaveError::Truncated(_)), "expected Truncated at {label}, got {err:?}");
    }

    // 4. Trailing extra bytes appended -> TrailingBytes
    let mut trailing = valid.clone();
    trailing.extend_from_slice(b"extra");
    let err =
        decode_save::<StrictManifestPayload>(&trailing, TEST_SCHEMA, 1, Some(TEST_RULES), None, DEFAULT_MAX_SAVE_BYTES)
            .expect_err("trailing bytes must fail");
    assert_eq!(err, SaveError::TrailingBytes { extra: 5 });

    // 5. Mid-payload single-bit flip -> EnvelopeChecksumMismatch
    let mut flipped_payload = valid.clone();
    let payload_marker_rel = find_subslice(&flipped_payload[payload_start..payload_end], b"cargo-manifest-alpha");
    let payload_flip_idx = payload_start + payload_marker_rel + 6;
    flipped_payload[payload_flip_idx] ^= 0x01;
    assert_eq!((flipped_payload[payload_flip_idx] ^ valid[payload_flip_idx]).count_ones(), 1);
    let err = decode_save::<StrictManifestPayload>(
        &flipped_payload,
        TEST_SCHEMA,
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("mid-payload single-bit flip must fail");
    assert!(
        matches!(err, SaveError::EnvelopeChecksumMismatch { .. }),
        "expected EnvelopeChecksumMismatch, got {err:?}"
    );

    // 6. Mid-header single-bit flip -> EnvelopeChecksumMismatch
    let mut flipped_header = valid.clone();
    let header_marker_rel = find_subslice(&flipped_header[header_start..header_end], TEST_SCENE.as_bytes());
    let header_flip_idx = header_start + header_marker_rel + 4;
    flipped_header[header_flip_idx] ^= 0x01;
    assert_eq!((flipped_header[header_flip_idx] ^ valid[header_flip_idx]).count_ones(), 1);
    let err = decode_save::<StrictManifestPayload>(
        &flipped_header,
        TEST_SCHEMA,
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("mid-header single-bit flip must fail");
    assert!(
        matches!(err, SaveError::EnvelopeChecksumMismatch { .. }),
        "expected EnvelopeChecksumMismatch, got {err:?}"
    );

    // 7. Recomputed envelope checksum over tampered payload without updating header.payload_sha256
    // -> PayloadChecksumMismatch
    let mut forged_env_checksum = flipped_payload;
    recompute_envelope_footer(&mut forged_env_checksum);
    let err = decode_save::<StrictManifestPayload>(
        &forged_env_checksum,
        TEST_SCHEMA,
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("payload checksum mismatch must fail");
    assert!(matches!(err, SaveError::PayloadChecksumMismatch { .. }), "expected PayloadChecksumMismatch, got {err:?}");

    // 8. Exceeding max_bytes -> FileTooLarge
    let tiny_limit = valid.len() - 1;
    let err = decode_save::<StrictManifestPayload>(&valid, TEST_SCHEMA, 1, Some(TEST_RULES), None, tiny_limit)
        .expect_err("oversized archive must fail");
    assert_eq!(err, SaveError::FileTooLarge { limit: tiny_limit, actual: valid.len() });

    // 9. Wrong schema_id -> SchemaMismatch
    let err = decode_save::<StrictManifestPayload>(
        &valid,
        "simivo.test.different-schema",
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("wrong schema_id must fail");
    assert_eq!(
        err,
        SaveError::SchemaMismatch {
            expected: "simivo.test.different-schema".to_string(),
            found: TEST_SCHEMA.to_string(),
        }
    );

    // 10. Wrong rules_version -> RulesVersionMismatch
    let err = decode_save::<StrictManifestPayload>(
        &valid,
        TEST_SCHEMA,
        1,
        Some("dispatch-rules-v99"),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("wrong rules_version must fail");
    assert_eq!(
        err,
        SaveError::RulesVersionMismatch { expected: "dispatch-rules-v99".to_string(), found: TEST_RULES.to_string() }
    );

    // 11. Future schema_version -> UnsupportedSchemaVersion
    let future_meta = sample_meta(TEST_SCHEMA, 5, 60, 0x2027_0102);
    let future_archive = encode_save(&future_meta, &payload).expect("encode future schema archive");
    let err = decode_save::<StrictManifestPayload>(
        &future_archive,
        TEST_SCHEMA,
        2,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("future schema version must fail");
    assert_eq!(err, SaveError::UnsupportedSchemaVersion { schema: TEST_SCHEMA.to_string(), expected: 2, found: 5 });

    // 12. Old schema_version with migrations = None -> UnsupportedSchemaVersion
    let err =
        decode_save::<StrictManifestPayload>(&valid, TEST_SCHEMA, 3, Some(TEST_RULES), None, DEFAULT_MAX_SAVE_BYTES)
            .expect_err("old schema version without migrations must fail");
    assert_eq!(err, SaveError::UnsupportedSchemaVersion { schema: TEST_SCHEMA.to_string(), expected: 3, found: 1 });

    // 13. Valid-checksum save with `null` root payload -> JsonDecode
    let null_root_archive = forge_valid_envelope(&meta, b"null");
    let raw_err = decode_save_raw(&null_root_archive, DEFAULT_MAX_SAVE_BYTES).expect_err("null root must fail raw");
    assert!(matches!(raw_err, SaveError::JsonDecode { .. }), "expected JsonDecode, got {raw_err:?}");
    let err = decode_save::<StrictManifestPayload>(
        &null_root_archive,
        TEST_SCHEMA,
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("null root must fail typed decode");
    assert!(matches!(err, SaveError::JsonDecode { .. }), "expected JsonDecode, got {err:?}");

    // 14. Valid-checksum save with `null` for a required struct field posing as an older version -> JsonDecode
    let mut migrations = MigrationRegistry::new();
    migrations
        .register_step(TEST_SCHEMA, 1, 2, |mut val| {
            let obj = val.as_object_mut().ok_or_else(|| "expected JSON object".to_string())?;
            obj.insert("upgraded_tier".to_string(), json!(2));
            Ok(val)
        })
        .expect("register v1->v2 step");

    let migrated_valid = decode_save::<StrictManifestPayloadV2>(
        &valid,
        TEST_SCHEMA,
        2,
        Some(TEST_RULES),
        Some(&migrations),
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect("valid v1 must migrate cleanly to v2");
    assert_eq!(migrated_valid.migrated_from, Some(1));
    assert_eq!(migrated_valid.payload.manifest_tag, payload.manifest_tag);
    assert_eq!(migrated_valid.payload.depot_code, payload.depot_code);
    assert_eq!(migrated_valid.payload.checkpoints, payload.checkpoints);
    assert_eq!(migrated_valid.payload.active_flag, payload.active_flag);
    assert_eq!(migrated_valid.payload.upgraded_tier, 2);

    let null_required_v1_json = serde_json::to_vec(&json!({
        "manifest_tag": Value::Null,
        "depot_code": 9001,
        "checkpoints": [1, 2, 3],
        "active_flag": true,
    }))
    .expect("serialize null-field v1 JSON");
    let null_required_archive = forge_valid_envelope(&meta, &null_required_v1_json);
    let err = decode_save::<StrictManifestPayloadV2>(
        &null_required_archive,
        TEST_SCHEMA,
        2,
        Some(TEST_RULES),
        Some(&migrations),
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("null required field posing as v1 must fail decode");
    assert!(matches!(err, SaveError::JsonDecode { .. }), "expected JsonDecode, got {err:?}");

    // 15. Valid-checksum save with unknown field when target uses #[serde(deny_unknown_fields)] -> JsonDecode
    let unknown_field_value = json!({
        "manifest_tag": "cargo-manifest-alpha",
        "depot_code": 9001,
        "checkpoints": [101, 202],
        "active_flag": true,
        "extra_unrecognized_field": 12345,
    });
    let unknown_field_archive = encode_save(&meta, &unknown_field_value).expect("encode unknown-field archive");
    let err = decode_save::<StrictManifestPayload>(
        &unknown_field_archive,
        TEST_SCHEMA,
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("unknown field must fail with deny_unknown_fields");
    assert!(matches!(err, SaveError::JsonDecode { .. }), "expected JsonDecode, got {err:?}");
}

#[test]
fn failed_load_never_pollutes_running_world() {
    let mut live_world = MockWorld::new(0x00C0_FFEE_2027, 1);
    live_world
        .commands
        .enqueue(15, 1, DispatchCommand { entity_id: 1, target_entity: Some(3), delta_x: 4, delta_y: -2 })
        .expect("enqueue live command");
    live_world
        .events
        .schedule(25, 30, 1, DispatchEvent { entity_id: 2, code: 77, cargo_delta: 9 })
        .expect("schedule live event");

    for _ in 0..10 {
        assert_eq!(live_world.clock.advance(STEP_NS, 4), Ok(1));
        live_world.step_tick();
    }

    let baseline_digest = live_world.digest();
    let baseline_clock = live_world.clock;
    let baseline_rng = live_world.rng.snapshot();
    let baseline_entities = live_world.entities.clone();
    let baseline_commands = live_world.commands.clone();
    let baseline_events = live_world.events.clone();

    // Build an alternate valid world snapshot to derive adversarial corrupted saves from.
    let mut alternate_world = MockWorld::new(0xDEAD_BEEF_9999, 1);
    alternate_world
        .commands
        .enqueue(80, 1, DispatchCommand { entity_id: 4, target_entity: Some(2), delta_x: 99, delta_y: 99 })
        .expect("enqueue alternate command");
    alternate_world
        .events
        .schedule(90, 50, 1, DispatchEvent { entity_id: 3, code: 999, cargo_delta: 50 })
        .expect("schedule alternate event");
    assert_eq!(alternate_world.clock.advance(STEP_NS, 4), Ok(1));
    alternate_world.step_tick();

    let alt_meta = sample_meta(TEST_SCHEMA, 1, alternate_world.clock.tick, 0xDEAD_BEEF_9999);
    let alt_snap = alternate_world.snapshot();
    let valid_alt = encode_save(&alt_meta, &alt_snap).expect("encode alternate world");

    let header_len = u32::from_le_bytes(valid_alt[20..24].try_into().expect("header_len")) as usize;
    let header_start = 24;
    let header_end = header_start + header_len;
    let payload_start = header_end;
    let payload_end = valid_alt.len() - 32;
    let payload_len = payload_end - payload_start;

    let mut bad_magic = valid_alt.clone();
    bad_magic[0..16].copy_from_slice(b"BAD-MAGIC/000000");
    recompute_envelope_footer(&mut bad_magic);

    let mut bad_env = valid_alt.clone();
    bad_env[16..20].copy_from_slice(&42_u32.to_le_bytes());
    recompute_envelope_footer(&mut bad_env);

    let mut trailing = valid_alt.clone();
    trailing.extend_from_slice(b"tail");

    let mut flipped_payload = valid_alt.clone();
    let p_off =
        payload_start + find_subslice(&flipped_payload[payload_start..payload_end], b"cargo-manifest-alpha") + 2;
    flipped_payload[p_off] ^= 0x01;

    let mut flipped_header = valid_alt.clone();
    let h_off = header_start + find_subslice(&flipped_header[header_start..header_end], TEST_SCENE.as_bytes()) + 2;
    flipped_header[h_off] ^= 0x01;

    let mut bad_payload_hash = flipped_payload.clone();
    recompute_envelope_footer(&mut bad_payload_hash);

    let wrong_schema_meta = sample_meta("simivo.test.other", 1, 1, 1);
    let wrong_schema = encode_save(&wrong_schema_meta, &alt_snap).expect("encode wrong schema");

    let mut wrong_rules_meta = alt_meta.clone();
    wrong_rules_meta.rules_version = "rules-incompatible".to_string();
    let wrong_rules = encode_save(&wrong_rules_meta, &alt_snap).expect("encode wrong rules");

    let future_meta = sample_meta(TEST_SCHEMA, 9, 1, 1);
    let future_ver = encode_save(&future_meta, &alt_snap).expect("encode future version");

    let null_root = forge_valid_envelope(&alt_meta, b"null");

    let mut null_field_val = serde_json::to_value(&alt_snap).expect("snap to value");
    null_field_val.as_object_mut().expect("object").insert("manifest_tag".to_string(), Value::Null);
    let null_field = forge_valid_envelope(&alt_meta, &serde_json::to_vec(&null_field_val).expect("serialize"));

    let mut unknown_field_val = serde_json::to_value(&alt_snap).expect("snap to value");
    unknown_field_val.as_object_mut().expect("object").insert("injected_field".to_string(), json!(77));
    let unknown_field = encode_save(&alt_meta, &unknown_field_val).expect("encode unknown field");

    // Semantic post-decode failures: invalid clock (`step_ns = 0`) and dangling entity reference in queue.
    let mut bad_clock_snap = alt_snap.clone();
    bad_clock_snap.clock.step_ns = 0;
    let bad_clock = encode_save(&alt_meta, &bad_clock_snap).expect("encode invalid clock");

    let mut dangling_snap = alt_snap;
    dangling_snap
        .commands
        .enqueue(85, 1, DispatchCommand { entity_id: 999_999, target_entity: None, delta_x: 1, delta_y: 1 })
        .expect("enqueue dangling command");
    let dangling_ref = encode_save(&alt_meta, &dangling_snap).expect("encode dangling ref");

    let cases: [(&str, Vec<u8>, u32, usize); 21] = [
        ("bad_magic", bad_magic, 1, DEFAULT_MAX_SAVE_BYTES),
        ("bad_env_ver", bad_env, 1, DEFAULT_MAX_SAVE_BYTES),
        ("trunc_magic", valid_alt[..8].to_vec(), 1, DEFAULT_MAX_SAVE_BYTES),
        ("trunc_prefix", valid_alt[..20].to_vec(), 1, DEFAULT_MAX_SAVE_BYTES),
        ("trunc_header", valid_alt[..header_start + header_len / 2].to_vec(), 1, DEFAULT_MAX_SAVE_BYTES),
        ("trunc_payload", valid_alt[..payload_start + payload_len / 2].to_vec(), 1, DEFAULT_MAX_SAVE_BYTES),
        ("trunc_footer", valid_alt[..valid_alt.len() - 16].to_vec(), 1, DEFAULT_MAX_SAVE_BYTES),
        ("trailing", trailing, 1, DEFAULT_MAX_SAVE_BYTES),
        ("flipped_payload", flipped_payload, 1, DEFAULT_MAX_SAVE_BYTES),
        ("flipped_header", flipped_header, 1, DEFAULT_MAX_SAVE_BYTES),
        ("bad_payload_hash", bad_payload_hash, 1, DEFAULT_MAX_SAVE_BYTES),
        ("file_too_large", valid_alt.clone(), 1, valid_alt.len() - 1),
        ("wrong_schema", wrong_schema, 1, DEFAULT_MAX_SAVE_BYTES),
        ("wrong_rules", wrong_rules, 1, DEFAULT_MAX_SAVE_BYTES),
        ("future_schema_ver", future_ver, 1, DEFAULT_MAX_SAVE_BYTES),
        ("old_without_migrations", valid_alt.clone(), 3, DEFAULT_MAX_SAVE_BYTES),
        ("null_root", null_root, 1, DEFAULT_MAX_SAVE_BYTES),
        ("null_required_field", null_field, 1, DEFAULT_MAX_SAVE_BYTES),
        ("unknown_field", unknown_field, 1, DEFAULT_MAX_SAVE_BYTES),
        ("invalid_clock_state", bad_clock, 1, DEFAULT_MAX_SAVE_BYTES),
        ("dangling_entity_ref", dangling_ref, 1, DEFAULT_MAX_SAVE_BYTES),
    ];

    for (label, archive, expected_ver, max_bytes) in cases {
        let res = try_load_into(&mut live_world, &archive, expected_ver, Some(TEST_RULES), None, max_bytes);
        assert!(res.is_err(), "adversarial case {label} must fail");
        assert_eq!(live_world.digest(), baseline_digest, "digest mutated after {label}");
        assert_eq!(live_world.clock, baseline_clock, "clock mutated after {label}");
        assert_eq!(live_world.rng.snapshot(), baseline_rng, "RNG mutated after {label}");
        assert_eq!(live_world.entities, baseline_entities, "entities mutated after {label}");
        assert_eq!(live_world.commands, baseline_commands, "commands mutated after {label}");
        assert_eq!(live_world.events, baseline_events, "events mutated after {label}");
    }

    // Confirm a genuinely valid archive still loads cleanly into live_world afterwards.
    try_load_into(&mut live_world, &valid_alt, 1, Some(TEST_RULES), None, DEFAULT_MAX_SAVE_BYTES)
        .expect("valid archive must load cleanly");
    assert_eq!(live_world.digest(), alternate_world.digest());
}

fn assert_no_leftover_temp_files(dir: &Path) {
    for entry in fs::read_dir(dir).expect("read temp dir") {
        let name = entry.expect("dir entry").file_name();
        let name_str = name.to_string_lossy();
        assert!(!name_str.contains(".simivo-tmp."), "unexpected leftover temp file in {}: {name_str}", dir.display());
    }
}

#[test]
fn atomic_file_write_preserves_existing_save_and_cleans_temp_files() {
    let dir = TempDirGuard::new("atomic");
    let save_path = dir.path().join("slot0.simsave");

    let meta_v1 = sample_meta(TEST_SCHEMA, 1, 10, 111);
    let payload_v1 = StrictManifestPayload {
        manifest_tag: "save-version-one".to_string(),
        depot_code: 101,
        checkpoints: vec![1, 2, 3],
        active_flag: true,
    };

    let receipt_v1 = save_to_file(&save_path, &meta_v1, &payload_v1).expect("atomic save v1");
    let bytes_v1 = read_save_file(&save_path, DEFAULT_MAX_SAVE_BYTES).expect("read v1 bytes");
    let loaded_v1 = load_from_file::<StrictManifestPayload>(
        &save_path,
        TEST_SCHEMA,
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect("load v1 from disk");

    assert_eq!(receipt_v1.bytes_written, bytes_v1.len());
    assert_eq!(receipt_v1.envelope_sha256, sha256_hex(&bytes_v1));
    assert_eq!(receipt_v1.payload_sha256, loaded_v1.header.payload_sha256);
    assert_eq!(receipt_v1.payload_sha256.len(), 64);
    assert_eq!(loaded_v1.payload, payload_v1);
    assert_no_leftover_temp_files(dir.path());

    // Enforce read_save_file upfront size cap.
    let size_err = read_save_file(&save_path, 4).expect_err("read_save_file must reject oversized file");
    assert_eq!(size_err, SaveError::FileTooLarge { limit: 4, actual: bytes_v1.len() });

    // Attempt atomic overwrite against an invalid target (an existing directory).
    let invalid_dir_target = dir.path().join("existing-directory");
    fs::create_dir(&invalid_dir_target).expect("create directory target");
    fs::write(invalid_dir_target.join("marker.txt"), b"keep").expect("write marker file");

    let meta_v2 = sample_meta(TEST_SCHEMA, 1, 20, 222);
    let payload_v2 = StrictManifestPayload {
        manifest_tag: "save-version-two".to_string(),
        depot_code: 202,
        checkpoints: vec![4, 5, 6, 7],
        active_flag: false,
    };

    let io_err = save_to_file(&invalid_dir_target, &meta_v2, &payload_v2)
        .expect_err("overwriting a directory path must return Io error");
    assert!(matches!(io_err, SaveError::Io { .. }), "expected SaveError::Io, got {io_err:?}");
    assert_no_leftover_temp_files(dir.path());

    // Original v1 save file remains intact and loads identically.
    let reloaded_v1 = load_from_file::<StrictManifestPayload>(
        &save_path,
        TEST_SCHEMA,
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect("v1 save must remain intact after failed write elsewhere");
    assert_eq!(reloaded_v1.payload, payload_v1);
    assert_eq!(reloaded_v1.header, loaded_v1.header);

    // Overwrite valid v1 cleanly with valid v2 via save_to_file and verify write_save_atomic receipt parity.
    let receipt_v2 = save_to_file(&save_path, &meta_v2, &payload_v2).expect("atomic overwrite with v2");
    let bytes_v2 = read_save_file(&save_path, DEFAULT_MAX_SAVE_BYTES).expect("read v2 bytes");
    let loaded_v2 = load_from_file::<StrictManifestPayload>(
        &save_path,
        TEST_SCHEMA,
        1,
        Some(TEST_RULES),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect("load v2 from disk");

    assert_eq!(receipt_v2.bytes_written, bytes_v2.len());
    assert_eq!(receipt_v2.envelope_sha256, sha256_hex(&bytes_v2));
    assert_eq!(receipt_v2.payload_sha256, loaded_v2.header.payload_sha256);
    assert_eq!(loaded_v2.payload, payload_v2);
    assert_ne!(receipt_v2.envelope_sha256, receipt_v1.envelope_sha256);
    assert_no_leftover_temp_files(dir.path());

    let raw_copy_path = dir.path().join("raw-copy.simsave");
    let raw_receipt = write_save_atomic(&raw_copy_path, &bytes_v2).expect("write_save_atomic raw copy");
    assert_eq!(raw_receipt.bytes_written, bytes_v2.len());
    assert_eq!(raw_receipt.envelope_sha256, sha256_hex(&bytes_v2));
    assert_no_leftover_temp_files(dir.path());
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct RelayRecordV1 {
    name: String,
    quota: u32,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct RelayRecordV3 {
    station_name: String,
    capacity_units: u64,
    tier: u32,
    migration_trail: Vec<u32>,
}

#[test]
fn sequential_schema_migration_v1_to_v3_and_error_cases() {
    let mut registry = MigrationRegistry::new();

    // Reject invalid migration step declarations.
    assert_eq!(
        registry.register_step(MIG_SCHEMA, 1, 3, Ok),
        Err(SaveError::InvalidMigrationStep { schema: MIG_SCHEMA.to_string(), from_version: 1, to_version: 3 })
    );
    assert_eq!(
        registry.register_step(MIG_SCHEMA, 0, 1, Ok),
        Err(SaveError::InvalidMigrationStep { schema: MIG_SCHEMA.to_string(), from_version: 0, to_version: 1 })
    );
    assert_eq!(
        registry.register_step(MIG_SCHEMA, 2, 2, Ok),
        Err(SaveError::InvalidMigrationStep { schema: MIG_SCHEMA.to_string(), from_version: 2, to_version: 2 })
    );
    assert_eq!(
        registry.register_step(MIG_SCHEMA, 3, 2, Ok),
        Err(SaveError::InvalidMigrationStep { schema: MIG_SCHEMA.to_string(), from_version: 3, to_version: 2 })
    );

    // Register valid v1 -> v2 step and reject duplicate registration.
    registry
        .register_step(MIG_SCHEMA, 1, 2, |mut value| {
            let obj = value.as_object_mut().ok_or_else(|| "v1 payload must be an object".to_string())?;
            let name = obj.remove("name").ok_or_else(|| "missing v1 name".to_string())?;
            let quota = obj.get("quota").and_then(Value::as_u64).ok_or_else(|| "missing v1 quota".to_string())?;
            let tier: u32 = if quota >= 10 { 2 } else { 1 };
            obj.insert("station_name".to_string(), name);
            obj.insert("tier".to_string(), json!(tier));
            obj.insert("migration_trail".to_string(), json!([1, 2]));
            Ok(value)
        })
        .expect("register v1 -> v2");
    assert!(registry.has_step(MIG_SCHEMA, 1));
    assert!(!registry.has_step(MIG_SCHEMA, 2));

    assert_eq!(
        registry.register_step(MIG_SCHEMA, 1, 2, Ok),
        Err(SaveError::DuplicateMigration { schema: MIG_SCHEMA.to_string(), from_version: 1 })
    );

    // Encode v1 payload and test missing intermediate step (v2 -> v3 not registered yet).
    let meta_v1 = sample_meta(MIG_SCHEMA, 1, 15, 404);
    let v1_payload = RelayRecordV1 { name: "dock-east".to_string(), quota: 12 };
    let v1_archive = encode_save(&meta_v1, &v1_payload).expect("encode v1 payload");

    let missing_err = decode_save::<RelayRecordV3>(
        &v1_archive,
        MIG_SCHEMA,
        3,
        Some(TEST_RULES),
        Some(&registry),
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("missing v2->v3 step must fail");
    match missing_err {
        SaveError::MigrationMissing { schema, from_version, target_version } => {
            assert_eq!(schema, MIG_SCHEMA);
            assert!(from_version == 2 || from_version == 1, "unexpected from_version {from_version}");
            assert_eq!(target_version, 3);
        }
        other => panic!("expected MigrationMissing, got {other:?}"),
    }

    let empty_registry = MigrationRegistry::new();
    let empty_missing = decode_save::<RelayRecordV3>(
        &v1_archive,
        MIG_SCHEMA,
        2,
        Some(TEST_RULES),
        Some(&empty_registry),
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("empty registry must return MigrationMissing");
    assert_eq!(
        empty_missing,
        SaveError::MigrationMissing { schema: MIG_SCHEMA.to_string(), from_version: 1, target_version: 2 }
    );

    // Register v2 -> v3 and verify sequential migration v1 -> v2 -> v3 produces exact v3 output.
    registry
        .register_step(MIG_SCHEMA, 2, 3, |mut value| {
            let obj = value.as_object_mut().ok_or_else(|| "v2 payload must be an object".to_string())?;
            let quota = obj.remove("quota").and_then(|v| v.as_u64()).ok_or_else(|| "missing v2 quota".to_string())?;
            obj.insert("capacity_units".to_string(), json!(quota * 100));
            let trail = obj
                .get_mut("migration_trail")
                .and_then(Value::as_array_mut)
                .ok_or_else(|| "missing migration_trail".to_string())?;
            trail.push(json!(3));
            Ok(value)
        })
        .expect("register v2 -> v3");
    assert!(registry.has_step(MIG_SCHEMA, 2));

    let loaded_v3 = decode_save::<RelayRecordV3>(
        &v1_archive,
        MIG_SCHEMA,
        3,
        Some(TEST_RULES),
        Some(&registry),
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect("v1 -> v3 sequential migration must succeed");
    assert_eq!(loaded_v3.migrated_from, Some(1));
    assert_eq!(
        loaded_v3.payload,
        RelayRecordV3 {
            station_name: "dock-east".to_string(),
            capacity_units: 1200,
            tier: 2,
            migration_trail: vec![1, 2, 3],
        }
    );

    // Native v3 archive requires no migration (`migrated_from == None`).
    let meta_v3 = sample_meta(MIG_SCHEMA, 3, 25, 405);
    let v3_archive = encode_save(&meta_v3, &loaded_v3.payload).expect("encode native v3");
    let native_v3 = decode_save::<RelayRecordV3>(
        &v3_archive,
        MIG_SCHEMA,
        3,
        Some(TEST_RULES),
        Some(&registry),
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect("native v3 decode");
    assert_eq!(native_v3.migrated_from, None);
    assert_eq!(native_v3.payload, loaded_v3.payload);

    // Failing migration closure returns SaveError::MigrationFailed with exact versions and detail.
    let mut failing_registry = MigrationRegistry::new();
    failing_registry.register_step(MIG_SCHEMA, 1, 2, Ok).expect("register pass-through v1->v2");
    failing_registry
        .register_step(MIG_SCHEMA, 2, 3, |_val| Err("incompatible quota encoding".to_string()))
        .expect("register failing v2->v3");

    let failed_err = decode_save::<RelayRecordV3>(
        &v1_archive,
        MIG_SCHEMA,
        3,
        Some(TEST_RULES),
        Some(&failing_registry),
        DEFAULT_MAX_SAVE_BYTES,
    )
    .expect_err("failing migration closure must return MigrationFailed");
    match failed_err {
        SaveError::MigrationFailed { schema, from_version, to_version, detail } => {
            assert_eq!(schema, MIG_SCHEMA);
            assert_eq!(from_version, 2);
            assert_eq!(to_version, 3);
            assert!(detail.contains("incompatible quota encoding"));
        }
        other => panic!("expected MigrationFailed, got {other:?}"),
    }
}

#[test]
fn entity_remap_bijection_dangling_rejection_and_atomic_checked() {
    let mut table = EntityRemapTable::new();
    assert!(table.is_empty());
    assert_eq!(table.len(), 0);

    table.insert(20, 200).expect("insert 20 -> 200");
    table.insert(5, 50).expect("insert 5 -> 50");
    table.insert(10, 100).expect("insert 10 -> 100");
    assert_eq!(table.len(), 3);
    assert!(table.contains_old(10));
    assert!(!table.contains_old(999));
    assert_eq!(table.iter().collect::<Vec<_>>(), vec![(5, 50), (10, 100), (20, 200)]);

    // Reject duplicate old ID without poisoning target 300.
    assert_eq!(table.insert(10, 300), Err(SaveError::DuplicateOldEntityId { old_id: 10 }));
    assert_eq!(EntityRemapTable::from_pairs([(1, 10), (1, 20)]), Err(SaveError::DuplicateOldEntityId { old_id: 1 }));
    table.insert(30, 300).expect("target 300 must remain available after duplicate-old rejection");

    // Reject duplicate target ID without leaking old_id 40 into forward map.
    assert_eq!(table.insert(40, 200), Err(SaveError::DuplicateNewEntityId { new_id: 200 }));
    assert!(!table.contains_old(40));
    assert_eq!(EntityRemapTable::from_pairs([(1, 10), (2, 10)]), Err(SaveError::DuplicateNewEntityId { new_id: 10 }));

    // Valid and dangling lookups across resolve / resolve_opt / resolve_slice.
    assert_eq!(table.resolve(10), Ok(100));
    assert_eq!(table.resolve(777), Err(SaveError::DanglingEntityRef { old_id: 777 }));
    assert_eq!(table.resolve_opt(None), Ok(None));
    assert_eq!(table.resolve_opt(Some(20)), Ok(Some(200)));
    assert_eq!(table.resolve_opt(Some(777)), Err(SaveError::DanglingEntityRef { old_id: 777 }));
    assert_eq!(table.resolve_slice(&[20, 5, 10]), Ok(vec![200, 50, 100]));
    assert_eq!(table.resolve_slice(&[20, 777, 10]), Err(SaveError::DanglingEntityRef { old_id: 777 }));

    // remap_checked on CommandQueueState leaves original completely untouched when one entry has a dangling ref.
    let mut bad_cmds = CommandQueueState::<DispatchCommand>::new(1, 16).expect("create command queue");
    bad_cmds
        .enqueue(10, 1, DispatchCommand { entity_id: 5, target_entity: Some(10), delta_x: 1, delta_y: 2 })
        .expect("enqueue valid cmd 1");
    bad_cmds
        .enqueue(12, 1, DispatchCommand { entity_id: 20, target_entity: Some(999), delta_x: 3, delta_y: 4 })
        .expect("enqueue dangling cmd 2");
    bad_cmds
        .enqueue(14, 1, DispatchCommand { entity_id: 10, target_entity: None, delta_x: 5, delta_y: 6 })
        .expect("enqueue valid cmd 3");

    let original_bad_cmds = bad_cmds.clone();
    assert_eq!(remap_checked(&bad_cmds, &table), Err(SaveError::DanglingEntityRef { old_id: 999 }));
    assert_eq!(bad_cmds, original_bad_cmds, "failed remap_checked must leave CommandQueueState untouched");

    // Clean CommandQueueState remaps atomically to exact new IDs.
    let mut good_cmds = CommandQueueState::<DispatchCommand>::new(1, 16).expect("create clean command queue");
    good_cmds
        .enqueue(10, 1, DispatchCommand { entity_id: 5, target_entity: Some(20), delta_x: 1, delta_y: 2 })
        .expect("enqueue clean cmd");
    let remapped_cmds = remap_checked(&good_cmds, &table).expect("valid command remap must succeed");
    assert_eq!(good_cmds.entries()[0].payload.entity_id, 5);
    assert_eq!(remapped_cmds.entries()[0].payload.entity_id, 50);
    assert_eq!(remapped_cmds.entries()[0].payload.target_entity, Some(200));

    // remap_checked on DelayedEventQueue leaves original untouched when one entry has a dangling ref.
    let mut bad_events = DelayedEventQueue::<DispatchEvent>::new(1, 16).expect("create event queue");
    bad_events
        .schedule(10, 20, 1, DispatchEvent { entity_id: 5, code: 1, cargo_delta: 2 })
        .expect("schedule valid ev 1");
    bad_events
        .schedule(15, 30, 1, DispatchEvent { entity_id: 888, code: 2, cargo_delta: 3 })
        .expect("schedule dangling ev 2");
    bad_events
        .schedule(20, 10, 1, DispatchEvent { entity_id: 30, code: 3, cargo_delta: 4 })
        .expect("schedule valid ev 3");

    let original_bad_events = bad_events.clone();
    assert_eq!(remap_checked(&bad_events, &table), Err(SaveError::DanglingEntityRef { old_id: 888 }));
    assert_eq!(bad_events, original_bad_events, "failed remap_checked must leave DelayedEventQueue untouched");

    // Clean DelayedEventQueue remaps atomically to exact new IDs.
    let mut good_events = DelayedEventQueue::<DispatchEvent>::new(1, 16).expect("create clean event queue");
    good_events
        .schedule(10, 20, 1, DispatchEvent { entity_id: 30, code: 7, cargo_delta: -2 })
        .expect("schedule clean ev");
    let remapped_events = remap_checked(&good_events, &table).expect("valid event remap must succeed");
    assert_eq!(good_events.entries()[0].payload.entity_id, 30);
    assert_eq!(remapped_events.entries()[0].payload.entity_id, 300);
}

#[test]
fn mid_run_snapshot_and_fresh_runtime_continuation_match_uninterrupted_bit_for_bit() {
    const SEED: u64 = 0x51A1_0B8E_2027_0001;
    const T_SNAP: u64 = 60;
    const T_END: u64 = 120;

    let dir = TempDirGuard::new("mid-run");
    let save_path = dir.path().join("midrun-t60.simsave");

    let mut uninterrupted = MockWorld::new(SEED, 1);

    // Schedule commands crossing T_snap = 60, including two commands sharing execute_tick = 75.
    let cmd_t25 = uninterrupted
        .commands
        .enqueue(25, 1, DispatchCommand { entity_id: 1, target_entity: Some(4), delta_x: 3, delta_y: 1 })
        .expect("enqueue t25");
    let cmd_t60 = uninterrupted
        .commands
        .enqueue(60, 1, DispatchCommand { entity_id: 2, target_entity: Some(1), delta_x: -2, delta_y: 4 })
        .expect("enqueue t60");
    let cmd_t61 = uninterrupted
        .commands
        .enqueue(61, 1, DispatchCommand { entity_id: 3, target_entity: Some(2), delta_x: 5, delta_y: -1 })
        .expect("enqueue t61");
    let cmd_t75_first = uninterrupted
        .commands
        .enqueue(75, 1, DispatchCommand { entity_id: 1, target_entity: Some(2), delta_x: 2, delta_y: 2 })
        .expect("enqueue t75 first");
    let cmd_t75_second = uninterrupted
        .commands
        .enqueue(75, 1, DispatchCommand { entity_id: 4, target_entity: None, delta_x: -4, delta_y: 7 })
        .expect("enqueue t75 second");
    let cmd_t115 = uninterrupted
        .commands
        .enqueue(115, 1, DispatchCommand { entity_id: 2, target_entity: Some(3), delta_x: 8, delta_y: -5 })
        .expect("enqueue t115");
    assert!(cmd_t25 < cmd_t60 && cmd_t60 < cmd_t61 && cmd_t61 < cmd_t75_first && cmd_t75_first < cmd_t75_second);
    assert!(cmd_t75_second < cmd_t115);

    // Schedule priority-ordered delayed events crossing T_snap = 60, including 4 sharing deliver_tick = 65.
    let ev_t61 = uninterrupted
        .events
        .schedule(61, 20, 1, DispatchEvent { entity_id: 1, code: 610, cargo_delta: 4 })
        .expect("schedule t61");
    let ev_t65_p10 = uninterrupted
        .events
        .schedule(65, 10, 1, DispatchEvent { entity_id: 1, code: 651, cargo_delta: 1 })
        .expect("schedule t65 p10");
    let ev_t65_p50_a = uninterrupted
        .events
        .schedule(65, 50, 1, DispatchEvent { entity_id: 2, code: 652, cargo_delta: 5 })
        .expect("schedule t65 p50 a");
    let ev_t65_p30 = uninterrupted
        .events
        .schedule(65, 30, 1, DispatchEvent { entity_id: 3, code: 653, cargo_delta: -2 })
        .expect("schedule t65 p30");
    let ev_t65_p50_b = uninterrupted
        .events
        .schedule(65, 50, 1, DispatchEvent { entity_id: 4, code: 654, cargo_delta: 3 })
        .expect("schedule t65 p50 b");
    let ev_t100 = uninterrupted
        .events
        .schedule(100, 15, 1, DispatchEvent { entity_id: 4, code: 1000, cargo_delta: -1 })
        .expect("schedule t100");
    let ev_t120 = uninterrupted
        .events
        .schedule(120, 99, 1, DispatchEvent { entity_id: 1, code: 1200, cargo_delta: 10 })
        .expect("schedule t120");
    assert!(ev_t61 < ev_t65_p10 && ev_t65_p10 < ev_t65_p50_a && ev_t65_p50_a < ev_t65_p30);
    assert!(ev_t65_p30 < ev_t65_p50_b && ev_t65_p50_b < ev_t100 && ev_t100 < ev_t120);

    // Run ticks 1..=60 in the uninterrupted runtime.
    for expected_tick in 1..=T_SNAP {
        assert_eq!(uninterrupted.clock.advance(STEP_NS, 4), Ok(1));
        let (tick, _, _) = uninterrupted.step_tick();
        assert_eq!(tick, expected_tick);
    }

    // Add a 5 ms sub-step accumulator remainder at T_snap = 60 to verify sub-step accumulator persistence.
    assert_eq!(uninterrupted.clock.advance(5_000_000, 4), Ok(0));
    assert_eq!(uninterrupted.clock.tick, T_SNAP);
    assert_eq!(uninterrupted.clock.accumulator_ns, 5_000_000);
    assert_eq!(uninterrupted.clock.sim_time_ns(), u128::from(T_SNAP) * u128::from(STEP_NS) + 5_000_000);
    let snap_digest_at_60 = uninterrupted.digest();

    // Persist snapshot to disk at T_snap = 60.
    let snap_meta = sample_meta(TEST_SCHEMA, 1, T_SNAP, SEED);
    let snapshot_payload = uninterrupted.snapshot();
    save_to_file(&save_path, &snap_meta, &snapshot_payload).expect("save mid-run snapshot at T_snap = 60");

    // Continue uninterrupted runtime from tick 61..=120.
    let mut uninterrupted_post = Vec::with_capacity((T_END - T_SNAP) as usize);
    assert_eq!(uninterrupted.clock.advance(15_000_000, 4), Ok(1));
    uninterrupted_post.push(uninterrupted.step_tick());
    for _ in (T_SNAP + 2)..=T_END {
        assert_eq!(uninterrupted.clock.advance(STEP_NS, 4), Ok(1));
        uninterrupted_post.push(uninterrupted.step_tick());
    }
    assert_eq!(uninterrupted.clock.tick, T_END);

    // Load snapshot into a brand-new runtime instance with ZERO pre-60 replay.
    let loaded =
        load_from_file::<MockWorldSnapshot>(&save_path, TEST_SCHEMA, 1, Some(TEST_RULES), None, DEFAULT_MAX_SAVE_BYTES)
            .expect("load mid-run snapshot from disk");
    assert_eq!(loaded.header.saved_tick, T_SNAP);
    assert_eq!(loaded.header.step_ns, STEP_NS);
    assert_eq!(loaded.header.seed, SEED);
    assert_eq!(loaded.migrated_from, None);

    let snap = loaded.payload;
    snap.clock.validate().expect("loaded clock valid");
    snap.commands.validate(T_SNAP).expect("loaded commands valid");
    snap.events.validate(T_SNAP).expect("loaded events valid");

    let mut fresh_entities = BTreeMap::new();
    for entity in snap.entities {
        fresh_entities.insert(entity.id, entity);
    }
    let mut resumed = MockWorld {
        manifest_tag: snap.manifest_tag,
        clock: snap.clock,
        rng: DeterministicRng::from_snapshot(snap.rng),
        commands: snap.commands,
        events: snap.events,
        entities: fresh_entities,
        emitted_count: snap.emitted_count,
    };
    assert_eq!(resumed.digest(), snap_digest_at_60, "restored digest at T_snap must match exactly");
    assert_eq!(resumed.clock.accumulator_ns, 5_000_000);

    // Continue fresh runtime directly across ticks 61..=120.
    let mut resumed_post = Vec::with_capacity((T_END - T_SNAP) as usize);
    assert_eq!(resumed.clock.advance(15_000_000, 4), Ok(1));
    resumed_post.push(resumed.step_tick());
    for _ in (T_SNAP + 2)..=T_END {
        assert_eq!(resumed.clock.advance(STEP_NS, 4), Ok(1));
        resumed_post.push(resumed.step_tick());
    }

    assert_eq!(resumed_post.len(), 60);
    assert_eq!(uninterrupted_post.len(), 60);

    for (expected, actual) in uninterrupted_post.iter().zip(resumed_post.iter()) {
        assert_eq!(actual.0, expected.0, "tick number diverged");
        assert_eq!(actual.1, expected.1, "tick {} digest diverged", expected.0);
        assert_eq!(actual.2, expected.2, "tick {} emitted events diverged", expected.0);
        for rec in &actual.2 {
            assert_eq!(rec.tick, actual.0);
            assert!(rec.kind == 1 || rec.kind == 2);
            assert!(rec.entity_id >= 1);
            assert_ne!(rec.value, i32::MIN);
        }
    }

    // Verify exact priority + seq tie-breaking at tick 65 and command FIFO order at tick 75.
    let tick_65_emitted = &resumed_post[(65 - T_SNAP - 1) as usize].2;
    let tick_65_order: Vec<(u16, u64)> = tick_65_emitted.iter().map(|r| (r.priority, r.seq)).collect();
    assert_eq!(tick_65_order, vec![(50, ev_t65_p50_a), (50, ev_t65_p50_b), (30, ev_t65_p30), (10, ev_t65_p10)]);

    let tick_75_emitted = &resumed_post[(75 - T_SNAP - 1) as usize].2;
    let tick_75_seqs: Vec<u64> = tick_75_emitted.iter().map(|r| r.seq).collect();
    assert_eq!(tick_75_seqs, vec![cmd_t75_first, cmd_t75_second]);

    // Verify reset_for_generation drops stale queued commands/events and rejects subsequent old-generation pushes.
    resumed
        .commands
        .enqueue(130, 1, DispatchCommand { entity_id: 1, target_entity: None, delta_x: 1, delta_y: 0 })
        .expect("enqueue pre-reset cmd 1");
    resumed
        .commands
        .enqueue(140, 1, DispatchCommand { entity_id: 2, target_entity: None, delta_x: 0, delta_y: 1 })
        .expect("enqueue pre-reset cmd 2");
    resumed
        .events
        .schedule(135, 10, 1, DispatchEvent { entity_id: 1, code: 1350, cargo_delta: 1 })
        .expect("schedule pre-reset ev 1");
    resumed
        .events
        .schedule(145, 20, 1, DispatchEvent { entity_id: 2, code: 1450, cargo_delta: 2 })
        .expect("schedule pre-reset ev 2");

    assert_eq!(resumed.commands.reset_for_generation(2), Ok(2));
    assert!(resumed.commands.is_empty());
    assert_eq!(resumed.commands.world_generation(), 2);

    assert_eq!(resumed.events.reset_for_generation(2), Ok(2));
    assert!(resumed.events.is_empty());
    assert_eq!(resumed.events.world_generation(), 2);

    assert!(resumed.commands.reset_for_generation(2).is_err(), "non-increasing command generation must fail");
    assert!(resumed.events.reset_for_generation(1).is_err(), "older event generation must fail");

    assert_eq!(
        resumed.commands.enqueue(150, 1, DispatchCommand { entity_id: 1, target_entity: None, delta_x: 1, delta_y: 1 }),
        Err(SaveError::StaleGeneration { expected: 2, found: 1 })
    );
    assert_eq!(
        resumed.events.schedule(150, 10, 1, DispatchEvent { entity_id: 1, code: 1500, cargo_delta: 1 }),
        Err(SaveError::StaleGeneration { expected: 2, found: 1 })
    );

    let live_cmd_seq = resumed
        .commands
        .enqueue(150, 2, DispatchCommand { entity_id: 1, target_entity: None, delta_x: 2, delta_y: 3 })
        .expect("new generation command accepted");
    let live_ev_seq = resumed
        .events
        .schedule(150, 10, 2, DispatchEvent { entity_id: 1, code: 1501, cargo_delta: 4 })
        .expect("new generation event accepted");
    assert_eq!(resumed.commands.drain_due(150).into_iter().map(|c| c.seq).collect::<Vec<_>>(), vec![live_cmd_seq]);
    assert_eq!(resumed.events.drain_due(150).into_iter().map(|e| e.seq).collect::<Vec<_>>(), vec![live_ev_seq]);
}
