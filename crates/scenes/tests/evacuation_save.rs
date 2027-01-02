//! Integration tests for Evacuation mid-run save/load parity, corrupt-archive
//! isolation, and `simivo-scene` lifecycle hosting (`EvacuationSceneHost`).

use serde_json::json;
use simivo_save::{
    SAVE_ENVELOPE_VERSION, SAVE_MAGIC, SaveError, SaveHeader, SaveMeta, encode_save, sha256_bytes, sha256_hex,
};
use simivo_scene::{SceneError, SceneEventKind};
use simivo_scenes::{
    Actor, Command, EVACUATION_COMPACT_SCENE_ID, EVACUATION_RULES_VERSION, EVACUATION_SAVE_SCHEMA,
    EVACUATION_SAVE_SCHEMA_VERSION, EVACUATION_SCENE_ID, EVACUATION_STEP_NS, EvacuationHostError, EvacuationSceneHost,
    FrameStamp, Metrics, Motion, Scenario, Simulation,
};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

const EVAC_STANDARD: Scenario = Scenario::Evacuation { civilians: 48, rescuers: 12 };
const TARGET_TICKS: u64 = 200;
const AFTERSHOCK_TICK: u64 = 90;
const SNAP_PRE_AFTERSHOCK: u64 = 60;
const SNAP_POST_AFTERSHOCK: u64 = 120;

static TEST_DIR_SEQ: AtomicU64 = AtomicU64::new(0);

struct TestDir {
    path: PathBuf,
}

impl TestDir {
    fn new(label: &str) -> Self {
        let seq = TEST_DIR_SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!("simivo-evac-save-test-{}-{seq}-{label}", std::process::id()));
        fs::create_dir_all(&path).expect("create temp test dir");
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

struct FullSnapshot {
    metrics: Metrics,
    stamp: FrameStamp,
    selection_hash: u64,
    actors: Vec<Actor>,
    motion: Vec<Motion>,
    field: Vec<u8>,
}

impl FullSnapshot {
    fn capture(sim: &Simulation) -> Self {
        Self {
            metrics: sim.metrics(),
            stamp: sim.frame_stamp(),
            selection_hash: sim.selection_hash(),
            actors: sim.actors().to_vec(),
            motion: sim.motion().to_vec(),
            field: sim.evacuation_field().to_vec(),
        }
    }

    fn assert_bit_exact(&self, sim: &Simulation, context: &str) {
        assert_eq!(sim.metrics(), self.metrics, "{context}: metrics mismatch");
        assert_eq!(sim.metrics().state_hash, self.metrics.state_hash, "{context}: state_hash mismatch");
        assert_eq!(sim.frame_stamp(), self.stamp, "{context}: frame_stamp mismatch");
        assert_eq!(sim.selection_hash(), self.selection_hash, "{context}: selection_hash mismatch");
        assert_eq!(sim.evacuation_field(), self.field.as_slice(), "{context}: evacuation_field mismatch");
        assert_eq!(sim.actors().len(), self.actors.len(), "{context}: actor count mismatch");
        for (idx, (actual, expected)) in sim.actors().iter().zip(&self.actors).enumerate() {
            assert_eq!(
                (
                    actual.id,
                    actual.generation,
                    actual.pos[0].to_bits(),
                    actual.pos[1].to_bits(),
                    actual.team,
                    actual.hp,
                    actual.visible,
                    actual.selected,
                    actual.vehicle,
                ),
                (
                    expected.id,
                    expected.generation,
                    expected.pos[0].to_bits(),
                    expected.pos[1].to_bits(),
                    expected.team,
                    expected.hp,
                    expected.visible,
                    expected.selected,
                    expected.vehicle,
                ),
                "{context}: actor {idx} mismatch"
            );
        }
        assert_eq!(sim.motion().len(), self.motion.len(), "{context}: motion count mismatch");
        for (idx, (actual, expected)) in sim.motion().iter().zip(&self.motion).enumerate() {
            assert_eq!(
                (actual.previous[0].to_bits(), actual.previous[1].to_bits(), actual.continuous),
                (expected.previous[0].to_bits(), expected.previous[1].to_bits(), expected.continuous),
                "{context}: motion {idx} mismatch"
            );
        }
    }
}

fn apply_standard_script(sim: &mut Simulation, tick: u64) {
    let all = Command::Select { a: [0.0, 0.0], b: [sim.extent(), sim.extent()] };
    if tick == 30 {
        sim.apply(all).expect("select all at tick 30");
        sim.apply(Command::Move { to: [1024.0, 1024.0] }).expect("move at tick 30");
    }
    if tick == AFTERSHOCK_TICK {
        sim.apply(Command::Jam(true)).expect("aftershock at tick 90");
    }
    if tick == 140 {
        sim.apply(all).expect("select all at tick 140");
        sim.apply(Command::Move { to: [1024.0, 512.0] }).expect("move at tick 140");
    }
}

fn pack_signed_envelope(header_bytes: &[u8], payload_bytes: &[u8]) -> Vec<u8> {
    let header_len = u32::try_from(header_bytes.len()).expect("header fits in u32");
    let mut out = Vec::new();
    out.extend_from_slice(SAVE_MAGIC);
    out.extend_from_slice(&SAVE_ENVELOPE_VERSION.to_le_bytes());
    out.extend_from_slice(&header_len.to_le_bytes());
    out.extend_from_slice(header_bytes);
    out.extend_from_slice(payload_bytes);
    let env_hash = sha256_bytes(&out);
    out.extend_from_slice(&env_hash);
    out
}

#[test]
fn evacuation_mid_run_save_pre_and_post_aftershock_match_uninterrupted_bit_for_bit() {
    let dir = TestDir::new("mid-run-parity");
    let save_pre = dir.path().join("evac-pre-aftershock-t60.simsave");
    let save_post = dir.path().join("evac-post-aftershock-t120.simsave");

    let mut uninterrupted = Simulation::new(EVAC_STANDARD).expect("create evacuation");
    let mut timeline: Vec<FullSnapshot> = Vec::with_capacity(TARGET_TICKS as usize + 1);
    timeline.push(FullSnapshot::capture(&uninterrupted));

    for tick in 1..=TARGET_TICKS {
        apply_standard_script(&mut uninterrupted, tick);
        uninterrupted.step();
        assert_ne!(uninterrupted.metrics().state_hash, 0, "tick {tick} zero hash");
        timeline.push(FullSnapshot::capture(&uninterrupted));

        if tick == SNAP_PRE_AFTERSHOCK {
            let receipt = uninterrupted.save_evacuation_to_file(&save_pre).expect("save tick 60");
            assert!(receipt.bytes_written > 0);
        } else if tick == SNAP_POST_AFTERSHOCK {
            let receipt = uninterrupted.save_evacuation_to_file(&save_post).expect("save tick 120");
            assert!(receipt.bytes_written > 0);
        }
    }

    // Sanity-check that real evacuation gameplay occurred across both halves.
    assert!(!timeline[SNAP_PRE_AFTERSHOCK as usize].metrics.jam, "tick 60 must be pre-aftershock");
    assert!(timeline[SNAP_POST_AFTERSHOCK as usize].metrics.jam, "tick 120 must be post-aftershock");
    assert!(timeline[TARGET_TICKS as usize].metrics.arrived > 0, "expected evacuations by tick 200");
    assert!(timeline[TARGET_TICKS as usize].metrics.engaged[1] > 0, "expected debris cleared by tick 200");

    // Boot a brand-new Simulation directly from each checkpoint (ZERO replay of 0..T_snap).
    for (snap_tick, save_path, label) in
        [(SNAP_PRE_AFTERSHOCK, &save_pre, "pre-aftershock"), (SNAP_POST_AFTERSHOCK, &save_post, "post-aftershock")]
    {
        let (mut resumed, header) =
            Simulation::from_evacuation_save_file(save_path).expect("boot directly from save file");
        assert_eq!(header.schema_id, EVACUATION_SAVE_SCHEMA);
        assert_eq!(header.schema_version, EVACUATION_SAVE_SCHEMA_VERSION);
        assert_eq!(header.rules_version, EVACUATION_RULES_VERSION);
        assert_eq!(header.scene_id, EVACUATION_SCENE_ID);
        assert_eq!(header.saved_tick, snap_tick);
        assert_eq!(header.step_ns, EVACUATION_STEP_NS);
        assert_eq!(header.world_generation, 1);

        timeline[snap_tick as usize].assert_bit_exact(&resumed, &format!("{label} immediate post-load t={snap_tick}"));

        for tick in (snap_tick + 1)..=TARGET_TICKS {
            apply_standard_script(&mut resumed, tick);
            resumed.step();
            timeline[tick as usize].assert_bit_exact(&resumed, &format!("{label} resumed tick={tick}"));
        }
    }

    // Also verify in-place atomic `load_evacuation_from_file` on an already-live Simulation.
    let mut inplace = Simulation::new(Scenario::Evacuation { civilians: 16, rescuers: 4 }).expect("different pop");
    for _ in 0..10 {
        inplace.step();
    }
    let inplace_header = inplace.load_evacuation_from_file(&save_post).expect("in-place restore");
    assert_eq!(inplace_header.saved_tick, SNAP_POST_AFTERSHOCK);
    timeline[SNAP_POST_AFTERSHOCK as usize].assert_bit_exact(&inplace, "in-place immediate t=120");
    for tick in (SNAP_POST_AFTERSHOCK + 1)..=TARGET_TICKS {
        apply_standard_script(&mut inplace, tick);
        inplace.step();
        timeline[tick as usize].assert_bit_exact(&inplace, &format!("in-place tick={tick}"));
    }
}

#[test]
fn evacuation_corrupt_saves_never_pollute_live_simulation() {
    let mut sim = Simulation::new(EVAC_STANDARD).expect("create live evacuation");
    let mut control = Simulation::new(EVAC_STANDARD).expect("create control evacuation");
    for tick in 1..=50_u64 {
        if tick == 30 {
            let all = Command::Select { a: [0.0, 0.0], b: [sim.extent(), sim.extent()] };
            sim.apply(all).expect("select live");
            sim.apply(Command::Move { to: [1024.0, 1024.0] }).expect("move live");
            control.apply(all).expect("select control");
            control.apply(Command::Move { to: [1024.0, 1024.0] }).expect("move control");
        }
        sim.step();
        control.step();
    }

    let valid_bytes = sim.save_evacuation_bytes().expect("encode valid evacuation save");
    let before = FullSnapshot::capture(&sim);

    let base_meta = SaveMeta {
        schema_id: EVACUATION_SAVE_SCHEMA.to_string(),
        schema_version: EVACUATION_SAVE_SCHEMA_VERSION,
        rules_version: EVACUATION_RULES_VERSION.to_string(),
        scene_id: EVACUATION_SCENE_ID.to_string(),
        world_generation: 1,
        saved_tick: 50,
        step_ns: EVACUATION_STEP_NS,
        seed: 0,
    };

    // 1. Wrong magic header.
    let mut wrong_magic = valid_bytes.clone();
    wrong_magic[0] = b'X';
    assert!(matches!(sim.load_evacuation_bytes(&wrong_magic), Err(SaveError::InvalidMagic { .. })));
    before.assert_bit_exact(&sim, "after wrong magic");

    // 2. Wrong rules_version (valid checksum envelope).
    let wrong_rules = encode_save(
        &SaveMeta { rules_version: "evacuation-r8-wrong".to_string(), ..base_meta.clone() },
        &json!({ "stub": true }),
    )
    .expect("encode wrong rules");
    assert!(matches!(sim.load_evacuation_bytes(&wrong_rules), Err(SaveError::RulesVersionMismatch { .. })));
    before.assert_bit_exact(&sim, "after wrong rules_version");

    // 3. Future schema_version (valid checksum envelope).
    let future_schema = encode_save(
        &SaveMeta { schema_version: EVACUATION_SAVE_SCHEMA_VERSION + 1, ..base_meta.clone() },
        &json!({ "stub": true }),
    )
    .expect("encode future schema");
    assert!(matches!(sim.load_evacuation_bytes(&future_schema), Err(SaveError::UnsupportedSchemaVersion { .. })));
    before.assert_bit_exact(&sim, "after future schema_version");

    // 4. Mid-body bit flip.
    let mut mid_flip = valid_bytes.clone();
    let mid = mid_flip.len() / 2;
    mid_flip[mid] ^= 0x01;
    assert!(matches!(sim.load_evacuation_bytes(&mid_flip), Err(SaveError::EnvelopeChecksumMismatch { .. })));
    before.assert_bit_exact(&sim, "after mid-body flip");

    // 5. Truncated bytes (short header and missing 1 checksum byte).
    assert!(matches!(sim.load_evacuation_bytes(&valid_bytes[..10]), Err(SaveError::Truncated(_))));
    before.assert_bit_exact(&sim, "after short truncation");
    assert!(matches!(sim.load_evacuation_bytes(&valid_bytes[..valid_bytes.len() - 1]), Err(SaveError::Truncated(_))));
    before.assert_bit_exact(&sim, "after 1-byte truncation");

    // 6. Trailing bytes.
    let mut trailing = valid_bytes.clone();
    trailing.extend_from_slice(&[0xde, 0xad]);
    assert_eq!(sim.load_evacuation_bytes(&trailing), Err(SaveError::TrailingBytes { extra: 2 }));
    before.assert_bit_exact(&sim, "after trailing bytes");

    // 7. Signed envelope carrying a JSON `null` root payload.
    let null_payload = b"null";
    let null_header = SaveHeader {
        magic: String::from_utf8_lossy(SAVE_MAGIC).into_owned(),
        envelope_version: SAVE_ENVELOPE_VERSION,
        schema_id: EVACUATION_SAVE_SCHEMA.to_string(),
        schema_version: EVACUATION_SAVE_SCHEMA_VERSION,
        rules_version: EVACUATION_RULES_VERSION.to_string(),
        scene_id: EVACUATION_SCENE_ID.to_string(),
        world_generation: 1,
        saved_tick: 50,
        step_ns: EVACUATION_STEP_NS,
        seed: 0,
        payload_bytes: null_payload.len(),
        payload_sha256: sha256_hex(null_payload),
    };
    let signed_null =
        pack_signed_envelope(&serde_json::to_vec(&null_header).expect("serialize null header"), null_payload);
    assert!(matches!(sim.load_evacuation_bytes(&signed_null), Err(SaveError::JsonDecode { stage: "payload", .. })));
    before.assert_bit_exact(&sim, "after null payload");

    // 8. Signed envelope with unknown/malformed typed payload object.
    let bad_typed = encode_save(&base_meta, &json!({ "unexpected_field": 123 })).expect("encode unknown field");
    assert!(matches!(sim.load_evacuation_bytes(&bad_typed), Err(SaveError::JsonDecode { stage: "typed payload", .. })));
    before.assert_bit_exact(&sim, "after unknown typed payload");

    // Non-evacuation simulations cleanly refuse evacuation save export.
    let sandbox = Simulation::new(Scenario::Sandbox { units: 16 }).expect("sandbox");
    assert_eq!(sandbox.save_evacuation_bytes(), Err(SaveError::InvalidMeta("active scenario is not evacuation")));

    // Subsequent stepping matches the untouched control twin bit-for-bit.
    for tick in 51..=70_u64 {
        sim.step();
        control.step();
        FullSnapshot::capture(&control).assert_bit_exact(&sim, &format!("post-rejection tick={tick}"));
    }
}

#[test]
fn evacuation_scene_host_lifecycle_restore_and_stale_command_isolation() {
    let dir = TestDir::new("scene-host");
    let compact_save = dir.path().join("compact-t30.simsave");
    let corrupt_save = dir.path().join("corrupt.simsave");
    fs::write(&corrupt_save, b"NOT-A-VALID-SIMIVO-SAVE").expect("write corrupt file");

    let mut host = EvacuationSceneHost::new();
    assert!(host.active_handle().is_none());
    assert!(host.active_simulation().is_none());

    // 1. Load primary evacuation scene (48/12) at generation 1.
    let h1 = host.load(EVACUATION_SCENE_ID).expect("load evacuation");
    assert_eq!(h1.id.as_str(), EVACUATION_SCENE_ID);
    assert_eq!(h1.generation.raw(), 1);
    assert_eq!(host.active_handle(), Some(&h1));
    assert_eq!(host.active_simulation().expect("active sim").actors().len(), 60);

    host.enqueue_command(&h1, Command::Select { a: [0.0, 0.0], b: [2048.0, 2048.0] }).expect("enqueue select h1");
    host.enqueue_command(&h1, Command::Move { to: [1024.0, 1024.0] }).expect("enqueue move h1");
    assert_eq!(host.pending_commands(), 2);
    assert_eq!(host.step().expect("step h1 with queued cmds"), 2);
    assert_eq!(host.pending_commands(), 0);
    for _ in 0..19 {
        assert_eq!(host.step().expect("step h1"), 0);
    }
    assert_eq!(host.active_simulation().expect("sim h1").metrics().tick, 20);

    // Enqueue a command under h1 right before switching; it must be discarded with zero leak!
    host.enqueue_command(&h1, Command::Jam(true)).expect("enqueue pre-switch jam");
    assert_eq!(host.pending_commands(), 1);

    // 2. Switch atomically to evacuation-compact (24/6) at generation 2.
    let h2 = host.switch_to(EVACUATION_COMPACT_SCENE_ID).expect("switch to compact");
    assert_eq!(h2.id.as_str(), EVACUATION_COMPACT_SCENE_ID);
    assert_eq!(h2.generation.raw(), 2);
    assert_eq!(host.active_simulation().expect("compact sim").actors().len(), 30);
    assert_eq!(host.pending_commands(), 0, "pre-switch pending command must be dropped");
    assert_eq!(host.discarded_stale_commands(), 1);

    // Paired hooks: new scene enters before prior scene exits and unloads.
    let hooks_after_switch: Vec<(&str, &str, u64)> =
        host.hook_log().iter().map(|r| (r.hook, r.scene_id.as_str(), r.generation.raw())).collect();
    assert_eq!(
        hooks_after_switch,
        vec![
            ("on_enter", EVACUATION_SCENE_ID, 1),
            ("on_enter", EVACUATION_COMPACT_SCENE_ID, 2),
            ("on_exit", EVACUATION_SCENE_ID, 1),
            ("on_unload", EVACUATION_SCENE_ID, 1),
        ]
    );

    // Stale h1 commands are rejected after switch without touching h2.
    assert!(matches!(
        host.enqueue_command(&h1, Command::Jam(true)),
        Err(EvacuationHostError::Scene(SceneError::StaleSceneHandle { .. }))
    ));
    assert_eq!(host.discarded_stale_commands(), 2);

    // Step compact scene to tick 30 (with valid h2 order at tick 10) and save.
    for tick in 1..=30_u64 {
        if tick == 10 {
            host.enqueue_command(&h2, Command::Select { a: [0.0, 0.0], b: [2048.0, 2048.0] })
                .expect("enqueue compact select");
            host.enqueue_command(&h2, Command::Move { to: [900.0, 900.0] }).expect("enqueue compact move");
        }
        host.step().expect("step compact");
    }
    assert!(!host.active_simulation().expect("compact sim").metrics().jam, "stale jam leaked into compact");
    let receipt = host.save_to_file(&compact_save).expect("save compact scene");
    assert!(receipt.bytes_written > 0);

    // 3. Reload compact into generation 3 and verify h2 is stale.
    let h3 = host.reload().expect("reload compact");
    assert_eq!(h3.id.as_str(), EVACUATION_COMPACT_SCENE_ID);
    assert_eq!(h3.generation.raw(), 3);
    assert_eq!(host.active_simulation().expect("reloaded sim").metrics().tick, 0);
    assert!(matches!(
        host.enqueue_command(&h2, Command::Clear),
        Err(EvacuationHostError::Scene(SceneError::StaleSceneHandle { .. }))
    ));

    // 4. Switch back to full evacuation (gen 4), advance 15 ticks, enqueue a pending command,
    //    and confirm a corrupt restore leaves the active scene + pending queue completely intact.
    let h4 = host.switch_to(EVACUATION_SCENE_ID).expect("switch back to evacuation");
    assert_eq!(h4.generation.raw(), 4);
    for _ in 0..15 {
        host.step().expect("step h4");
    }
    host.enqueue_command(&h4, Command::Jam(true)).expect("enqueue pending h4 jam");
    let before_corrupt = FullSnapshot::capture(host.active_simulation().expect("sim h4"));
    let hooks_len_before = host.hook_log().len();
    let events_len_before = host.events().len();

    assert!(matches!(host.restore_from_file(&corrupt_save), Err(EvacuationHostError::Save(_))));
    assert_eq!(host.active_handle(), Some(&h4));
    assert_eq!(host.pending_commands(), 1, "failed restore must not drop live queued commands");
    assert_eq!(host.hook_log().len(), hooks_len_before, "failed restore must not invoke lifecycle hooks");
    assert_eq!(host.events().len(), events_len_before, "failed restore must not emit lifecycle events");
    before_corrupt.assert_bit_exact(host.active_simulation().expect("sim h4 intact"), "after corrupt host restore");

    // 5. Restore compact_save: strictly monotonic SceneGeneration jump (4 -> 5), discards h4's
    //    pending Jam(true), rejects h4, records RestoredFromSave, and continues bit-for-bit identically!
    let discarded_before_restore = host.discarded_stale_commands();
    let (h5, restored_header) = host.restore_from_file(&compact_save).expect("restore compact save");
    assert_eq!(h5.id.as_str(), EVACUATION_COMPACT_SCENE_ID);
    assert_eq!(restored_header.scene_id, EVACUATION_COMPACT_SCENE_ID);
    assert_eq!(restored_header.saved_tick, 30);
    assert!(h5.generation.raw() > h4.generation.raw(), "generation must strictly advance on restore");
    assert!(h5.generation.raw() > restored_header.world_generation, "restored scene generation must exceed saved gen");
    assert_eq!(h5.generation.raw(), 5);
    assert_eq!(host.pending_commands(), 0, "restore must drop pre-restore queued commands");
    assert_eq!(host.discarded_stale_commands(), discarded_before_restore + 1);
    assert!(matches!(
        host.enqueue_command(&h4, Command::Jam(true)),
        Err(EvacuationHostError::Scene(SceneError::StaleSceneHandle { .. }))
    ));
    assert!(
        host.events().iter().any(|ev| ev.kind == SceneEventKind::RestoredFromSave && ev.generation == h5.generation),
        "missing RestoredFromSave event"
    );

    // Compare 20 continued ticks inside EvacuationSceneHost against a fresh Simulation loaded from disk.
    let (mut fresh, _) = Simulation::from_evacuation_save_file(&compact_save).expect("fresh compact load");
    for tick in 31..=50_u64 {
        host.step().expect("step restored host");
        fresh.step();
        assert!(!host.active_simulation().expect("restored sim").metrics().jam, "stale jam leaked on tick {tick}");
        FullSnapshot::capture(&fresh).assert_bit_exact(
            host.active_simulation().expect("restored sim"),
            &format!("host restored vs fresh tick={tick}"),
        );
    }

    // 6. Unload cleanly and confirm every on_enter has a matching on_exit + on_unload.
    host.unload().expect("unload final scene");
    assert!(host.active_handle().is_none());
    let enters = host.hook_log().iter().filter(|r| r.hook == "on_enter").count();
    let exits = host.hook_log().iter().filter(|r| r.hook == "on_exit").count();
    let unloads = host.hook_log().iter().filter(|r| r.hook == "on_unload").count();
    assert_eq!(enters, 5);
    assert_eq!(exits, 5);
    assert_eq!(unloads, 5);
}
