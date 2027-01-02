//! Round 8 independent black-box and adversarial verification suite for `simivo-scene`,
//! `simivo-save`, and `#[cfg(feature = "bevy")] simivo::bevy::scene_save`.
//!
//! Uses only the frozen public API contract (`simivo_scene::*`, `simivo_save::*`,
//! `simivo::scene::*`, `simivo::save::*`, and under `#[cfg(feature = "bevy")]`
//! `simivo::bevy::*`) with zero internal module access, zero wall-clock reads,
//! and zero game-private dependencies.

#![forbid(unsafe_code)]

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use simivo_save::{
    CommandQueueState, DEFAULT_MAX_SAVE_BYTES, DelayedEventQueue, DeterministicRng, EntityRemapTable,
    MigrationRegistry, QueuedCommand, RemapEntities, RngState, SAVE_API_VERSION, SAVE_ENVELOPE_VERSION, SAVE_MAGIC,
    SaveError, SaveMeta, SimClockState, decode_save, decode_save_raw, encode_save, load_from_file, read_save_file,
    remap_checked, save_to_file, sha256_bytes, sha256_hex, write_save_atomic,
};
use simivo_scene::{
    EntityGen, EntitySlot, HandleTable, MAX_SCENE_ID_LEN, SCENE_API_VERSION, SceneDescriptor, SceneError,
    SceneEventKind, SceneGeneration, SceneHandle, SceneId, SceneInstance, SceneLifecycleState, SceneManager,
    SceneQueue, SceneRegistry, SceneTransitionKind, ScopedHandle,
};

// ============================================================================
// Shared Black-Box Helpers
// ============================================================================

const FIXED_STEP_NS: u64 = 20_000_000;
const UNIFIED_SEED: u64 = 1_380_930_894;

fn scene_id(raw: &str) -> SceneId {
    SceneId::new(raw).expect("valid test scene id")
}

fn descriptor(id: &str, schema_id: &str, schema_version: u32, supports_save: bool) -> SceneDescriptor {
    SceneDescriptor {
        id: scene_id(id),
        title: format!("Scene {id}"),
        schema_id: schema_id.to_string(),
        schema_version,
        supports_save,
    }
}

fn base_meta(schema_id: &str, schema_version: u32, rules_version: &str, scene_id: &str) -> SaveMeta {
    SaveMeta {
        schema_id: schema_id.to_string(),
        schema_version,
        rules_version: rules_version.to_string(),
        scene_id: scene_id.to_string(),
        world_generation: 1,
        saved_tick: 42,
        step_ns: FIXED_STEP_NS,
        seed: UNIFIED_SEED,
    }
}

fn build_raw_envelope(magic: &[u8; 16], envelope_version: u32, header_json: &[u8], payload_bytes: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(24 + header_json.len() + payload_bytes.len() + 32);
    out.extend_from_slice(magic);
    out.extend_from_slice(&envelope_version.to_le_bytes());
    out.extend_from_slice(&(header_json.len() as u32).to_le_bytes());
    out.extend_from_slice(header_json);
    out.extend_from_slice(payload_bytes);
    let digest = sha256_bytes(&out);
    out.extend_from_slice(&digest);
    out
}

#[allow(clippy::too_many_arguments)]
fn format_header_json(
    magic: &str,
    envelope_version: u32,
    schema_id: &str,
    schema_version: u32,
    rules_version: &str,
    scene: &str,
    world_generation: u64,
    saved_tick: u64,
    step_ns: u64,
    seed: u64,
    payload_bytes: usize,
    payload_sha256: &str,
    extra_json_field: Option<&str>,
) -> String {
    let extra = extra_json_field.map_or_else(String::new, |f| format!(",{f}"));
    format!(
        "{{\"magic\":\"{magic}\",\"envelope_version\":{envelope_version},\"schema_id\":\"{schema_id}\",\"schema_version\":{schema_version},\"rules_version\":\"{rules_version}\",\"scene_id\":\"{scene}\",\"world_generation\":{world_generation},\"saved_tick\":{saved_tick},\"step_ns\":{step_ns},\"seed\":{seed},\"payload_bytes\":{payload_bytes},\"payload_sha256\":\"{payload_sha256}\"{extra}}}"
    )
}

fn fnv1a_init() -> u64 {
    0xcbf2_9ce4_8422_2325
}

fn fnv1a_mix_u64(hash: &mut u64, value: u64) {
    for byte in value.to_le_bytes() {
        *hash ^= u64::from(byte);
        *hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
}

fn fnv1a_mix_i64(hash: &mut u64, value: i64) {
    fnv1a_mix_u64(hash, value as u64);
}

fn fnv1a_mix_i32(hash: &mut u64, value: i32) {
    fnv1a_mix_u64(hash, u64::from(value as u32));
}

struct TempTestDir {
    path: PathBuf,
}

impl TempTestDir {
    fn new(label: &str) -> Self {
        static NEXT_ID: AtomicU64 = AtomicU64::new(1);
        let seq = NEXT_ID.fetch_add(1, Ordering::Relaxed);
        let pid = std::process::id();
        let path = std::env::temp_dir().join(format!("simivo_r8_scene_save_{pid}_{seq}_{label}"));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("create temp test directory");
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }

    fn file_names(&self) -> Vec<String> {
        let mut names = Vec::new();
        for entry in fs::read_dir(&self.path).expect("read temp test directory") {
            let entry = entry.expect("directory entry");
            names.push(entry.file_name().to_string_lossy().into_owned());
        }
        names.sort();
        names
    }
}

impl Drop for TempTestDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

#[derive(Clone, Debug)]
struct TraceScene {
    tag: String,
    counter: u64,
    fail_enter: bool,
}

impl TraceScene {
    fn new(tag: impl Into<String>, counter: u64, fail_enter: bool) -> Self {
        Self { tag: tag.into(), counter, fail_enter }
    }
}

impl SceneInstance<Vec<String>> for TraceScene {
    fn on_enter(&mut self, ctx: &mut Vec<String>, handle: &SceneHandle) -> Result<(), String> {
        ctx.push(format!("enter:{}:{}:{}", self.tag, handle.id, handle.generation.raw()));
        if self.fail_enter {
            return Err(format!("enter refused for {}", self.tag));
        }
        Ok(())
    }

    fn on_exit(&mut self, ctx: &mut Vec<String>, handle: &SceneHandle) {
        ctx.push(format!("exit:{}:{}:{}", self.tag, handle.id, handle.generation.raw()));
    }

    fn on_unload(&mut self, ctx: &mut Vec<String>, handle: &SceneHandle) {
        ctx.push(format!("unload:{}:{}:{}", self.tag, handle.id, handle.generation.raw()));
    }
}

// ============================================================================
// 1. Scene Registry, Atomic Lifecycle, Reentrancy Guard & Handle/Queue Isolation
// ============================================================================

#[test]
fn scene_api_version_and_id_validation_rejects_invalid_slugs() {
    assert_eq!(SCENE_API_VERSION, 1);
    assert_eq!(MAX_SCENE_ID_LEN, 128);
    assert_eq!(simivo::scene::SCENE_API_VERSION, SCENE_API_VERSION);
    assert_eq!(simivo::prelude::SCENE_API_VERSION, SCENE_API_VERSION);

    let max_slug = "a".repeat(MAX_SCENE_ID_LEN);
    for valid in ["arena", "campaign/01-intro.v2", "a", "x_y.z-0/1", max_slug.as_str()] {
        let id = SceneId::new(valid).expect("valid scene slug");
        assert_eq!(id.as_str(), valid);
        assert_eq!(id.to_string(), valid);
    }

    let overlong = "a".repeat(MAX_SCENE_ID_LEN + 1);
    let invalid_cases = [
        "",
        "..",
        "a/../b",
        "../escape",
        "escape/..",
        "/leading",
        "trailing/",
        "/",
        "UpperCase",
        "has space",
        "tab\there",
        "back\\slash",
        "colon:bad",
        "non_ascii_场景",
        "null\0byte",
        overlong.as_str(),
    ];
    for bad in invalid_cases {
        assert_eq!(SceneId::new(bad), Err(SceneError::InvalidSceneId { value: bad.to_string() }));
    }

    assert_eq!(SceneGeneration::INVALID, SceneGeneration::new(0));
    assert!(!SceneGeneration::INVALID.is_valid());
    assert!(SceneGeneration::new(1).is_valid());
    assert_eq!(SceneGeneration::new(1).next(), Ok(SceneGeneration::new(2)));
    assert_eq!(SceneGeneration::new(u64::MAX).next(), Err(SceneError::GenerationOverflow));

    assert_eq!(
        HandleTable::<u32>::new(SceneGeneration::INVALID).unwrap_err(),
        SceneError::InvalidGeneration { generation: SceneGeneration::INVALID }
    );
    assert_eq!(
        SceneQueue::<u32>::new(SceneGeneration::INVALID, 8).unwrap_err(),
        SceneError::InvalidGeneration { generation: SceneGeneration::INVALID }
    );

    // Public enum surface sanity check.
    let _transitions = [
        SceneTransitionKind::Load,
        SceneTransitionKind::Switch,
        SceneTransitionKind::Reload,
        SceneTransitionKind::Unload,
        SceneTransitionKind::RestoreFromSave,
    ];
}

#[test]
fn scene_registry_duplicate_unknown_and_deterministic_order() {
    let mut registry: SceneRegistry<TraceScene> = SceneRegistry::new();
    assert!(registry.is_empty());
    assert_eq!(registry.len(), 0);

    let d_zeta = descriptor("zeta", "simivo.zeta", 1, true);
    let d_alpha = descriptor("alpha", "simivo.alpha", 2, true);
    let d_mid = descriptor("mid/sub", "simivo.mid", 1, false);

    registry.register(d_zeta.clone(), |g| Ok(TraceScene::new("zeta", g.raw(), false))).unwrap();
    registry.register(d_alpha.clone(), |g| Ok(TraceScene::new("alpha", g.raw(), false))).unwrap();
    registry.register(d_mid.clone(), |_| Err("broken factory".to_string())).unwrap();

    assert_eq!(registry.len(), 3);
    assert!(!registry.is_empty());
    assert!(registry.contains(&scene_id("alpha")));
    assert!(!registry.contains(&scene_id("missing")));
    assert_eq!(registry.ids(), vec![scene_id("alpha"), scene_id("mid/sub"), scene_id("zeta")]);
    assert_eq!(registry.descriptor(&scene_id("alpha")), Some(&d_alpha));
    assert_eq!(registry.descriptor(&scene_id("zeta")), Some(&d_zeta));
    assert_eq!(registry.descriptor(&scene_id("mid/sub")), Some(&d_mid));
    assert_eq!(registry.descriptor(&scene_id("missing")), None);

    // Duplicate registration must fail without overwriting original descriptor or factory.
    let dup = descriptor("alpha", "simivo.other", 9, false);
    assert_eq!(
        registry.register(dup, |_| Ok(TraceScene::new("hijack", 999, false))),
        Err(SceneError::DuplicateSceneId { id: scene_id("alpha") })
    );
    assert_eq!(registry.descriptor(&scene_id("alpha")), Some(&d_alpha));
    assert_eq!(registry.len(), 3);

    // Unknown scene and invalid generation rejection.
    assert_eq!(
        registry.instantiate(&scene_id("missing"), SceneGeneration::new(1)).unwrap_err(),
        SceneError::UnknownScene { id: scene_id("missing") }
    );
    assert_eq!(
        registry.instantiate(&scene_id("alpha"), SceneGeneration::INVALID).unwrap_err(),
        SceneError::InvalidGeneration { generation: SceneGeneration::INVALID }
    );

    // Factory failure propagates with SceneError::FactoryFailed.
    match registry.instantiate(&scene_id("mid/sub"), SceneGeneration::new(1)) {
        Err(SceneError::FactoryFailed { id, reason }) => {
            assert_eq!(id, scene_id("mid/sub"));
            assert!(!reason.is_empty());
        }
        other => panic!("expected FactoryFailed, got {other:?}"),
    }

    let inst = registry.instantiate(&scene_id("alpha"), SceneGeneration::new(7)).unwrap();
    assert_eq!(inst.tag, "alpha");
    assert_eq!(inst.counter, 7);
}

#[test]
fn scene_manager_lifecycle_paired_hooks_and_atomic_order() {
    let mut manager: SceneManager<TraceScene> = SceneManager::new(16);
    assert_eq!(manager.state(), SceneLifecycleState::Unloaded);
    assert!(manager.active_handle().is_none());
    assert!(manager.active().is_none());

    manager
        .register(descriptor("scene_a", "simivo.a", 1, true), |g| Ok(TraceScene::new("a", g.raw(), false)), 0)
        .unwrap();
    manager
        .register(descriptor("scene_b", "simivo.b", 1, true), |g| Ok(TraceScene::new("b", g.raw(), false)), 0)
        .unwrap();

    // Unloaded invalid operations.
    let mut hooks = Vec::new();
    assert_eq!(manager.pause(1), Err(SceneError::NoActiveScene));
    assert_eq!(manager.resume(1), Err(SceneError::NoActiveScene));
    assert_eq!(manager.reload(&mut hooks, 1), Err(SceneError::NoActiveScene));
    assert_eq!(manager.unload(&mut hooks, 1), Err(SceneError::NoActiveScene));
    assert!(hooks.is_empty());

    // Load scene_a -> gen 1.
    let h1 = manager.load(&scene_id("scene_a"), &mut hooks, 10).unwrap();
    assert_eq!(h1, SceneHandle { id: scene_id("scene_a"), generation: SceneGeneration::new(1) });
    assert_eq!(manager.state(), SceneLifecycleState::Active);
    assert_eq!(manager.active_handle(), Some(&h1));
    assert_eq!(hooks, vec!["enter:a:scene_a:1"]);
    hooks.clear();

    // Pause / double-pause / resume / double-resume.
    manager.pause(15).unwrap();
    assert_eq!(manager.state(), SceneLifecycleState::Paused);
    assert_eq!(
        manager.pause(16),
        Err(SceneError::InvalidState { expected: SceneLifecycleState::Active, actual: SceneLifecycleState::Paused })
    );
    manager.resume(20).unwrap();
    assert_eq!(manager.state(), SceneLifecycleState::Active);
    assert_eq!(
        manager.resume(21),
        Err(SceneError::InvalidState { expected: SceneLifecycleState::Paused, actual: SceneLifecycleState::Active })
    );

    // Atomic switch_to scene_b -> new on_enter BEFORE old on_exit -> old on_unload!
    let h2 = manager.switch_to(&scene_id("scene_b"), &mut hooks, 30).unwrap();
    assert_eq!(h2, SceneHandle { id: scene_id("scene_b"), generation: SceneGeneration::new(2) });
    assert_eq!(manager.state(), SceneLifecycleState::Active);
    assert_eq!(hooks, vec!["enter:b:scene_b:2", "exit:a:scene_a:1", "unload:a:scene_a:1"]);
    hooks.clear();

    // Reload scene_b -> gen 3, paired enter:3 -> exit:2 -> unload:2.
    let h3 = manager.reload(&mut hooks, 40).unwrap();
    assert_eq!(h3, SceneHandle { id: scene_id("scene_b"), generation: SceneGeneration::new(3) });
    assert_eq!(hooks, vec!["enter:b:scene_b:3", "exit:b:scene_b:2", "unload:b:scene_b:2"]);
    hooks.clear();

    // Restore instance of scene_a with restored_generation 10 -> forced gen 11, paired enter -> exit -> unload.
    let h4 = manager
        .restore_instance(
            &scene_id("scene_a"),
            TraceScene::new("restored_a", 777, false),
            SceneGeneration::new(10),
            &mut hooks,
            50,
        )
        .unwrap();
    assert_eq!(h4, SceneHandle { id: scene_id("scene_a"), generation: SceneGeneration::new(11) });
    assert_eq!(manager.active().unwrap().counter, 777);
    assert_eq!(hooks, vec!["enter:restored_a:scene_a:11", "exit:b:scene_b:3", "unload:b:scene_b:3"]);
    hooks.clear();

    // Unload -> exit -> unload, state Unloaded.
    manager.unload(&mut hooks, 60).unwrap();
    assert_eq!(manager.state(), SceneLifecycleState::Unloaded);
    assert!(manager.active_handle().is_none());
    assert!(manager.active().is_none());
    assert_eq!(hooks, vec!["exit:restored_a:scene_a:11", "unload:restored_a:scene_a:11"]);
    assert_eq!(manager.unload(&mut hooks, 61), Err(SceneError::NoActiveScene));

    // Verify event log monotonicity, cap enforcement, and drain.
    let events = manager.drain_events();
    assert!(!events.is_empty());
    assert!(events.len() <= 16);
    for pair in events.windows(2) {
        assert!(pair[0].seq < pair[1].seq, "event sequence numbers must strictly increase");
    }
    assert!(events.iter().any(|e| e.kind == SceneEventKind::Unloaded));
    assert!(manager.events().is_empty());
}

#[test]
fn scene_manager_failed_transitions_preserve_active_scene_atomically() {
    let fail_reload_factory = Arc::new(AtomicBool::new(false));
    let fail_reload_enter = Arc::new(AtomicBool::new(false));

    let mut manager: SceneManager<TraceScene> = SceneManager::new(32);
    let f_factory = Arc::clone(&fail_reload_factory);
    let f_enter = Arc::clone(&fail_reload_enter);
    manager
        .register(
            descriptor("live", "simivo.live", 1, true),
            move |g| {
                if f_factory.load(Ordering::Relaxed) {
                    return Err("transient factory failure".to_string());
                }
                Ok(TraceScene::new("live", g.raw() * 100, f_enter.load(Ordering::Relaxed)))
            },
            0,
        )
        .unwrap();
    manager.register(descriptor("bad_factory", "simivo.bf", 1, true), |_| Err("boom".to_string()), 0).unwrap();
    manager
        .register(descriptor("bad_enter", "simivo.be", 1, true), |g| Ok(TraceScene::new("bad_enter", g.raw(), true)), 0)
        .unwrap();
    manager
        .register(descriptor("no_save", "simivo.ns", 1, false), |g| Ok(TraceScene::new("no_save", g.raw(), false)), 0)
        .unwrap();
    manager
        .register(
            descriptor("healthy_b", "simivo.hb", 1, true),
            |g| Ok(TraceScene::new("healthy_b", g.raw(), false)),
            0,
        )
        .unwrap();

    let mut hooks = Vec::new();
    let h_live = manager.load(&scene_id("live"), &mut hooks, 1).unwrap();
    manager.active_mut().unwrap().counter = 4242;
    hooks.clear();

    // 1. load while already active fails without disturbing live scene.
    assert_eq!(
        manager.load(&scene_id("healthy_b"), &mut hooks, 2),
        Err(SceneError::AlreadyActive { active: h_live.clone() })
    );
    assert!(hooks.is_empty());

    // 2. switch_to unknown scene fails atomically.
    assert_eq!(
        manager.switch_to(&scene_id("unknown"), &mut hooks, 3),
        Err(SceneError::UnknownScene { id: scene_id("unknown") })
    );
    assert!(hooks.is_empty());

    // 3. switch_to failing factory fails atomically: zero exit/unload, same handle/gen/state.
    assert!(matches!(
        manager.switch_to(&scene_id("bad_factory"), &mut hooks, 4),
        Err(SceneError::FactoryFailed { id, .. }) if id == scene_id("bad_factory")
    ));
    assert!(hooks.is_empty());
    assert_eq!(manager.active_handle(), Some(&h_live));
    assert_eq!(manager.active().unwrap().counter, 4242);

    // 4. switch_to failing on_enter fails atomically: zero exit/unload on old scene!
    assert!(matches!(
        manager.switch_to(&scene_id("bad_enter"), &mut hooks, 5),
        Err(SceneError::HookFailed { id, .. }) if id == scene_id("bad_enter")
    ));
    assert!(!hooks.iter().any(|entry| entry.starts_with("exit:") || entry.starts_with("unload:")));
    assert_eq!(manager.active_handle(), Some(&h_live));
    assert_eq!(manager.active().unwrap().counter, 4242);
    hooks.clear();

    // 5. reload with failing factory preserves old scene untouched.
    fail_reload_factory.store(true, Ordering::Relaxed);
    assert!(matches!(manager.reload(&mut hooks, 6), Err(SceneError::FactoryFailed { .. })));
    fail_reload_factory.store(false, Ordering::Relaxed);
    assert!(hooks.is_empty());
    assert_eq!(manager.active_handle(), Some(&h_live));
    assert_eq!(manager.active().unwrap().counter, 4242);

    // 6. reload with failing on_enter preserves old scene untouched with zero exit/unload.
    fail_reload_enter.store(true, Ordering::Relaxed);
    assert!(matches!(manager.reload(&mut hooks, 7), Err(SceneError::HookFailed { .. })));
    fail_reload_enter.store(false, Ordering::Relaxed);
    assert!(!hooks.iter().any(|entry| entry.starts_with("exit:") || entry.starts_with("unload:")));
    assert_eq!(manager.active_handle(), Some(&h_live));
    assert_eq!(manager.active().unwrap().counter, 4242);
    hooks.clear();

    // 7. restore_instance with supports_save=false, invalid generation, overflow, or failing on_enter all leave live intact.
    assert_eq!(
        manager.restore_instance(
            &scene_id("no_save"),
            TraceScene::new("ns", 1, false),
            SceneGeneration::new(2),
            &mut hooks,
            8
        ),
        Err(SceneError::SaveUnsupported { id: scene_id("no_save") })
    );
    assert_eq!(
        manager.restore_instance(
            &scene_id("live"),
            TraceScene::new("zero", 1, false),
            SceneGeneration::INVALID,
            &mut hooks,
            9
        ),
        Err(SceneError::InvalidGeneration { generation: SceneGeneration::INVALID })
    );
    assert_eq!(
        manager.restore_instance(
            &scene_id("live"),
            TraceScene::new("ovf", 1, false),
            SceneGeneration::new(u64::MAX),
            &mut hooks,
            10
        ),
        Err(SceneError::GenerationOverflow)
    );
    assert!(matches!(
        manager.restore_instance(&scene_id("live"), TraceScene::new("bad_restore", 1, true), SceneGeneration::new(5), &mut hooks, 11),
        Err(SceneError::HookFailed { id, .. }) if id == scene_id("live")
    ));
    assert!(!hooks.iter().any(|entry| entry.starts_with("exit:") || entry.starts_with("unload:")));
    assert_eq!(manager.active_handle(), Some(&h_live));
    assert_eq!(manager.active().unwrap().counter, 4242);
    assert_eq!(manager.state(), SceneLifecycleState::Active);
    hooks.clear();

    // 8. After all failed transitions, the transition guard must NOT be stuck: a valid switch_to succeeds cleanly.
    let h_next = manager.switch_to(&scene_id("healthy_b"), &mut hooks, 12).unwrap();
    assert_eq!(h_next.id, scene_id("healthy_b"));
    assert!(h_next.generation > h_live.generation);
    assert!(hooks.iter().any(|entry| entry.starts_with("exit:live:")));
    assert!(hooks.iter().any(|entry| entry.starts_with("unload:live:")));
}

#[test]
fn scene_manager_reentrant_transition_guard_and_deferred_switch() {
    // Verify public SceneError::ReentrantTransition error contract.
    let reentrant = SceneError::ReentrantTransition;
    assert_eq!(reentrant.clone(), SceneError::ReentrantTransition);
    assert!(!reentrant.to_string().is_empty());
    let err_obj: &dyn std::error::Error = &reentrant;
    assert!(!err_obj.to_string().is_empty());

    // Under `#![forbid(unsafe_code)]`, `SceneManager`'s transition methods require `&mut self`,
    // which statically prevents synchronous aliased `&mut` re-entry. Wrapping in `Rc<RefCell<...>>`
    // models a host callback attempting nested transition inside `on_enter` and `on_exit`:
    // nested mutable acquisition must fail cleanly without corrupting manager state, while a
    // deferred transition requested during the hook executes cleanly after the transition returns.
    struct ReentrantCtx {
        mgr: Rc<RefCell<SceneManager<ReentrantScene>>>,
        nested_enter_blocked: usize,
        nested_exit_blocked: usize,
        deferred_target: Option<SceneId>,
        log: Vec<String>,
    }

    struct ReentrantScene {
        name: &'static str,
        abort_on_nested_enter: bool,
        queue_deferred: Option<SceneId>,
    }

    impl SceneInstance<ReentrantCtx> for ReentrantScene {
        fn on_enter(&mut self, ctx: &mut ReentrantCtx, handle: &SceneHandle) -> Result<(), String> {
            ctx.log.push(format!("enter:{}:{}", self.name, handle.generation.raw()));
            if ctx.mgr.try_borrow_mut().is_err() {
                ctx.nested_enter_blocked += 1;
                if self.abort_on_nested_enter {
                    return Err(SceneError::ReentrantTransition.to_string());
                }
            }
            if let Some(target) = self.queue_deferred.clone() {
                ctx.deferred_target = Some(target);
            }
            Ok(())
        }

        fn on_exit(&mut self, ctx: &mut ReentrantCtx, handle: &SceneHandle) {
            ctx.log.push(format!("exit:{}:{}", self.name, handle.generation.raw()));
            if ctx.mgr.try_borrow_mut().is_err() {
                ctx.nested_exit_blocked += 1;
            }
        }

        fn on_unload(&mut self, ctx: &mut ReentrantCtx, handle: &SceneHandle) {
            ctx.log.push(format!("unload:{}:{}", self.name, handle.generation.raw()));
        }
    }

    let mgr = Rc::new(RefCell::new(SceneManager::new(32)));
    {
        let mut m = mgr.borrow_mut();
        m.register(
            descriptor("alpha", "simivo.a", 1, true),
            |_| Ok(ReentrantScene { name: "alpha", abort_on_nested_enter: false, queue_deferred: None }),
            0,
        )
        .unwrap();
        m.register(
            descriptor("reentrant_abort", "simivo.r", 1, true),
            |_| Ok(ReentrantScene { name: "reentrant_abort", abort_on_nested_enter: true, queue_deferred: None }),
            0,
        )
        .unwrap();
        m.register(
            descriptor("beta", "simivo.b", 1, true),
            |_| {
                Ok(ReentrantScene {
                    name: "beta",
                    abort_on_nested_enter: false,
                    queue_deferred: Some(scene_id("gamma")),
                })
            },
            0,
        )
        .unwrap();
        m.register(
            descriptor("gamma", "simivo.g", 1, true),
            |_| Ok(ReentrantScene { name: "gamma", abort_on_nested_enter: false, queue_deferred: None }),
            0,
        )
        .unwrap();
    }

    let mut ctx = ReentrantCtx {
        mgr: Rc::clone(&mgr),
        nested_enter_blocked: 0,
        nested_exit_blocked: 0,
        deferred_target: None,
        log: Vec::new(),
    };

    let h_alpha = mgr.borrow_mut().load(&scene_id("alpha"), &mut ctx, 1).unwrap();
    assert_eq!(ctx.nested_enter_blocked, 1);

    // Attempting a nested reentrant switch inside on_enter aborts without corrupting alpha.
    let err = mgr.borrow_mut().switch_to(&scene_id("reentrant_abort"), &mut ctx, 2).unwrap_err();
    assert!(matches!(err, SceneError::HookFailed { id, .. } if id == scene_id("reentrant_abort")));
    assert_eq!(mgr.borrow().active_handle(), Some(&h_alpha));
    assert_eq!(mgr.borrow().state(), SceneLifecycleState::Active);
    assert_eq!(ctx.nested_exit_blocked, 0);

    // Switching to beta exercises nested lock check in both enter and exit, and schedules deferred gamma.
    let h_beta = mgr.borrow_mut().switch_to(&scene_id("beta"), &mut ctx, 3).unwrap();
    assert_eq!(h_beta.id, scene_id("beta"));
    assert_eq!(ctx.nested_exit_blocked, 1);
    let next_target = ctx.deferred_target.take().expect("beta queued deferred switch");
    let h_gamma = mgr.borrow_mut().switch_to(&next_target, &mut ctx, 4).unwrap();
    assert_eq!(h_gamma.id, scene_id("gamma"));
    assert!(h_gamma.generation > h_beta.generation);
    assert!(ctx.log.iter().any(|entry| entry == "enter:alpha:1"));
    assert!(ctx.log.iter().any(|entry| entry == "exit:alpha:1"));
    assert!(ctx.log.iter().any(|entry| entry == "unload:alpha:1"));
    assert!(ctx.log.iter().any(|entry| entry.starts_with("enter:gamma:")));
}

#[test]
fn scene_handle_table_generation_and_slot_recycling_isolation() {
    let mut table: HandleTable<String> = HandleTable::new(SceneGeneration::new(1)).unwrap();
    assert_eq!(table.scene_generation(), SceneGeneration::new(1));
    assert!(table.is_empty());

    let h0 = table.insert("unit_0".to_string()).unwrap();
    let h1 = table.insert("unit_1".to_string()).unwrap();
    let h2 = table.insert("unit_2".to_string()).unwrap();
    assert_eq!(table.len(), 3);
    assert_eq!(h0.slot, EntitySlot(0));
    assert_eq!(h1.slot, EntitySlot(1));
    assert_eq!(h2.slot, EntitySlot(2));

    // Remove middle slot; old handle must be rejected with StaleEntityHandle.
    assert_eq!(table.remove(h1).unwrap(), "unit_1");
    assert_eq!(table.len(), 2);
    assert!(matches!(table.get(h1), Err(SceneError::StaleEntityHandle { slot, .. }) if slot == EntitySlot(1)));
    assert!(matches!(table.get_mut(h1), Err(SceneError::StaleEntityHandle { slot, .. }) if slot == EntitySlot(1)));
    assert!(matches!(table.remove(h1), Err(SceneError::StaleEntityHandle { slot, .. }) if slot == EntitySlot(1)));

    // Recycling slot 1 bumps entity_gen; stale h1 must NOT read, mutate, or remove new entity!
    let h1_new = table.insert("unit_1_reborn".to_string()).unwrap();
    assert_eq!(h1_new.slot, EntitySlot(1));
    assert_ne!(h1_new.entity_gen, h1.entity_gen);
    assert!(matches!(table.get(h1), Err(SceneError::StaleEntityHandle { slot, .. }) if slot == EntitySlot(1)));
    assert!(matches!(table.get_mut(h1), Err(SceneError::StaleEntityHandle { slot, .. }) if slot == EntitySlot(1)));
    assert!(matches!(table.remove(h1), Err(SceneError::StaleEntityHandle { slot, .. }) if slot == EntitySlot(1)));
    assert_eq!(table.get(h1_new).unwrap(), "unit_1_reborn");
    table.get_mut(h1_new).unwrap().push_str("_ok");
    assert_eq!(table.get(h1_new).unwrap(), "unit_1_reborn_ok");

    // Deterministic ascending EntitySlot iteration even after removal + recycling.
    let ordered: Vec<(EntitySlot, &str)> = table.iter().map(|(h, v)| (h.slot, v.as_str())).collect();
    assert_eq!(
        ordered,
        vec![(EntitySlot(0), "unit_0"), (EntitySlot(1), "unit_1_reborn_ok"), (EntitySlot(2), "unit_2")]
    );

    // Out-of-bounds slot and wrong scene generation rejection.
    let oob = ScopedHandle::new(SceneGeneration::new(1), EntitySlot(99), EntityGen(0));
    assert_eq!(table.get(oob), Err(SceneError::EntitySlotOutOfBounds { slot: EntitySlot(99), len: 3 }));
    let wrong_scene = ScopedHandle::new(SceneGeneration::new(2), EntitySlot(0), h0.entity_gen);
    assert_eq!(
        table.get(wrong_scene),
        Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(1), found: SceneGeneration::new(2) })
    );

    // reset_for_generation rejects invalid (0), equal (1), or lower generations without clearing table.
    assert_eq!(
        table.reset_for_generation(SceneGeneration::INVALID),
        Err(SceneError::InvalidGeneration { generation: SceneGeneration::INVALID })
    );
    assert!(matches!(
        table.reset_for_generation(SceneGeneration::new(1)),
        Err(SceneError::InvalidGeneration { .. } | SceneError::StaleSceneHandle { .. })
    ));
    assert_eq!(table.len(), 3);

    // Strictly newer generation clears table and permanently invalidates all gen-1 handles.
    table.reset_for_generation(SceneGeneration::new(2)).unwrap();
    assert!(table.is_empty());
    assert_eq!(table.scene_generation(), SceneGeneration::new(2));

    let h0_gen2 = table.insert("fresh_gen2".to_string()).unwrap();
    assert_eq!(h0_gen2.slot, EntitySlot(0));
    assert_eq!(h0_gen2.scene_gen, SceneGeneration::new(2));
    assert_eq!(
        table.get(h0),
        Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(2), found: SceneGeneration::new(1) })
    );
    assert_eq!(
        table.get_mut(h0),
        Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(2), found: SceneGeneration::new(1) })
    );
    assert_eq!(
        table.remove(h0),
        Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(2), found: SceneGeneration::new(1) })
    );
    assert_eq!(table.get(h0_gen2).unwrap(), "fresh_gen2");
}

#[test]
fn scene_queue_bounded_capacity_and_stale_generation_isolation() {
    let mut queue: SceneQueue<u32> = SceneQueue::new(SceneGeneration::new(2), 3).unwrap();
    assert_eq!(queue.scene_generation(), SceneGeneration::new(2));
    assert_eq!(queue.capacity(), 3);
    assert!(queue.is_empty());
    assert_eq!(queue.discarded_stale_total(), 0);

    let active_id = scene_id("battle");
    let other_id = scene_id("menu");
    let active_handle = SceneHandle { id: active_id.clone(), generation: SceneGeneration::new(2) };
    let stale_handle = SceneHandle { id: active_id.clone(), generation: SceneGeneration::new(1) };
    let wrong_id_handle = SceneHandle { id: other_id, generation: SceneGeneration::new(2) };

    // Reject stale generation and mismatched scene id before filling.
    assert_eq!(
        queue.push_for_generation(SceneGeneration::new(1), 99),
        Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(2), found: SceneGeneration::new(1) })
    );
    assert_eq!(
        queue.push_for_handle(&stale_handle, &active_id, 99),
        Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(2), found: SceneGeneration::new(1) })
    );
    assert_eq!(
        queue.push_for_handle(&wrong_id_handle, &active_id, 99),
        Err(SceneError::SceneIdMismatch { expected: active_id.clone(), found: scene_id("menu") })
    );
    assert!(queue.is_empty());

    // Push up to bounded capacity 3; 4th push fails with QueueCapacityExceeded.
    queue.push_for_generation(SceneGeneration::new(2), 10).unwrap();
    queue.push_for_handle(&active_handle, &active_id, 20).unwrap();
    queue.push_for_generation(SceneGeneration::new(2), 30).unwrap();
    assert_eq!(queue.len(), 3);
    assert_eq!(
        queue.push_for_generation(SceneGeneration::new(2), 40),
        Err(SceneError::QueueCapacityExceeded { max_entries: 3 })
    );

    // Matching drain preserves strict FIFO order. The 2 prior stale pushes already incremented discarded_stale_total.
    assert_eq!(queue.drain_for_generation(SceneGeneration::new(2)), vec![10, 20, 30]);
    assert!(queue.is_empty());
    assert_eq!(queue.discarded_stale_total(), 2);

    // Refill under gen 2, then drain under gen 3 -> auto-discards 3 stale entries (2 + 3 = 5) with zero leak!
    queue.push_for_generation(SceneGeneration::new(2), 101).unwrap();
    queue.push_for_generation(SceneGeneration::new(2), 102).unwrap();
    queue.push_for_generation(SceneGeneration::new(2), 103).unwrap();
    let leaked = queue.drain_for_generation(SceneGeneration::new(3));
    assert!(leaked.is_empty(), "stale items must never leak into a newer generation");
    assert!(queue.is_empty());
    assert_eq!(queue.discarded_stale_total(), 5);

    // reset_for_generation rejects non-increasing generation, accepts strictly newer generation.
    queue.push_for_generation(SceneGeneration::new(2), 201).unwrap();
    queue.push_for_generation(SceneGeneration::new(2), 202).unwrap();
    assert!(matches!(
        queue.reset_for_generation(SceneGeneration::new(2)),
        Err(SceneError::InvalidGeneration { .. } | SceneError::StaleSceneHandle { .. })
    ));
    assert!(matches!(
        queue.reset_for_generation(SceneGeneration::new(1)),
        Err(SceneError::InvalidGeneration { .. } | SceneError::StaleSceneHandle { .. })
    ));
    assert_eq!(queue.len(), 2);

    let dropped = queue.reset_for_generation(SceneGeneration::new(5)).unwrap();
    assert_eq!(dropped, 2);
    assert!(queue.is_empty());
    assert_eq!(queue.discarded_stale_total(), 7);
    assert_eq!(queue.scene_generation(), SceneGeneration::new(5));
    assert_eq!(
        queue.push_for_generation(SceneGeneration::new(2), 300),
        Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(5), found: SceneGeneration::new(2) })
    );
    queue.push_for_generation(SceneGeneration::new(5), 501).unwrap();
    assert_eq!(queue.drain_for_generation(SceneGeneration::new(5)), vec![501]);
}

#[test]
fn scene_restore_instance_forces_strictly_newer_generation_and_invalidates_prior_handles() {
    let mut manager: SceneManager<TraceScene> = SceneManager::new(32);
    manager
        .register(descriptor("arena", "simivo.arena", 1, true), |g| Ok(TraceScene::new("arena", g.raw(), false)), 0)
        .unwrap();
    manager
        .register(descriptor("camp", "simivo.camp", 1, true), |g| Ok(TraceScene::new("camp", g.raw(), false)), 0)
        .unwrap();

    let mut hooks = Vec::new();
    let h1 = manager.load(&scene_id("arena"), &mut hooks, 1).unwrap();
    let h2 = manager.switch_to(&scene_id("camp"), &mut hooks, 2).unwrap();
    assert_eq!(h1.generation, SceneGeneration::new(1));
    assert_eq!(h2.generation, SceneGeneration::new(2));

    // Restoring a snapshot stamped with generation 20 forces max(next_gen=3, 20+1) = 21.
    let h_high = manager
        .restore_instance(
            &scene_id("arena"),
            TraceScene::new("snap20", 20, false),
            SceneGeneration::new(20),
            &mut hooks,
            10,
        )
        .unwrap();
    assert_eq!(h_high.generation, SceneGeneration::new(21));

    // Restoring an older snapshot stamped with generation 5 must NOT regress: forces max(next_gen=22, 5+1) = 22.
    let h_low = manager
        .restore_instance(
            &scene_id("arena"),
            TraceScene::new("snap5", 5, false),
            SceneGeneration::new(5),
            &mut hooks,
            20,
        )
        .unwrap();
    assert_eq!(h_low.generation, SceneGeneration::new(22));

    // Every prior handle is immediately rejected by validate_handle and active_with_handle_mut.
    for stale in [&h1, &h2, &h_high] {
        assert!(matches!(
            manager.validate_handle(stale),
            Err(SceneError::StaleSceneHandle { .. } | SceneError::SceneIdMismatch { .. })
        ));
        assert!(matches!(
            manager.active_with_handle_mut(stale),
            Err(SceneError::StaleSceneHandle { .. } | SceneError::SceneIdMismatch { .. })
        ));
    }

    // Wrong scene ID with matching generation returns SceneIdMismatch.
    let wrong_id = SceneHandle { id: scene_id("camp"), generation: h_low.generation };
    assert_eq!(
        manager.validate_handle(&wrong_id),
        Err(SceneError::SceneIdMismatch { expected: scene_id("arena"), found: scene_id("camp") })
    );

    // Current handle validates and grants mutable access.
    manager.validate_handle(&h_low).unwrap();
    manager.active_with_handle_mut(&h_low).unwrap().counter = 999;
    assert_eq!(manager.active().unwrap().counter, 999);
}

// ============================================================================
// 2. Save Envelope Integrity, Anti-Tamper, Atomic I/O, Versioning & Remap
// ============================================================================

#[test]
fn save_sha256_rfc6234_vectors_and_clean_envelope_roundtrip() {
    assert_eq!(SAVE_API_VERSION, 1);
    assert_eq!(SAVE_ENVELOPE_VERSION, 1);
    assert_eq!(SAVE_MAGIC, b"SIMIVO-SAVE/0001");
    assert_eq!(DEFAULT_MAX_SAVE_BYTES, 64 * 1024 * 1024);
    assert_eq!(simivo::save::SAVE_API_VERSION, SAVE_API_VERSION);
    assert_eq!(simivo::prelude::SAVE_MAGIC, SAVE_MAGIC);

    // RFC 6234 / FIPS 180-4 SHA-256 test vectors.
    assert_eq!(sha256_hex(b""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    assert_eq!(sha256_hex(b"abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    assert_eq!(
        sha256_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
        "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
    );
    assert_eq!(
        sha256_hex(b"abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu"),
        "cf5b16a778af8380036ce59e7b0492370b249b11e8f07a51afac45037afee9d1"
    );
    let raw_abc = sha256_bytes(b"abc");
    assert_eq!(raw_abc[0], 0xba);
    assert_eq!(raw_abc[1], 0x78);
    assert_eq!(raw_abc[31], 0xad);

    let meta = base_meta("simivo.test.clock", 1, "rules-r8-v1", "arena/01");
    let mut clock = SimClockState::new(FIXED_STEP_NS, 1).unwrap();
    clock.tick = 42;
    clock.accumulator_ns = 5_000_000;

    let bytes = encode_save(&meta, &clock).unwrap();
    assert_eq!(&bytes[..16], SAVE_MAGIC);
    assert_eq!(u32::from_le_bytes(bytes[16..20].try_into().unwrap()), SAVE_ENVELOPE_VERSION);

    let raw = decode_save_raw(&bytes, DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(raw.header.magic, "SIMIVO-SAVE/0001");
    assert_eq!(raw.header.envelope_version, SAVE_ENVELOPE_VERSION);
    assert_eq!(raw.header.schema_id, meta.schema_id);
    assert_eq!(raw.header.schema_version, meta.schema_version);
    assert_eq!(raw.header.rules_version, meta.rules_version);
    assert_eq!(raw.header.scene_id, meta.scene_id);
    assert_eq!(raw.header.world_generation, meta.world_generation);
    assert_eq!(raw.header.saved_tick, meta.saved_tick);
    assert_eq!(raw.header.step_ns, meta.step_ns);
    assert_eq!(raw.header.seed, meta.seed);
    assert_eq!(raw.header.payload_sha256.len(), 64);
    assert!(raw.header.payload_bytes > 0);
    assert_eq!(raw.payload.get("tick").and_then(|v| v.as_u64()), Some(42));

    let loaded: simivo_save::LoadedSave<SimClockState> =
        decode_save(&bytes, "simivo.test.clock", 1, Some("rules-r8-v1"), None, DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(loaded.migrated_from, None);
    assert_eq!(loaded.payload, clock);
    assert_eq!(loaded.header, raw.header);

    // Passing expected_rules_version = None accepts any non-empty rules version.
    let loaded_any_rules: simivo_save::LoadedSave<SimClockState> =
        decode_save(&bytes, "simivo.test.clock", 1, None, None, DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(loaded_any_rules.payload, clock);
}

#[test]
fn save_atomic_file_roundtrip_temp_cleanup_and_failure_preservation() {
    let dir = TempTestDir::new("atomic_io");
    let save_path = dir.path().join("slot01.simsave");

    let meta_v1 = base_meta("simivo.test.io", 1, "rules-v1", "valley");
    let mut clock_v1 = SimClockState::new(FIXED_STEP_NS, 1).unwrap();
    clock_v1.tick = 100;

    let receipt = save_to_file(&save_path, &meta_v1, &clock_v1).unwrap();
    assert!(receipt.bytes_written > 56);
    assert_eq!(receipt.envelope_sha256.len(), 64);
    assert!(receipt.envelope_sha256.bytes().all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase()));
    assert_eq!(dir.file_names(), vec!["slot01.simsave"], "no leftover temporary files may remain");

    let loaded_v1: simivo_save::LoadedSave<SimClockState> =
        load_from_file(&save_path, "simivo.test.io", 1, Some("rules-v1"), None, DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(loaded_v1.payload, clock_v1);
    assert_eq!(receipt.payload_sha256, loaded_v1.header.payload_sha256);

    // read_save_file size limit & missing path errors.
    let raw_bytes = read_save_file(&save_path, DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(raw_bytes.len(), receipt.bytes_written);
    assert_eq!(
        read_save_file(&save_path, raw_bytes.len() - 1),
        Err(SaveError::FileTooLarge { limit: raw_bytes.len() - 1, actual: raw_bytes.len() })
    );
    assert!(matches!(
        read_save_file(&dir.path().join("missing.simsave"), DEFAULT_MAX_SAVE_BYTES),
        Err(SaveError::Io { .. })
    ));

    // Failure case A: save_to_file with invalid metadata must fail before touching existing valid file.
    let mut bad_meta = meta_v1.clone();
    bad_meta.step_ns = 0;
    assert!(matches!(save_to_file(&save_path, &bad_meta, &clock_v1), Err(SaveError::InvalidMeta(_))));
    let still_v1: simivo_save::LoadedSave<SimClockState> =
        load_from_file(&save_path, "simivo.test.io", 1, Some("rules-v1"), None, DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(still_v1.payload, clock_v1);
    assert_eq!(dir.file_names(), vec!["slot01.simsave"]);

    // Failure case B: write_save_atomic with a regular file as parent fails with Io error and leaves existing save intact.
    let impossible_parent = save_path.join("child.simsave");
    assert!(matches!(write_save_atomic(&impossible_parent, &raw_bytes), Err(SaveError::Io { .. })));
    assert_eq!(dir.file_names(), vec!["slot01.simsave"]);
    let still_v1_after_b: simivo_save::LoadedSave<SimClockState> =
        load_from_file(&save_path, "simivo.test.io", 1, Some("rules-v1"), None, DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(still_v1_after_b.payload, clock_v1);

    // Failure case C: write_save_atomic targeting an existing directory fails rename and cleans up its temp file.
    let subdir = dir.path().join("occupied_dir");
    fs::create_dir(&subdir).unwrap();
    assert!(matches!(write_save_atomic(&subdir, &raw_bytes), Err(SaveError::Io { .. })));
    assert_eq!(
        dir.file_names(),
        vec!["occupied_dir", "slot01.simsave"],
        "failed atomic rename must clean up temp file"
    );

    // Atomic overwrite of valid save v1 with valid save v2 replaces cleanly with zero leftover temp files.
    let mut clock_v2 = SimClockState::new(FIXED_STEP_NS, 2).unwrap();
    clock_v2.tick = 250;
    let mut meta_v2 = meta_v1;
    meta_v2.saved_tick = 250;
    meta_v2.world_generation = 2;
    let encoded_v2 = encode_save(&meta_v2, &clock_v2).unwrap();
    let receipt_v2 = write_save_atomic(&save_path, &encoded_v2).unwrap();
    assert_eq!(receipt_v2.bytes_written, encoded_v2.len());
    assert_eq!(dir.file_names(), vec!["occupied_dir", "slot01.simsave"]);

    let loaded_v2: simivo_save::LoadedSave<SimClockState> =
        load_from_file(&save_path, "simivo.test.io", 1, Some("rules-v1"), None, DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(loaded_v2.payload, clock_v2);
}

#[test]
fn save_adversarial_framing_magic_version_truncation_trailing_and_size_limit() {
    let meta = base_meta("simivo.test.framing", 1, "rules-v1", "arena");
    let clock = SimClockState::new(FIXED_STEP_NS, 1).unwrap();
    let valid = encode_save(&meta, &clock).unwrap();

    // 1. FileTooLarge.
    assert_eq!(
        decode_save_raw(&valid, valid.len() - 1),
        Err(SaveError::FileTooLarge { limit: valid.len() - 1, actual: valid.len() })
    );

    // 2. InvalidMagic (wrong 16-byte prefix with valid outer SHA-256).
    let payload = b"{\"step_ns\":20000000,\"tick\":0,\"accumulator_ns\":0,\"world_generation\":1}";
    let payload_sha = sha256_hex(payload);
    let hdr_good = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        "simivo.test.framing",
        1,
        "rules-v1",
        "arena",
        1,
        0,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        payload.len(),
        &payload_sha,
        None,
    );
    let bad_magic = build_raw_envelope(b"SIMIVO-FAKE/9999", SAVE_ENVELOPE_VERSION, hdr_good.as_bytes(), payload);
    assert!(matches!(decode_save_raw(&bad_magic, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::InvalidMagic { .. })));

    // Header JSON magic mismatch with valid prefix magic.
    let hdr_bad_magic = format_header_json(
        "WRONG-MAGIC-0000",
        SAVE_ENVELOPE_VERSION,
        "simivo.test.framing",
        1,
        "rules-v1",
        "arena",
        1,
        0,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        payload.len(),
        &payload_sha,
        None,
    );
    let bad_hdr_magic_env = build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_bad_magic.as_bytes(), payload);
    assert!(matches!(
        decode_save_raw(&bad_hdr_magic_env, DEFAULT_MAX_SAVE_BYTES),
        Err(SaveError::InvalidMagic { .. } | SaveError::InvalidMeta(_))
    ));

    // 3. UnsupportedEnvelopeVersion (0, 2, 99).
    for bad_ver in [0_u32, 2, 99] {
        let hdr_ver = format_header_json(
            "SIMIVO-SAVE/0001",
            bad_ver,
            "simivo.test.framing",
            1,
            "rules-v1",
            "arena",
            1,
            0,
            FIXED_STEP_NS,
            UNIFIED_SEED,
            payload.len(),
            &payload_sha,
            None,
        );
        let env = build_raw_envelope(SAVE_MAGIC, bad_ver, hdr_ver.as_bytes(), payload);
        assert_eq!(
            decode_save_raw(&env, DEFAULT_MAX_SAVE_BYTES),
            Err(SaveError::UnsupportedEnvelopeVersion { expected: SAVE_ENVELOPE_VERSION, found: bad_ver })
        );
    }

    // 4. Truncated (empty, short prefix, truncated header, truncated payload, truncated 32B trailer).
    for short_len in [0_usize, 1, 15, 16, 23, 24, 30, 55] {
        assert!(
            matches!(decode_save_raw(&valid[..short_len], DEFAULT_MAX_SAVE_BYTES), Err(SaveError::Truncated(_))),
            "slice of length {short_len} must fail with Truncated"
        );
    }

    // Truncated inside header: declared header_len exceeds remaining bytes before trailer.
    let mut trunc_hdr = valid[..24 + 12].to_vec();
    let digest_hdr = sha256_bytes(&trunc_hdr);
    trunc_hdr.extend_from_slice(&digest_hdr);
    assert!(matches!(decode_save_raw(&trunc_hdr, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::Truncated(_))));

    // Truncated payload (1 byte missing from payload) with recomputed trailer -> Truncated or PayloadLengthMismatch.
    let trunc_payload =
        build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_good.as_bytes(), &payload[..payload.len() - 1]);
    assert!(matches!(
        decode_save_raw(&trunc_payload, DEFAULT_MAX_SAVE_BYTES),
        Err(SaveError::Truncated(_) | SaveError::PayloadLengthMismatch { .. })
    ));

    // Truncated 32-byte SHA-256 trailer (missing final byte of valid archive).
    assert!(matches!(
        decode_save_raw(&valid[..valid.len() - 1], DEFAULT_MAX_SAVE_BYTES),
        Err(SaveError::Truncated(_)
            | SaveError::EnvelopeChecksumMismatch { .. }
            | SaveError::PayloadLengthMismatch { .. })
    ));

    // 5. TrailingBytes (1 extra byte and 7 extra bytes appended after 32B trailer).
    let mut plus_one = valid.clone();
    plus_one.push(0xAA);
    assert_eq!(decode_save_raw(&plus_one, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::TrailingBytes { extra: 1 }));

    let mut plus_seven = valid;
    plus_seven.extend_from_slice(&[1, 2, 3, 4, 5, 6, 7]);
    assert_eq!(decode_save_raw(&plus_seven, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::TrailingBytes { extra: 7 }));
}

#[test]
fn save_adversarial_checksum_tamper_envelope_and_payload() {
    let meta = base_meta("simivo.test.checksum", 1, "rules-v1", "arena");
    let mut clock = SimClockState::new(FIXED_STEP_NS, 1).unwrap();
    clock.tick = 1234;
    let valid = encode_save(&meta, &clock).unwrap();

    // 1. 1-bit flip in the 32-byte SHA-256 trailer -> EnvelopeChecksumMismatch.
    let mut bad_trailer = valid.clone();
    let last = bad_trailer.len() - 1;
    bad_trailer[last] ^= 0x01;
    assert!(matches!(
        decode_save_raw(&bad_trailer, DEFAULT_MAX_SAVE_BYTES),
        Err(SaveError::EnvelopeChecksumMismatch { .. })
    ));

    // 2. 1-bit flip in header JSON (same length, still valid JSON!) -> EnvelopeChecksumMismatch.
    let header_len = u32::from_le_bytes(valid[20..24].try_into().unwrap()) as usize;
    let mut bad_header_bit = valid.clone();
    let header_slice = &mut bad_header_bit[24..24 + header_len];
    let pos = header_slice
        .windows(4)
        .position(|w| w == b"1234" || w == b":42,")
        .expect("saved_tick digit present in header json");
    // Flip a decimal digit ('4' -> '5') to keep valid JSON and identical byte length.
    let digit_offset = if &header_slice[pos..pos + 4] == b":42," { pos + 1 } else { pos };
    header_slice[digit_offset] ^= 0x01;
    assert!(matches!(
        decode_save_raw(&bad_header_bit, DEFAULT_MAX_SAVE_BYTES),
        Err(SaveError::EnvelopeChecksumMismatch { .. })
    ));

    // 3. 1-bit flip in payload WITHOUT recomputing trailer -> rejected.
    // Flip the final digit ('4' -> '5') so `1234` becomes valid JSON `1235` with identical byte length.
    let payload_start = 24 + header_len;
    let mut bad_payload_raw = valid.clone();
    let tick_pos = bad_payload_raw[payload_start..bad_payload_raw.len() - 32]
        .windows(4)
        .position(|w| w == b"1234")
        .expect("tick digit present in payload json");
    bad_payload_raw[payload_start + tick_pos + 3] ^= 0x01;
    assert!(matches!(
        decode_save_raw(&bad_payload_raw, DEFAULT_MAX_SAVE_BYTES),
        Err(SaveError::EnvelopeChecksumMismatch { .. } | SaveError::PayloadChecksumMismatch { .. })
    ));

    // 4. 1-bit flip in payload WITH recomputed outer 32B envelope SHA-256 while header.payload_sha256 disagrees
    //    -> MUST fail specifically with PayloadChecksumMismatch!
    let mut payload_tampered_valid_outer = bad_payload_raw[..bad_payload_raw.len() - 32].to_vec();
    let recomputed_outer = sha256_bytes(&payload_tampered_valid_outer);
    payload_tampered_valid_outer.extend_from_slice(&recomputed_outer);
    assert!(matches!(
        decode_save_raw(&payload_tampered_valid_outer, DEFAULT_MAX_SAVE_BYTES),
        Err(SaveError::PayloadChecksumMismatch { .. })
    ));

    // 5. Reversed case: valid payload + wrong header.payload_sha256 + valid recomputed outer SHA-256
    //    -> MUST fail with PayloadChecksumMismatch!
    let payload = b"{\"step_ns\":20000000,\"tick\":77,\"accumulator_ns\":0,\"world_generation\":1}";
    let wrong_sha = sha256_hex(b"completely different payload");
    let hdr_wrong_sha = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        "simivo.test.checksum",
        1,
        "rules-v1",
        "arena",
        1,
        77,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        payload.len(),
        &wrong_sha,
        None,
    );
    let env_wrong_sha = build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_wrong_sha.as_bytes(), payload);
    assert!(matches!(
        decode_save_raw(&env_wrong_sha, DEFAULT_MAX_SAVE_BYTES),
        Err(SaveError::PayloadChecksumMismatch { .. })
    ));
}

#[test]
fn save_adversarial_json_decode_null_unknown_field_and_missing_field() {
    let valid_payload = b"{\"step_ns\":20000000,\"tick\":5,\"accumulator_ns\":0,\"world_generation\":1}";
    let valid_payload_sha = sha256_hex(valid_payload);

    // 1. Malformed header JSON.
    let env_bad_hdr = build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, b"{\"magic\": broken", valid_payload);
    assert!(matches!(decode_save_raw(&env_bad_hdr, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::JsonDecode { .. })));

    // 2. Unknown extra field in SaveHeader JSON (hits #[serde(deny_unknown_fields)]).
    let hdr_extra = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        "simivo.test.json",
        1,
        "rules-v1",
        "arena",
        1,
        5,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        valid_payload.len(),
        &valid_payload_sha,
        Some("\"rogue_header_field\":999"),
    );
    let env_hdr_extra = build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_extra.as_bytes(), valid_payload);
    assert!(matches!(decode_save_raw(&env_hdr_extra, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::JsonDecode { .. })));

    // 3. Malformed payload JSON (checksums valid).
    let bad_json_payload = b"{\"step_ns\": 20000000, broken";
    let hdr_bad_payload = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        "simivo.test.json",
        1,
        "rules-v1",
        "arena",
        1,
        5,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        bad_json_payload.len(),
        &sha256_hex(bad_json_payload),
        None,
    );
    let env_bad_payload =
        build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_bad_payload.as_bytes(), bad_json_payload);
    assert!(matches!(decode_save_raw(&env_bad_payload, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::JsonDecode { .. })));

    // 4. `null` root payload spoofing legacy format (checksums valid).
    let null_payload = b"null";
    let hdr_null = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        "simivo.test.json",
        1,
        "rules-v1",
        "arena",
        1,
        5,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        null_payload.len(),
        &sha256_hex(null_payload),
        None,
    );
    let env_null = build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_null.as_bytes(), null_payload);
    assert!(matches!(decode_save_raw(&env_null, DEFAULT_MAX_SAVE_BYTES), Err(SaveError::JsonDecode { .. })));

    // 5. Unknown extra field in typed payload (SimClockState has #[serde(deny_unknown_fields)]).
    let extra_field_payload =
        b"{\"step_ns\":20000000,\"tick\":5,\"accumulator_ns\":0,\"world_generation\":1,\"extra_rogue\":true}";
    let hdr_extra_payload = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        "simivo.test.json",
        1,
        "rules-v1",
        "arena",
        1,
        5,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        extra_field_payload.len(),
        &sha256_hex(extra_field_payload),
        None,
    );
    let env_extra_payload =
        build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_extra_payload.as_bytes(), extra_field_payload);
    assert!(decode_save_raw(&env_extra_payload, DEFAULT_MAX_SAVE_BYTES).is_ok());
    assert!(matches!(
        decode_save::<SimClockState>(
            &env_extra_payload,
            "simivo.test.json",
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES
        ),
        Err(SaveError::JsonDecode { .. })
    ));

    // 6. Missing required field in typed payload.
    let missing_field_payload = b"{\"step_ns\":20000000,\"tick\":5}";
    let hdr_missing = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        "simivo.test.json",
        1,
        "rules-v1",
        "arena",
        1,
        5,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        missing_field_payload.len(),
        &sha256_hex(missing_field_payload),
        None,
    );
    let env_missing =
        build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_missing.as_bytes(), missing_field_payload);
    assert!(matches!(
        decode_save::<SimClockState>(
            &env_missing,
            "simivo.test.json",
            1,
            Some("rules-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES
        ),
        Err(SaveError::JsonDecode { .. })
    ));
}

#[test]
fn save_adversarial_schema_rules_version_and_invalid_header_metadata() {
    let clock = SimClockState::new(FIXED_STEP_NS, 1).unwrap();
    let meta_v2 = base_meta("simivo.ember-basin.match", 2, "ember-basin-r7-v1", "arena");
    let encoded_v2 = encode_save(&meta_v2, &clock).unwrap();

    // 1. SchemaMismatch.
    assert_eq!(
        decode_save::<SimClockState>(
            &encoded_v2,
            "simivo.other.schema",
            2,
            Some("ember-basin-r7-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES
        ),
        Err(SaveError::SchemaMismatch {
            expected: "simivo.other.schema".to_string(),
            found: "simivo.ember-basin.match".to_string(),
        })
    );

    // 2. RulesVersionMismatch (R7 save fed to R8 loader).
    assert_eq!(
        decode_save::<SimClockState>(
            &encoded_v2,
            "simivo.ember-basin.match",
            2,
            Some("ember-basin-r8-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES
        ),
        Err(SaveError::RulesVersionMismatch {
            expected: "ember-basin-r8-v1".to_string(),
            found: "ember-basin-r7-v1".to_string(),
        })
    );

    // 3. UnsupportedSchemaVersion: future version (found=2 > expected=1).
    assert_eq!(
        decode_save::<SimClockState>(
            &encoded_v2,
            "simivo.ember-basin.match",
            1,
            Some("ember-basin-r7-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES
        ),
        Err(SaveError::UnsupportedSchemaVersion {
            schema: "simivo.ember-basin.match".to_string(),
            expected: 1,
            found: 2,
        })
    );

    // 4. Old version without migration path (found=2 < expected=3, migrations=None and empty registry).
    assert!(matches!(
        decode_save::<SimClockState>(
            &encoded_v2,
            "simivo.ember-basin.match",
            3,
            Some("ember-basin-r7-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES
        ),
        Err(SaveError::UnsupportedSchemaVersion { .. } | SaveError::MigrationMissing { .. })
    ));
    let empty_mig = MigrationRegistry::new();
    assert!(matches!(
        decode_save::<SimClockState>(
            &encoded_v2,
            "simivo.ember-basin.match",
            3,
            Some("ember-basin-r7-v1"),
            Some(&empty_mig),
            DEFAULT_MAX_SAVE_BYTES
        ),
        Err(SaveError::UnsupportedSchemaVersion { .. } | SaveError::MigrationMissing { .. })
    ));

    // 5. Invalid SaveMeta rejected by encode_save AND hand-crafted invalid SaveHeader rejected by decode_save_raw.
    let invalid_metas = [
        SaveMeta { world_generation: 0, ..meta_v2.clone() },
        SaveMeta { step_ns: 0, ..meta_v2.clone() },
        SaveMeta { schema_version: 0, ..meta_v2.clone() },
        SaveMeta { schema_id: String::new(), ..meta_v2.clone() },
        SaveMeta { rules_version: String::new(), ..meta_v2.clone() },
        SaveMeta { scene_id: String::new(), ..meta_v2.clone() },
    ];
    let payload = b"{\"step_ns\":20000000,\"tick\":0,\"accumulator_ns\":0,\"world_generation\":1}";
    let payload_sha = sha256_hex(payload);
    for bad in &invalid_metas {
        assert!(
            matches!(encode_save(bad, &clock), Err(SaveError::InvalidMeta(_) | SaveError::StaleGeneration { .. })),
            "encode_save must reject invalid meta {bad:?}"
        );

        let raw_hdr = format_header_json(
            "SIMIVO-SAVE/0001",
            SAVE_ENVELOPE_VERSION,
            &bad.schema_id,
            bad.schema_version,
            &bad.rules_version,
            &bad.scene_id,
            bad.world_generation,
            bad.saved_tick,
            bad.step_ns,
            bad.seed,
            payload.len(),
            &payload_sha,
            None,
        );
        let crafted = build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, raw_hdr.as_bytes(), payload);
        assert!(
            matches!(
                decode_save_raw(&crafted, DEFAULT_MAX_SAVE_BYTES),
                Err(SaveError::InvalidMeta(_)
                    | SaveError::StaleGeneration { .. }
                    | SaveError::UnsupportedSchemaVersion { found: 0, .. })
            ),
            "decode_save_raw must reject crafted invalid header {bad:?}"
        );
    }
}

#[test]
fn save_migration_registry_sequential_chain_and_negative_cases() {
    let schema = "simivo.test.mig";
    let mut reg = MigrationRegistry::new();

    // Negative registrations: from_version == 0, skipped step, identity, downgrade.
    assert_eq!(
        reg.register_step(schema, 0, 1, Ok),
        Err(SaveError::InvalidMigrationStep { schema: schema.to_string(), from_version: 0, to_version: 1 })
    );
    assert_eq!(
        reg.register_step(schema, 1, 3, Ok),
        Err(SaveError::InvalidMigrationStep { schema: schema.to_string(), from_version: 1, to_version: 3 })
    );
    assert_eq!(
        reg.register_step(schema, 2, 2, Ok),
        Err(SaveError::InvalidMigrationStep { schema: schema.to_string(), from_version: 2, to_version: 2 })
    );
    assert_eq!(
        reg.register_step(schema, 3, 2, Ok),
        Err(SaveError::InvalidMigrationStep { schema: schema.to_string(), from_version: 3, to_version: 2 })
    );

    // Register valid sequential steps v1 -> v2 -> v3.
    reg.register_step(schema, 1, 2, |mut doc| {
        let obj = doc.as_object_mut().ok_or_else(|| "expected json object".to_string())?;
        let base = obj.get("gold").and_then(|v| v.as_i64()).ok_or_else(|| "missing gold".to_string())?;
        obj.insert("gold".to_string(), (base + 25).into());
        obj.insert("v2_flag".to_string(), 2_i64.into());
        Ok(doc)
    })
    .unwrap();
    reg.register_step(schema, 2, 3, |mut doc| {
        let obj = doc.as_object_mut().ok_or_else(|| "expected json object".to_string())?;
        let v2_flag = obj.get("v2_flag").and_then(|v| v.as_i64()).ok_or_else(|| "v1->v2 must run first".to_string())?;
        obj.insert("v3_total".to_string(), (v2_flag * 100).into());
        Ok(doc)
    })
    .unwrap();

    assert!(reg.has_step(schema, 1));
    assert!(reg.has_step(schema, 2));
    assert!(!reg.has_step(schema, 3));

    // Duplicate registration rejected.
    assert_eq!(
        reg.register_step(schema, 1, 2, Ok),
        Err(SaveError::DuplicateMigration { schema: schema.to_string(), from_version: 1 })
    );

    // Encode v1 map payload and decode expecting v3 through decode_save.
    let mut v1_data: BTreeMap<String, i64> = BTreeMap::new();
    v1_data.insert("gold".to_string(), 100);
    let meta_v1 = base_meta(schema, 1, "rules-v1", "arena");
    let bytes_v1 = encode_save(&meta_v1, &v1_data).unwrap();

    let loaded_v3: simivo_save::LoadedSave<BTreeMap<String, i64>> =
        decode_save(&bytes_v1, schema, 3, Some("rules-v1"), Some(&reg), DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(loaded_v3.migrated_from, Some(1));
    assert_eq!(loaded_v3.payload.get("gold"), Some(&125));
    assert_eq!(loaded_v3.payload.get("v2_flag"), Some(&2));
    assert_eq!(loaded_v3.payload.get("v3_total"), Some(&200));

    // Determinism: migrating twice yields identical output.
    let loaded_v3_again: simivo_save::LoadedSave<BTreeMap<String, i64>> =
        decode_save(&bytes_v1, schema, 3, Some("rules-v1"), Some(&reg), DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(loaded_v3.payload, loaded_v3_again.payload);

    // Current version v3 -> v3 reports migrated_from == None.
    let meta_v3 = base_meta(schema, 3, "rules-v1", "arena");
    let bytes_v3 = encode_save(&meta_v3, &loaded_v3.payload).unwrap();
    let loaded_same: simivo_save::LoadedSave<BTreeMap<String, i64>> =
        decode_save(&bytes_v3, schema, 3, Some("rules-v1"), Some(&reg), DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert_eq!(loaded_same.migrated_from, None);
    assert_eq!(loaded_same.payload, loaded_v3.payload);

    // Missing step (v1 -> v4) and downgrade (v3 -> v1) fail cleanly.
    let raw_v1 = decode_save_raw(&bytes_v1, DEFAULT_MAX_SAVE_BYTES).unwrap();
    assert!(matches!(
        reg.migrate(schema, 1, 4, raw_v1.payload.clone()),
        Err(SaveError::MigrationMissing { schema: s, target_version: 4, .. }) if s == schema
    ));
    assert!(matches!(
        reg.migrate(schema, 3, 1, raw_v1.payload.clone()),
        Err(SaveError::UnsupportedSchemaVersion { .. } | SaveError::InvalidMigrationStep { .. })
    ));

    // Identity migration v1 -> v1 returns payload unchanged.
    let identical = reg.migrate(schema, 1, 1, raw_v1.payload.clone()).unwrap();
    assert_eq!(identical, raw_v1.payload);

    // Step closure returning Err propagates as MigrationFailed.
    let mut failing_reg = MigrationRegistry::new();
    failing_reg.register_step(schema, 1, 2, |_| Err("corrupt v1 field".to_string())).unwrap();
    assert!(matches!(
        failing_reg.migrate(schema, 1, 2, raw_v1.payload),
        Err(SaveError::MigrationFailed { schema: s, from_version: 1, to_version: 2, .. }) if s == schema
    ));
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct OrderRef {
    actor: u64,
    target: Option<u64>,
    escorts: Vec<u64>,
}

impl RemapEntities for OrderRef {
    fn remap_entities(&mut self, table: &EntityRemapTable) -> Result<(), SaveError> {
        self.actor = table.resolve(self.actor)?;
        self.target = table.resolve_opt(self.target)?;
        self.escorts = table.resolve_slice(&self.escorts)?;
        Ok(())
    }
}

#[test]
fn save_entity_remap_table_bijection_errors_and_atomic_remap_checked() {
    let mut table = EntityRemapTable::new();
    assert!(table.is_empty());
    table.insert(30, 300).unwrap();
    table.insert(10, 100).unwrap();
    table.insert(20, 200).unwrap();
    assert_eq!(table.len(), 3);
    assert!(table.contains_old(10));
    assert!(!table.contains_old(99));

    // Deterministic ascending old_id iteration regardless of insertion order.
    let pairs: Vec<(u64, u64)> = table.iter().collect();
    assert_eq!(pairs, vec![(10, 100), (20, 200), (30, 300)]);

    // Duplicate old ID and duplicate target ID rejections (insert and from_pairs).
    assert_eq!(table.insert(10, 999), Err(SaveError::DuplicateOldEntityId { old_id: 10 }));
    assert_eq!(table.insert(40, 200), Err(SaveError::DuplicateNewEntityId { new_id: 200 }));
    assert_eq!(EntityRemapTable::from_pairs([(1, 10), (1, 11)]), Err(SaveError::DuplicateOldEntityId { old_id: 1 }));
    assert_eq!(EntityRemapTable::from_pairs([(1, 10), (2, 10)]), Err(SaveError::DuplicateNewEntityId { new_id: 10 }));

    // Direct lookups and dangling rejections.
    assert_eq!(table.resolve(20), Ok(200));
    assert_eq!(table.resolve(77), Err(SaveError::DanglingEntityRef { old_id: 77 }));
    assert_eq!(table.resolve_opt(None), Ok(None));
    assert_eq!(table.resolve_opt(Some(30)), Ok(Some(300)));
    assert_eq!(table.resolve_opt(Some(77)), Err(SaveError::DanglingEntityRef { old_id: 77 }));
    assert_eq!(table.resolve_slice(&[30, 10]), Ok(vec![300, 100]));
    assert_eq!(table.resolve_slice(&[10, 77, 20]), Err(SaveError::DanglingEntityRef { old_id: 77 }));

    // remap_checked succeeds atomically on valid refs and leaves original untouched on dangling ref.
    let valid_order = OrderRef { actor: 10, target: Some(20), escorts: vec![30, 10] };
    let remapped = remap_checked(&valid_order, &table).unwrap();
    assert_eq!(remapped, OrderRef { actor: 100, target: Some(200), escorts: vec![300, 100] });
    assert_eq!(valid_order.actor, 10);

    let broken_order = OrderRef { actor: 10, target: Some(20), escorts: vec![30, 888] };
    assert_eq!(remap_checked(&broken_order, &table), Err(SaveError::DanglingEntityRef { old_id: 888 }));
    assert_eq!(broken_order.actor, 10, "original order must remain completely untouched on failed remap");
    assert_eq!(broken_order.escorts, vec![30, 888]);

    // RemapEntities on CommandQueueState and DelayedEventQueue.
    let mut cmd_q: CommandQueueState<OrderRef> = CommandQueueState::new(1, 8).unwrap();
    cmd_q.enqueue(10, 1, valid_order.clone()).unwrap();
    let remapped_cmd_q = remap_checked(&cmd_q, &table).unwrap();
    assert_eq!(remapped_cmd_q.entries()[0].payload, remapped);

    cmd_q.enqueue(11, 1, broken_order).unwrap();
    assert_eq!(remap_checked(&cmd_q, &table), Err(SaveError::DanglingEntityRef { old_id: 888 }));
    assert_eq!(cmd_q.entries()[0].payload.actor, 10, "original queue untouched on dangling second entry");

    let mut evt_q: DelayedEventQueue<OrderRef> = DelayedEventQueue::new(1, 8).unwrap();
    evt_q.schedule(20, 5, 1, valid_order).unwrap();
    let remapped_evt_q = remap_checked(&evt_q, &table).unwrap();
    assert_eq!(remapped_evt_q.entries()[0].payload, remapped);
}

// ============================================================================
// 3. Runtime Determinism Helpers & Atomic Live-World No-Contamination Proof
// ============================================================================

#[test]
fn runtime_clock_rng_command_and_delayed_event_queues_roundtrip_determinism() {
    // --- SimClockState ---
    assert!(matches!(SimClockState::new(0, 1), Err(SaveError::InvalidClockState(_))));
    assert!(matches!(
        SimClockState::new(FIXED_STEP_NS, 0),
        Err(SaveError::InvalidClockState(_) | SaveError::StaleGeneration { .. })
    ));

    let mut clock_unbroken = SimClockState::new(FIXED_STEP_NS, 1).unwrap();
    clock_unbroken.validate().unwrap();
    assert_eq!(clock_unbroken.advance(35_000_000, 10).unwrap(), 1);
    assert_eq!(clock_unbroken.accumulator_ns, 15_000_000);
    assert_eq!(clock_unbroken.step_once().unwrap(), 1);
    assert_eq!(clock_unbroken.sim_time_ns(), 35_000_000);

    // Invalid clock states fail validate().
    let bad_acc = SimClockState { accumulator_ns: FIXED_STEP_NS, ..clock_unbroken };
    assert!(matches!(bad_acc.validate(), Err(SaveError::InvalidClockState(_))));
    let bad_step = SimClockState { step_ns: 0, ..clock_unbroken };
    assert!(matches!(bad_step.validate(), Err(SaveError::InvalidClockState(_))));

    // Save/load round-trip of clock continues bit-for-bit identically.
    let meta = base_meta("simivo.test.rt", 1, "rules-v1", "arena");
    let clock_bytes = encode_save(&meta, &clock_unbroken).unwrap();
    let mut clock_restored: SimClockState =
        decode_save(&clock_bytes, "simivo.test.rt", 1, Some("rules-v1"), None, DEFAULT_MAX_SAVE_BYTES).unwrap().payload;
    assert_eq!(clock_restored.digest(), clock_unbroken.digest());
    for elapsed in [25_000_000_u64, 10_000_000, 75_000_000, 200_000_000] {
        let s1 = clock_unbroken.advance(elapsed, 3).unwrap();
        let s2 = clock_restored.advance(elapsed, 3).unwrap();
        assert_eq!(s1, s2);
        assert!(s1 <= 3);
        for _ in 0..s1 {
            assert_eq!(clock_unbroken.step_once().unwrap(), clock_restored.step_once().unwrap());
        }
        clock_restored.validate().unwrap();
        assert_eq!(clock_restored, clock_unbroken);
        assert_eq!(clock_restored.digest(), clock_unbroken.digest());
    }

    // --- DeterministicRng (SplitMix64) ---
    let mut rng_unbroken = DeterministicRng::from_seed(UNIFIED_SEED);
    assert_eq!(rng_unbroken.next_range_u64(0), 0);
    assert_eq!(rng_unbroken.next_range_u64(1), 0);
    for _ in 0..64 {
        let v = rng_unbroken.next_range_u64(97);
        assert!(v < 97);
        let _ = rng_unbroken.next_u32();
    }
    let rng_snap = rng_unbroken.snapshot();
    assert!(rng_snap.draws >= 128);
    let rng_bytes = encode_save(&meta, &rng_snap).unwrap();
    let loaded_rng_snap: RngState =
        decode_save(&rng_bytes, "simivo.test.rt", 1, Some("rules-v1"), None, DEFAULT_MAX_SAVE_BYTES).unwrap().payload;
    let mut rng_restored = DeterministicRng::from_snapshot(loaded_rng_snap);
    assert_eq!(rng_restored.digest(), rng_unbroken.digest());
    for _ in 0..500 {
        assert_eq!(rng_restored.next_u64(), rng_unbroken.next_u64());
        assert_eq!(rng_restored.next_u32(), rng_unbroken.next_u32());
        assert_eq!(rng_restored.next_range_u64(997), rng_unbroken.next_range_u64(997));
    }
    assert_eq!(rng_restored.digest(), rng_unbroken.digest());

    // --- CommandQueueState<u64> ---
    let mut cmd_unbroken: CommandQueueState<u64> = CommandQueueState::new(3, 4).unwrap();
    assert_eq!(cmd_unbroken.world_generation(), 3);
    assert_eq!(cmd_unbroken.enqueue(10, 2, 999), Err(SaveError::StaleGeneration { expected: 3, found: 2 }));
    assert_eq!(cmd_unbroken.enqueue(10, 0, 999), Err(SaveError::StaleGeneration { expected: 3, found: 0 }));

    let s1 = cmd_unbroken.enqueue(15, 3, 150).unwrap();
    let s2 = cmd_unbroken.enqueue(10, 3, 100).unwrap();
    let s3 = cmd_unbroken.enqueue(10, 3, 101).unwrap();
    let s4 = cmd_unbroken.enqueue(20, 3, 200).unwrap();
    assert!(s1 < s2 && s2 < s3 && s3 < s4);
    assert_eq!(cmd_unbroken.enqueue(25, 3, 250), Err(SaveError::QueueCapacityExceeded { max_entries: 4 }));
    cmd_unbroken.validate(10).unwrap();

    let cmd_bytes = encode_save(&meta, &cmd_unbroken).unwrap();
    let mut cmd_restored: CommandQueueState<u64> =
        decode_save(&cmd_bytes, "simivo.test.rt", 1, Some("rules-v1"), None, DEFAULT_MAX_SAVE_BYTES).unwrap().payload;
    cmd_restored.validate(10).unwrap();
    assert_eq!(cmd_restored.next_seq(), cmd_unbroken.next_seq());

    let d1 = cmd_unbroken.drain_due(10);
    let d2 = cmd_restored.drain_due(10);
    assert_eq!(d1, d2);
    assert_eq!(d1.iter().map(|c| c.payload).collect::<Vec<_>>(), vec![100, 101]);
    assert_eq!(cmd_unbroken.drain_due(25), cmd_restored.drain_due(25));

    // Reset command queue for newer generation rejects old gen and non-increasing gen.
    cmd_restored.enqueue(30, 3, 300).unwrap();
    assert!(matches!(
        cmd_restored.reset_for_generation(3),
        Err(SaveError::StaleGeneration { .. } | SaveError::InvalidQueueState(_))
    ));
    assert_eq!(cmd_restored.reset_for_generation(4).unwrap(), 1);
    assert!(cmd_restored.is_empty());
    assert_eq!(cmd_restored.enqueue(31, 3, 301), Err(SaveError::StaleGeneration { expected: 4, found: 3 }));

    // Tampered CommandQueueState deserialized from crafted JSON must fail validate(min_tick):
    // tick < min_tick, unsorted entries, generation mismatch, and capacity overflow.
    for (label, tampered_cmd_json) in [
        (
            "past_tick",
            br#"{"world_generation":3,"next_seq":4,"max_entries":4,"entries":[{"seq":1,"execute_tick":5,"generation":3,"payload":1}]}"#.as_slice(),
        ),
        (
            "unsorted",
            br#"{"world_generation":3,"next_seq":4,"max_entries":4,"entries":[{"seq":1,"execute_tick":20,"generation":3,"payload":1},{"seq":2,"execute_tick":12,"generation":3,"payload":2}]}"#.as_slice(),
        ),
        (
            "wrong_gen",
            br#"{"world_generation":3,"next_seq":4,"max_entries":4,"entries":[{"seq":1,"execute_tick":12,"generation":2,"payload":1}]}"#.as_slice(),
        ),
        (
            "over_capacity",
            br#"{"world_generation":3,"next_seq":4,"max_entries":1,"entries":[{"seq":1,"execute_tick":12,"generation":3,"payload":1},{"seq":2,"execute_tick":13,"generation":3,"payload":2}]}"#.as_slice(),
        ),
    ] {
        let hdr_tampered_cmd = format_header_json(
            "SIMIVO-SAVE/0001",
            SAVE_ENVELOPE_VERSION,
            "simivo.test.rt",
            1,
            "rules-v1",
            "arena",
            3,
            10,
            FIXED_STEP_NS,
            UNIFIED_SEED,
            tampered_cmd_json.len(),
            &sha256_hex(tampered_cmd_json),
            None,
        );
        let env_tampered_cmd =
            build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_tampered_cmd.as_bytes(), tampered_cmd_json);
        let loaded_bad_cmd: CommandQueueState<u64> =
            decode_save(&env_tampered_cmd, "simivo.test.rt", 1, Some("rules-v1"), None, DEFAULT_MAX_SAVE_BYTES)
                .unwrap()
                .payload;
        assert!(
            matches!(
                loaded_bad_cmd.validate(10),
                Err(SaveError::InvalidQueueState(_) | SaveError::StaleGeneration { .. } | SaveError::QueueCapacityExceeded { .. })
            ),
            "tampered CommandQueueState '{label}' must fail validate(10)"
        );
    }

    // --- DelayedEventQueue<u64> ---
    let mut evt_unbroken: DelayedEventQueue<u64> = DelayedEventQueue::new(2, 5).unwrap();
    assert_eq!(evt_unbroken.schedule(50, 1, 1, 999), Err(SaveError::StaleGeneration { expected: 2, found: 1 }));
    evt_unbroken.schedule(50, 1, 2, 1001).unwrap();
    evt_unbroken.schedule(50, 10, 2, 1002).unwrap();
    evt_unbroken.schedule(50, 10, 2, 1003).unwrap();
    evt_unbroken.schedule(50, 5, 2, 1004).unwrap();
    evt_unbroken.schedule(40, 1, 2, 1000).unwrap();
    assert_eq!(evt_unbroken.schedule(60, 1, 2, 1005), Err(SaveError::QueueCapacityExceeded { max_entries: 5 }));
    evt_unbroken.validate(40).unwrap();

    let evt_bytes = encode_save(&meta, &evt_unbroken).unwrap();
    let mut evt_restored: DelayedEventQueue<u64> =
        decode_save(&evt_bytes, "simivo.test.rt", 1, Some("rules-v1"), None, DEFAULT_MAX_SAVE_BYTES).unwrap().payload;
    evt_restored.validate(40).unwrap();

    // Strict (deliver_tick, Reverse(priority), seq) delivery order!
    let drained_u = evt_unbroken.drain_due(50);
    let drained_r = evt_restored.drain_due(50);
    assert_eq!(drained_u, drained_r);
    assert_eq!(drained_u.iter().map(|e| e.payload).collect::<Vec<_>>(), vec![1000, 1002, 1003, 1004, 1001]);

    // Reset delayed event queue invalidates prior generation.
    evt_restored.schedule(70, 3, 2, 700).unwrap();
    assert_eq!(evt_restored.reset_for_generation(5).unwrap(), 1);
    assert_eq!(evt_restored.schedule(71, 3, 2, 701), Err(SaveError::StaleGeneration { expected: 5, found: 2 }));

    // Tampered DelayedEventQueue with wrong priority sort order or past tick fails validate(min_tick).
    let tampered_evt_json = br#"{"world_generation":2,"next_seq":3,"max_entries":4,"entries":[{"seq":1,"deliver_tick":50,"priority":1,"generation":2,"payload":1},{"seq":2,"deliver_tick":50,"priority":9,"generation":2,"payload":2}]}"#;
    let hdr_tampered_evt = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        "simivo.test.rt",
        1,
        "rules-v1",
        "arena",
        2,
        40,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        tampered_evt_json.len(),
        &sha256_hex(tampered_evt_json),
        None,
    );
    let env_tampered_evt =
        build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_tampered_evt.as_bytes(), tampered_evt_json);
    let loaded_bad_evt: DelayedEventQueue<u64> =
        decode_save(&env_tampered_evt, "simivo.test.rt", 1, Some("rules-v1"), None, DEFAULT_MAX_SAVE_BYTES)
            .unwrap()
            .payload;
    assert!(matches!(loaded_bad_evt.validate(40), Err(SaveError::InvalidQueueState(_))));
}

// ============================================================================
// 4. Dual-Gameplay Harnesses & Atomic Live-World No-Contamination Proof
// ============================================================================

/// Compact serializable RTS unit wire record: `(entity_id, unit_tag, faction, hp, pos_x, pos_y, target_id)`.
type RtsUnitWire = (u64, u32, u8, i32, i32, i32, Option<u64>);
/// Compact serializable RTS command: `(kind, actor_id, target_id, value)`.
/// `kind`: 1 = retarget, 2 = boost_hp, 3 = queue_build.
type RtsCmdWire = (u8, u64, Option<u64>, i32);
/// Compact serializable RTS delayed event: `(kind, faction, target_id, amount)`.
/// `kind`: 1 = spawn_unit, 2 = artillery_strike.
type RtsEventWire = (u8, u8, Option<u64>, i32);
/// Economy & match summary: `(credits_a, credits_b, power_a, power_b, next_entity_id, next_unit_tag, outcome)`.
type RtsMetaWire = (i64, i64, i64, i64, u64, u32, u8);
type RtsWorldBody = (
    SimClockState,
    RngState,
    CommandQueueState<RtsCmdWire>,
    DelayedEventQueue<RtsEventWire>,
    Vec<RtsUnitWire>,
    RtsMetaWire,
);
type RtsSnapshotEnvelope = QueuedCommand<RtsWorldBody>;

const RTS_SCHEMA_ID: &str = "simivo.test.tactical_rts";
const RTS_SCHEMA_VERSION: u32 = 1;
const RTS_RULES_VERSION: &str = "tactical-rts-r8-v1";

#[derive(Clone, Debug)]
struct RtsUnit {
    entity_id: u64,
    unit_tag: u32,
    faction: u8,
    hp: i32,
    pos_x: i32,
    pos_y: i32,
    target_id: Option<u64>,
}

#[derive(Clone, Debug)]
struct RtsScene {
    clock: SimClockState,
    rng: DeterministicRng,
    units: HandleTable<RtsUnit>,
    id_to_handle: BTreeMap<u64, ScopedHandle>,
    legacy_id_remap: EntityRemapTable,
    commands: CommandQueueState<RtsCmdWire>,
    delayed_events: DelayedEventQueue<RtsEventWire>,
    radio: SceneQueue<u64>,
    credits: [i64; 2],
    power: [i64; 2],
    next_entity_id: u64,
    next_unit_tag: u32,
    outcome: u8,
    refuse_enter: bool,
}

impl RtsScene {
    fn new_match(scene_gen: SceneGeneration, seed: u64) -> Self {
        let mut scene = Self {
            clock: SimClockState::new(FIXED_STEP_NS, 1).expect("valid clock"),
            rng: DeterministicRng::from_seed(seed),
            units: HandleTable::new(scene_gen).expect("valid handle table"),
            id_to_handle: BTreeMap::new(),
            legacy_id_remap: EntityRemapTable::new(),
            commands: CommandQueueState::new(1, 64).expect("valid cmd queue"),
            delayed_events: DelayedEventQueue::new(1, 64).expect("valid event queue"),
            radio: SceneQueue::new(scene_gen, 32).expect("valid scene queue"),
            credits: [500, 500],
            power: [100, 100],
            next_entity_id: 1,
            next_unit_tag: 1,
            outcome: 0,
            refuse_enter: false,
        };
        // Spawn initial squads for factions 0 and 1.
        let a1 = scene.spawn_unit(0, 180, 10, 10, None);
        let a2 = scene.spawn_unit(0, 160, 14, 18, None);
        let b1 = scene.spawn_unit(1, 180, 90, 12, Some(a1));
        let b2 = scene.spawn_unit(1, 160, 86, 20, Some(a2));
        scene.set_target(a1, Some(b1));
        scene.set_target(a2, Some(b2));

        // Schedule deterministic player commands & delayed events spanning across T_snap = 80.
        let wg = scene.clock.world_generation;
        scene.commands.enqueue(25, wg, (2, a1, None, 30)).unwrap();
        scene.commands.enqueue(55, wg, (3, a2, None, 150)).unwrap();
        scene.commands.enqueue(85, wg, (1, a1, Some(b2), 0)).unwrap();
        scene.commands.enqueue(110, wg, (2, b1, None, 25)).unwrap();
        scene.commands.enqueue(145, wg, (3, a1, None, 140)).unwrap();

        scene.delayed_events.schedule(40, 5, wg, (1, 0, None, 150)).unwrap();
        scene.delayed_events.schedule(82, 10, wg, (2, 0, Some(b1), 45)).unwrap();
        scene.delayed_events.schedule(90, 20, wg, (1, 1, None, 165)).unwrap();
        scene.delayed_events.schedule(105, 15, wg, (2, 1, Some(a2), 35)).unwrap();
        scene.delayed_events.schedule(150, 8, wg, (1, 0, None, 175)).unwrap();
        scene
    }

    fn spawn_unit(&mut self, faction: u8, hp: i32, pos_x: i32, pos_y: i32, target_id: Option<u64>) -> u64 {
        let entity_id = self.next_entity_id;
        self.next_entity_id += 1;
        let unit_tag = self.next_unit_tag;
        self.next_unit_tag += 1;
        let unit = RtsUnit { entity_id, unit_tag, faction, hp, pos_x, pos_y, target_id };
        let handle = self.units.insert(unit).expect("insert unit");
        self.id_to_handle.insert(entity_id, handle);
        entity_id
    }

    fn resolve_live_id(&self, raw_id: u64) -> Option<u64> {
        if self.id_to_handle.contains_key(&raw_id) {
            return Some(raw_id);
        }
        self.legacy_id_remap.resolve(raw_id).ok().filter(|id| self.id_to_handle.contains_key(id))
    }

    fn set_target(&mut self, actor_id: u64, target_id: Option<u64>) {
        let Some(live_actor) = self.resolve_live_id(actor_id) else {
            return;
        };
        let live_target = target_id.and_then(|tid| self.resolve_live_id(tid));
        if let Some(&handle) = self.id_to_handle.get(&live_actor)
            && let Ok(u) = self.units.get_mut(handle)
        {
            u.target_id = live_target;
        }
    }

    fn step_one_tick(&mut self) {
        let due = self.clock.advance(FIXED_STEP_NS, 1).expect("clock advance");
        assert_eq!(due, 1);
        let tick = self.clock.step_once().expect("clock step");

        // Economy tick.
        self.credits[0] += 7 + (self.power[0] / 25);
        self.credits[1] += 7 + (self.power[1] / 25);

        // Drain due player commands.
        let wg = self.clock.world_generation;
        for cmd in self.commands.drain_due(tick) {
            let (kind, actor_id, target_id, value) = cmd.payload;
            match kind {
                1 => self.set_target(actor_id, target_id),
                2 => {
                    if let Some(live_actor) = self.resolve_live_id(actor_id)
                        && let Some(&h) = self.id_to_handle.get(&live_actor)
                        && let Ok(u) = self.units.get_mut(h)
                    {
                        u.hp += value;
                    }
                }
                3 => {
                    let faction = self
                        .resolve_live_id(actor_id)
                        .and_then(|id| self.id_to_handle.get(&id))
                        .and_then(|&h| self.units.get(h).ok())
                        .map_or(0, |u| u.faction);
                    if self.credits[usize::from(faction)] >= 100 {
                        self.credits[usize::from(faction)] -= 100;
                        let _ = self.delayed_events.schedule(tick + 12, 12, wg, (1, faction, None, value));
                    }
                }
                _ => {}
            }
        }

        // Drain due delayed events in strict (deliver_tick, Reverse(priority), seq) order.
        for evt in self.delayed_events.drain_due(tick) {
            let (kind, faction, target_id, amount) = evt.payload;
            match kind {
                1 => {
                    let spawn_x = if faction == 0 { 12 } else { 88 };
                    let spawn_y = 10 + (self.rng.next_range_u64(30) as i32);
                    let _ = self.spawn_unit(faction, amount, spawn_x, spawn_y, None);
                }
                2 => {
                    if let Some(tid) = target_id
                        && let Some(live_tid) = self.resolve_live_id(tid)
                        && let Some(&h) = self.id_to_handle.get(&live_tid)
                        && let Ok(u) = self.units.get_mut(h)
                    {
                        u.hp -= amount;
                    }
                }
                _ => {}
            }
        }

        // Movement and deterministic combat pass ordered by logical unit_tag (invariant to entity ID remap).
        let mut ordered_units: Vec<(u32, u64, ScopedHandle)> =
            self.units.iter().map(|(h, u)| (u.unit_tag, u.entity_id, h)).collect();
        ordered_units.sort_by_key(|(tag, _, _)| *tag);

        let mut damage_events: Vec<(u64, i32)> = Vec::new();
        for &(_, _, handle) in &ordered_units {
            let (faction, pos_x, current_target) = match self.units.get(handle) {
                Ok(u) if u.hp > 0 => (u.faction, u.pos_x, u.target_id),
                _ => continue,
            };
            // Resolve live target or pick lowest-tag living enemy deterministically.
            let target_id = match current_target {
                Some(tid)
                    if self
                        .id_to_handle
                        .get(&tid)
                        .and_then(|&th| self.units.get(th).ok())
                        .is_some_and(|tu| tu.hp > 0) =>
                {
                    Some(tid)
                }
                _ => ordered_units.iter().find_map(|&(_, eid, eh)| {
                    self.units.get(eh).ok().filter(|tu| tu.faction != faction && tu.hp > 0).map(|_| eid)
                }),
            };
            if let Some(tid) = target_id {
                let target_x = self.units.get(self.id_to_handle[&tid]).unwrap().pos_x;
                let step_x = (target_x - pos_x).signum();
                let u_mut = self.units.get_mut(handle).unwrap();
                u_mut.target_id = Some(tid);
                if (target_x - pos_x).abs() > 8 {
                    u_mut.pos_x += step_x * 2;
                } else {
                    let dmg = 4 + (self.rng.next_range_u64(5) as i32);
                    damage_events.push((tid, dmg));
                }
            }
        }

        for (tid, dmg) in damage_events {
            if let Some(&h) = self.id_to_handle.get(&tid)
                && let Ok(u) = self.units.get_mut(h)
            {
                u.hp -= dmg;
            }
        }

        // Despawn destroyed units.
        let dead: Vec<(u64, ScopedHandle)> =
            self.units.iter().filter(|(_, u)| u.hp <= 0).map(|(h, u)| (u.entity_id, h)).collect();
        for (eid, h) in dead {
            let _ = self.units.remove(h);
            self.id_to_handle.remove(&eid);
        }

        // Update outcome flag.
        let alive_a = self.units.iter().filter(|(_, u)| u.faction == 0).count();
        let alive_b = self.units.iter().filter(|(_, u)| u.faction == 1).count();
        self.outcome = match (alive_a > 0, alive_b > 0) {
            (true, true) => 0,
            (true, false) => 1,
            (false, true) => 2,
            (false, false) => 3,
        };
    }

    fn digest(&self) -> u64 {
        let mut h = fnv1a_init();
        fnv1a_mix_u64(&mut h, self.clock.digest());
        fnv1a_mix_u64(&mut h, self.rng.digest());
        fnv1a_mix_i64(&mut h, self.credits[0]);
        fnv1a_mix_i64(&mut h, self.credits[1]);
        fnv1a_mix_i64(&mut h, self.power[0]);
        fnv1a_mix_i64(&mut h, self.power[1]);
        fnv1a_mix_u64(&mut h, u64::from(self.outcome));
        fnv1a_mix_u64(&mut h, self.commands.len() as u64);
        fnv1a_mix_u64(&mut h, self.commands.next_seq());
        fnv1a_mix_u64(&mut h, self.delayed_events.len() as u64);
        fnv1a_mix_u64(&mut h, self.delayed_events.next_seq());

        let mut units: Vec<&RtsUnit> = self.units.iter().map(|(_, u)| u).collect();
        units.sort_by_key(|u| u.unit_tag);
        fnv1a_mix_u64(&mut h, units.len() as u64);
        for u in units {
            fnv1a_mix_u64(&mut h, u64::from(u.unit_tag));
            fnv1a_mix_u64(&mut h, u64::from(u.faction));
            fnv1a_mix_i32(&mut h, u.hp);
            fnv1a_mix_i32(&mut h, u.pos_x);
            fnv1a_mix_i32(&mut h, u.pos_y);
            let target_tag = u
                .target_id
                .and_then(|tid| self.id_to_handle.get(&tid))
                .and_then(|&th| self.units.get(th).ok())
                .map_or(0_u64, |tu| u64::from(tu.unit_tag));
            fnv1a_mix_u64(&mut h, target_tag);
        }
        h
    }

    fn export_snapshot(&self) -> (SaveMeta, RtsSnapshotEnvelope) {
        let mut units: Vec<RtsUnitWire> = self
            .units
            .iter()
            .map(|(_, u)| (u.entity_id, u.unit_tag, u.faction, u.hp, u.pos_x, u.pos_y, u.target_id))
            .collect();
        units.sort_by_key(|u| u.1);

        let meta = SaveMeta {
            schema_id: RTS_SCHEMA_ID.to_string(),
            schema_version: RTS_SCHEMA_VERSION,
            rules_version: RTS_RULES_VERSION.to_string(),
            scene_id: "combat/skirmish".to_string(),
            world_generation: self.clock.world_generation,
            saved_tick: self.clock.tick,
            step_ns: self.clock.step_ns,
            seed: UNIFIED_SEED,
        };
        let envelope = QueuedCommand {
            seq: 1,
            execute_tick: self.clock.tick,
            generation: self.clock.world_generation,
            payload: (
                self.clock,
                self.rng.snapshot(),
                self.commands.clone(),
                self.delayed_events.clone(),
                units,
                (
                    self.credits[0],
                    self.credits[1],
                    self.power[0],
                    self.power[1],
                    self.next_entity_id,
                    self.next_unit_tag,
                    self.outcome,
                ),
            ),
        };
        (meta, envelope)
    }

    /// Build a fully validated, entity-remapped fresh `RtsScene` from decoded snapshot bytes.
    /// Any validation or remap error fails on the temporary copy without touching any live world.
    fn from_snapshot_envelope(
        envelope: RtsSnapshotEnvelope,
        new_scene_gen: SceneGeneration,
        id_remap_offset: u64,
    ) -> Result<Self, SaveError> {
        let (clock, rng_state, raw_commands, raw_events, raw_units, meta_wire) = envelope.payload;
        clock.validate()?;
        raw_commands.validate(clock.tick)?;
        raw_events.validate(clock.tick)?;
        if raw_commands.world_generation() != clock.world_generation {
            return Err(SaveError::StaleGeneration {
                expected: clock.world_generation,
                found: raw_commands.world_generation(),
            });
        }
        if raw_events.world_generation() != clock.world_generation {
            return Err(SaveError::StaleGeneration {
                expected: clock.world_generation,
                found: raw_events.world_generation(),
            });
        }

        // Construct bijective EntityRemapTable for all saved entity IDs.
        let mut remap = EntityRemapTable::new();
        let mut max_new_id = 0_u64;
        for &(old_id, ..) in &raw_units {
            let new_id = old_id + id_remap_offset;
            remap.insert(old_id, new_id)?;
            max_new_id = max_new_id.max(new_id);
        }

        let mut units =
            HandleTable::new(new_scene_gen).map_err(|_| SaveError::InvalidMeta("invalid scene generation"))?;
        let mut id_to_handle = BTreeMap::new();
        for (old_id, unit_tag, faction, hp, pos_x, pos_y, target_id) in raw_units {
            let new_id = remap.resolve(old_id)?;
            let remapped_target = match target_id {
                Some(tid) if remap.contains_old(tid) => Some(remap.resolve(tid)?),
                _ => None,
            };
            let h = units
                .insert(RtsUnit { entity_id: new_id, unit_tag, faction, hp, pos_x, pos_y, target_id: remapped_target })
                .map_err(|_| SaveError::InvalidMeta("handle table capacity exceeded"))?;
            id_to_handle.insert(new_id, h);
        }

        // Preserve deserialized command & delayed-event queues verbatim (keeping exact `next_seq`
        // and entry `seq` continuity) while storing the bijective `EntityRemapTable` for resolving
        // pre-save entity IDs inside queued payloads.
        let (credits_a, credits_b, power_a, power_b, saved_next_id, next_unit_tag, outcome) = meta_wire;
        Ok(Self {
            clock,
            rng: DeterministicRng::from_snapshot(rng_state),
            units,
            id_to_handle,
            legacy_id_remap: remap,
            commands: raw_commands,
            delayed_events: raw_events,
            radio: SceneQueue::new(new_scene_gen, 32).map_err(|_| SaveError::InvalidMeta("invalid scene queue"))?,
            credits: [credits_a, credits_b],
            power: [power_a, power_b],
            next_entity_id: saved_next_id.max(max_new_id + 1),
            next_unit_tag,
            outcome,
            refuse_enter: false,
        })
    }
}

impl SceneInstance<Vec<String>> for RtsScene {
    fn on_enter(&mut self, ctx: &mut Vec<String>, handle: &SceneHandle) -> Result<(), String> {
        ctx.push(format!("enter:rts:{}:{}", handle.id, handle.generation.raw()));
        if self.refuse_enter {
            return Err("rts on_enter refused".to_string());
        }
        Ok(())
    }

    fn on_exit(&mut self, ctx: &mut Vec<String>, handle: &SceneHandle) {
        ctx.push(format!("exit:rts:{}:{}", handle.id, handle.generation.raw()));
    }

    fn on_unload(&mut self, ctx: &mut Vec<String>, handle: &SceneHandle) {
        ctx.push(format!("unload:rts:{}:{}", handle.id, handle.generation.raw()));
    }
}

fn try_transactional_rts_load(
    manager: &mut SceneManager<RtsScene>,
    bytes: &[u8],
    hooks: &mut Vec<String>,
    force_enter_failure: bool,
) -> Result<SceneHandle, String> {
    let loaded: simivo_save::LoadedSave<RtsSnapshotEnvelope> =
        decode_save(bytes, RTS_SCHEMA_ID, RTS_SCHEMA_VERSION, Some(RTS_RULES_VERSION), None, DEFAULT_MAX_SAVE_BYTES)
            .map_err(|e| format!("save:{e}"))?;

    let target_scene_id = SceneId::new(loaded.header.scene_id.as_str()).map_err(|e| format!("scene:{e}"))?;
    let restored_gen = SceneGeneration::new(loaded.header.world_generation);
    let current_gen = manager.active_handle().map_or(0, |h| h.generation.raw());
    let next_scene_gen = SceneGeneration::new(current_gen.max(restored_gen.raw()) + 1);

    let mut candidate =
        RtsScene::from_snapshot_envelope(loaded.payload, next_scene_gen, 1000).map_err(|e| format!("state:{e}"))?;
    candidate.refuse_enter = force_enter_failure;

    manager
        .restore_instance(&target_scene_id, candidate, restored_gen, hooks, loaded.header.saved_tick)
        .map_err(|e| format!("mount:{e}"))
}

#[test]
fn atomic_live_world_zero_contamination_against_all_corrupt_saves() {
    let mut live_mgr: SceneManager<RtsScene> = SceneManager::new(64);
    let mut twin_mgr: SceneManager<RtsScene> = SceneManager::new(64);
    for mgr in [&mut live_mgr, &mut twin_mgr] {
        mgr.register(
            descriptor("combat/skirmish", RTS_SCHEMA_ID, RTS_SCHEMA_VERSION, true),
            |g| Ok(RtsScene::new_match(g, UNIFIED_SEED)),
            0,
        )
        .unwrap();
    }

    let mut live_hooks = Vec::new();
    let mut twin_hooks = Vec::new();
    let live_handle = live_mgr.load(&scene_id("combat/skirmish"), &mut live_hooks, 0).unwrap();
    let _twin_handle = twin_mgr.load(&scene_id("combat/skirmish"), &mut twin_hooks, 0).unwrap();

    for _ in 0..50 {
        live_mgr.active_mut().unwrap().step_one_tick();
        twin_mgr.active_mut().unwrap().step_one_tick();
    }
    live_mgr.active_mut().unwrap().radio.push_for_generation(live_handle.generation, 777).unwrap();

    let (valid_meta, valid_env) = live_mgr.active().unwrap().export_snapshot();
    let valid_bytes = encode_save(&valid_meta, &valid_env).unwrap();

    // Record complete live-world baseline before feeding corrupt saves.
    let before_digest = live_mgr.active().unwrap().digest();
    let before_tick = live_mgr.active().unwrap().clock.tick;
    let before_rng = live_mgr.active().unwrap().rng.snapshot();
    let before_units = live_mgr.active().unwrap().units.len();
    let before_cmds = live_mgr.active().unwrap().commands.len();
    let before_events = live_mgr.active().unwrap().delayed_events.len();
    let before_radio = live_mgr.active().unwrap().radio.len();

    // Build exhaustive corpus of adversarial corrupt / mismatched / invalid saves.
    let mut bad_saves: Vec<(&str, Vec<u8>)> = vec![
        ("empty", Vec::new()),
        ("truncated_prefix", valid_bytes[..12].to_vec()),
        ("truncated_trailer", valid_bytes[..valid_bytes.len() - 1].to_vec()),
    ];

    let mut trailing = valid_bytes.clone();
    trailing.push(0x42);
    bad_saves.push(("trailing_byte", trailing));

    let mut flipped_trailer = valid_bytes.clone();
    let last = flipped_trailer.len() - 1;
    flipped_trailer[last] ^= 0x80;
    bad_saves.push(("envelope_checksum_flip", flipped_trailer));

    // Payload tamper with recomputed outer SHA-256 (PayloadChecksumMismatch).
    let hdr_len = u32::from_le_bytes(valid_bytes[20..24].try_into().unwrap()) as usize;
    let mut bad_payload_sha = valid_bytes[..valid_bytes.len() - 32].to_vec();
    bad_payload_sha[24 + hdr_len + 2] ^= 0x01;
    let outer = sha256_bytes(&bad_payload_sha);
    bad_payload_sha.extend_from_slice(&outer);
    bad_saves.push(("payload_checksum_mismatch", bad_payload_sha));

    // Wrong magic, wrong envelope version, malformed payload JSON, null root payload, unknown field.
    let small_payload = b"{\"seq\":1,\"execute_tick\":50,\"generation\":1,\"payload\":[]}";
    let small_hdr = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        RTS_SCHEMA_ID,
        RTS_SCHEMA_VERSION,
        RTS_RULES_VERSION,
        "combat/skirmish",
        1,
        50,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        small_payload.len(),
        &sha256_hex(small_payload),
        None,
    );
    bad_saves.push((
        "invalid_magic",
        build_raw_envelope(b"BAD-MAGIC-000000", SAVE_ENVELOPE_VERSION, small_hdr.as_bytes(), small_payload),
    ));
    bad_saves.push(("bad_envelope_version", build_raw_envelope(SAVE_MAGIC, 99, small_hdr.as_bytes(), small_payload)));

    let malformed_json = b"{not-json";
    let hdr_malformed = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        RTS_SCHEMA_ID,
        RTS_SCHEMA_VERSION,
        RTS_RULES_VERSION,
        "combat/skirmish",
        1,
        50,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        malformed_json.len(),
        &sha256_hex(malformed_json),
        None,
    );
    bad_saves.push((
        "malformed_json",
        build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_malformed.as_bytes(), malformed_json),
    ));

    let null_payload = b"null";
    let hdr_null = format_header_json(
        "SIMIVO-SAVE/0001",
        SAVE_ENVELOPE_VERSION,
        RTS_SCHEMA_ID,
        RTS_SCHEMA_VERSION,
        RTS_RULES_VERSION,
        "combat/skirmish",
        1,
        50,
        FIXED_STEP_NS,
        UNIFIED_SEED,
        null_payload.len(),
        &sha256_hex(null_payload),
        None,
    );
    bad_saves.push((
        "null_root_payload",
        build_raw_envelope(SAVE_MAGIC, SAVE_ENVELOPE_VERSION, hdr_null.as_bytes(), null_payload),
    ));

    // Wrong schema_id, wrong rules_version, future schema_version.
    let mut wrong_schema = valid_meta.clone();
    wrong_schema.schema_id = "simivo.wrong.schema".to_string();
    bad_saves.push(("wrong_schema", encode_save(&wrong_schema, &valid_env).unwrap()));

    let mut wrong_rules = valid_meta.clone();
    wrong_rules.rules_version = "tactical-rts-r7-legacy".to_string();
    bad_saves.push(("wrong_rules", encode_save(&wrong_rules, &valid_env).unwrap()));

    let mut future_ver = valid_meta.clone();
    future_ver.schema_version = RTS_SCHEMA_VERSION + 5;
    bad_saves.push(("future_version", encode_save(&future_ver, &valid_env).unwrap()));

    // Structurally invalid runtime clock (accumulator_ns >= step_ns) inside a checksum-valid envelope!
    let mut bad_clock_env = valid_env;
    bad_clock_env.payload.0.accumulator_ns = FIXED_STEP_NS + 1;
    bad_saves.push(("invalid_clock_invariant", encode_save(&valid_meta, &bad_clock_env).unwrap()));

    for (label, bytes) in &bad_saves {
        let res = try_transactional_rts_load(&mut live_mgr, bytes, &mut live_hooks, false);
        assert!(res.is_err(), "corrupt save '{label}' must be rejected");
        assert_eq!(live_mgr.active_handle(), Some(&live_handle), "active handle mutated on '{label}'");
        assert_eq!(live_mgr.state(), SceneLifecycleState::Active, "lifecycle state mutated on '{label}'");
        let active = live_mgr.active().unwrap();
        assert_eq!(active.digest(), before_digest, "live world digest contaminated by '{label}'");
        assert_eq!(active.clock.tick, before_tick);
        assert_eq!(active.rng.snapshot(), before_rng);
        assert_eq!(active.units.len(), before_units);
        assert_eq!(active.commands.len(), before_cmds);
        assert_eq!(active.delayed_events.len(), before_events);
        assert_eq!(active.radio.len(), before_radio);
    }

    // Also verify valid save whose on_enter fails during restore_instance leaves live world 100% untouched.
    let enter_fail = try_transactional_rts_load(&mut live_mgr, &valid_bytes, &mut live_hooks, true);
    assert!(enter_fail.is_err(), "failing on_enter during restore must reject");
    assert_eq!(live_mgr.active_handle(), Some(&live_handle));
    assert_eq!(live_mgr.active().unwrap().digest(), before_digest);
    assert_eq!(live_mgr.active().unwrap().radio.len(), before_radio);

    // Advance both the attacked live world and the untouched twin 20 more ticks: bit-for-bit identical!
    for _ in 0..20 {
        live_mgr.active_mut().unwrap().step_one_tick();
        twin_mgr.active_mut().unwrap().step_one_tick();
        assert_eq!(live_mgr.active().unwrap().digest(), twin_mgr.active().unwrap().digest());
    }
}

#[test]
fn dual_gameplay_scenario_a_tactical_rts_midrun_save_resume_exact_equivalence() {
    const T_SNAP: usize = 80;
    const T_END: usize = 200;

    // --- Run 1: Unbroken 0..=200 ---
    let mut unbroken_mgr: SceneManager<RtsScene> = SceneManager::new(64);
    unbroken_mgr
        .register(
            descriptor("combat/skirmish", RTS_SCHEMA_ID, RTS_SCHEMA_VERSION, true),
            |g| Ok(RtsScene::new_match(g, UNIFIED_SEED)),
            0,
        )
        .unwrap();
    let mut unbroken_hooks = Vec::new();
    let _ = unbroken_mgr.load(&scene_id("combat/skirmish"), &mut unbroken_hooks, 0).unwrap();

    let mut unbroken_digests = Vec::with_capacity(T_END + 1);
    unbroken_digests.push(unbroken_mgr.active().unwrap().digest());
    for _ in 0..T_END {
        unbroken_mgr.active_mut().unwrap().step_one_tick();
        unbroken_digests.push(unbroken_mgr.active().unwrap().digest());
    }

    // --- Run 2: Run 0..80 -> save_to_file -> load into brand-new SceneManager -> continue 80..=200 ---
    let dir = TempTestDir::new("scenario_a_rts");
    let save_path = dir.path().join("rts_t80.simsave");

    let mut pre_mgr: SceneManager<RtsScene> = SceneManager::new(64);
    pre_mgr
        .register(
            descriptor("combat/skirmish", RTS_SCHEMA_ID, RTS_SCHEMA_VERSION, true),
            |g| Ok(RtsScene::new_match(g, UNIFIED_SEED)),
            0,
        )
        .unwrap();
    let mut pre_hooks = Vec::new();
    let pre_scene_handle = pre_mgr.load(&scene_id("combat/skirmish"), &mut pre_hooks, 0).unwrap();
    for _ in 0..T_SNAP {
        pre_mgr.active_mut().unwrap().step_one_tick();
    }

    // Capture pre-load ScopedHandles before saving to verify stale-handle rejection after restore.
    let pre_unit_handles: Vec<ScopedHandle> = pre_mgr.active().unwrap().units.iter().map(|(h, _)| h).collect();
    assert!(!pre_unit_handles.is_empty());
    assert!(!pre_mgr.active().unwrap().commands.is_empty(), "snapshot must carry pending commands");
    assert!(!pre_mgr.active().unwrap().delayed_events.is_empty(), "snapshot must carry pending delayed events");

    let (snap_meta, snap_env) = pre_mgr.active().unwrap().export_snapshot();
    save_to_file(&save_path, &snap_meta, &snap_env).unwrap();

    // Brand-new SceneManager + fresh restored world loaded from disk.
    let mut resumed_mgr: SceneManager<RtsScene> = SceneManager::new(64);
    resumed_mgr
        .register(
            descriptor("combat/skirmish", RTS_SCHEMA_ID, RTS_SCHEMA_VERSION, true),
            |g| Ok(RtsScene::new_match(g, UNIFIED_SEED)),
            0,
        )
        .unwrap();

    let loaded: simivo_save::LoadedSave<RtsSnapshotEnvelope> = load_from_file(
        &save_path,
        RTS_SCHEMA_ID,
        RTS_SCHEMA_VERSION,
        Some(RTS_RULES_VERSION),
        None,
        DEFAULT_MAX_SAVE_BYTES,
    )
    .unwrap();
    assert_eq!(loaded.header.saved_tick, T_SNAP as u64);

    let restored_gen = SceneGeneration::new(loaded.header.world_generation);
    let forced_gen = SceneGeneration::new(restored_gen.raw() + 1);
    let restored_scene = RtsScene::from_snapshot_envelope(loaded.payload, forced_gen, 5000).unwrap();

    let mut resumed_hooks = Vec::new();
    let resumed_handle = resumed_mgr
        .restore_instance(
            &scene_id("combat/skirmish"),
            restored_scene,
            restored_gen,
            &mut resumed_hooks,
            loaded.header.saved_tick,
        )
        .unwrap();
    assert!(resumed_handle.generation > pre_scene_handle.generation);
    assert_eq!(resumed_handle.generation, forced_gen);

    // Every pre-load SceneHandle, ScopedHandle, and stale-generation SceneQueue push must be rejected!
    assert_eq!(
        resumed_mgr.validate_handle(&pre_scene_handle),
        Err(SceneError::StaleSceneHandle { expected: resumed_handle.generation, found: pre_scene_handle.generation })
    );
    for stale_unit in &pre_unit_handles {
        assert_eq!(
            resumed_mgr.active().unwrap().units.get(*stale_unit).unwrap_err(),
            SceneError::StaleSceneHandle { expected: resumed_handle.generation, found: pre_scene_handle.generation }
        );
    }
    assert_eq!(
        resumed_mgr.active_mut().unwrap().radio.push_for_generation(pre_scene_handle.generation, 1),
        Err(SceneError::StaleSceneHandle { expected: resumed_handle.generation, found: pre_scene_handle.generation })
    );

    // Step-by-step digest comparison from T_SNAP through T_END must be 100% bit-for-bit identical!
    assert_eq!(resumed_mgr.active().unwrap().digest(), unbroken_digests[T_SNAP]);
    for (offset, &expected_digest) in unbroken_digests[(T_SNAP + 1)..=T_END].iter().enumerate() {
        let tick = T_SNAP + 1 + offset;
        resumed_mgr.active_mut().unwrap().step_one_tick();
        assert_eq!(
            resumed_mgr.active().unwrap().digest(),
            expected_digest,
            "RTS resumed state diverged from unbroken run at tick {tick}"
        );
    }

    let u_final = unbroken_mgr.active().unwrap();
    let r_final = resumed_mgr.active().unwrap();
    assert_eq!(r_final.clock, u_final.clock);
    assert_eq!(r_final.rng.snapshot(), u_final.rng.snapshot());
    assert_eq!(r_final.credits, u_final.credits);
    assert_eq!(r_final.outcome, u_final.outcome);
    assert_eq!(r_final.units.len(), u_final.units.len());
}

// --- Scenario B: Non-Combat Evacuation / Logistics (Exact Same Public API) ---

/// Compact serializable evacuee group wire record: `(entity_id, group_tag, members, distance, route_id, rescued)`.
type EvacGroupWire = (u64, u32, u32, i32, u8, bool);
/// Compact serializable rescue dispatch command: `(kind, group_id, speed_boost)`.
type EvacCmdWire = (u8, u64, i32);
/// Compact serializable delayed disaster/supply event: `(kind, route_id, delta)`.
/// `kind`: 1 = aftershock_collapse, 2 = supply_drop.
type EvacEventWire = (u8, u8, i32);
/// Logistics summary: `(rescued_total, supply_stock, route_0_open, aftershock_applied, next_entity_id)`.
type EvacMetaWire = (u32, i64, bool, bool, u64);
type EvacWorldBody = (
    SimClockState,
    RngState,
    CommandQueueState<EvacCmdWire>,
    DelayedEventQueue<EvacEventWire>,
    Vec<EvacGroupWire>,
    EvacMetaWire,
);
type EvacSnapshotEnvelope = QueuedCommand<EvacWorldBody>;

const EVAC_SCHEMA_ID: &str = "simivo.test.evacuation";
const EVAC_SCHEMA_VERSION: u32 = 1;
const EVAC_RULES_VERSION: &str = "evacuation-r8-v1";
const AFTERSHOCK_TICK: u64 = 90;

#[derive(Clone, Debug)]
struct EvacueeGroup {
    entity_id: u64,
    group_tag: u32,
    members: u32,
    distance: i32,
    route_id: u8,
    rescued: bool,
}

#[derive(Clone, Debug)]
enum EvacSceneKind {
    District(Box<EvacDistrict>),
    Debrief { final_rescued: u32 },
}

#[derive(Clone, Debug)]
struct EvacDistrict {
    clock: SimClockState,
    rng: DeterministicRng,
    groups: HandleTable<EvacueeGroup>,
    id_to_handle: BTreeMap<u64, ScopedHandle>,
    legacy_id_remap: EntityRemapTable,
    commands: CommandQueueState<EvacCmdWire>,
    delayed_events: DelayedEventQueue<EvacEventWire>,
    alerts: SceneQueue<u64>,
    rescued_total: u32,
    supply_stock: i64,
    route_0_open: bool,
    aftershock_applied: bool,
    next_entity_id: u64,
}

impl EvacDistrict {
    fn new(scene_gen: SceneGeneration, seed: u64) -> Self {
        let mut district = Self {
            clock: SimClockState::new(FIXED_STEP_NS, 1).expect("valid clock"),
            rng: DeterministicRng::from_seed(seed),
            groups: HandleTable::new(scene_gen).expect("valid handle table"),
            id_to_handle: BTreeMap::new(),
            legacy_id_remap: EntityRemapTable::new(),
            commands: CommandQueueState::new(1, 64).expect("valid cmd queue"),
            delayed_events: DelayedEventQueue::new(1, 64).expect("valid event queue"),
            alerts: SceneQueue::new(scene_gen, 16).expect("valid scene queue"),
            rescued_total: 0,
            supply_stock: 200,
            route_0_open: true,
            aftershock_applied: false,
            next_entity_id: 1,
        };
        // Distances chosen so g1 finishes early while g4 is guaranteed still on Route 0 at tick 90.
        let g1 = district.spawn_group(1, 18, 100, 0);
        let g2 = district.spawn_group(2, 24, 220, 0);
        let g3 = district.spawn_group(3, 15, 320, 1);
        let g4 = district.spawn_group(4, 30, 400, 0);

        // Rescue shuttle dispatches before and after both snapshots (60 and 120).
        let wg = district.clock.world_generation;
        district.commands.enqueue(20, wg, (1, g1, 15)).unwrap();
        district.commands.enqueue(50, wg, (1, g2, 10)).unwrap();
        district.commands.enqueue(75, wg, (1, g3, 18)).unwrap();
        district.commands.enqueue(110, wg, (1, g4, 22)).unwrap();
        district.commands.enqueue(145, wg, (1, g2, 20)).unwrap();

        // Scheduled tick-90 aftershock collapse (high priority) + supply drops.
        district.delayed_events.schedule(65, 10, wg, (2, 0, 50)).unwrap();
        district.delayed_events.schedule(AFTERSHOCK_TICK, 100, wg, (1, 0, 30)).unwrap();
        district.delayed_events.schedule(130, 10, wg, (2, 1, 40)).unwrap();
        district
    }

    fn resolve_group_id(&self, raw_id: u64) -> Option<u64> {
        if self.id_to_handle.contains_key(&raw_id) {
            return Some(raw_id);
        }
        self.legacy_id_remap.resolve(raw_id).ok().filter(|id| self.id_to_handle.contains_key(id))
    }

    fn spawn_group(&mut self, group_tag: u32, members: u32, distance: i32, route_id: u8) -> u64 {
        let entity_id = self.next_entity_id;
        self.next_entity_id += 1;
        let h = self
            .groups
            .insert(EvacueeGroup { entity_id, group_tag, members, distance, route_id, rescued: false })
            .expect("insert group");
        self.id_to_handle.insert(entity_id, h);
        entity_id
    }

    fn step_one_tick(&mut self) {
        let due = self.clock.advance(FIXED_STEP_NS, 1).expect("advance");
        assert_eq!(due, 1);
        let tick = self.clock.step_once().expect("step");

        // Drain rescue shuttle dispatch commands.
        for cmd in self.commands.drain_due(tick) {
            let (kind, group_id, boost) = cmd.payload;
            if kind == 1
                && self.supply_stock >= 20
                && let Some(live_group) = self.resolve_group_id(group_id)
                && let Some(&h) = self.id_to_handle.get(&live_group)
                && let Ok(g) = self.groups.get_mut(h)
                && !g.rescued
            {
                self.supply_stock -= 20;
                g.distance = (g.distance - boost).max(0);
            }
        }

        // Drain delayed disaster / supply events.
        for evt in self.delayed_events.drain_due(tick) {
            let (kind, route_id, delta) = evt.payload;
            match kind {
                1 => {
                    // Aftershock collapses route_id: reroute remaining evacuees with detour penalty.
                    assert!(!self.aftershock_applied, "aftershock must trigger exactly once");
                    self.aftershock_applied = true;
                    if route_id == 0 {
                        self.route_0_open = false;
                    }
                    let handles: Vec<ScopedHandle> = self.groups.iter().map(|(h, _)| h).collect();
                    for h in handles {
                        let g = self.groups.get_mut(h).unwrap();
                        if !g.rescued && g.route_id == route_id {
                            g.route_id = 1;
                            g.distance += delta;
                        }
                    }
                }
                2 => {
                    self.supply_stock += i64::from(delta);
                }
                _ => {}
            }
        }

        // Advance evacuees in deterministic logical group_tag order.
        let mut ordered: Vec<(u32, ScopedHandle)> = self.groups.iter().map(|(h, g)| (g.group_tag, h)).collect();
        ordered.sort_by_key(|(tag, _)| *tag);
        for (_, h) in ordered {
            let g = self.groups.get_mut(h).unwrap();
            if g.rescued {
                continue;
            }
            let pace = 1 + (self.rng.next_range_u64(3) as i32) + i32::from(g.route_id == 0 && self.route_0_open);
            g.distance = (g.distance - pace).max(0);
            if g.distance == 0 {
                g.rescued = true;
                self.rescued_total += g.members;
            }
        }
    }

    fn digest(&self) -> u64 {
        let mut h = fnv1a_init();
        fnv1a_mix_u64(&mut h, self.clock.digest());
        fnv1a_mix_u64(&mut h, self.rng.digest());
        fnv1a_mix_u64(&mut h, u64::from(self.rescued_total));
        fnv1a_mix_i64(&mut h, self.supply_stock);
        fnv1a_mix_u64(&mut h, u64::from(self.route_0_open));
        fnv1a_mix_u64(&mut h, u64::from(self.aftershock_applied));
        fnv1a_mix_u64(&mut h, self.commands.len() as u64);
        fnv1a_mix_u64(&mut h, self.commands.next_seq());
        fnv1a_mix_u64(&mut h, self.delayed_events.len() as u64);
        fnv1a_mix_u64(&mut h, self.delayed_events.next_seq());

        let mut groups: Vec<&EvacueeGroup> = self.groups.iter().map(|(_, g)| g).collect();
        groups.sort_by_key(|g| g.group_tag);
        for g in groups {
            fnv1a_mix_u64(&mut h, u64::from(g.group_tag));
            fnv1a_mix_u64(&mut h, u64::from(g.members));
            fnv1a_mix_i32(&mut h, g.distance);
            fnv1a_mix_u64(&mut h, u64::from(g.route_id));
            fnv1a_mix_u64(&mut h, u64::from(g.rescued));
        }
        h
    }

    fn export_snapshot(&self) -> (SaveMeta, EvacSnapshotEnvelope) {
        let mut groups: Vec<EvacGroupWire> = self
            .groups
            .iter()
            .map(|(_, g)| (g.entity_id, g.group_tag, g.members, g.distance, g.route_id, g.rescued))
            .collect();
        groups.sort_by_key(|g| g.1);
        let meta = SaveMeta {
            schema_id: EVAC_SCHEMA_ID.to_string(),
            schema_version: EVAC_SCHEMA_VERSION,
            rules_version: EVAC_RULES_VERSION.to_string(),
            scene_id: "evac/district".to_string(),
            world_generation: self.clock.world_generation,
            saved_tick: self.clock.tick,
            step_ns: self.clock.step_ns,
            seed: UNIFIED_SEED,
        };
        let env = QueuedCommand {
            seq: 1,
            execute_tick: self.clock.tick,
            generation: self.clock.world_generation,
            payload: (
                self.clock,
                self.rng.snapshot(),
                self.commands.clone(),
                self.delayed_events.clone(),
                groups,
                (
                    self.rescued_total,
                    self.supply_stock,
                    self.route_0_open,
                    self.aftershock_applied,
                    self.next_entity_id,
                ),
            ),
        };
        (meta, env)
    }

    fn from_snapshot(
        env: EvacSnapshotEnvelope,
        new_scene_gen: SceneGeneration,
        id_offset: u64,
    ) -> Result<Self, SaveError> {
        let (clock, rng_state, raw_cmds, raw_events, raw_groups, meta_wire) = env.payload;
        clock.validate()?;
        raw_cmds.validate(clock.tick)?;
        raw_events.validate(clock.tick)?;

        let mut remap = EntityRemapTable::new();
        let mut max_new = 0_u64;
        for &(old_id, ..) in &raw_groups {
            let new_id = old_id + id_offset;
            remap.insert(old_id, new_id)?;
            max_new = max_new.max(new_id);
        }

        let mut groups = HandleTable::new(new_scene_gen).map_err(|_| SaveError::InvalidMeta("invalid scene gen"))?;
        let mut id_to_handle = BTreeMap::new();
        for (old_id, group_tag, members, distance, route_id, rescued) in raw_groups {
            let new_id = remap.resolve(old_id)?;
            let h = groups
                .insert(EvacueeGroup { entity_id: new_id, group_tag, members, distance, route_id, rescued })
                .map_err(|_| SaveError::InvalidMeta("group table capacity"))?;
            id_to_handle.insert(new_id, h);
        }

        // Validate that every queued command references a valid group in the remap table.
        for entry in raw_cmds.entries() {
            let (_, old_group, _) = entry.payload;
            let _ = remap.resolve(old_group)?;
        }

        let (rescued_total, supply_stock, route_0_open, aftershock_applied, saved_next_id) = meta_wire;
        Ok(Self {
            clock,
            rng: DeterministicRng::from_snapshot(rng_state),
            groups,
            id_to_handle,
            legacy_id_remap: remap,
            commands: raw_cmds,
            delayed_events: raw_events,
            alerts: SceneQueue::new(new_scene_gen, 16).map_err(|_| SaveError::InvalidMeta("invalid alert queue"))?,
            rescued_total,
            supply_stock,
            route_0_open,
            aftershock_applied,
            next_entity_id: saved_next_id.max(max_new + 1),
        })
    }
}

impl SceneInstance<Vec<String>> for EvacSceneKind {
    fn on_enter(&mut self, ctx: &mut Vec<String>, handle: &SceneHandle) -> Result<(), String> {
        let tag = match self {
            Self::District(_) => "district",
            Self::Debrief { .. } => "debrief",
        };
        ctx.push(format!("enter:{tag}:{}:{}", handle.id, handle.generation.raw()));
        Ok(())
    }

    fn on_exit(&mut self, ctx: &mut Vec<String>, handle: &SceneHandle) {
        let tag = match self {
            Self::District(_) => "district",
            Self::Debrief { .. } => "debrief",
        };
        ctx.push(format!("exit:{tag}:{}:{}", handle.id, handle.generation.raw()));
    }

    fn on_unload(&mut self, ctx: &mut Vec<String>, handle: &SceneHandle) {
        let tag = match self {
            Self::District(_) => "district",
            Self::Debrief { .. } => "debrief",
        };
        ctx.push(format!("unload:{tag}:{}:{}", handle.id, handle.generation.raw()));
    }
}

fn register_evac_scenes(mgr: &mut SceneManager<EvacSceneKind>) {
    mgr.register(
        descriptor("evac/district", EVAC_SCHEMA_ID, EVAC_SCHEMA_VERSION, true),
        |g| Ok(EvacSceneKind::District(Box::new(EvacDistrict::new(g, UNIFIED_SEED)))),
        0,
    )
    .unwrap();
    mgr.register(
        descriptor("evac/debrief", "simivo.test.debrief", 1, false),
        |_| Ok(EvacSceneKind::Debrief { final_rescued: 0 }),
        0,
    )
    .unwrap();
}

#[test]
fn dual_gameplay_scenario_b_evacuation_logistics_pre_and_post_event_save_resume_and_switch() {
    const T_PRE: usize = 60;
    const T_POST: usize = 120;
    const T_END: usize = 200;

    let dir = TempTestDir::new("scenario_b_evac");
    let pre_path = dir.path().join("evac_pre_t60.simsave");
    let post_path = dir.path().join("evac_post_t120.simsave");

    // --- Unbroken run 0..=200 capturing pre-event (T=60) and post-event (T=120) snapshots ---
    let mut unbroken_mgr: SceneManager<EvacSceneKind> = SceneManager::new(64);
    register_evac_scenes(&mut unbroken_mgr);
    let mut hooks = Vec::new();
    let _ = unbroken_mgr.load(&scene_id("evac/district"), &mut hooks, 0).unwrap();

    let mut unbroken_digests = Vec::with_capacity(T_END + 1);
    for tick in 0..=T_END {
        let district = match unbroken_mgr.active_mut().unwrap() {
            EvacSceneKind::District(d) => d,
            EvacSceneKind::Debrief { .. } => unreachable!(),
        };
        if tick > 0 {
            district.step_one_tick();
        }
        unbroken_digests.push(district.digest());

        if tick == T_PRE {
            assert!(!district.aftershock_applied, "aftershock must not have fired yet at T=60");
            assert!(district.route_0_open);
            let (meta, env) = district.export_snapshot();
            save_to_file(&pre_path, &meta, &env).unwrap();
        } else if tick == T_POST {
            assert!(district.aftershock_applied, "aftershock must have fired at T=90 before T=120");
            assert!(!district.route_0_open);
            let (meta, env) = district.export_snapshot();
            save_to_file(&post_path, &meta, &env).unwrap();
        }
    }
    let unbroken_final_rescued = match unbroken_mgr.active().unwrap() {
        EvacSceneKind::District(d) => d.rescued_total,
        EvacSceneKind::Debrief { .. } => unreachable!(),
    };
    assert!(unbroken_final_rescued > 0);

    // Helper to load a snapshot into a brand-new SceneManager and verify step-by-step equivalence through T_END.
    let verify_resume_from =
        |path: &Path, snap_tick: usize, id_offset: u64| -> (SceneManager<EvacSceneKind>, SceneHandle) {
            let mut mgr: SceneManager<EvacSceneKind> = SceneManager::new(64);
            register_evac_scenes(&mut mgr);
            let loaded: simivo_save::LoadedSave<EvacSnapshotEnvelope> = load_from_file(
                path,
                EVAC_SCHEMA_ID,
                EVAC_SCHEMA_VERSION,
                Some(EVAC_RULES_VERSION),
                None,
                DEFAULT_MAX_SAVE_BYTES,
            )
            .unwrap();
            assert_eq!(loaded.header.saved_tick, snap_tick as u64);

            let restored_gen = SceneGeneration::new(loaded.header.world_generation);
            let forced_gen = SceneGeneration::new(restored_gen.raw() + 1);
            let district = EvacDistrict::from_snapshot(loaded.payload, forced_gen, id_offset).unwrap();
            let mut resume_hooks = Vec::new();
            let handle = mgr
                .restore_instance(
                    &scene_id("evac/district"),
                    EvacSceneKind::District(Box::new(district)),
                    restored_gen,
                    &mut resume_hooks,
                    loaded.header.saved_tick,
                )
                .unwrap();
            assert_eq!(handle.generation, forced_gen);

            let d_at_snap = match mgr.active().unwrap() {
                EvacSceneKind::District(d) => d,
                EvacSceneKind::Debrief { .. } => unreachable!(),
            };
            assert_eq!(d_at_snap.digest(), unbroken_digests[snap_tick]);

            for (offset, &expected_digest) in unbroken_digests[(snap_tick + 1)..=T_END].iter().enumerate() {
                let tick = snap_tick + 1 + offset;
                let d = match mgr.active_mut().unwrap() {
                    EvacSceneKind::District(d) => d,
                    EvacSceneKind::Debrief { .. } => unreachable!(),
                };
                d.step_one_tick();
                assert_eq!(
                    d.digest(),
                    expected_digest,
                    "Evacuation resumed from T={snap_tick} diverged from unbroken run at tick {tick}"
                );
                if tick == AFTERSHOCK_TICK as usize {
                    assert!(d.aftershock_applied, "aftershock must fire at exact tick 90");
                    assert!(!d.route_0_open);
                }
            }
            (mgr, handle)
        };

    // 1. Pre-event save (T=60) resumed through tick-90 aftershock to T=200.
    let (_pre_mgr, _) = verify_resume_from(&pre_path, T_PRE, 2000);

    // 2. Post-event save (T=120) resumed to T=200 (aftershock does not re-fire).
    let (mut post_mgr, district_handle) = verify_resume_from(&post_path, T_POST, 4000);

    // 3. Scene switch to debrief with stale alert queue & stale handle isolation!
    let mut alert_queue = match post_mgr.active_mut().unwrap() {
        EvacSceneKind::District(d) => {
            d.alerts.push_for_generation(district_handle.generation, 11).unwrap();
            d.alerts.push_for_generation(district_handle.generation, 22).unwrap();
            d.alerts.push_for_generation(district_handle.generation, 33).unwrap();
            d.alerts.clone()
        }
        EvacSceneKind::Debrief { .. } => unreachable!(),
    };

    let mut switch_hooks = Vec::new();
    let debrief_handle = post_mgr.switch_to(&scene_id("evac/debrief"), &mut switch_hooks, T_END as u64).unwrap();
    assert!(debrief_handle.generation > district_handle.generation);
    assert_eq!(
        switch_hooks,
        vec![
            format!("enter:debrief:evac/debrief:{}", debrief_handle.generation.raw()),
            format!("exit:district:evac/district:{}", district_handle.generation.raw()),
            format!("unload:district:evac/district:{}", district_handle.generation.raw()),
        ]
    );

    if let EvacSceneKind::Debrief { final_rescued } = post_mgr.active_mut().unwrap() {
        *final_rescued = unbroken_final_rescued;
    }
    assert!(matches!(
        post_mgr.active(),
        Some(EvacSceneKind::Debrief { final_rescued }) if *final_rescued == unbroken_final_rescued
    ));

    // Prior district handle rejected; stale radio alerts auto-discarded on drain with zero cross-scene leak!
    assert!(matches!(
        post_mgr.validate_handle(&district_handle),
        Err(SceneError::StaleSceneHandle { .. } | SceneError::SceneIdMismatch { .. })
    ));
    assert!(alert_queue.drain_for_generation(debrief_handle.generation).is_empty());
    assert_eq!(alert_queue.discarded_stale_total(), 3);

    // Attempting to restore into non-saveable debrief scene fails with SaveUnsupported without touching debrief.
    assert_eq!(
        post_mgr.restore_instance(
            &scene_id("evac/debrief"),
            EvacSceneKind::Debrief { final_rescued: 0 },
            SceneGeneration::new(1),
            &mut switch_hooks,
            201,
        ),
        Err(SceneError::SaveUnsupported { id: scene_id("evac/debrief") })
    );
    assert_eq!(post_mgr.active_handle(), Some(&debrief_handle));
}

// ============================================================================
// 5. Embedded Bevy Bridge (`#[cfg(feature = "bevy")] simivo::bevy::scene_save`)
// ============================================================================

#[cfg(feature = "bevy")]
mod bevy_scene_save_bridge {
    use super::*;
    use simivo::bevy::app::App;
    use simivo::bevy::ecs::prelude::{Entity, Name, World};
    use simivo::bevy::math::Vec3;
    use simivo::bevy::scene_save::{
        ActiveSceneMeta, BevySaveError, BevyWorldSnapshot, SimivoScenePlugin, SimivoSceneState, restore_bevy_world,
        snapshot_bevy_world,
    };
    use simivo::bevy::state::app::StatesPlugin;
    use simivo::bevy::state::state::{NextState, State};
    use simivo::bevy::transform::components::Transform;

    fn build_headless_scene_app() -> App {
        let mut app = App::new();
        app.add_plugins(SimivoScenePlugin);
        app.register_type::<Name>();
        app.register_type::<Transform>();
        app
    }

    fn named_entities_snapshot(world: &mut World) -> Vec<(Entity, String, Transform)> {
        let mut query = world.query::<(Entity, &Name, &Transform)>();
        let mut rows: Vec<(Entity, String, Transform)> =
            query.iter(world).map(|(e, n, t)| (e, n.as_str().to_string(), *t)).collect();
        rows.sort_by(|a, b| a.1.cmp(&b.1).then_with(|| a.0.cmp(&b.0)));
        rows
    }

    #[test]
    fn bevy_scene_plugin_state_transitions_and_active_meta_headless() {
        // Pure headless App with zero window, zero GPU, and zero AssetPlugin.
        let mut app = build_headless_scene_app();
        app.update();

        assert_eq!(*app.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Unloaded);
        assert_eq!(app.world().resource::<ActiveSceneMeta>().handle, None);

        // Transition Unloaded -> Active -> Paused -> Unloaded.
        let handle = SceneHandle { id: scene_id("combat/skirmish"), generation: SceneGeneration::new(1) };
        app.world_mut().resource_mut::<ActiveSceneMeta>().handle = Some(handle.clone());
        app.world_mut().resource_mut::<NextState<SimivoSceneState>>().set(SimivoSceneState::Active);
        app.update();
        assert_eq!(*app.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Active);
        assert_eq!(app.world().resource::<ActiveSceneMeta>().handle, Some(handle));

        app.world_mut().resource_mut::<NextState<SimivoSceneState>>().set(SimivoSceneState::Paused);
        app.update();
        assert_eq!(*app.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Paused);

        app.world_mut().resource_mut::<ActiveSceneMeta>().handle = None;
        app.world_mut().resource_mut::<NextState<SimivoSceneState>>().set(SimivoSceneState::Unloaded);
        app.update();
        assert_eq!(*app.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Unloaded);
        assert_eq!(app.world().resource::<ActiveSceneMeta>().handle, None);

        // Installing SimivoScenePlugin when StatesPlugin is already present must not panic.
        let mut app_with_states = App::new();
        app_with_states.add_plugins((StatesPlugin, SimivoScenePlugin));
        app_with_states.update();
        assert_eq!(*app_with_states.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Unloaded);
    }

    #[test]
    fn bevy_world_snapshot_and_restore_roundtrip_headless() {
        let mut src_app = build_headless_scene_app();
        let tf_alpha = Transform::from_xyz(12.5, -4.0, 8.25).with_scale(Vec3::splat(2.0));
        let tf_beta = Transform::from_xyz(-100.0, 50.0, 0.5);
        let tf_gamma = Transform::from_xyz(3.0, 6.0, 9.0);

        let e_alpha = src_app.world_mut().spawn((Name::new("unit_alpha"), tf_alpha)).id();
        let e_beta = src_app.world_mut().spawn((Name::new("beacon_beta"), tf_beta)).id();
        let e_gamma = src_app.world_mut().spawn((Name::new("depot_gamma"), tf_gamma)).id();

        let meta = base_meta("simivo.bevy.world", 1, "bevy-r8-v1", "arena/bevy");
        let bytes = snapshot_bevy_world(src_app.world(), &meta).expect("snapshot headless Bevy world");

        // Envelope must verify cleanly through simivo-save public decoder too.
        let decoded: simivo_save::LoadedSave<BevyWorldSnapshot> =
            decode_save(&bytes, "simivo.bevy.world", 1, Some("bevy-r8-v1"), None, DEFAULT_MAX_SAVE_BYTES)
                .expect("decode BevyWorldSnapshot envelope");
        assert!(!decoded.payload.format.is_empty());
        assert!(!decoded.payload.world_ron.is_empty());

        // Restore into a brand-new headless App/World.
        let mut dst_app = build_headless_scene_app();
        let (header, entity_map) = restore_bevy_world(
            dst_app.world_mut(),
            &bytes,
            "simivo.bevy.world",
            1,
            Some("bevy-r8-v1"),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )
        .expect("restore headless Bevy world");

        assert_eq!(header.schema_id, "simivo.bevy.world");
        assert_eq!(header.rules_version, "bevy-r8-v1");
        assert_eq!(header.saved_tick, meta.saved_tick);

        for (src_entity, expected_name, expected_tf) in
            [(e_alpha, "unit_alpha", tf_alpha), (e_beta, "beacon_beta", tf_beta), (e_gamma, "depot_gamma", tf_gamma)]
        {
            let dst_entity = *entity_map.get(&src_entity).expect("restored entity must be present in entity map");
            assert_eq!(dst_app.world().get::<Name>(dst_entity).map(Name::as_str), Some(expected_name));
            assert_eq!(dst_app.world().get::<Transform>(dst_entity), Some(&expected_tf));
        }

        let restored_rows = named_entities_snapshot(dst_app.world_mut());
        assert_eq!(restored_rows.len(), 3);
    }

    #[test]
    fn bevy_world_restore_rejects_corrupt_and_mismatched_snapshots_without_contaminating_live_world() {
        // Build a valid foreign snapshot to mutate into adversarial cases.
        let mut foreign_app = build_headless_scene_app();
        foreign_app.world_mut().spawn((Name::new("foreign_intruder"), Transform::from_xyz(999.0, 999.0, 999.0)));
        let meta = base_meta("simivo.bevy.world", 1, "bevy-r8-v1", "arena/bevy");
        let valid_foreign = snapshot_bevy_world(foreign_app.world(), &meta).unwrap();
        let valid_snap: BevyWorldSnapshot =
            decode_save(&valid_foreign, "simivo.bevy.world", 1, Some("bevy-r8-v1"), None, DEFAULT_MAX_SAVE_BYTES)
                .unwrap()
                .payload;

        // Build a live Bevy world with active state and sentinel entities.
        let mut live_app = build_headless_scene_app();
        let live_handle = SceneHandle { id: scene_id("arena/bevy"), generation: SceneGeneration::new(4) };
        live_app.world_mut().resource_mut::<ActiveSceneMeta>().handle = Some(live_handle.clone());
        live_app.world_mut().resource_mut::<NextState<SimivoSceneState>>().set(SimivoSceneState::Active);
        live_app.update();

        let hq_tf = Transform::from_xyz(10.0, 20.0, 30.0);
        let scout_tf = Transform::from_xyz(-5.0, 0.0, 12.0);
        let e_hq = live_app.world_mut().spawn((Name::new("live_hq"), hq_tf)).id();
        let e_scout = live_app.world_mut().spawn((Name::new("live_scout"), scout_tf)).id();

        let before_entities = named_entities_snapshot(live_app.world_mut());
        let before_spawned_count = live_app.world().entities().count_spawned();
        let before_entity_len = live_app.world().entities().len();

        // 1. Truncated archive.
        assert!(matches!(
            restore_bevy_world(
                live_app.world_mut(),
                &valid_foreign[..12],
                "simivo.bevy.world",
                1,
                Some("bevy-r8-v1"),
                None,
                DEFAULT_MAX_SAVE_BYTES
            ),
            Err(BevySaveError::Save(SaveError::Truncated(_)))
        ));

        // 2. Tampered 32-byte SHA-256 trailer.
        let mut bad_trailer = valid_foreign.clone();
        let last = bad_trailer.len() - 1;
        bad_trailer[last] ^= 0x01;
        assert!(matches!(
            restore_bevy_world(
                live_app.world_mut(),
                &bad_trailer,
                "simivo.bevy.world",
                1,
                Some("bevy-r8-v1"),
                None,
                DEFAULT_MAX_SAVE_BYTES
            ),
            Err(BevySaveError::Save(SaveError::EnvelopeChecksumMismatch { .. }))
        ));

        // 3. Schema mismatch.
        assert!(matches!(
            restore_bevy_world(
                live_app.world_mut(),
                &valid_foreign,
                "simivo.bevy.wrong_schema",
                1,
                Some("bevy-r8-v1"),
                None,
                DEFAULT_MAX_SAVE_BYTES
            ),
            Err(BevySaveError::Save(SaveError::SchemaMismatch { .. }))
        ));

        // 4. Rules version mismatch.
        assert!(matches!(
            restore_bevy_world(
                live_app.world_mut(),
                &valid_foreign,
                "simivo.bevy.world",
                1,
                Some("bevy-r9-future-rules"),
                None,
                DEFAULT_MAX_SAVE_BYTES
            ),
            Err(BevySaveError::Save(SaveError::RulesVersionMismatch { .. }))
        ));

        // 5. Future schema version.
        let mut future_meta = meta.clone();
        future_meta.schema_version = 9;
        let future_bytes = encode_save(&future_meta, &valid_snap).unwrap();
        assert!(matches!(
            restore_bevy_world(
                live_app.world_mut(),
                &future_bytes,
                "simivo.bevy.world",
                1,
                Some("bevy-r8-v1"),
                None,
                DEFAULT_MAX_SAVE_BYTES
            ),
            Err(BevySaveError::Save(SaveError::UnsupportedSchemaVersion { expected: 1, found: 9, .. }))
        ));

        // 6. Valid simivo-save envelope wrapping corrupt RON payload -> DeserializeRon error.
        let corrupt_ron_snap =
            BevyWorldSnapshot { format: valid_snap.format, world_ron: "(((not valid ron syntax".to_string() };
        let corrupt_ron_bytes = encode_save(&meta, &corrupt_ron_snap).unwrap();
        assert!(matches!(
            restore_bevy_world(
                live_app.world_mut(),
                &corrupt_ron_bytes,
                "simivo.bevy.world",
                1,
                Some("bevy-r8-v1"),
                None,
                DEFAULT_MAX_SAVE_BYTES
            ),
            Err(BevySaveError::DeserializeRon(_))
        ));

        // Live Bevy world must remain 100% uncontaminated across ALL failed restores!
        assert_eq!(live_app.world().entities().count_spawned(), before_spawned_count);
        assert_eq!(live_app.world().entities().len(), before_entity_len);
        assert_eq!(named_entities_snapshot(live_app.world_mut()), before_entities);
        assert_eq!(live_app.world().get::<Name>(e_hq).map(Name::as_str), Some("live_hq"));
        assert_eq!(live_app.world().get::<Transform>(e_hq), Some(&hq_tf));
        assert_eq!(live_app.world().get::<Name>(e_scout).map(Name::as_str), Some("live_scout"));
        assert_eq!(live_app.world().get::<Transform>(e_scout), Some(&scout_tf));
        assert_eq!(*live_app.world().resource::<State<SimivoSceneState>>().get(), SimivoSceneState::Active);
        assert_eq!(live_app.world().resource::<ActiveSceneMeta>().handle, Some(live_handle));

        // 7. Bare World missing AppTypeRegistry returns MissingTypeRegistry for both snapshot and restore.
        let mut bare_world = World::new();
        assert_eq!(snapshot_bevy_world(&bare_world, &meta), Err(BevySaveError::MissingTypeRegistry));
        assert_eq!(
            restore_bevy_world(
                &mut bare_world,
                &valid_foreign,
                "simivo.bevy.world",
                1,
                Some("bevy-r8-v1"),
                None,
                DEFAULT_MAX_SAVE_BYTES
            ),
            Err(BevySaveError::MissingTypeRegistry)
        );
    }
}
