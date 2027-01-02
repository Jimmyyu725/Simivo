#![forbid(unsafe_code)]

use simivo_scene::{
    EntitySlot, HandleTable, MAX_SCENE_ID_LEN, SCENE_API_VERSION, SceneDescriptor, SceneError, SceneEvent,
    SceneEventKind, SceneGeneration, SceneHandle, SceneId, SceneInstance, SceneLifecycleState, SceneManager,
    SceneQueue, SceneRegistry, ScopedHandle,
};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum HookOp {
    Enter,
    Exit,
    Unload,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct HookRecord {
    op: HookOp,
    scene_id: SceneId,
    generation: SceneGeneration,
    tag: &'static str,
}

#[derive(Default)]
struct HookContext {
    trace: Vec<HookRecord>,
}

#[derive(Debug)]
struct MockScene {
    tag: &'static str,
    created_generation: SceneGeneration,
    counter: u64,
    fail_on_enter: bool,
}

impl MockScene {
    fn new(tag: &'static str, created_generation: SceneGeneration, fail_on_enter: bool) -> Self {
        Self { tag, created_generation, counter: 0, fail_on_enter }
    }
}

impl SceneInstance<HookContext> for MockScene {
    fn on_enter(&mut self, ctx: &mut HookContext, handle: &SceneHandle) -> Result<(), String> {
        if self.fail_on_enter {
            return Err(format!("rejected enter for {}", handle.id));
        }
        ctx.trace.push(HookRecord {
            op: HookOp::Enter,
            scene_id: handle.id.clone(),
            generation: handle.generation,
            tag: self.tag,
        });
        Ok(())
    }

    fn on_exit(&mut self, ctx: &mut HookContext, handle: &SceneHandle) {
        ctx.trace.push(HookRecord {
            op: HookOp::Exit,
            scene_id: handle.id.clone(),
            generation: handle.generation,
            tag: self.tag,
        });
    }

    fn on_unload(&mut self, ctx: &mut HookContext, handle: &SceneHandle) {
        ctx.trace.push(HookRecord {
            op: HookOp::Unload,
            scene_id: handle.id.clone(),
            generation: handle.generation,
            tag: self.tag,
        });
    }
}

fn descriptor(raw_id: &str, title: &str, schema_id: &str) -> SceneDescriptor {
    SceneDescriptor {
        id: SceneId::new(raw_id).expect("valid test scene id"),
        title: title.to_string(),
        schema_id: schema_id.to_string(),
        schema_version: 1,
        supports_save: true,
    }
}

fn assert_consecutive_seq_and_tick(events: &[SceneEvent], expected_start_seq: u64, expected_tick: u64) {
    assert!(!events.is_empty(), "expected at least one lifecycle event");
    for (idx, event) in events.iter().enumerate() {
        assert_eq!(event.seq, expected_start_seq + idx as u64, "event seq must advance strictly by 1");
        assert_eq!(event.tick, expected_tick, "event tick mismatch for {event:?}");
    }
}

#[test]
fn scene_id_validation_and_registry_determinism() {
    assert_eq!(SCENE_API_VERSION, 1);

    let too_long = "a".repeat(MAX_SCENE_ID_LEN + 1);
    let invalid_ids = [
        "",
        "Warehouse",
        "EVAC-SECTOR",
        "mixedCase/scene",
        "a..b",
        "../escape",
        "sector/..",
        "/leading",
        "trailing/",
        "/",
        "bad space",
        "tab\tid",
        "colon:id",
        too_long.as_str(),
    ];

    for raw in invalid_ids {
        let err = SceneId::new(raw).expect_err("invalid scene id must be rejected");
        assert_eq!(err, SceneError::InvalidSceneId { value: raw.to_string() });
    }

    let max_len_raw = "z".repeat(MAX_SCENE_ID_LEN);
    let max_len_id = SceneId::new(max_len_raw.as_str()).expect("exact max-length scene id must succeed");
    assert_eq!(max_len_id.as_str(), max_len_raw);

    let complex_id = SceneId::new("logistics/warehouse-dispatch_01.v2").expect("valid slug must succeed");
    assert_eq!(complex_id.as_str(), "logistics/warehouse-dispatch_01.v2");
    assert_eq!(complex_id.to_string(), "logistics/warehouse-dispatch_01.v2");

    let mut registry = SceneRegistry::<MockScene>::new();
    assert!(registry.is_empty());
    assert_eq!(registry.len(), 0);
    assert!(registry.ids().is_empty());

    let registration_order = [
        ("z-yard", "Yard Dispatch", "simivo.test.yard"),
        ("evac-sector", "Evacuation Sector", "simivo.test.evac"),
        ("depot/alpha", "Depot Alpha", "simivo.test.depot"),
        ("warehouse-dispatch", "Warehouse Dispatch", "simivo.test.warehouse"),
    ];

    for (raw_id, title, schema) in registration_order {
        let desc = descriptor(raw_id, title, schema);
        registry.register(desc, |scene_gen| Ok(MockScene::new("reg", scene_gen, false))).expect("register scene");
    }

    assert!(!registry.is_empty());
    assert_eq!(registry.len(), 4);

    let dup_id = SceneId::new("evac-sector").expect("valid id");
    let dup_err = registry
        .register(descriptor("evac-sector", "Duplicate", "simivo.test.dup"), |scene_gen| {
            Ok(MockScene::new("dup", scene_gen, false))
        })
        .expect_err("duplicate scene id must be rejected");
    assert_eq!(dup_err, SceneError::DuplicateSceneId { id: dup_id.clone() });

    let expected_sorted: Vec<SceneId> = ["depot/alpha", "evac-sector", "warehouse-dispatch", "z-yard"]
        .into_iter()
        .map(|s| SceneId::new(s).expect("valid id"))
        .collect();
    let actual_ids = registry.ids();
    assert_eq!(actual_ids, expected_sorted);
    assert!(actual_ids.windows(2).all(|pair| pair[0] < pair[1]), "ids() must be strictly ascending");

    let mut reverse_registry = SceneRegistry::<MockScene>::new();
    for (raw_id, title, schema) in registration_order.into_iter().rev() {
        reverse_registry
            .register(descriptor(raw_id, title, schema), |scene_gen| Ok(MockScene::new("rev", scene_gen, false)))
            .expect("register in reverse order");
    }
    assert_eq!(reverse_registry.ids(), expected_sorted);

    assert!(registry.contains(&dup_id));
    assert_eq!(registry.descriptor(&dup_id).expect("descriptor exists").title, "Evacuation Sector");

    let missing_id = SceneId::new("unregistered-sector").expect("valid id");
    assert!(!registry.contains(&missing_id));
    assert!(registry.descriptor(&missing_id).is_none());
    let missing_err =
        registry.instantiate(&missing_id, SceneGeneration::new(1)).expect_err("instantiating unknown scene must fail");
    assert_eq!(missing_err, SceneError::UnknownScene { id: missing_id });

    let built = registry.instantiate(&dup_id, SceneGeneration::new(7)).expect("instantiate registered scene");
    assert_eq!(built.created_generation, SceneGeneration::new(7));
}

#[test]
fn paired_hooks_and_monotonic_generation_across_full_lifecycle() {
    let mut manager = SceneManager::<MockScene>::new(64);
    let mut ctx = HookContext::default();

    assert_eq!(manager.state(), SceneLifecycleState::Unloaded);
    assert!(manager.active_handle().is_none());
    assert!(manager.active().is_none());

    let warehouse_id = SceneId::new("warehouse-dispatch").expect("valid id");
    let evac_id = SceneId::new("evac-sector").expect("valid id");

    manager
        .register(
            descriptor("warehouse-dispatch", "Warehouse Dispatch", "simivo.test.warehouse"),
            |scene_gen| Ok(MockScene::new("warehouse", scene_gen, false)),
            0,
        )
        .expect("register warehouse");
    manager
        .register(
            descriptor("evac-sector", "Evacuation Sector", "simivo.test.evac"),
            |scene_gen| Ok(MockScene::new("evac", scene_gen, false)),
            0,
        )
        .expect("register evac");

    assert_eq!(manager.registry().ids(), vec![evac_id.clone(), warehouse_id.clone()]);
    let reg_events = manager.events().to_vec();
    assert_eq!(
        reg_events,
        vec![
            SceneEvent {
                seq: 1,
                tick: 0,
                kind: SceneEventKind::Registered,
                scene_id: warehouse_id.clone(),
                generation: SceneGeneration::INVALID,
            },
            SceneEvent {
                seq: 2,
                tick: 0,
                kind: SceneEventKind::Registered,
                scene_id: evac_id.clone(),
                generation: SceneGeneration::INVALID,
            },
        ]
    );
    let mut seen_len = manager.events().len();

    // 1. load(warehouse)
    let h1 = manager.load(&warehouse_id, &mut ctx, 10).expect("load warehouse");
    assert_eq!(h1.id, warehouse_id);
    assert!(h1.generation.is_valid());
    assert_eq!(h1.generation, SceneGeneration::new(1));
    assert_eq!(manager.state(), SceneLifecycleState::Active);
    assert_eq!(manager.active_handle(), Some(&h1));
    assert_eq!(manager.active().expect("active warehouse").created_generation, h1.generation);

    let step_events = &manager.events()[seen_len..];
    assert_consecutive_seq_and_tick(step_events, seen_len as u64 + 1, 10);
    assert!(step_events.iter().all(|ev| ev.scene_id == warehouse_id && ev.generation == h1.generation));
    assert!(step_events.iter().all(|ev| {
        matches!(ev.kind, SceneEventKind::TransitionStarted | SceneEventKind::Loading | SceneEventKind::Loaded)
    }));
    assert_eq!(step_events.last().expect("loaded event").kind, SceneEventKind::Loaded);
    seen_len = manager.events().len();

    // 2. pause
    manager.pause(20).expect("pause warehouse");
    assert_eq!(manager.state(), SceneLifecycleState::Paused);
    let step_events = &manager.events()[seen_len..];
    assert_eq!(
        step_events,
        &[SceneEvent {
            seq: seen_len as u64 + 1,
            tick: 20,
            kind: SceneEventKind::Paused,
            scene_id: warehouse_id.clone(),
            generation: h1.generation,
        }]
    );
    seen_len = manager.events().len();

    // 3. resume
    manager.resume(30).expect("resume warehouse");
    assert_eq!(manager.state(), SceneLifecycleState::Active);
    let step_events = &manager.events()[seen_len..];
    assert_eq!(
        step_events,
        &[SceneEvent {
            seq: seen_len as u64 + 1,
            tick: 30,
            kind: SceneEventKind::Resumed,
            scene_id: warehouse_id.clone(),
            generation: h1.generation,
        }]
    );
    seen_len = manager.events().len();

    // 4. switch_to(evac)
    let h2 = manager.switch_to(&evac_id, &mut ctx, 40).expect("switch to evac");
    assert_eq!(h2.id, evac_id);
    assert!(h2.generation > h1.generation, "generation must increase on switch");
    assert_eq!(manager.state(), SceneLifecycleState::Active);
    assert_eq!(manager.active_handle(), Some(&h2));

    let step_events = &manager.events()[seen_len..];
    assert_consecutive_seq_and_tick(step_events, seen_len as u64 + 1, 40);
    assert_eq!(
        step_events
            .iter()
            .filter(|ev| ev.kind == SceneEventKind::Loaded && ev.scene_id == evac_id && ev.generation == h2.generation)
            .count(),
        1
    );
    assert!(step_events.iter().all(|ev| match ev.kind {
        SceneEventKind::TransitionStarted => {
            (ev.scene_id == warehouse_id && ev.generation == h1.generation)
                || (ev.scene_id == evac_id && ev.generation == h2.generation)
        }
        SceneEventKind::Loading | SceneEventKind::Loaded => ev.scene_id == evac_id && ev.generation == h2.generation,
        SceneEventKind::Unloaded => ev.scene_id == warehouse_id && ev.generation == h1.generation,
        _ => false,
    }));
    seen_len = manager.events().len();

    // 5. reload(evac)
    let h3 = manager.reload(&mut ctx, 50).expect("reload evac");
    assert_eq!(h3.id, evac_id);
    assert!(h3.generation > h2.generation, "generation must increase on reload");
    assert_eq!(manager.state(), SceneLifecycleState::Active);
    assert_eq!(manager.active_handle(), Some(&h3));

    let step_events = &manager.events()[seen_len..];
    assert_consecutive_seq_and_tick(step_events, seen_len as u64 + 1, 50);
    assert_eq!(
        step_events
            .iter()
            .filter(|ev| ev.kind == SceneEventKind::Reloaded
                && ev.scene_id == evac_id
                && ev.generation == h3.generation)
            .count(),
        1
    );
    assert!(step_events.iter().all(|ev| match ev.kind {
        SceneEventKind::TransitionStarted => {
            ev.scene_id == evac_id && (ev.generation == h2.generation || ev.generation == h3.generation)
        }
        SceneEventKind::Loading | SceneEventKind::Reloaded => ev.scene_id == evac_id && ev.generation == h3.generation,
        SceneEventKind::Unloaded => ev.scene_id == evac_id && ev.generation == h2.generation,
        _ => false,
    }));
    seen_len = manager.events().len();

    // 6. restore_instance(warehouse, restored_generation = 10 -> active generation >= 11)
    let restored_scene = MockScene::new("warehouse-restored", SceneGeneration::new(10), false);
    let h4 = manager
        .restore_instance(&warehouse_id, restored_scene, SceneGeneration::new(10), &mut ctx, 60)
        .expect("restore warehouse snapshot");
    assert_eq!(h4.id, warehouse_id);
    assert!(h4.generation > h3.generation);
    assert!(h4.generation >= SceneGeneration::new(11));
    assert_eq!(manager.state(), SceneLifecycleState::Active);
    assert_eq!(manager.active_handle(), Some(&h4));

    let step_events = &manager.events()[seen_len..];
    assert_consecutive_seq_and_tick(step_events, seen_len as u64 + 1, 60);
    assert_eq!(
        step_events
            .iter()
            .filter(|ev| ev.kind == SceneEventKind::RestoredFromSave
                && ev.scene_id == warehouse_id
                && ev.generation == h4.generation)
            .count(),
        1
    );
    assert!(step_events.iter().all(|ev| match ev.kind {
        SceneEventKind::TransitionStarted => {
            (ev.scene_id == evac_id && ev.generation == h3.generation)
                || (ev.scene_id == warehouse_id && ev.generation == h4.generation)
        }
        SceneEventKind::Loading | SceneEventKind::RestoredFromSave => {
            ev.scene_id == warehouse_id && ev.generation == h4.generation
        }
        SceneEventKind::Unloaded => ev.scene_id == evac_id && ev.generation == h3.generation,
        _ => false,
    }));
    seen_len = manager.events().len();

    // 7. unload
    manager.unload(&mut ctx, 70).expect("unload restored warehouse");
    assert_eq!(manager.state(), SceneLifecycleState::Unloaded);
    assert!(manager.active_handle().is_none());
    assert!(manager.active().is_none());

    let step_events = &manager.events()[seen_len..];
    assert_consecutive_seq_and_tick(step_events, seen_len as u64 + 1, 70);
    assert!(step_events.iter().all(|ev| ev.scene_id == warehouse_id && ev.generation == h4.generation));
    assert!(
        step_events.iter().all(|ev| matches!(ev.kind, SceneEventKind::TransitionStarted | SceneEventKind::Unloaded))
    );
    assert_eq!(step_events.last().expect("unloaded event").kind, SceneEventKind::Unloaded);
    assert_eq!(step_events.iter().filter(|ev| ev.kind == SceneEventKind::Unloaded).count(), 1);

    assert!(
        ctx.trace
            .iter()
            .all(|rec| !rec.scene_id.as_str().is_empty() && rec.generation.is_valid() && !rec.tag.is_empty())
    );

    // Exact paired lifecycle hook trace: on_enter of replacement completes before old on_exit + on_unload.
    assert_eq!(
        ctx.trace,
        vec![
            HookRecord {
                op: HookOp::Enter,
                scene_id: warehouse_id.clone(),
                generation: h1.generation,
                tag: "warehouse"
            },
            HookRecord { op: HookOp::Enter, scene_id: evac_id.clone(), generation: h2.generation, tag: "evac" },
            HookRecord {
                op: HookOp::Exit,
                scene_id: warehouse_id.clone(),
                generation: h1.generation,
                tag: "warehouse"
            },
            HookRecord {
                op: HookOp::Unload,
                scene_id: warehouse_id.clone(),
                generation: h1.generation,
                tag: "warehouse",
            },
            HookRecord { op: HookOp::Enter, scene_id: evac_id.clone(), generation: h3.generation, tag: "evac" },
            HookRecord { op: HookOp::Exit, scene_id: evac_id.clone(), generation: h2.generation, tag: "evac" },
            HookRecord { op: HookOp::Unload, scene_id: evac_id.clone(), generation: h2.generation, tag: "evac" },
            HookRecord {
                op: HookOp::Enter,
                scene_id: warehouse_id.clone(),
                generation: h4.generation,
                tag: "warehouse-restored",
            },
            HookRecord { op: HookOp::Exit, scene_id: evac_id.clone(), generation: h3.generation, tag: "evac" },
            HookRecord { op: HookOp::Unload, scene_id: evac_id.clone(), generation: h3.generation, tag: "evac" },
            HookRecord {
                op: HookOp::Exit,
                scene_id: warehouse_id.clone(),
                generation: h4.generation,
                tag: "warehouse-restored",
            },
            HookRecord {
                op: HookOp::Unload,
                scene_id: warehouse_id.clone(),
                generation: h4.generation,
                tag: "warehouse-restored",
            },
        ]
    );

    // Full event log must have strictly consecutive sequence numbers and non-decreasing ticks.
    let all_events = manager.events();
    for (idx, event) in all_events.iter().enumerate() {
        assert_eq!(event.seq, idx as u64 + 1);
    }
    assert!(all_events.windows(2).all(|pair| pair[0].tick <= pair[1].tick));

    let milestones: Vec<(SceneEventKind, SceneId, SceneGeneration, u64)> = all_events
        .iter()
        .filter(|ev| {
            matches!(
                ev.kind,
                SceneEventKind::Registered
                    | SceneEventKind::Loaded
                    | SceneEventKind::Paused
                    | SceneEventKind::Resumed
                    | SceneEventKind::Reloaded
                    | SceneEventKind::RestoredFromSave
            ) || (ev.kind == SceneEventKind::Unloaded && ev.tick == 70)
        })
        .map(|ev| (ev.kind, ev.scene_id.clone(), ev.generation, ev.tick))
        .collect();

    assert_eq!(
        milestones,
        vec![
            (SceneEventKind::Registered, warehouse_id.clone(), SceneGeneration::INVALID, 0),
            (SceneEventKind::Registered, evac_id.clone(), SceneGeneration::INVALID, 0),
            (SceneEventKind::Loaded, warehouse_id.clone(), h1.generation, 10),
            (SceneEventKind::Paused, warehouse_id.clone(), h1.generation, 20),
            (SceneEventKind::Resumed, warehouse_id.clone(), h1.generation, 30),
            (SceneEventKind::Loaded, evac_id.clone(), h2.generation, 40),
            (SceneEventKind::Reloaded, evac_id, h3.generation, 50),
            (SceneEventKind::RestoredFromSave, warehouse_id.clone(), h4.generation, 60),
            (SceneEventKind::Unloaded, warehouse_id, h4.generation, 70),
        ]
    );
}

#[test]
fn atomic_switch_reload_and_restore_failure_leave_active_scene_intact() {
    let mut manager = SceneManager::<MockScene>::new(64);
    let mut ctx = HookContext::default();

    let warehouse_id = SceneId::new("warehouse-dispatch").expect("valid id");
    let broken_factory_id = SceneId::new("broken-factory-sector").expect("valid id");
    let broken_enter_id = SceneId::new("broken-enter-sector").expect("valid id");

    let fail_warehouse_factory = Arc::new(AtomicBool::new(false));
    let fail_warehouse_enter = Arc::new(AtomicBool::new(false));

    let factory_flag = Arc::clone(&fail_warehouse_factory);
    let enter_flag = Arc::clone(&fail_warehouse_enter);
    manager
        .register(
            descriptor("warehouse-dispatch", "Warehouse Dispatch", "simivo.test.warehouse"),
            move |scene_gen| {
                if factory_flag.load(Ordering::SeqCst) {
                    return Err("warehouse factory boom".to_string());
                }
                Ok(MockScene::new("warehouse", scene_gen, enter_flag.load(Ordering::SeqCst)))
            },
            0,
        )
        .expect("register warehouse");

    manager
        .register(
            descriptor("broken-factory-sector", "Broken Factory", "simivo.test.broken-factory"),
            |_scene_gen| Err("factory unavailable".to_string()),
            0,
        )
        .expect("register broken factory scene");

    manager
        .register(
            descriptor("broken-enter-sector", "Broken Enter", "simivo.test.broken-enter"),
            |scene_gen| Ok(MockScene::new("broken-enter", scene_gen, true)),
            0,
        )
        .expect("register broken enter scene");

    let active_handle = manager.load(&warehouse_id, &mut ctx, 1).expect("initial load");
    manager.active_with_handle_mut(&active_handle).expect("borrow active scene").counter = 42;
    let baseline_trace_len = ctx.trace.len();

    let assert_intact = |mgr: &mut SceneManager<MockScene>, context: &HookContext, expected_counter: u64| {
        assert_eq!(mgr.state(), SceneLifecycleState::Active);
        assert_eq!(mgr.active_handle(), Some(&active_handle));
        assert!(mgr.validate_handle(&active_handle).is_ok());
        assert_eq!(context.trace.len(), baseline_trace_len, "no spurious hooks may run on failure");
        assert!(
            context.trace.iter().all(|rec| rec.op == HookOp::Enter),
            "zero on_exit/on_unload calls allowed on failed transition"
        );
        let scene = mgr.active_with_handle_mut(&active_handle).expect("active scene must stay usable");
        assert_eq!(scene.counter, expected_counter);
    };

    // 1. switch_to factory failure
    let err = manager.switch_to(&broken_factory_id, &mut ctx, 10).expect_err("switch factory must fail");
    match err {
        SceneError::FactoryFailed { id, reason } => {
            assert_eq!(id, broken_factory_id);
            assert!(reason.contains("factory unavailable"));
        }
        other => panic!("expected FactoryFailed, got {other:?}"),
    }
    assert_intact(&mut manager, &ctx, 42);

    // 2. switch_to on_enter failure
    let err = manager.switch_to(&broken_enter_id, &mut ctx, 11).expect_err("switch on_enter must fail");
    match err {
        SceneError::HookFailed { id, reason, .. } => {
            assert_eq!(id, broken_enter_id);
            assert!(reason.contains("rejected enter"));
        }
        other => panic!("expected HookFailed, got {other:?}"),
    }
    assert_intact(&mut manager, &ctx, 42);

    // 3. reload factory failure
    fail_warehouse_factory.store(true, Ordering::SeqCst);
    let err = manager.reload(&mut ctx, 12).expect_err("reload factory must fail");
    match err {
        SceneError::FactoryFailed { id, reason } => {
            assert_eq!(id, warehouse_id);
            assert!(reason.contains("warehouse factory boom"));
        }
        other => panic!("expected FactoryFailed, got {other:?}"),
    }
    fail_warehouse_factory.store(false, Ordering::SeqCst);
    assert_intact(&mut manager, &ctx, 42);

    // 4. reload on_enter failure
    fail_warehouse_enter.store(true, Ordering::SeqCst);
    let err = manager.reload(&mut ctx, 13).expect_err("reload on_enter must fail");
    match err {
        SceneError::HookFailed { id, reason, .. } => {
            assert_eq!(id, warehouse_id);
            assert!(reason.contains("rejected enter"));
        }
        other => panic!("expected HookFailed, got {other:?}"),
    }
    fail_warehouse_enter.store(false, Ordering::SeqCst);
    assert_intact(&mut manager, &ctx, 42);

    // 5. restore_instance on_enter failure
    let failing_restored = MockScene::new("restored-fail", SceneGeneration::new(9), true);
    let err = manager
        .restore_instance(&warehouse_id, failing_restored, SceneGeneration::new(9), &mut ctx, 14)
        .expect_err("restore on_enter must fail");
    match err {
        SceneError::HookFailed { id, reason, .. } => {
            assert_eq!(id, warehouse_id);
            assert!(reason.contains("rejected enter"));
        }
        other => panic!("expected HookFailed, got {other:?}"),
    }
    assert_intact(&mut manager, &ctx, 42);

    // Live state remains mutable and usable after all failed transitions, and clean reload succeeds afterwards.
    manager.active_with_handle_mut(&active_handle).expect("live scene still mutable").counter += 8;
    assert_eq!(manager.active().expect("active scene").counter, 50);

    let reloaded = manager.reload(&mut ctx, 20).expect("subsequent clean reload must succeed");
    assert_eq!(reloaded.id, warehouse_id);
    assert!(reloaded.generation > active_handle.generation);
    assert_eq!(manager.active().expect("fresh scene").counter, 0);
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum QueuedAction {
    Command(u32),
    Message(&'static str),
    Callback(u32),
}

impl QueuedAction {
    fn tag_code(&self) -> u32 {
        match self {
            Self::Command(code) => *code,
            Self::Message(label) => label.len() as u32,
            Self::Callback(id) => *id,
        }
    }
}

#[test]
fn stale_handles_and_pre_switch_queues_are_isolated_with_zero_side_effects() {
    let mut manager = SceneManager::<MockScene>::new(64);
    let mut ctx = HookContext::default();

    let scene_a_id = SceneId::new("warehouse-dispatch").expect("valid id");
    let scene_b_id = SceneId::new("evac-sector").expect("valid id");

    manager
        .register(
            descriptor("warehouse-dispatch", "Warehouse Dispatch", "simivo.test.warehouse"),
            |scene_gen| Ok(MockScene::new("scene-a", scene_gen, false)),
            0,
        )
        .expect("register scene A");
    manager
        .register(
            descriptor("evac-sector", "Evacuation Sector", "simivo.test.evac"),
            |scene_gen| Ok(MockScene::new("scene-b", scene_gen, false)),
            0,
        )
        .expect("register scene B");

    assert_eq!(
        HandleTable::<u64>::new(SceneGeneration::INVALID).err(),
        Some(SceneError::InvalidGeneration { generation: SceneGeneration::INVALID })
    );
    assert_eq!(
        SceneQueue::<QueuedAction>::new(SceneGeneration::INVALID, 8).err(),
        Some(SceneError::InvalidGeneration { generation: SceneGeneration::INVALID })
    );

    // Phase 1: Scene A (gen 1)
    let handle_a = manager.load(&scene_a_id, &mut ctx, 1).expect("load scene A");
    let gen_a = handle_a.generation;
    assert_eq!(gen_a, SceneGeneration::new(1));

    let mut handles = HandleTable::<u64>::new(gen_a).expect("create handle table");
    let ent_a0 = handles.insert(100).expect("insert slot 0");
    let ent_a1 = handles.insert(200).expect("insert slot 1");
    assert_eq!(ent_a0.scene_gen, gen_a);
    assert_eq!(ent_a0.slot, EntitySlot(0));
    assert_eq!(ent_a1.slot, EntitySlot(1));

    // Recycle slot 0 within Scene A so `ent_a0` has wrong `entity_gen` for the recycled slot.
    assert_eq!(handles.remove(ent_a0), Ok(100));
    let ent_a0_recycled = handles.insert(150).expect("recycle slot 0");
    assert_eq!(ent_a0_recycled.slot, ent_a0.slot);
    assert!(ent_a0_recycled.entity_gen > ent_a0.entity_gen);
    assert_eq!(
        handles.get(ent_a0),
        Err(SceneError::StaleEntityHandle {
            slot: ent_a0.slot,
            expected_gen: ent_a0_recycled.entity_gen,
            found_gen: ent_a0.entity_gen,
        })
    );
    assert_eq!(handles.get(ent_a0_recycled), Ok(&150));

    let ordered_slots: Vec<EntitySlot> = handles.iter().map(|(h, _)| h.slot).collect();
    assert_eq!(ordered_slots, vec![EntitySlot(0), EntitySlot(1)]);

    let mut cmd_queue = SceneQueue::<QueuedAction>::new(gen_a, 8).expect("create command queue");
    let mut msg_queue = SceneQueue::<QueuedAction>::new(gen_a, 8).expect("create message queue");
    let mut cb_queue = SceneQueue::<QueuedAction>::new(gen_a, 8).expect("create callback queue");

    cmd_queue.push_for_handle(&handle_a, &scene_a_id, QueuedAction::Command(1)).expect("push cmd 1");
    cmd_queue.push_for_generation(gen_a, QueuedAction::Command(2)).expect("push cmd 2");
    msg_queue.push_for_handle(&handle_a, &scene_a_id, QueuedAction::Message("old-alert")).expect("push msg 1");
    msg_queue.push_for_generation(gen_a, QueuedAction::Message("old-route")).expect("push msg 2");
    cb_queue.push_for_generation(gen_a, QueuedAction::Callback(77)).expect("push cb 1");

    // Phase 2: Switch to Scene B (gen 2)
    let handle_b = manager.switch_to(&scene_b_id, &mut ctx, 10).expect("switch to scene B");
    let gen_b = handle_b.generation;
    assert_eq!(gen_b, SceneGeneration::new(2));

    // Old SceneHandle A rejected by manager; active Scene B counter remains untouched.
    assert!(manager.validate_handle(&handle_a).is_err());
    assert!(manager.active_with_handle_mut(&handle_a).is_err());
    assert_eq!(
        manager.validate_handle(&SceneHandle { id: scene_a_id.clone(), generation: gen_b }),
        Err(SceneError::SceneIdMismatch { expected: scene_b_id.clone(), found: scene_a_id.clone() })
    );

    // Draining Scene A's message & callback queues with Scene B's generation discards all stale entries.
    assert!(msg_queue.drain_for_generation(gen_b).is_empty());
    assert!(msg_queue.is_empty());
    assert_eq!(msg_queue.discarded_stale_total(), 2);

    assert!(cb_queue.drain_for_generation(gen_b).is_empty());
    assert!(cb_queue.is_empty());
    assert_eq!(cb_queue.discarded_stale_total(), 1);

    // Resetting command queue for gen B discards all 2 queued Scene A commands and increments discarded_stale_total.
    let dropped_cmds = cmd_queue.reset_for_generation(gen_b).expect("reset cmd queue to gen B");
    assert_eq!(dropped_cmds, 2);
    assert!(cmd_queue.is_empty());
    assert_eq!(cmd_queue.discarded_stale_total(), 2);
    assert_eq!(msg_queue.reset_for_generation(gen_b), Ok(0));
    assert_eq!(cb_queue.reset_for_generation(gen_b), Ok(0));

    // Rebind HandleTable to gen B; old ScopedHandles from gen A fail even after slots 0 and 1 are reused.
    assert!(handles.reset_for_generation(gen_a).is_err(), "reset to non-newer generation must fail");
    handles.reset_for_generation(gen_b).expect("reset handle table to gen B");
    assert!(handles.is_empty());

    let ent_b0 = handles.insert(500).expect("insert B slot 0");
    let ent_b1 = handles.insert(600).expect("insert B slot 1");
    for old_scoped in [ent_a0, ent_a0_recycled, ent_a1] {
        assert_eq!(handles.get(old_scoped), Err(SceneError::StaleSceneHandle { expected: gen_b, found: gen_a }));
        assert_eq!(handles.get_mut(old_scoped), Err(SceneError::StaleSceneHandle { expected: gen_b, found: gen_a }));
        assert_eq!(handles.remove(old_scoped), Err(SceneError::StaleSceneHandle { expected: gen_b, found: gen_a }));
    }
    assert_eq!(handles.get(ent_b0), Ok(&500));
    assert_eq!(handles.get(ent_b1), Ok(&600));

    // Stale pushes into gen B queues are rejected without modifying queue length.
    assert_eq!(
        cmd_queue.push_for_generation(gen_a, QueuedAction::Command(99)),
        Err(SceneError::StaleSceneHandle { expected: gen_b, found: gen_a })
    );
    assert_eq!(
        cmd_queue.push_for_handle(
            &SceneHandle { id: scene_b_id.clone(), generation: gen_a },
            &scene_b_id,
            QueuedAction::Command(98)
        ),
        Err(SceneError::StaleSceneHandle { expected: gen_b, found: gen_a })
    );
    assert_eq!(
        cmd_queue.push_for_handle(
            &SceneHandle { id: scene_a_id.clone(), generation: gen_b },
            &scene_b_id,
            QueuedAction::Command(97)
        ),
        Err(SceneError::SceneIdMismatch { expected: scene_b_id.clone(), found: scene_a_id.clone() })
    );
    assert!(cmd_queue.is_empty());

    // Enqueue fresh gen B items before reload.
    cmd_queue.push_for_handle(&handle_b, &scene_b_id, QueuedAction::Command(20)).expect("push B cmd");
    msg_queue.push_for_generation(gen_b, QueuedAction::Message("b-msg")).expect("push B msg");
    cb_queue.push_for_generation(gen_b, QueuedAction::Callback(20)).expect("push B cb");

    // Phase 3: Reload Scene B (gen 3)
    let handle_b_reloaded = manager.reload(&mut ctx, 20).expect("reload scene B");
    let gen_b2 = handle_b_reloaded.generation;
    assert_eq!(gen_b2, SceneGeneration::new(3));

    assert_eq!(
        manager.validate_handle(&handle_b),
        Err(SceneError::StaleSceneHandle { expected: gen_b2, found: gen_b })
    );
    assert!(manager.active_with_handle_mut(&handle_b).is_err());

    let before_cmd_discard = cmd_queue.discarded_stale_total();
    assert_eq!(cmd_queue.reset_for_generation(gen_b2), Ok(1));
    assert_eq!(cmd_queue.discarded_stale_total(), before_cmd_discard + 1);

    let before_msg_discard = msg_queue.discarded_stale_total();
    assert!(msg_queue.drain_for_generation(gen_b2).is_empty());
    assert_eq!(msg_queue.discarded_stale_total(), before_msg_discard + 1);
    assert_eq!(msg_queue.reset_for_generation(gen_b2), Ok(0));

    let before_cb_discard = cb_queue.discarded_stale_total();
    assert_eq!(cb_queue.reset_for_generation(gen_b2), Ok(1));
    assert_eq!(cb_queue.discarded_stale_total(), before_cb_discard + 1);

    handles.reset_for_generation(gen_b2).expect("reset handles to gen 3");
    let ent_b2 = handles.insert(700).expect("insert gen 3 entity");
    cmd_queue.push_for_generation(gen_b2, QueuedAction::Command(30)).expect("push gen 3 cmd");
    msg_queue.push_for_generation(gen_b2, QueuedAction::Message("gen3-msg")).expect("push gen 3 msg");
    cb_queue.push_for_generation(gen_b2, QueuedAction::Callback(30)).expect("push gen 3 cb");

    // Phase 4: restore_instance with restored_generation = 10 -> active generation >= 11
    let restored_instance = MockScene::new("restored-a", SceneGeneration::new(10), false);
    let handle_restored = manager
        .restore_instance(&scene_a_id, restored_instance, SceneGeneration::new(10), &mut ctx, 30)
        .expect("restore scene A");
    let gen_restored = handle_restored.generation;
    assert!(gen_restored >= SceneGeneration::new(11), "restored handle must be >= 11");

    // Every prior SceneHandle (gen 1, 2, 3, and restored_generation = 10) is rejected.
    let stale_restored_epoch = SceneHandle { id: scene_a_id.clone(), generation: SceneGeneration::new(10) };
    assert_eq!(
        manager.validate_handle(&handle_a),
        Err(SceneError::StaleSceneHandle { expected: gen_restored, found: gen_a })
    );
    assert!(manager.validate_handle(&handle_b).is_err());
    assert!(manager.validate_handle(&handle_b_reloaded).is_err());
    assert_eq!(
        manager.validate_handle(&stale_restored_epoch),
        Err(SceneError::StaleSceneHandle { expected: gen_restored, found: SceneGeneration::new(10) })
    );
    for stale_scene_handle in [&handle_a, &handle_b, &handle_b_reloaded, &stale_restored_epoch] {
        assert!(manager.active_with_handle_mut(stale_scene_handle).is_err());
    }

    // Drain/reset every pre-restore queue and verify accurate discarded_stale_total increments.
    let before_cmd = cmd_queue.discarded_stale_total();
    assert_eq!(cmd_queue.reset_for_generation(gen_restored), Ok(1));
    assert_eq!(cmd_queue.discarded_stale_total(), before_cmd + 1);

    let before_msg = msg_queue.discarded_stale_total();
    assert!(msg_queue.drain_for_generation(gen_restored).is_empty());
    assert_eq!(msg_queue.discarded_stale_total(), before_msg + 1);
    assert_eq!(msg_queue.reset_for_generation(gen_restored), Ok(0));

    let before_cb = cb_queue.discarded_stale_total();
    assert!(cb_queue.drain_for_generation(gen_restored).is_empty());
    assert_eq!(cb_queue.discarded_stale_total(), before_cb + 1);
    assert_eq!(cb_queue.reset_for_generation(gen_restored), Ok(0));

    // Rebind HandleTable to gen_restored and test both stale scene_gen AND recycled-slot entity_gen.
    handles.reset_for_generation(gen_restored).expect("reset handles to restored gen");
    let ent_restored_old_slot = handles.insert(900).expect("alloc restored slot 0");
    assert_eq!(handles.remove(ent_restored_old_slot), Ok(900));
    let ent_restored_live = handles.insert(999).expect("recycle restored slot 0");
    assert_eq!(ent_restored_live.slot, ent_restored_old_slot.slot);
    assert!(ent_restored_live.entity_gen > ent_restored_old_slot.entity_gen);

    let forged_epoch_10 =
        ScopedHandle::new(SceneGeneration::new(10), ent_restored_live.slot, ent_restored_live.entity_gen);
    for stale_scoped in [ent_a0, ent_a0_recycled, ent_a1, ent_b0, ent_b1, ent_b2, forged_epoch_10] {
        assert_eq!(
            handles.get(stale_scoped),
            Err(SceneError::StaleSceneHandle { expected: gen_restored, found: stale_scoped.scene_gen })
        );
        assert_eq!(
            handles.remove(stale_scoped),
            Err(SceneError::StaleSceneHandle { expected: gen_restored, found: stale_scoped.scene_gen })
        );
    }
    assert_eq!(
        handles.get(ent_restored_old_slot),
        Err(SceneError::StaleEntityHandle {
            slot: ent_restored_old_slot.slot,
            expected_gen: ent_restored_live.entity_gen,
            found_gen: ent_restored_old_slot.entity_gen,
        })
    );
    assert_eq!(handles.get(ent_restored_live), Ok(&999));

    // All old generations rejected when pushing to restored queues; fresh generation works with zero leaked items.
    for old_gen in [gen_a, gen_b, gen_b2, SceneGeneration::new(10)] {
        assert_eq!(
            cmd_queue.push_for_generation(old_gen, QueuedAction::Command(404)),
            Err(SceneError::StaleSceneHandle { expected: gen_restored, found: old_gen })
        );
        assert_eq!(
            msg_queue.push_for_generation(old_gen, QueuedAction::Message("stale")),
            Err(SceneError::StaleSceneHandle { expected: gen_restored, found: old_gen })
        );
        assert_eq!(
            cb_queue.push_for_generation(old_gen, QueuedAction::Callback(404)),
            Err(SceneError::StaleSceneHandle { expected: gen_restored, found: old_gen })
        );
    }

    cmd_queue.push_for_handle(&handle_restored, &scene_a_id, QueuedAction::Command(1100)).expect("push live cmd");
    msg_queue.push_for_generation(gen_restored, QueuedAction::Message("live-msg")).expect("push live msg");
    cb_queue.push_for_generation(gen_restored, QueuedAction::Callback(1100)).expect("push live cb");

    let live_cmds = cmd_queue.drain_for_generation(gen_restored);
    let live_msgs = msg_queue.drain_for_generation(gen_restored);
    let live_cbs = cb_queue.drain_for_generation(gen_restored);
    assert_eq!(live_cmds, vec![QueuedAction::Command(1100)]);
    assert_eq!(live_msgs, vec![QueuedAction::Message("live-msg")]);
    assert_eq!(live_cbs, vec![QueuedAction::Callback(1100)]);
    assert_eq!(live_cmds[0].tag_code(), 1100);
    assert_eq!(live_msgs[0].tag_code(), 8);
    assert_eq!(live_cbs[0].tag_code(), 1100);
    assert_eq!(manager.active().expect("restored scene").counter, 0);

    manager.active_with_handle_mut(&handle_restored).expect("live handle accepted").counter = 11;
    assert_eq!(manager.active().expect("restored scene").counter, 11);
}

#[test]
fn event_log_ring_cap_and_drain_behavior() {
    let mut manager = SceneManager::<MockScene>::new(4);
    let mut ctx = HookContext::default();

    let alpha_id = SceneId::new("depot/alpha").expect("valid id");
    let beta_id = SceneId::new("depot/beta").expect("valid id");

    manager
        .register(
            descriptor("depot/alpha", "Depot Alpha", "simivo.test.alpha"),
            |scene_gen| Ok(MockScene::new("alpha", scene_gen, false)),
            0,
        )
        .expect("register alpha");
    manager
        .register(
            descriptor("depot/beta", "Depot Beta", "simivo.test.beta"),
            |scene_gen| Ok(MockScene::new("beta", scene_gen, false)),
            0,
        )
        .expect("register beta");

    manager.load(&alpha_id, &mut ctx, 10).expect("load alpha");
    manager.pause(20).expect("pause 1");
    manager.resume(30).expect("resume 1");
    manager.pause(40).expect("pause 2");
    manager.resume(50).expect("resume 2");
    manager.pause(60).expect("pause 3");
    manager.resume(70).expect("resume 3");

    let retained = manager.events().to_vec();
    assert_eq!(retained.len(), 4, "event buffer must cap at max_events");
    assert!(retained[0].seq > 1, "older events must be evicted from ring buffer");
    assert!(retained.windows(2).all(|pair| pair[1].seq == pair[0].seq + 1), "retained seq must be strictly monotonic");
    assert_eq!(
        retained.iter().map(|ev| (ev.kind, ev.tick)).collect::<Vec<_>>(),
        vec![
            (SceneEventKind::Paused, 40),
            (SceneEventKind::Resumed, 50),
            (SceneEventKind::Paused, 60),
            (SceneEventKind::Resumed, 70),
        ]
    );

    let drained = manager.drain_events();
    assert_eq!(drained, retained);
    assert!(manager.events().is_empty());
    assert!(manager.drain_events().is_empty());

    let last_seq = drained.last().expect("non-empty drained events").seq;
    manager.pause(80).expect("pause after drain");
    manager.resume(90).expect("resume after drain");

    let after_drain = manager.events();
    assert_eq!(after_drain.len(), 2);
    assert_eq!(after_drain[0].seq, last_seq + 1, "drain_events must not reset seq");
    assert_eq!(after_drain[0].kind, SceneEventKind::Paused);
    assert_eq!(after_drain[0].tick, 80);
    assert_eq!(after_drain[1].seq, last_seq + 2);
    assert_eq!(after_drain[1].kind, SceneEventKind::Resumed);
    assert_eq!(after_drain[1].tick, 90);
    manager.unload(&mut ctx, 100).expect("unload alpha after drain check");

    // Zero max_events clamps to capacity 1 and keeps only the single newest event.
    let mut single_cap = SceneManager::<MockScene>::new(0);
    single_cap
        .register(
            descriptor("depot/beta", "Depot Beta", "simivo.test.beta"),
            |scene_gen| Ok(MockScene::new("beta", scene_gen, false)),
            1,
        )
        .expect("register beta");
    single_cap.load(&beta_id, &mut ctx, 2).expect("load beta");
    single_cap.pause(3).expect("pause beta");
    assert_eq!(single_cap.events().len(), 1);
    assert_eq!(single_cap.events()[0].kind, SceneEventKind::Paused);
    assert_eq!(single_cap.events()[0].tick, 3);
}
