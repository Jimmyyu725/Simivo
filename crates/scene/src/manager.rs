use crate::{
    SceneDescriptor, SceneError, SceneEvent, SceneEventKind, SceneGeneration, SceneHandle, SceneId,
    SceneLifecycleState, SceneRegistry,
};

/// Lifecycle hooks implemented by host-managed scene instances.
pub trait SceneInstance<Ctx> {
    /// Invoked once when the scene enters active duty. Returning `Err` aborts activation
    /// and leaves any prior active scene intact during [`SceneManager::switch_to`].
    fn on_enter(&mut self, ctx: &mut Ctx, handle: &SceneHandle) -> Result<(), String> {
        let _ = (ctx, handle);
        Ok(())
    }

    /// Invoked once before a live scene leaves active duty (switch, reload, or unload).
    fn on_exit(&mut self, ctx: &mut Ctx, handle: &SceneHandle) {
        let _ = (ctx, handle);
    }

    /// Invoked once after `on_exit` right before the scene instance is dropped.
    fn on_unload(&mut self, ctx: &mut Ctx, handle: &SceneHandle) {
        let _ = (ctx, handle);
    }
}

struct ActiveScene<S> {
    handle: SceneHandle,
    state: SceneLifecycleState,
    instance: S,
}

/// Deterministic scene manager owning registration, atomic switching, paired lifecycle hooks,
/// re-entrancy guards, stale handle rejection, and an ordered event log.
pub struct SceneManager<S> {
    registry: SceneRegistry<S>,
    active: Option<ActiveScene<S>>,
    next_generation: u64,
    next_event_seq: u64,
    in_transition: bool,
    max_events: usize,
    events: Vec<SceneEvent>,
}

impl<S> Default for SceneManager<S> {
    fn default() -> Self {
        Self::new(256)
    }
}

impl<S> SceneManager<S> {
    pub fn new(max_events: usize) -> Self {
        Self {
            registry: SceneRegistry::new(),
            active: None,
            next_generation: 1,
            next_event_seq: 1,
            in_transition: false,
            max_events: max_events.max(1),
            events: Vec::new(),
        }
    }

    fn push_event(&mut self, tick: u64, kind: SceneEventKind, scene_id: SceneId, generation: SceneGeneration) {
        let seq = self.next_event_seq;
        self.next_event_seq = self.next_event_seq.saturating_add(1);
        self.events.push(SceneEvent { seq, tick, kind, scene_id, generation });
        if self.events.len() > self.max_events {
            self.events.remove(0);
        }
    }

    fn run_transition<T, F>(&mut self, op: F) -> Result<T, SceneError>
    where
        F: FnOnce(&mut Self) -> Result<T, SceneError>,
    {
        if self.in_transition {
            return Err(SceneError::ReentrantTransition);
        }
        self.in_transition = true;
        let result = op(self);
        self.in_transition = false;
        result
    }

    fn teardown_active<Ctx>(&mut self, ctx: &mut Ctx, tick: u64) -> bool
    where
        S: SceneInstance<Ctx>,
    {
        let Some(ActiveScene { handle: old_handle, mut instance, .. }) = self.active.take() else {
            return false;
        };
        instance.on_exit(ctx, &old_handle);
        instance.on_unload(ctx, &old_handle);
        drop(instance);
        self.push_event(tick, SceneEventKind::Unloaded, old_handle.id, old_handle.generation);
        true
    }

    pub fn registry(&self) -> &SceneRegistry<S> {
        &self.registry
    }

    pub fn register<F>(&mut self, descriptor: SceneDescriptor, factory: F, tick: u64) -> Result<(), SceneError>
    where
        F: Fn(SceneGeneration) -> Result<S, String> + Send + Sync + 'static,
    {
        let scene_id = descriptor.id.clone();
        self.registry.register(descriptor, factory)?;
        self.push_event(tick, SceneEventKind::Registered, scene_id, SceneGeneration::INVALID);
        Ok(())
    }

    pub fn state(&self) -> SceneLifecycleState {
        self.active.as_ref().map_or(SceneLifecycleState::Unloaded, |a| a.state)
    }

    pub fn active_handle(&self) -> Option<&SceneHandle> {
        self.active.as_ref().map(|a| &a.handle)
    }

    pub fn active(&self) -> Option<&S> {
        self.active.as_ref().map(|a| &a.instance)
    }

    pub fn active_mut(&mut self) -> Option<&mut S> {
        self.active.as_mut().map(|a| &mut a.instance)
    }

    /// Reject handles whose `generation` or `id` does not match the currently active scene.
    pub fn validate_handle(&self, handle: &SceneHandle) -> Result<(), SceneError> {
        let Some(active) = self.active.as_ref() else {
            return Err(SceneError::NoActiveScene);
        };
        if handle.generation != active.handle.generation {
            return Err(SceneError::StaleSceneHandle { expected: active.handle.generation, found: handle.generation });
        }
        if handle.id != active.handle.id {
            return Err(SceneError::SceneIdMismatch { expected: active.handle.id.clone(), found: handle.id.clone() });
        }
        Ok(())
    }

    /// Borrow the active scene mutably only after proving `handle` matches the current generation.
    pub fn active_with_handle_mut(&mut self, handle: &SceneHandle) -> Result<&mut S, SceneError> {
        self.validate_handle(handle)?;
        Ok(&mut self.active.as_mut().expect("validated active scene").instance)
    }

    /// Load a scene when no scene is currently active.
    pub fn load<Ctx>(&mut self, id: &SceneId, ctx: &mut Ctx, tick: u64) -> Result<SceneHandle, SceneError>
    where
        S: SceneInstance<Ctx>,
    {
        self.run_transition(|this| {
            if let Some(active) = &this.active {
                return Err(SceneError::AlreadyActive { active: active.handle.clone() });
            }
            if !this.registry.contains(id) {
                return Err(SceneError::UnknownScene { id: id.clone() });
            }
            let generation = SceneGeneration::new(this.next_generation);
            let next_gen = generation.next()?;
            this.push_event(tick, SceneEventKind::Loading, id.clone(), generation);

            let mut instance = this.registry.instantiate(id, generation)?;
            let handle = SceneHandle { id: id.clone(), generation };
            if let Err(reason) = instance.on_enter(ctx, &handle) {
                return Err(SceneError::HookFailed { id: id.clone(), stage: "on_enter", reason });
            }

            this.next_generation = next_gen.raw();
            this.active = Some(ActiveScene { handle: handle.clone(), state: SceneLifecycleState::Active, instance });
            this.push_event(tick, SceneEventKind::Loaded, id.clone(), generation);
            Ok(handle)
        })
    }

    /// Atomically build and activate `id`, exiting and unloading any prior scene only after
    /// the replacement scene constructs and passes `on_enter`.
    pub fn switch_to<Ctx>(&mut self, id: &SceneId, ctx: &mut Ctx, tick: u64) -> Result<SceneHandle, SceneError>
    where
        S: SceneInstance<Ctx>,
    {
        self.run_transition(|this| {
            if !this.registry.contains(id) {
                return Err(SceneError::UnknownScene { id: id.clone() });
            }
            let new_gen = SceneGeneration::new(this.next_generation);
            let next_gen = new_gen.next()?;
            this.push_event(tick, SceneEventKind::TransitionStarted, id.clone(), new_gen);

            let mut new_instance = this.registry.instantiate(id, new_gen)?;
            let new_handle = SceneHandle { id: id.clone(), generation: new_gen };
            if let Err(reason) = new_instance.on_enter(ctx, &new_handle) {
                return Err(SceneError::HookFailed { id: id.clone(), stage: "on_enter", reason });
            }

            this.teardown_active(ctx, tick);
            this.next_generation = next_gen.raw();
            this.active = Some(ActiveScene {
                handle: new_handle.clone(),
                state: SceneLifecycleState::Active,
                instance: new_instance,
            });
            this.push_event(tick, SceneEventKind::Loaded, id.clone(), new_gen);
            Ok(new_handle)
        })
    }

    /// Reload the active scene into a fresh generation, invalidating all prior handles.
    pub fn reload<Ctx>(&mut self, ctx: &mut Ctx, tick: u64) -> Result<SceneHandle, SceneError>
    where
        S: SceneInstance<Ctx>,
    {
        self.run_transition(|this| {
            let active_id = this.active.as_ref().ok_or(SceneError::NoActiveScene)?.handle.id.clone();
            let new_gen = SceneGeneration::new(this.next_generation);
            let next_gen = new_gen.next()?;

            let mut new_instance = this.registry.instantiate(&active_id, new_gen)?;
            let new_handle = SceneHandle { id: active_id.clone(), generation: new_gen };
            if let Err(reason) = new_instance.on_enter(ctx, &new_handle) {
                return Err(SceneError::HookFailed { id: active_id, stage: "on_enter", reason });
            }

            this.teardown_active(ctx, tick);
            this.next_generation = next_gen.raw();
            this.active = Some(ActiveScene {
                handle: new_handle.clone(),
                state: SceneLifecycleState::Active,
                instance: new_instance,
            });
            this.push_event(tick, SceneEventKind::Reloaded, active_id, new_gen);
            Ok(new_handle)
        })
    }

    /// Pause the currently active scene.
    pub fn pause(&mut self, tick: u64) -> Result<(), SceneError> {
        let Some(active) = self.active.as_mut() else {
            return Err(SceneError::NoActiveScene);
        };
        if active.state != SceneLifecycleState::Active {
            return Err(SceneError::InvalidState { expected: SceneLifecycleState::Active, actual: active.state });
        }
        active.state = SceneLifecycleState::Paused;
        let scene_id = active.handle.id.clone();
        let generation = active.handle.generation;
        self.push_event(tick, SceneEventKind::Paused, scene_id, generation);
        Ok(())
    }

    /// Resume a paused scene.
    pub fn resume(&mut self, tick: u64) -> Result<(), SceneError> {
        let Some(active) = self.active.as_mut() else {
            return Err(SceneError::NoActiveScene);
        };
        if active.state != SceneLifecycleState::Paused {
            return Err(SceneError::InvalidState { expected: SceneLifecycleState::Paused, actual: active.state });
        }
        active.state = SceneLifecycleState::Active;
        let scene_id = active.handle.id.clone();
        let generation = active.handle.generation;
        self.push_event(tick, SceneEventKind::Resumed, scene_id, generation);
        Ok(())
    }

    /// Exit, unload, and drop the active scene, returning to `Unloaded`.
    pub fn unload<Ctx>(&mut self, ctx: &mut Ctx, tick: u64) -> Result<(), SceneError>
    where
        S: SceneInstance<Ctx>,
    {
        self.run_transition(|this| {
            if !this.teardown_active(ctx, tick) {
                return Err(SceneError::NoActiveScene);
            }
            Ok(())
        })
    }

    /// Mount a scene instance restored directly from a save snapshot.
    /// Allocates a strictly newer [`SceneGeneration`] (`max(next_generation, restored_generation + 1)`)
    /// so every pre-restore handle, queued command, or callback is immediately invalidated.
    /// If `on_enter` fails, any previously active scene remains intact and untouched.
    pub fn restore_instance<Ctx>(
        &mut self,
        id: &SceneId,
        instance: S,
        restored_generation: SceneGeneration,
        ctx: &mut Ctx,
        tick: u64,
    ) -> Result<SceneHandle, SceneError>
    where
        S: SceneInstance<Ctx>,
    {
        self.run_transition(|this| {
            let Some(descriptor) = this.registry.descriptor(id) else {
                return Err(SceneError::UnknownScene { id: id.clone() });
            };
            if !descriptor.supports_save {
                return Err(SceneError::SaveUnsupported { id: id.clone() });
            }
            if !restored_generation.is_valid() {
                return Err(SceneError::InvalidGeneration { generation: restored_generation });
            }
            let min_next = restored_generation.next()?.raw();
            let new_gen = SceneGeneration::new(this.next_generation.max(min_next));
            let next_gen = new_gen.next()?;

            let mut restored = instance;
            let new_handle = SceneHandle { id: id.clone(), generation: new_gen };
            if let Err(reason) = restored.on_enter(ctx, &new_handle) {
                return Err(SceneError::HookFailed { id: id.clone(), stage: "on_enter", reason });
            }

            this.teardown_active(ctx, tick);
            this.next_generation = next_gen.raw();
            this.active = Some(ActiveScene {
                handle: new_handle.clone(),
                state: SceneLifecycleState::Active,
                instance: restored,
            });
            this.push_event(tick, SceneEventKind::RestoredFromSave, id.clone(), new_gen);
            Ok(new_handle)
        })
    }

    pub fn events(&self) -> &[SceneEvent] {
        &self.events
    }

    pub fn drain_events(&mut self) -> Vec<SceneEvent> {
        std::mem::take(&mut self.events)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex};

    struct HookLog {
        entries: Arc<Mutex<Vec<String>>>,
    }

    impl HookLog {
        fn new() -> Self {
            Self { entries: Arc::new(Mutex::new(Vec::new())) }
        }

        fn push(&self, entry: String) {
            self.entries.lock().expect("log lock").push(entry);
        }

        fn snapshot(&self) -> Vec<String> {
            self.entries.lock().expect("log lock").clone()
        }

        fn clear(&self) {
            self.entries.lock().expect("log lock").clear();
        }
    }

    struct MockScene {
        label: String,
        counter: u64,
        fail_enter: Option<String>,
        drop_log: Arc<Mutex<Vec<String>>>,
        assigned_gen: SceneGeneration,
    }

    impl MockScene {
        fn new(
            label: &str,
            assigned_gen: SceneGeneration,
            fail_enter: Option<&str>,
            drop_log: Arc<Mutex<Vec<String>>>,
        ) -> Self {
            Self {
                label: label.to_string(),
                counter: 0,
                fail_enter: fail_enter.map(str::to_string),
                drop_log,
                assigned_gen,
            }
        }
    }

    impl Drop for MockScene {
        fn drop(&mut self) {
            self.drop_log.lock().expect("drop lock").push(format!("drop:{}:{}", self.label, self.assigned_gen.raw()));
        }
    }

    impl SceneInstance<HookLog> for MockScene {
        fn on_enter(&mut self, ctx: &mut HookLog, handle: &SceneHandle) -> Result<(), String> {
            ctx.push(format!("enter:{}:{}", handle.id, handle.generation.raw()));
            if let Some(reason) = &self.fail_enter {
                return Err(reason.clone());
            }
            Ok(())
        }

        fn on_exit(&mut self, ctx: &mut HookLog, handle: &SceneHandle) {
            ctx.push(format!("exit:{}:{}", handle.id, handle.generation.raw()));
        }

        fn on_unload(&mut self, ctx: &mut HookLog, handle: &SceneHandle) {
            ctx.push(format!("unload:{}:{}", handle.id, handle.generation.raw()));
        }
    }

    fn descriptor(id: &str, supports_save: bool) -> SceneDescriptor {
        SceneDescriptor {
            id: SceneId::new(id).expect("valid id"),
            title: id.to_string(),
            schema_id: format!("simivo.test.{id}"),
            schema_version: 1,
            supports_save,
        }
    }

    #[test]
    fn load_pause_resume_unload_and_paired_hooks() {
        let mut manager: SceneManager<MockScene> = SceneManager::new(32);
        let mut log = HookLog::new();
        let drop_log = Arc::clone(&log.entries);
        let id = SceneId::new("alpha").expect("id");
        let missing = SceneId::new("missing").expect("id");

        assert_eq!(manager.state(), SceneLifecycleState::Unloaded);
        assert_eq!(manager.pause(1), Err(SceneError::NoActiveScene));
        assert_eq!(manager.resume(1), Err(SceneError::NoActiveScene));
        assert_eq!(manager.unload(&mut log, 1), Err(SceneError::NoActiveScene));
        assert_eq!(manager.load(&missing, &mut log, 1), Err(SceneError::UnknownScene { id: missing }));

        manager
            .register(
                descriptor("alpha", true),
                move |g| Ok(MockScene::new("alpha", g, None, Arc::clone(&drop_log))),
                1,
            )
            .expect("register alpha");
        assert_eq!(manager.registry().len(), 1);

        let handle = manager.load(&id, &mut log, 2).expect("load alpha");
        assert_eq!(handle, SceneHandle { id: id.clone(), generation: SceneGeneration::new(1) });
        assert_eq!(manager.state(), SceneLifecycleState::Active);
        assert_eq!(manager.active_handle(), Some(&handle));
        assert_eq!(manager.active().map(|s| s.label.as_str()), Some("alpha"));

        manager.active_with_handle_mut(&handle).expect("valid handle").counter = 7;
        assert_eq!(manager.active().map(|s| s.counter), Some(7));

        assert_eq!(manager.load(&id, &mut log, 3), Err(SceneError::AlreadyActive { active: handle.clone() }));

        manager.pause(4).expect("pause");
        assert_eq!(manager.state(), SceneLifecycleState::Paused);
        assert_eq!(
            manager.pause(5),
            Err(SceneError::InvalidState {
                expected: SceneLifecycleState::Active,
                actual: SceneLifecycleState::Paused
            })
        );

        manager.resume(6).expect("resume");
        assert_eq!(manager.state(), SceneLifecycleState::Active);
        assert_eq!(
            manager.resume(7),
            Err(SceneError::InvalidState {
                expected: SceneLifecycleState::Paused,
                actual: SceneLifecycleState::Active
            })
        );

        manager.unload(&mut log, 8).expect("unload");
        assert_eq!(manager.state(), SceneLifecycleState::Unloaded);
        assert!(manager.active_handle().is_none());
        assert!(manager.active().is_none());
        assert_eq!(manager.validate_handle(&handle), Err(SceneError::NoActiveScene));

        assert_eq!(log.snapshot(), vec!["enter:alpha:1", "exit:alpha:1", "unload:alpha:1", "drop:alpha:1"]);

        let kinds: Vec<SceneEventKind> = manager.events().iter().map(|e| e.kind).collect();
        assert_eq!(
            kinds,
            vec![
                SceneEventKind::Registered,
                SceneEventKind::Loading,
                SceneEventKind::Loaded,
                SceneEventKind::Paused,
                SceneEventKind::Resumed,
                SceneEventKind::Unloaded,
            ]
        );
    }

    #[test]
    fn switch_to_preserves_prior_scene_on_failure_and_orders_hooks_on_success() {
        let mut manager: SceneManager<MockScene> = SceneManager::new(32);
        let mut log = HookLog::new();
        let id_a = SceneId::new("scene_a").expect("id");
        let id_b = SceneId::new("scene_b").expect("id");
        let id_bad_factory = SceneId::new("bad_factory").expect("id");
        let id_bad_enter = SceneId::new("bad_enter").expect("id");
        let id_unknown = SceneId::new("unknown").expect("id");

        let log_a = Arc::clone(&log.entries);
        manager
            .register(
                descriptor("scene_a", true),
                move |g| Ok(MockScene::new("scene_a", g, None, Arc::clone(&log_a))),
                0,
            )
            .expect("reg a");
        let log_b = Arc::clone(&log.entries);
        manager
            .register(
                descriptor("scene_b", true),
                move |g| Ok(MockScene::new("scene_b", g, None, Arc::clone(&log_b))),
                0,
            )
            .expect("reg b");
        manager
            .register(descriptor("bad_factory", true), |_| Err("factory error".to_string()), 0)
            .expect("reg bad_factory");
        let log_bad = Arc::clone(&log.entries);
        manager
            .register(
                descriptor("bad_enter", true),
                move |g| Ok(MockScene::new("bad_enter", g, Some("enter denied"), Arc::clone(&log_bad))),
                0,
            )
            .expect("reg bad_enter");

        let h_a = manager.load(&id_a, &mut log, 1).expect("load a");
        manager.active_mut().expect("active a").counter = 42;
        log.clear();
        manager.drain_events();

        // Unknown target leaves active scene untouched.
        assert_eq!(manager.switch_to(&id_unknown, &mut log, 2), Err(SceneError::UnknownScene { id: id_unknown }));
        assert_eq!(manager.active_handle(), Some(&h_a));
        assert_eq!(manager.active().map(|s| s.counter), Some(42));

        // Factory failure leaves prior active scene intact without running exit/unload.
        assert_eq!(
            manager.switch_to(&id_bad_factory, &mut log, 3),
            Err(SceneError::FactoryFailed { id: id_bad_factory, reason: "factory error".to_string() })
        );
        assert_eq!(manager.active_handle(), Some(&h_a));
        assert_eq!(manager.state(), SceneLifecycleState::Active);
        assert_eq!(manager.active().map(|s| s.counter), Some(42));
        assert!(log.snapshot().is_empty());

        // on_enter failure leaves prior active scene intact without running its exit/unload.
        assert_eq!(
            manager.switch_to(&id_bad_enter, &mut log, 4),
            Err(SceneError::HookFailed { id: id_bad_enter, stage: "on_enter", reason: "enter denied".to_string() })
        );
        assert_eq!(manager.active_handle(), Some(&h_a));
        assert_eq!(manager.state(), SceneLifecycleState::Active);
        assert_eq!(manager.active().map(|s| s.counter), Some(42));
        assert_eq!(log.snapshot(), vec!["enter:bad_enter:2", "drop:bad_enter:2"]);

        log.clear();
        manager.drain_events();

        // Successful switch enters replacement before exiting, unloading, and dropping prior scene.
        let h_b = manager.switch_to(&id_b, &mut log, 5).expect("switch to b");
        assert_eq!(h_b, SceneHandle { id: id_b.clone(), generation: SceneGeneration::new(2) });
        assert_eq!(log.snapshot(), vec!["enter:scene_b:2", "exit:scene_a:1", "unload:scene_a:1", "drop:scene_a:1"]);

        let events: Vec<(SceneEventKind, SceneId, u64)> =
            manager.events().iter().map(|e| (e.kind, e.scene_id.clone(), e.generation.raw())).collect();
        assert_eq!(
            events,
            vec![
                (SceneEventKind::TransitionStarted, id_b.clone(), 2),
                (SceneEventKind::Unloaded, id_a.clone(), 1),
                (SceneEventKind::Loaded, id_b.clone(), 2),
            ]
        );

        // Prior handle is stale; forged handle with matching gen but wrong id returns SceneIdMismatch.
        assert_eq!(
            manager.active_with_handle_mut(&h_a).err(),
            Some(SceneError::StaleSceneHandle { expected: SceneGeneration::new(2), found: SceneGeneration::new(1) })
        );
        let wrong_id_handle = SceneHandle { id: id_a.clone(), generation: SceneGeneration::new(2) };
        assert_eq!(
            manager.validate_handle(&wrong_id_handle),
            Err(SceneError::SceneIdMismatch { expected: id_b, found: id_a.clone() })
        );

        // switch_to also works from Unloaded without emitting Unloaded.
        manager.unload(&mut log, 6).expect("unload b");
        manager.drain_events();
        let h_a2 = manager.switch_to(&id_a, &mut log, 7).expect("switch from unloaded");
        assert_eq!(h_a2, SceneHandle { id: id_a, generation: SceneGeneration::new(3) });
        let events: Vec<SceneEventKind> = manager.events().iter().map(|e| e.kind).collect();
        assert_eq!(events, vec![SceneEventKind::TransitionStarted, SceneEventKind::Loaded]);
    }

    #[test]
    fn reload_is_atomic_and_advances_generation() {
        let mut manager: SceneManager<MockScene> = SceneManager::new(32);
        let mut log = HookLog::new();
        let id = SceneId::new("stage").expect("id");
        let fail_next_enter = Arc::new(AtomicBool::new(false));
        let fail_flag = Arc::clone(&fail_next_enter);
        let drop_log = Arc::clone(&log.entries);

        assert_eq!(manager.reload(&mut log, 0), Err(SceneError::NoActiveScene));

        manager
            .register(
                descriptor("stage", true),
                move |g| {
                    let fail = fail_flag.load(Ordering::Relaxed).then_some("reload enter failed");
                    Ok(MockScene::new("stage", g, fail, Arc::clone(&drop_log)))
                },
                0,
            )
            .expect("register stage");

        let h1 = manager.load(&id, &mut log, 1).expect("load");
        manager.active_mut().expect("active").counter = 9;
        log.clear();
        manager.drain_events();

        // Failing reload preserves gen 1 instance completely.
        fail_next_enter.store(true, Ordering::Relaxed);
        assert_eq!(
            manager.reload(&mut log, 2),
            Err(SceneError::HookFailed {
                id: id.clone(),
                stage: "on_enter",
                reason: "reload enter failed".to_string(),
            })
        );
        assert_eq!(manager.active_handle(), Some(&h1));
        assert_eq!(manager.active().map(|s| s.counter), Some(9));
        assert_eq!(log.snapshot(), vec!["enter:stage:2", "drop:stage:2"]);

        // Successful reload replaces gen 1 with gen 2 and emits Unloaded + Reloaded.
        fail_next_enter.store(false, Ordering::Relaxed);
        log.clear();
        manager.drain_events();
        let h2 = manager.reload(&mut log, 3).expect("reload");
        assert_eq!(h2, SceneHandle { id: id.clone(), generation: SceneGeneration::new(2) });
        assert_eq!(log.snapshot(), vec!["enter:stage:2", "exit:stage:1", "unload:stage:1", "drop:stage:1"]);
        assert_eq!(
            manager.validate_handle(&h1),
            Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(2), found: SceneGeneration::new(1) })
        );
        let kinds: Vec<SceneEventKind> = manager.events().iter().map(|e| e.kind).collect();
        assert_eq!(kinds, vec![SceneEventKind::Unloaded, SceneEventKind::Reloaded]);

        // Reloading a paused scene succeeds and returns to Active in a fresh generation.
        manager.pause(4).expect("pause");
        assert_eq!(manager.state(), SceneLifecycleState::Paused);
        let h3 = manager.reload(&mut log, 5).expect("reload paused");
        assert_eq!(h3, SceneHandle { id, generation: SceneGeneration::new(3) });
        assert_eq!(manager.state(), SceneLifecycleState::Active);
    }

    #[test]
    fn restore_instance_jumps_generation_monotonically_and_is_atomic() {
        let mut manager: SceneManager<MockScene> = SceneManager::new(32);
        let mut log = HookLog::new();
        let saveable = SceneId::new("saveable").expect("id");
        let ephemeral = SceneId::new("ephemeral").expect("id");
        let missing = SceneId::new("missing").expect("id");

        let log_s = Arc::clone(&log.entries);
        manager
            .register(
                descriptor("saveable", true),
                move |g| Ok(MockScene::new("saveable", g, None, Arc::clone(&log_s))),
                0,
            )
            .expect("reg saveable");
        let log_e = Arc::clone(&log.entries);
        manager
            .register(
                descriptor("ephemeral", false),
                move |g| Ok(MockScene::new("ephemeral", g, None, Arc::clone(&log_e))),
                0,
            )
            .expect("reg ephemeral");

        let h1 = manager.load(&saveable, &mut log, 1).expect("load saveable");
        manager.active_mut().expect("active").counter = 55;
        log.clear();
        manager.drain_events();

        // Reject unknown scene, save-unsupported scene, invalid generation, overflow, and on_enter failure.
        assert_eq!(
            manager.restore_instance(
                &missing,
                MockScene::new("missing", SceneGeneration::new(1), None, Arc::clone(&log.entries)),
                SceneGeneration::new(1),
                &mut log,
                2,
            ),
            Err(SceneError::UnknownScene { id: missing })
        );
        assert_eq!(
            manager.restore_instance(
                &ephemeral,
                MockScene::new("ephemeral", SceneGeneration::new(1), None, Arc::clone(&log.entries)),
                SceneGeneration::new(1),
                &mut log,
                3,
            ),
            Err(SceneError::SaveUnsupported { id: ephemeral })
        );
        assert_eq!(
            manager.restore_instance(
                &saveable,
                MockScene::new("saveable", SceneGeneration::INVALID, None, Arc::clone(&log.entries)),
                SceneGeneration::INVALID,
                &mut log,
                4,
            ),
            Err(SceneError::InvalidGeneration { generation: SceneGeneration::INVALID })
        );
        assert_eq!(
            manager.restore_instance(
                &saveable,
                MockScene::new("saveable", SceneGeneration::new(u64::MAX), None, Arc::clone(&log.entries)),
                SceneGeneration::new(u64::MAX),
                &mut log,
                5,
            ),
            Err(SceneError::GenerationOverflow)
        );
        assert_eq!(
            manager.restore_instance(
                &saveable,
                MockScene::new("saveable", SceneGeneration::new(u64::MAX - 1), None, Arc::clone(&log.entries)),
                SceneGeneration::new(u64::MAX - 1),
                &mut log,
                6,
            ),
            Err(SceneError::GenerationOverflow)
        );
        assert_eq!(
            manager.restore_instance(
                &saveable,
                MockScene::new("saveable", SceneGeneration::new(10), Some("restore failed"), Arc::clone(&log.entries)),
                SceneGeneration::new(10),
                &mut log,
                7,
            ),
            Err(SceneError::HookFailed {
                id: saveable.clone(),
                stage: "on_enter",
                reason: "restore failed".to_string(),
            })
        );
        assert_eq!(manager.active_handle(), Some(&h1));
        assert_eq!(manager.active().map(|s| s.counter), Some(55));

        log.clear();
        manager.drain_events();

        // Restoring a snapshot from generation 10 jumps active generation to 11.
        let mut restored_a = MockScene::new("restored_a", SceneGeneration::new(11), None, Arc::clone(&log.entries));
        restored_a.counter = 101;
        let h_restored_a =
            manager.restore_instance(&saveable, restored_a, SceneGeneration::new(10), &mut log, 8).expect("restore 10");
        assert_eq!(h_restored_a, SceneHandle { id: saveable.clone(), generation: SceneGeneration::new(11) });
        assert_eq!(manager.active().map(|s| s.counter), Some(101));
        assert_eq!(
            log.snapshot(),
            vec!["enter:saveable:11", "exit:saveable:1", "unload:saveable:1", "drop:saveable:1"]
        );
        assert_eq!(
            manager.validate_handle(&h1),
            Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(11), found: SceneGeneration::new(1) })
        );
        assert_eq!(
            manager.validate_handle(&SceneHandle { id: saveable.clone(), generation: SceneGeneration::new(10) }),
            Err(SceneError::StaleSceneHandle { expected: SceneGeneration::new(11), found: SceneGeneration::new(10) })
        );

        let events: Vec<(SceneEventKind, u64)> =
            manager.events().iter().map(|e| (e.kind, e.generation.raw())).collect();
        assert_eq!(events, vec![(SceneEventKind::Unloaded, 1), (SceneEventKind::RestoredFromSave, 11)]);

        // Restoring an older snapshot (generation 3) still advances monotonically to 12.
        let restored_b = MockScene::new("restored_b", SceneGeneration::new(12), None, Arc::clone(&log.entries));
        let h_restored_b =
            manager.restore_instance(&saveable, restored_b, SceneGeneration::new(3), &mut log, 9).expect("restore 3");
        assert_eq!(h_restored_b, SceneHandle { id: saveable.clone(), generation: SceneGeneration::new(12) });

        // Restoring from Unloaded emits only RestoredFromSave and keeps advancing monotonically.
        manager.unload(&mut log, 10).expect("unload");
        manager.drain_events();
        let restored_c = MockScene::new("restored_c", SceneGeneration::new(13), None, Arc::clone(&log.entries));
        let h_restored_c =
            manager.restore_instance(&saveable, restored_c, SceneGeneration::new(5), &mut log, 11).expect("restore c");
        assert_eq!(h_restored_c, SceneHandle { id: saveable, generation: SceneGeneration::new(13) });
        let events: Vec<SceneEventKind> = manager.events().iter().map(|e| e.kind).collect();
        assert_eq!(events, vec![SceneEventKind::RestoredFromSave]);
    }

    #[test]
    fn reentrancy_guard_blocks_all_transitions_and_resets_after_error() {
        let mut manager: SceneManager<MockScene> = SceneManager::new(16);
        let mut log = HookLog::new();
        let id = SceneId::new("guarded").expect("id");
        let drop_log = Arc::clone(&log.entries);
        manager
            .register(
                descriptor("guarded", true),
                move |g| Ok(MockScene::new("guarded", g, Some("fail"), Arc::clone(&drop_log))),
                0,
            )
            .expect("register");

        manager.in_transition = true;
        assert_eq!(manager.load(&id, &mut log, 1), Err(SceneError::ReentrantTransition));
        assert_eq!(manager.switch_to(&id, &mut log, 1), Err(SceneError::ReentrantTransition));
        assert_eq!(manager.reload(&mut log, 1), Err(SceneError::ReentrantTransition));
        assert_eq!(manager.unload(&mut log, 1), Err(SceneError::ReentrantTransition));
        assert_eq!(
            manager.restore_instance(
                &id,
                MockScene::new("guarded", SceneGeneration::new(1), None, Arc::clone(&log.entries)),
                SceneGeneration::new(1),
                &mut log,
                1,
            ),
            Err(SceneError::ReentrantTransition)
        );
        assert!(manager.in_transition);

        // Clearing the flag and failing inside a transition must still reset in_transition to false.
        manager.in_transition = false;
        assert!(matches!(manager.load(&id, &mut log, 2), Err(SceneError::HookFailed { .. })));
        assert!(!manager.in_transition);
        assert!(matches!(manager.switch_to(&id, &mut log, 3), Err(SceneError::HookFailed { .. })));
        assert!(!manager.in_transition);
    }

    #[test]
    fn event_log_bounds_to_max_events_with_monotonic_seq() {
        let mut manager: SceneManager<MockScene> = SceneManager::new(3);
        let mut log = HookLog::new();
        let id = SceneId::new("bounded").expect("id");
        let drop_log = Arc::clone(&log.entries);

        manager
            .register(
                descriptor("bounded", true),
                move |g| Ok(MockScene::new("bounded", g, None, Arc::clone(&drop_log))),
                10,
            )
            .expect("reg");
        manager.load(&id, &mut log, 11).expect("load");
        manager.pause(12).expect("pause");
        manager.resume(13).expect("resume");
        manager.unload(&mut log, 14).expect("unload");

        // Six events emitted total (seq 1..=6); only the last 3 remain.
        let retained: Vec<(u64, SceneEventKind)> = manager.events().iter().map(|e| (e.seq, e.kind)).collect();
        assert_eq!(
            retained,
            vec![(4, SceneEventKind::Paused), (5, SceneEventKind::Resumed), (6, SceneEventKind::Unloaded)]
        );

        let drained = manager.drain_events();
        assert_eq!(drained.len(), 3);
        assert!(manager.events().is_empty());

        manager.load(&id, &mut log, 15).expect("reload after drain");
        let next_seqs: Vec<u64> = manager.events().iter().map(|e| e.seq).collect();
        assert_eq!(next_seqs, vec![7, 8]);

        // Zero max_events clamps to 1.
        let mut single: SceneManager<MockScene> = SceneManager::new(0);
        let drop_log_single = Arc::clone(&log.entries);
        single
            .register(
                descriptor("bounded", true),
                move |g| Ok(MockScene::new("bounded", g, None, Arc::clone(&drop_log_single))),
                1,
            )
            .expect("reg");
        single.load(&id, &mut log, 2).expect("load");
        assert_eq!(single.events().len(), 1);
        assert_eq!(single.events()[0].kind, SceneEventKind::Loaded);
        assert_eq!(single.events()[0].seq, 3);
    }

    #[test]
    fn generation_overflow_rejected_before_transition() {
        let mut manager: SceneManager<MockScene> = SceneManager::new(8);
        let mut log = HookLog::new();
        let id = SceneId::new("cap").expect("id");
        let drop_log = Arc::clone(&log.entries);
        manager
            .register(descriptor("cap", true), move |g| Ok(MockScene::new("cap", g, None, Arc::clone(&drop_log))), 0)
            .expect("reg");
        manager.drain_events();

        manager.next_generation = u64::MAX;
        assert_eq!(manager.load(&id, &mut log, 1), Err(SceneError::GenerationOverflow));
        assert_eq!(manager.switch_to(&id, &mut log, 1), Err(SceneError::GenerationOverflow));
        assert!(manager.events().is_empty());

        manager.next_generation = 1;
        manager.load(&id, &mut log, 2).expect("load");
        manager.drain_events();
        manager.next_generation = u64::MAX;
        assert_eq!(manager.reload(&mut log, 3), Err(SceneError::GenerationOverflow));
        assert!(manager.events().is_empty());
        assert_eq!(manager.active_handle().map(|h| h.generation), Some(SceneGeneration::new(1)));
    }
}
