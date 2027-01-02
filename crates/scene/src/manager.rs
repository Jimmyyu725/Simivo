use crate::{
    SceneDescriptor, SceneError, SceneEvent, SceneGeneration, SceneHandle, SceneId, SceneLifecycleState, SceneRegistry,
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

    pub fn registry(&self) -> &SceneRegistry<S> {
        &self.registry
    }

    pub fn register<F>(&mut self, descriptor: SceneDescriptor, factory: F, tick: u64) -> Result<(), SceneError>
    where
        F: Fn(SceneGeneration) -> Result<S, String> + Send + Sync + 'static,
    {
        let _ = (descriptor, factory, tick);
        todo!("implemented by E01")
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
        let _ = handle;
        todo!("implemented by E01")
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
        let _ = (id, ctx, tick);
        todo!("implemented by E01")
    }

    /// Atomically build and activate `id`, exiting and unloading any prior scene only after
    /// the replacement scene constructs and passes `on_enter`.
    pub fn switch_to<Ctx>(&mut self, id: &SceneId, ctx: &mut Ctx, tick: u64) -> Result<SceneHandle, SceneError>
    where
        S: SceneInstance<Ctx>,
    {
        let _ = (id, ctx, tick);
        todo!("implemented by E01")
    }

    /// Reload the active scene into a fresh generation, invalidating all prior handles.
    pub fn reload<Ctx>(&mut self, ctx: &mut Ctx, tick: u64) -> Result<SceneHandle, SceneError>
    where
        S: SceneInstance<Ctx>,
    {
        let _ = (ctx, tick);
        todo!("implemented by E01")
    }

    /// Pause the currently active scene.
    pub fn pause(&mut self, tick: u64) -> Result<(), SceneError> {
        let _ = tick;
        todo!("implemented by E01")
    }

    /// Resume a paused scene.
    pub fn resume(&mut self, tick: u64) -> Result<(), SceneError> {
        let _ = tick;
        todo!("implemented by E01")
    }

    /// Exit, unload, and drop the active scene, returning to `Unloaded`.
    pub fn unload<Ctx>(&mut self, ctx: &mut Ctx, tick: u64) -> Result<(), SceneError>
    where
        S: SceneInstance<Ctx>,
    {
        let _ = (ctx, tick);
        todo!("implemented by E01")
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
        let _ = (id, instance, restored_generation, ctx, tick);
        todo!("implemented by E01")
    }

    pub fn events(&self) -> &[SceneEvent] {
        &self.events
    }

    pub fn drain_events(&mut self) -> Vec<SceneEvent> {
        std::mem::take(&mut self.events)
    }
}
