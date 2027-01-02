//! Mid-run single-player save/load and scene lifecycle hosting for the
//! non-combat Evacuation & Rescue scenario (`simivo-scene` + `simivo-save`).

use crate::evacuation::{EvacuationSnapshot, EvacuationWorld};
use crate::{Actor, Command, Engine, Formation, Metrics, Motion, Scenario, Simulation};
use serde::{Deserialize, Serialize};
use simivo_save::{
    CommandQueueState, DEFAULT_MAX_SAVE_BYTES, DelayedEventQueue, SaveError, SaveHeader, SaveMeta, SaveReceipt,
    SimClockState, decode_save, encode_save, read_save_file, save_to_file,
};
use simivo_scene::{
    SceneDescriptor, SceneError, SceneEvent, SceneGeneration, SceneHandle, SceneId, SceneInstance, SceneManager,
    SceneQueue,
};
use std::fmt;
use std::path::Path;
use std::sync::OnceLock;

/// Canonical scene ID for the standard Evacuation & Rescue scenario (`48` civilians / `12` rescuers).
pub const EVACUATION_SCENE_ID: &str = "evacuation";
/// Secondary compact Evacuation & Rescue scene ID (`24` civilians / `6` rescuers) registered by [`EvacuationSceneHost`].
pub const EVACUATION_COMPACT_SCENE_ID: &str = "evacuation-compact";
/// Versioned save schema identifier for Evacuation mid-run snapshots.
pub const EVACUATION_SAVE_SCHEMA: &str = "simivo.scenes.evacuation";
/// Current Evacuation save schema version.
pub const EVACUATION_SAVE_SCHEMA_VERSION: u32 = 1;
/// Rules version stamped into Evacuation save headers.
pub const EVACUATION_RULES_VERSION: &str = "evacuation-r8-v1";
/// Fixed simulation step duration in nanoseconds (20 ms).
pub const EVACUATION_STEP_NS: u64 = 20_000_000;
/// Default deterministic seed stamped into Evacuation save headers.
pub const EVACUATION_DEFAULT_SEED: u64 = 1;

const DEFAULT_EVAC_CIVILIANS: usize = 48;
const DEFAULT_EVAC_RESCUERS: usize = 12;
const COMPACT_EVAC_CIVILIANS: usize = 24;
const COMPACT_EVAC_RESCUERS: usize = 6;
const DEFAULT_QUEUE_CAPACITY: usize = 256;
const DEFAULT_EVENT_QUEUE_CAPACITY: usize = 64;
const DEFAULT_HOST_MAX_EVENTS: usize = 256;

/// Serializable mirror of [`Actor`] stored inside [`EvacuationSavePayload`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedActor {
    pub id: u32,
    pub generation: u32,
    pub pos: [f32; 2],
    pub team: u8,
    pub hp: u8,
    pub visible: bool,
    pub selected: bool,
    pub vehicle: bool,
}

impl From<Actor> for SavedActor {
    fn from(a: Actor) -> Self {
        Self {
            id: a.id,
            generation: a.generation,
            pos: a.pos,
            team: a.team,
            hp: a.hp,
            visible: a.visible,
            selected: a.selected,
            vehicle: a.vehicle,
        }
    }
}

impl From<SavedActor> for Actor {
    fn from(a: SavedActor) -> Self {
        Self {
            id: a.id,
            generation: a.generation,
            pos: a.pos,
            team: a.team,
            hp: a.hp,
            visible: a.visible,
            selected: a.selected,
            vehicle: a.vehicle,
        }
    }
}

/// Serializable mirror of [`Motion`] stored inside [`EvacuationSavePayload`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedMotion {
    pub previous: [f32; 2],
    pub continuous: bool,
}

impl From<Motion> for SavedMotion {
    fn from(m: Motion) -> Self {
        Self { previous: m.previous, continuous: m.continuous }
    }
}

impl From<SavedMotion> for Motion {
    fn from(m: SavedMotion) -> Self {
        Self { previous: m.previous, continuous: m.continuous }
    }
}

/// Pending evacuation command recorded in [`EvacuationSavePayload`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EvacuationQueuedOrder {
    pub command: Command,
}

/// Pending delayed evacuation event recorded in [`EvacuationSavePayload`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum EvacuationDelayedEvent {
    AftershockToggle { active: bool },
    HazardPulse { phase: u8 },
}

/// Complete, self-contained mid-run save payload for the Evacuation scenario.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EvacuationSavePayload {
    pub civilians: usize,
    pub rescuers: usize,
    pub clock: SimClockState,
    pub world: EvacuationSnapshot,
    pub actors: Vec<SavedActor>,
    pub motion: Vec<SavedMotion>,
    pub selected: Vec<usize>,
    pub formation: Formation,
    pub queued_orders: CommandQueueState<EvacuationQueuedOrder>,
    pub delayed_events: DelayedEventQueue<EvacuationDelayedEvent>,
}

impl Simulation {
    fn build_evacuation_save_parts(&self, scene_id: &str) -> Result<(SaveMeta, EvacuationSavePayload), SaveError> {
        let Engine::Evacuation(world) = &self.engine else {
            return Err(SaveError::InvalidMeta("active scenario is not evacuation"));
        };
        let Scenario::Evacuation { civilians, rescuers } = self.scenario else {
            return Err(SaveError::InvalidMeta("active scenario is not evacuation"));
        };
        if scene_id.is_empty() {
            return Err(SaveError::InvalidMeta("scene_id must not be empty"));
        }
        let clock = SimClockState {
            step_ns: EVACUATION_STEP_NS,
            tick: self.metrics.tick,
            accumulator_ns: 0,
            world_generation: self.metrics.generation,
        };
        clock.validate()?;
        let queued_orders = CommandQueueState::new(self.metrics.generation, DEFAULT_QUEUE_CAPACITY)?;
        let delayed_events = DelayedEventQueue::new(self.metrics.generation, DEFAULT_EVENT_QUEUE_CAPACITY)?;
        let payload = EvacuationSavePayload {
            civilians,
            rescuers,
            clock,
            world: world.snapshot(),
            actors: self.actors.iter().copied().map(SavedActor::from).collect(),
            motion: self.motion.iter().copied().map(SavedMotion::from).collect(),
            selected: self.selected.clone(),
            formation: self.formation,
            queued_orders,
            delayed_events,
        };
        let meta = SaveMeta {
            schema_id: EVACUATION_SAVE_SCHEMA.to_string(),
            schema_version: EVACUATION_SAVE_SCHEMA_VERSION,
            rules_version: EVACUATION_RULES_VERSION.to_string(),
            scene_id: scene_id.to_string(),
            world_generation: self.metrics.generation,
            saved_tick: self.metrics.tick,
            step_ns: EVACUATION_STEP_NS,
            seed: EVACUATION_DEFAULT_SEED,
        };
        Ok((meta, payload))
    }

    /// Encode the live Evacuation simulation into a checksummed, versioned binary save archive.
    pub fn save_evacuation_bytes(&self) -> Result<Vec<u8>, SaveError> {
        let (meta, payload) = self.build_evacuation_save_parts(EVACUATION_SCENE_ID)?;
        encode_save(&meta, &payload)
    }

    /// Atomically persist the live Evacuation simulation snapshot to `path`.
    pub fn save_evacuation_to_file(&self, path: &Path) -> Result<SaveReceipt, SaveError> {
        self.save_evacuation_to_file_for_scene(EVACUATION_SCENE_ID, path)
    }

    pub(crate) fn save_evacuation_to_file_for_scene(
        &self,
        scene_id: &str,
        path: &Path,
    ) -> Result<SaveReceipt, SaveError> {
        let (meta, payload) = self.build_evacuation_save_parts(scene_id)?;
        save_to_file(path, &meta, &payload)
    }

    /// Boot a fresh Evacuation [`Simulation`] directly from save archive bytes without replaying prior ticks.
    pub fn from_evacuation_save_bytes(bytes: &[u8]) -> Result<(Self, SaveHeader), SaveError> {
        let loaded = decode_save::<EvacuationSavePayload>(
            bytes,
            EVACUATION_SAVE_SCHEMA,
            EVACUATION_SAVE_SCHEMA_VERSION,
            Some(EVACUATION_RULES_VERSION),
            None,
            DEFAULT_MAX_SAVE_BYTES,
        )?;
        let header = loaded.header;
        let payload = loaded.payload;

        payload.clock.validate()?;
        if payload.clock.tick != header.saved_tick {
            return Err(SaveError::InvalidClockState("clock tick does not match save header"));
        }
        if payload.clock.step_ns != EVACUATION_STEP_NS || header.step_ns != EVACUATION_STEP_NS {
            return Err(SaveError::InvalidClockState("step_ns does not match evacuation fixed step"));
        }
        if payload.clock.world_generation != header.world_generation {
            return Err(SaveError::StaleGeneration {
                expected: header.world_generation,
                found: payload.clock.world_generation,
            });
        }

        payload.queued_orders.validate(payload.clock.tick)?;
        payload.delayed_events.validate(payload.clock.tick)?;
        if payload.queued_orders.world_generation() != header.world_generation {
            return Err(SaveError::StaleGeneration {
                expected: header.world_generation,
                found: payload.queued_orders.world_generation(),
            });
        }
        if payload.delayed_events.world_generation() != header.world_generation {
            return Err(SaveError::StaleGeneration {
                expected: header.world_generation,
                found: payload.delayed_events.world_generation(),
            });
        }

        if !(4..=10_000).contains(&payload.civilians) || !(2..=2_000).contains(&payload.rescuers) {
            return Err(SaveError::InvalidMeta("evacuation population out of bounds"));
        }
        if payload.world.civilian_count() != payload.civilians || payload.world.rescuer_count() != payload.rescuers {
            return Err(SaveError::InvalidQueueState("evacuation snapshot population mismatch"));
        }
        if payload.world.epoch() != header.world_generation {
            return Err(SaveError::StaleGeneration { expected: header.world_generation, found: payload.world.epoch() });
        }
        if payload.world.tick() != header.saved_tick {
            return Err(SaveError::InvalidClockState("evacuation world tick does not match save header"));
        }

        let total = payload
            .rescuers
            .checked_add(payload.civilians)
            .ok_or(SaveError::InvalidMeta("evacuation population overflow"))?;
        if payload.actors.len() != total {
            return Err(SaveError::InvalidQueueState("actor snapshot length mismatch"));
        }
        if payload.motion.len() != total {
            return Err(SaveError::InvalidQueueState("motion snapshot length mismatch"));
        }

        let mut actor_selected_count = 0_usize;
        for (idx, actor) in payload.actors.iter().enumerate() {
            if actor.id as usize != idx {
                return Err(SaveError::InvalidQueueState("actor slot id mismatch"));
            }
            if !actor.pos[0].is_finite() || !actor.pos[1].is_finite() {
                return Err(SaveError::InvalidQueueState("non-finite actor position"));
            }
            if actor.selected {
                actor_selected_count += 1;
            }
        }
        for m in &payload.motion {
            if !m.previous[0].is_finite() || !m.previous[1].is_finite() {
                return Err(SaveError::InvalidQueueState("non-finite motion position"));
            }
        }
        let mut prev_selected: Option<usize> = None;
        for &slot in &payload.selected {
            if slot >= total || !payload.actors[slot].selected {
                return Err(SaveError::InvalidQueueState("selected slot inconsistent with actors"));
            }
            if prev_selected.is_some_and(|prev| slot <= prev) {
                return Err(SaveError::InvalidQueueState("selected slots must be strictly ascending"));
            }
            prev_selected = Some(slot);
        }
        if actor_selected_count != payload.selected.len() {
            return Err(SaveError::InvalidQueueState("selected count mismatch"));
        }

        let world = EvacuationWorld::from_snapshot(payload.world)?;
        let state_hash = if header.saved_tick == 0 { 0 } else { world.state_hash() };
        let evacuation_field = world.field().to_vec();
        let metrics = Metrics {
            tick: header.saved_tick,
            generation: header.world_generation,
            state_hash,
            selected: payload.selected.len(),
            queued: world.sheltering_count(),
            moving: world.moved_count(),
            arrived: world.evacuated_count(),
            engaged: [world.active_debris_count(), world.cleared_debris_count()],
            jam: world.aftershock(),
        };
        let actors: Vec<Actor> = payload.actors.into_iter().map(Actor::from).collect();
        let motion: Vec<Motion> = payload.motion.into_iter().map(Motion::from).collect();

        let sim = Self {
            scenario: Scenario::Evacuation { civilians: payload.civilians, rescuers: payload.rescuers },
            legacy: false,
            engine: Engine::Evacuation(Box::new(world)),
            actors,
            motion,
            selected: payload.selected,
            selected_hash: OnceLock::new(),
            formation: payload.formation,
            fog: Vec::new(),
            evacuation_field,
            queues: Vec::new(),
            projectiles: Vec::new(),
            impacts: Vec::new(),
            metrics,
        };
        Ok((sim, header))
    }

    /// Boot a fresh Evacuation [`Simulation`] directly from a save file on disk.
    pub fn from_evacuation_save_file(path: &Path) -> Result<(Self, SaveHeader), SaveError> {
        let bytes = read_save_file(path, DEFAULT_MAX_SAVE_BYTES)?;
        Self::from_evacuation_save_bytes(&bytes)
    }

    /// Validate and restore an Evacuation save archive into `self` atomically.
    /// On any error, `self` remains completely untouched.
    pub fn load_evacuation_bytes(&mut self, bytes: &[u8]) -> Result<SaveHeader, SaveError> {
        let (next, header) = Self::from_evacuation_save_bytes(bytes)?;
        *self = next;
        Ok(header)
    }

    /// Read, validate, and restore an Evacuation save file into `self` atomically.
    /// On any error, `self` remains completely untouched.
    pub fn load_evacuation_from_file(&mut self, path: &Path) -> Result<SaveHeader, SaveError> {
        let bytes = read_save_file(path, DEFAULT_MAX_SAVE_BYTES)?;
        self.load_evacuation_bytes(&bytes)
    }
}

/// Lifecycle hook call recorded by [`EvacuationSceneHost`] in strict invocation order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EvacuationHookRecord {
    pub hook: &'static str,
    pub scene_id: SceneId,
    pub generation: SceneGeneration,
}

/// Ordered log of [`SceneInstance`] lifecycle callbacks observed by [`EvacuationSceneHost`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct EvacuationHookLog {
    entries: Vec<EvacuationHookRecord>,
}

impl EvacuationHookLog {
    pub fn entries(&self) -> &[EvacuationHookRecord] {
        &self.entries
    }
}

/// Live Evacuation scene instance hosted inside [`SceneManager`].
pub struct EvacuationSceneEntry {
    simulation: Simulation,
}

impl EvacuationSceneEntry {
    pub fn simulation(&self) -> &Simulation {
        &self.simulation
    }

    pub fn simulation_mut(&mut self) -> &mut Simulation {
        &mut self.simulation
    }
}

impl SceneInstance<EvacuationHookLog> for EvacuationSceneEntry {
    fn on_enter(&mut self, ctx: &mut EvacuationHookLog, handle: &SceneHandle) -> Result<(), String> {
        ctx.entries.push(EvacuationHookRecord {
            hook: "on_enter",
            scene_id: handle.id.clone(),
            generation: handle.generation,
        });
        Ok(())
    }

    fn on_exit(&mut self, ctx: &mut EvacuationHookLog, handle: &SceneHandle) {
        ctx.entries.push(EvacuationHookRecord {
            hook: "on_exit",
            scene_id: handle.id.clone(),
            generation: handle.generation,
        });
    }

    fn on_unload(&mut self, ctx: &mut EvacuationHookLog, handle: &SceneHandle) {
        ctx.entries.push(EvacuationHookRecord {
            hook: "on_unload",
            scene_id: handle.id.clone(),
            generation: handle.generation,
        });
    }
}

/// Combined scene lifecycle and save/load error returned by [`EvacuationSceneHost`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum EvacuationHostError {
    Scene(SceneError),
    Save(SaveError),
    CommandFailed(String),
}

impl From<SceneError> for EvacuationHostError {
    fn from(err: SceneError) -> Self {
        Self::Scene(err)
    }
}

impl From<SaveError> for EvacuationHostError {
    fn from(err: SaveError) -> Self {
        Self::Save(err)
    }
}

impl fmt::Display for EvacuationHostError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Scene(err) => write!(f, "scene error: {err}"),
            Self::Save(err) => write!(f, "save error: {err}"),
            Self::CommandFailed(detail) => write!(f, "command failed: {detail}"),
        }
    }
}

impl std::error::Error for EvacuationHostError {}

/// Scene-managed host pairing [`SceneManager`] and a generation-bound [`SceneQueue`]
/// for the Evacuation scenarios with fail-closed mid-run save/restore.
pub struct EvacuationSceneHost {
    manager: SceneManager<EvacuationSceneEntry>,
    queue: Option<SceneQueue<Command>>,
    queue_capacity: usize,
    hooks: EvacuationHookLog,
}

impl Default for EvacuationSceneHost {
    fn default() -> Self {
        Self::new()
    }
}

impl EvacuationSceneHost {
    /// Construct a host pre-registered with `"evacuation"` (`48`/`12`) and
    /// `"evacuation-compact"` (`24`/`6`), both supporting mid-run save snapshots.
    pub fn new() -> Self {
        let mut manager = SceneManager::new(DEFAULT_HOST_MAX_EVENTS);
        manager
            .register(
                SceneDescriptor {
                    id: SceneId::new(EVACUATION_SCENE_ID).expect("valid evacuation scene id"),
                    title: "Evacuation & Rescue".to_string(),
                    schema_id: EVACUATION_SAVE_SCHEMA.to_string(),
                    schema_version: EVACUATION_SAVE_SCHEMA_VERSION,
                    supports_save: true,
                },
                |generation| {
                    let simulation = Simulation::with_rules(
                        Scenario::Evacuation { civilians: DEFAULT_EVAC_CIVILIANS, rescuers: DEFAULT_EVAC_RESCUERS },
                        false,
                        generation.raw(),
                    )?;
                    Ok(EvacuationSceneEntry { simulation })
                },
                0,
            )
            .expect("register evacuation scene");
        manager
            .register(
                SceneDescriptor {
                    id: SceneId::new(EVACUATION_COMPACT_SCENE_ID).expect("valid compact evacuation scene id"),
                    title: "Evacuation & Rescue (Compact)".to_string(),
                    schema_id: EVACUATION_SAVE_SCHEMA.to_string(),
                    schema_version: EVACUATION_SAVE_SCHEMA_VERSION,
                    supports_save: true,
                },
                |generation| {
                    let simulation = Simulation::with_rules(
                        Scenario::Evacuation { civilians: COMPACT_EVAC_CIVILIANS, rescuers: COMPACT_EVAC_RESCUERS },
                        false,
                        generation.raw(),
                    )?;
                    Ok(EvacuationSceneEntry { simulation })
                },
                0,
            )
            .expect("register compact evacuation scene");
        Self { manager, queue: None, queue_capacity: DEFAULT_QUEUE_CAPACITY, hooks: EvacuationHookLog::default() }
    }

    fn current_tick(&self) -> u64 {
        self.manager.active().map_or(0, |entry| entry.simulation.metrics().tick)
    }

    fn rebind_queue(&mut self, next_gen: SceneGeneration) -> Result<(), SceneError> {
        if let Some(queue) = &mut self.queue {
            let _ = queue.reset_for_generation(next_gen)?;
        } else {
            self.queue = Some(SceneQueue::new(next_gen, self.queue_capacity)?);
        }
        Ok(())
    }

    /// Load a registered Evacuation scene when no scene is currently active.
    pub fn load(&mut self, scene_id: &str) -> Result<SceneHandle, EvacuationHostError> {
        let id = SceneId::new(scene_id)?;
        let tick = self.current_tick();
        let handle = self.manager.load(&id, &mut self.hooks, tick)?;
        self.rebind_queue(handle.generation)?;
        Ok(handle)
    }

    /// Atomically switch to another registered Evacuation scene, discarding pre-switch queued commands.
    pub fn switch_to(&mut self, scene_id: &str) -> Result<SceneHandle, EvacuationHostError> {
        let id = SceneId::new(scene_id)?;
        let tick = self.current_tick();
        let handle = self.manager.switch_to(&id, &mut self.hooks, tick)?;
        self.rebind_queue(handle.generation)?;
        Ok(handle)
    }

    /// Reload the active scene into a strictly newer [`SceneGeneration`], discarding queued commands.
    pub fn reload(&mut self) -> Result<SceneHandle, EvacuationHostError> {
        let tick = self.current_tick();
        let handle = self.manager.reload(&mut self.hooks, tick)?;
        self.rebind_queue(handle.generation)?;
        Ok(handle)
    }

    /// Exit, unload, and drop the active scene, discarding any pending queued commands.
    pub fn unload(&mut self) -> Result<(), EvacuationHostError> {
        let tick = self.current_tick();
        self.manager.unload(&mut self.hooks, tick)?;
        if let Some(queue) = &mut self.queue {
            let _ = queue.drain_for_generation(SceneGeneration::INVALID);
        }
        Ok(())
    }

    /// Atomically save the currently active Evacuation scene to `path`.
    pub fn save_to_file(&self, path: &Path) -> Result<SaveReceipt, EvacuationHostError> {
        let handle = self.manager.active_handle().ok_or(SceneError::NoActiveScene)?;
        let entry = self.manager.active().ok_or(SceneError::NoActiveScene)?;
        entry.simulation.save_evacuation_to_file_for_scene(handle.id.as_str(), path).map_err(Into::into)
    }

    /// Fully decode, verify, and construct the replacement Evacuation simulation BEFORE mounting it
    /// via [`SceneManager::restore_instance`]. Strictly advances [`SceneGeneration`] and resets the
    /// generation-bound [`SceneQueue`]. On any error, the active scene and queue remain intact.
    pub fn restore_from_file(&mut self, path: &Path) -> Result<(SceneHandle, SaveHeader), EvacuationHostError> {
        let (simulation, header) = Simulation::from_evacuation_save_file(path)?;
        let scene_id = SceneId::new(header.scene_id.clone())?;
        let restored_gen = SceneGeneration::new(header.world_generation);
        let entry = EvacuationSceneEntry { simulation };
        let handle =
            self.manager.restore_instance(&scene_id, entry, restored_gen, &mut self.hooks, header.saved_tick)?;
        self.rebind_queue(handle.generation)?;
        Ok((handle, header))
    }

    /// Enqueue a command scoped to `handle`. Rejects stale scene generations or mismatched scene IDs.
    pub fn enqueue_command(&mut self, handle: &SceneHandle, command: Command) -> Result<(), EvacuationHostError> {
        let active_id = self.manager.active_handle().ok_or(SceneError::NoActiveScene)?.id.clone();
        let queue = self.queue.as_mut().ok_or(SceneError::NoActiveScene)?;
        queue.push_for_handle(handle, &active_id, command)?;
        Ok(())
    }

    /// Drain commands bound to the active generation, apply them, and advance one fixed step.
    /// Returns the number of queued commands applied before stepping.
    pub fn step(&mut self) -> Result<usize, EvacuationHostError> {
        let active_gen = self.manager.active_handle().ok_or(SceneError::NoActiveScene)?.generation;
        let commands = self.queue.as_mut().map_or_else(Vec::new, |q| q.drain_for_generation(active_gen));
        let entry = self.manager.active_mut().ok_or(SceneError::NoActiveScene)?;
        let mut applied = 0_usize;
        for cmd in commands {
            entry.simulation.apply(cmd).map_err(EvacuationHostError::CommandFailed)?;
            applied += 1;
        }
        entry.simulation.step();
        Ok(applied)
    }

    pub fn active_handle(&self) -> Option<&SceneHandle> {
        self.manager.active_handle()
    }

    pub fn active_simulation(&self) -> Option<&Simulation> {
        self.manager.active().map(EvacuationSceneEntry::simulation)
    }

    pub fn events(&self) -> &[SceneEvent] {
        self.manager.events()
    }

    pub fn hook_log(&self) -> &[EvacuationHookRecord] {
        self.hooks.entries()
    }

    pub fn discarded_stale_commands(&self) -> u64 {
        self.queue.as_ref().map_or(0, SceneQueue::discarded_stale_total)
    }

    pub fn pending_commands(&self) -> usize {
        self.queue.as_ref().map_or(0, SceneQueue::len)
    }
}
