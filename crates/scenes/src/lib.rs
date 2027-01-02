//! Window-free fixed-step access to the City, Battle, Sandbox and Evacuation worlds.
//! An application owns wall time: pause by not calling [`Simulation::step`].
pub mod evacuation;
pub mod evacuation_media;
pub mod replay;
pub mod save_support;
mod snapshot;
mod types;
pub use evacuation::{EvacuationSnapshot, EvacuationWorld};
pub use evacuation_media::{
    EvacuationMediaFeedback, EvacuationMediaHandles, EvacuationMediaReport, EvacuationMediaStep,
};
pub use save_support::{
    EVACUATION_COMPACT_SCENE_ID, EVACUATION_DEFAULT_SEED, EVACUATION_RULES_VERSION, EVACUATION_SAVE_SCHEMA,
    EVACUATION_SAVE_SCHEMA_VERSION, EVACUATION_SCENE_ID, EVACUATION_STEP_NS, EvacuationDelayedEvent, EvacuationHookLog,
    EvacuationHookRecord, EvacuationHostError, EvacuationQueuedOrder, EvacuationSavePayload, EvacuationSceneEntry,
    EvacuationSceneHost, SavedActor, SavedMotion,
};
pub use snapshot::*;
pub use types::*;

use simivo_battle::{Battle, Pos, Scene};
use simivo_city::City;
use simivo_core::Tick;
use simivo_sandbox::World;
use std::sync::OnceLock;
use std::time::{Duration, Instant};

pub const STEP: Duration = Duration::from_millis(20);

enum Engine {
    City(Box<City>),
    Battle(Box<Battle>),
    Sandbox(World),
    Evacuation(Box<EvacuationWorld>),
}

/// Commands are applied in call order at the boundary before the next step.
/// Snapshot storage is reused, and cannot be borrowed across a mutation.
pub struct Simulation {
    scenario: Scenario,
    legacy: bool,
    engine: Engine,
    actors: Vec<Actor>,
    motion: Vec<Motion>,
    selected: Vec<usize>,
    selected_hash: OnceLock<u64>,
    formation: Formation,
    fog: Vec<u8>,
    evacuation_field: Vec<u8>,
    queues: Vec<u32>,
    projectiles: Vec<Effect>,
    impacts: Vec<Effect>,
    metrics: Metrics,
}

impl Simulation {
    pub fn new(scenario: Scenario) -> Result<Self, String> {
        Self::with_rules(scenario, false, 1)
    }

    /// Use the historical simulation only when validating an unmodified v1 recording.
    pub(crate) fn new_legacy(scenario: Scenario) -> Result<Self, String> {
        Self::with_rules(scenario, true, 1)
    }

    fn with_rules(scenario: Scenario, legacy: bool, generation: u64) -> Result<Self, String> {
        let (engine, count) = match scenario {
            Scenario::City { entities, vehicles }
                if (4096..=1_000_000).contains(&entities)
                    && (1..=100_000).contains(&vehicles)
                    && vehicles < entities =>
            {
                let city = City::new(entities, vehicles, "hot", 32)?;
                (Engine::City(Box::new(city)), entities)
            }
            Scenario::Battle { side, dense } if (16..=25_000).contains(&side) => {
                let scene = if dense { Scene::Dense } else { Scene::Dispersed };
                let battle = if legacy { Battle::new_legacy(scene, side) } else { Battle::new(scene, side) };
                (Engine::Battle(Box::new(battle)), side * 2)
            }
            Scenario::Sandbox { units } if (1..=1_000_000).contains(&units) => {
                (Engine::Sandbox(World::new(units)), units)
            }
            Scenario::Evacuation { civilians, rescuers }
                if (4..=10_000).contains(&civilians) && (2..=2_000).contains(&rescuers) =>
            {
                let evac = EvacuationWorld::new(civilians, rescuers, generation)?;
                (Engine::Evacuation(Box::new(evac)), rescuers + civilians)
            }
            _ => return Err("invalid population for scenario".into()),
        };
        let actors =
            (0..count).map(|id| Actor { id: id as u32, hp: 100, visible: true, ..Default::default() }).collect();
        let mut sim = Self {
            scenario,
            legacy,
            engine,
            actors,
            motion: vec![Motion::default(); count],
            selected: Vec::new(),
            selected_hash: OnceLock::new(),
            formation: Formation::Box,
            fog: Vec::new(),
            evacuation_field: Vec::new(),
            queues: Vec::new(),
            projectiles: Vec::new(),
            impacts: Vec::new(),
            metrics: Metrics { generation, ..Default::default() },
        };
        sim.refresh();
        sim.metrics.state_hash = 0;
        Ok(sim)
    }

    /// Construct the replacement first. A rejected configuration leaves the live world intact.
    pub fn reset(&mut self, scenario: Scenario) -> Result<(), String> {
        let generation = self.metrics.generation.checked_add(1).ok_or("world generation exhausted")?;
        let next = Self::with_rules(scenario, self.legacy, generation)?;
        *self = next;
        Ok(())
    }

    /// Create a deterministic headless `simivo-media` feedback controller bound to an Evacuation simulation.
    pub fn create_evacuation_media(&self) -> Result<EvacuationMediaFeedback, String> {
        if !matches!(self.scenario, Scenario::Evacuation { .. }) {
            return Err("active scenario is not evacuation".into());
        }
        EvacuationMediaFeedback::new(self.metrics.generation).map_err(|err| err.to_string())
    }

    pub fn scenario(&self) -> Scenario {
        self.scenario
    }
    pub fn metrics(&self) -> Metrics {
        self.metrics
    }
    pub fn actors(&self) -> &[Actor] {
        &self.actors
    }
    pub fn projectiles(&self) -> &[Effect] {
        &self.projectiles
    }
    pub fn impacts(&self) -> &[Effect] {
        &self.impacts
    }
    /// Team A visibility. Row-major 128 × 128 cells, or empty outside battle.
    pub fn fog(&self) -> &[u8] {
        &self.fog
    }
    /// Evacuation live field grid. Row-major 128 × 128 cells, or empty outside evacuation.
    pub fn evacuation_field(&self) -> &[u8] {
        &self.evacuation_field
    }
    /// City FIFO population after transfers. These are not denied departures.
    pub fn queues(&self) -> &[u32] {
        &self.queues
    }
    pub fn extent(&self) -> f32 {
        if matches!(self.scenario, Scenario::City { .. }) { 3200.0 } else { 2048.0 }
    }

    pub fn step(&mut self) {
        self.update();
        self.refresh();
    }

    /// Execute one real step and time world evolution and slot export separately.
    /// Neither duration participates in a state digest or replay.
    pub fn step_timed(&mut self) -> (Duration, Duration) {
        let start = Instant::now();
        self.update();
        let snapshot = Instant::now();
        self.refresh();
        (snapshot - start, snapshot.elapsed())
    }

    fn update(&mut self) {
        self.metrics.tick = self.metrics.tick.checked_add(1).expect("scene clock exhausted");
        let tick = Tick { index: self.metrics.tick, step: STEP };
        match &mut self.engine {
            Engine::City(c) => c.step(tick),
            Engine::Battle(b) => b.step(tick),
            Engine::Sandbox(s) => s.step(),
            Engine::Evacuation(e) => e.step(tick),
        }
    }

    fn refresh(&mut self) {
        let m = &mut self.metrics;
        match &self.engine {
            Engine::City(c) => {
                let Scenario::City { vehicles, .. } = self.scenario else { unreachable!() };
                let sample = c.sample();
                m.state_hash = sample.hash;
                m.queued = sample.traffic.queued;
                m.moving = sample.traffic.moving;
                m.arrived = sample.traffic.arrived;
                for ((a, history), p) in self.actors.iter_mut().zip(&mut self.motion).zip(c.points()) {
                    let next = [p.x as f32, p.y as f32];
                    // A car moves one 32-unit road edge. Pedestrians approach
                    // their destination by at most 64 on each axis.
                    let limit = if (a.id as usize) < vehicles { 32.0 } else { 64.0 };
                    *history = Motion::between(a.pos, next, m.tick != 0, limit);
                    a.pos = next;
                    a.vehicle = (a.id as usize) < vehicles;
                }
                self.queues.clear();
                self.queues.extend(c.queues());
            }
            Engine::Battle(b) => {
                m.state_hash = b.frame().hash;
                m.engaged = b.frame().engaged;
                m.arrived = 0;
                m.moving = b.frame().moved;
                for ((a, history), u) in self.actors.iter_mut().zip(&mut self.motion).zip(b.units()) {
                    let old = *a;
                    if !u.alive() || a.generation != u.gen_id {
                        a.selected = false;
                    }
                    a.generation = u.gen_id;
                    a.pos = [u.pos.x as f32, u.pos.y as f32];
                    a.team = u.team;
                    a.hp = u.hp.clamp(0, 100) as u8;
                    a.visible = u.alive() && (u.team == 0 || b.visible(0, u.pos));
                    let same = m.tick != 0 && a.visible && old.visible && old.hp != 0 && old.generation == a.generation;
                    // A two-axis cell crossing could cut a blocked corner.
                    let corner = old.pos[0] as i32 / 16 != u.pos.x / 16 && old.pos[1] as i32 / 16 != u.pos.y / 16;
                    *history = Motion::between(old.pos, a.pos, same && !corner, 3.0);
                }
                // A dead or recycled slot is removed, never re-selected implicitly.
                self.selected.retain(|&i| self.actors[i].selected);
                if self.selected.len() != m.selected {
                    self.selected_hash.take();
                }
                m.selected = self.selected.len();
                self.fog.resize(128 * 128, 0);
                for (i, v) in self.fog.iter_mut().enumerate() {
                    *v = u8::from(b.visible(0, Pos::new((i % 128) as i32 * 16 + 8, (i / 128) as i32 * 16 + 8)));
                }
                let effect = |(p, team): (Pos, u8)| Effect { pos: [p.x as f32, p.y as f32], team };
                self.projectiles.clear();
                self.projectiles.extend(b.projectiles().map(effect));
                self.impacts.clear();
                self.impacts.extend(b.impacts().map(effect));
            }
            Engine::Sandbox(s) => {
                m.state_hash = s.state_hash();
                m.queued = s.queued();
                m.moving = 0;
                for ((a, history), u) in self.actors.iter_mut().zip(&mut self.motion).zip(&s.units) {
                    // The only larger jump is wrapping to the other map edge.
                    *history = Motion::between(a.pos, u.pos, m.tick != 0, 10.001);
                    m.moving += usize::from(m.tick != 0 && a.pos != u.pos);
                    a.pos = u.pos;
                }
            }
            Engine::Evacuation(e) => {
                let rescuers = e.rescuer_count();
                m.state_hash = e.state_hash();
                m.queued = e.sheltering_count();
                m.moving = e.moved_count();
                m.arrived = e.evacuated_count();
                m.engaged = [e.active_debris_count(), e.cleared_debris_count()];
                m.jam = e.aftershock();
                for ((a, history), pos) in
                    self.actors[..rescuers].iter_mut().zip(&mut self.motion[..rescuers]).zip(e.rescuer_positions())
                {
                    let next = pos.to_f32_array();
                    *history = Motion::between(a.pos, next, m.tick != 0, 8.0);
                    a.pos = next;
                    a.team = 0;
                    a.vehicle = true;
                    a.hp = 100;
                    a.visible = true;
                }
                for ((a, history), (pos, state)) in
                    self.actors[rescuers..].iter_mut().zip(&mut self.motion[rescuers..]).zip(e.civilian_views())
                {
                    let old = *a;
                    let next = pos.to_f32_array();
                    let visible = state != evacuation::CivilianState::Evacuated;
                    *history = Motion::between(old.pos, next, m.tick != 0 && visible && old.visible, 8.0);
                    a.pos = next;
                    a.team = 1;
                    a.vehicle = false;
                    a.hp = state.hp_encoding();
                    a.visible = visible;
                }
                self.evacuation_field.resize(e.field().len(), 0);
                self.evacuation_field.copy_from_slice(e.field());
            }
        }
    }

    /// Reject input delayed across a reset, even when the slot ID exists in both worlds.
    pub fn apply_at(&mut self, generation: u64, command: Command) -> Result<usize, String> {
        if generation != self.metrics.generation {
            return Err("stale world generation".into());
        }
        self.apply(command)
    }

    pub fn apply(&mut self, command: Command) -> Result<usize, String> {
        let extent = self.extent();
        let valid = |p: [f32; 2]| p.iter().all(|n| n.is_finite());
        match command {
            Command::Clear => {
                let count = self.selected.len();
                self.clear_selection();
                Ok(count)
            }
            Command::Select { a, b } => {
                if !valid(a) || !valid(b) {
                    return Err("non-finite selection".into());
                }
                // City has permanent, living team-A slots. A full-map box needs
                // no position scans or clear-and-reselect pass over the same IDs.
                if matches!(self.scenario, Scenario::City { .. })
                    && (0..2).all(|i| a[i].min(b[i]) <= 0.0 && a[i].max(b[i]) >= extent)
                {
                    if self.selected.len() != self.actors.len() {
                        self.selected_hash.take();
                        self.selected.clear();
                        self.selected.extend(0..self.actors.len());
                        self.actors.iter_mut().for_each(|actor| actor.selected = true);
                        self.metrics.selected = self.selected.len();
                    }
                    return Ok(self.metrics.selected);
                }
                self.clear_selection();
                if let Engine::Sandbox(s) = &mut self.engine {
                    s.select(a, b);
                    for (id, u) in s.units.iter().enumerate().filter(|(_, u)| u.selected) {
                        self.actors[id].selected = u.selected;
                        self.selected.push(id);
                    }
                    self.metrics.selected = self.selected.len();
                    return Ok(self.metrics.selected);
                }
                let x = a[0].min(b[0])..=a[0].max(b[0]);
                let y = a[1].min(b[1])..=a[1].max(b[1]);
                for (i, actor) in self.actors.iter_mut().enumerate() {
                    if actor.hp > 0 && actor.team == 0 && x.contains(&actor.pos[0]) && y.contains(&actor.pos[1]) {
                        actor.selected = true;
                        self.selected.push(i);
                    }
                }
                self.metrics.selected = self.selected.len();
                Ok(self.metrics.selected)
            }
            Command::Jam(on) => {
                match &mut self.engine {
                    Engine::Sandbox(s) => {
                        if s.jam != on {
                            s.toggle_jam()
                        }
                    }
                    Engine::City(c) => c.set_jam(on),
                    Engine::Battle(_) => return Err("battle does not have traffic".into()),
                    Engine::Evacuation(e) => e.set_aftershock(on),
                }
                let changed = self.metrics.jam != on;
                self.metrics.jam = on;
                Ok(usize::from(changed))
            }
            Command::Formation(f) => {
                self.formation = f;
                Ok(self.selected.len())
            }
            Command::Move { to } => {
                if !valid(to) || to.iter().any(|&x| x < 0.0 || x >= extent) {
                    return Err("destination outside the world".into());
                }
                if let Engine::Sandbox(s) = &mut self.engine
                    && self.formation == Formation::Box
                {
                    s.order(to);
                    return Ok(s.selected());
                }
                // Selection is in ascending slot order, with City vehicles first.
                let skip = match self.scenario {
                    Scenario::City { vehicles, .. } => self.selected.partition_point(|&id| id < vehicles),
                    _ => 0,
                };
                let ids = &self.selected[skip..];
                if ids.is_empty() {
                    return Ok(0);
                }
                if let Engine::Evacuation(e) = &mut self.engine {
                    e.order_rescuers(ids, to);
                    return Ok(ids.len());
                }
                let layout = Layout::new(self.formation, to, ids.len(), extent);
                let targets = ids.iter().enumerate().map(|(slot, &id)| (id, layout.at(slot)));
                match &mut self.engine {
                    Engine::City(c) => {
                        c.order_moves(targets.map(|(id, [x, y])| (id, simivo_spatial::Point::new(x as i32, y as i32))))
                    }
                    Engine::Battle(b) => {
                        for (id, [x, y]) in targets {
                            b.order_move(id, Pos::new(x as i32, y as i32));
                        }
                    }
                    Engine::Sandbox(s) => {
                        for (id, pos) in targets {
                            assert!(s.order_unit(id, pos));
                        }
                    }
                    Engine::Evacuation(_) => unreachable!(),
                }
                Ok(ids.len())
            }
            Command::Attack { target } => {
                if matches!(self.engine, Engine::Evacuation(_)) {
                    return Err("evacuation is a non-combat scenario".into());
                }
                let Engine::Battle(b) = &mut self.engine else { return Err("attack requires battle".into()) };
                let target = target as usize;
                if !self.actors.get(target).is_some_and(|a| a.visible && a.hp > 0 && a.team == 1) {
                    return Err("target is not a visible living opponent".into());
                }
                for &id in &self.selected {
                    b.order_attack(id, target);
                }
                Ok(self.selected.len())
            }
        }
    }

    fn clear_selection(&mut self) {
        self.selected_hash.take();
        if let Engine::Sandbox(s) = &mut self.engine {
            s.clear_selection();
        }
        for id in self.selected.drain(..) {
            self.actors[id].selected = false;
        }
        self.metrics.selected = 0;
    }

    /// Stable slot order; count and ID generation changes both affect the digest.
    pub fn selection_hash(&self) -> u64 {
        *self.selected_hash.get_or_init(|| {
            self.selected.iter().fold(0xcbf29ce484222325, |h, &id| {
                let a = self.actors[id];
                (h ^ ((u64::from(a.generation) << 32) | u64::from(a.id))).wrapping_mul(0x100000001b3)
            })
        })
    }
}

// Place the formation as a whole inside the map. Independently clamping
// each member would collapse an entire row on the boundary.
struct Layout {
    columns: usize,
    apex: Option<f32>,
    gap: f32,
    center: [f32; 2],
    half: [f32; 2],
    last: f32,
}

impl Layout {
    fn new(formation: Formation, center: [f32; 2], n: usize, extent: f32) -> Self {
        let width = (n - 1).isqrt() + 1;
        let columns = if formation == Formation::Line { n.min(width * 4) } else { width };
        let rows = n.div_ceil(columns);
        let gap = (extent * 0.60 / columns.max(rows) as f32).min(6.0);
        let apex = (formation == Formation::Wedge).then_some((rows - 1) as f32 * 0.5);
        let half = [(columns - 1) as f32 + apex.unwrap_or(0.), (rows - 1) as f32].map(|span| span * gap * 0.5);
        let last = extent - 1.0;
        let center = std::array::from_fn(|i| center[i].clamp(half[i], last - half[i]));
        Self { columns, apex, gap, center, half, last }
    }

    fn at(&self, slot: usize) -> [f32; 2] {
        let row = (slot / self.columns) as f32;
        let col = (slot % self.columns) as f32;
        let offset = [col + self.apex.map_or(0.0, |a| (row - a).abs()), row];
        // Retain v1 float operation order: quantizing to an integer happens later.
        std::array::from_fn(|i| (self.center[i] + offset[i] * self.gap - self.half[i]).clamp(0.0, self.last))
    }
}
