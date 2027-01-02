//! Non-RTS Example 2: Planetary Research Outpost — Expedition & Crisis Dispatch.
//!
//! Demonstrates `simivo_ai` in a multi-agent logistics & hazard-response domain
//! (zero combat, zero RTS units/economies):
//! - `GridVisibility` + `PerceptionSnapshot::collect` + `MemoryStore`
//! - `EventBus` priority storm/beacon alerts with independent `EventCursor`s
//! - `Blackboard` TTL site reservations and storm flags
//! - `DecisionClock` cadence throttling
//! - `rank_options`, `select_with_hysteresis`, `select_weighted`, and `DecisionRng`
//! - `StuckMonitor` corridor rockslide fallback detour
//! - `ScopedHandle` epoch validation and `BehaviorTree` storm preemption + restart reset.

#![forbid(unsafe_code)]

use std::collections::VecDeque;

use simivo_ai::bt::{AbortReason, BehaviorTree, BtBuilder, BtHandler, BtState, BtStatus};
use simivo_ai::decision::{
    ClockAction, DecisionClock, DecisionRng, ScoredOption, WeightedOption, rank_options, select_weighted,
    select_with_hysteresis,
};
use simivo_ai::events::{EventBus, EventCursor};
use simivo_ai::fsm::StuckMonitor;
use simivo_ai::memory::{Blackboard, MemoryStore};
use simivo_ai::perception::{GridVisibility, PerceptionSnapshot, SenseChannel, Stimulus};
use simivo_ai::{AgentId, AiError, Coord2, Epoch, Hasher64, ScopedHandle, SimTick, SubjectId};

const WIDTH: i32 = 12;
const HEIGHT: i32 = 8;
const SENSOR_RADIUS: u64 = 4;
const HUB_SHELTER: Coord2 = Coord2::new(1, 4);
const ROCKSLIDE_CELL: Coord2 = Coord2::new(5, 4);
const MASTER_SEED: u64 = 0x51a0_0007_2027_0102;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct SiteId(u16);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum FieldReading {
    BeaconFault,
    Rockslide,
    CoreDeposit,
}

impl FieldReading {
    const fn code(self) -> u8 {
        match self {
            Self::BeaconFault => 1,
            Self::Rockslide => 2,
            Self::CoreDeposit => 3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DispatchEvent {
    TelemetryPing { sector: u16 },
    StormWarning { duration: u64 },
    BeaconDistress { site: SiteId },
}

impl DispatchEvent {
    fn mix(self, h: &mut Hasher64) {
        match self {
            Self::TelemetryPing { sector } => {
                h.mix_u8(1);
                h.mix_u32(u32::from(sector));
            }
            Self::StormWarning { duration } => {
                h.mix_u8(2);
                h.mix_u64(duration);
            }
            Self::BeaconDistress { site } => {
                h.mix_u8(3);
                h.mix_u32(u32::from(site.0));
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum BbKey {
    StormActive,
    SiteReservation(SiteId),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BbVal {
    Active,
    ReservedBy(AgentId),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RoverRole {
    Science,
    Maintenance,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RoverCond {
    StormActive,
    HasAssignment,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RoverAction {
    SeekShelter,
    DriveToSite,
    ServiceSite,
    StandbyAtHub,
}

impl RoverAction {
    const fn code(self) -> u8 {
        match self {
            Self::SeekShelter => 1,
            Self::DriveToSite => 2,
            Self::ServiceSite => 3,
            Self::StandbyAtHub => 4,
        }
    }
}

fn site_coord(site: SiteId) -> Coord2 {
    match site.0 {
        1 => Coord2::new(9, 4),
        2 => Coord2::new(5, 1),
        3 => Coord2::new(9, 6),
        4 => Coord2::new(0, 0),
        5 => Coord2::new(0, 7),
        _ => Coord2::new(2, 0),
    }
}

fn in_bounds(cell: Coord2) -> bool {
    (0..WIDTH).contains(&cell.x) && (0..HEIGHT).contains(&cell.y)
}

fn direct_step(from: Coord2, goal: Coord2, prefer_y_first: bool) -> Coord2 {
    let step_x = Coord2::new(from.x + (goal.x - from.x).signum(), from.y);
    let step_y = Coord2::new(from.x, from.y + (goal.y - from.y).signum());
    let candidate = if prefer_y_first {
        if from.y != goal.y { step_y } else { step_x }
    } else if from.x != goal.x {
        step_x
    } else {
        step_y
    };
    if in_bounds(candidate) && candidate != ROCKSLIDE_CELL { candidate } else { from }
}

fn detour_step(from: Coord2, goal: Coord2) -> Coord2 {
    if from == goal || !in_bounds(goal) || goal == ROCKSLIDE_CELL {
        return from;
    }
    let idx = |c: Coord2| (c.y * WIDTH + c.x) as usize;
    let total = (WIDTH * HEIGHT) as usize;
    let mut visited = vec![false; total];
    let mut parent: Vec<Option<Coord2>> = vec![None; total];
    let mut queue = VecDeque::new();
    visited[idx(from)] = true;
    queue.push_back(from);
    let dirs = [Coord2::new(0, -1), Coord2::new(1, 0), Coord2::new(0, 1), Coord2::new(-1, 0)];
    while let Some(cur) = queue.pop_front() {
        if cur == goal {
            break;
        }
        for d in dirs {
            let next = Coord2::new(cur.x + d.x, cur.y + d.y);
            if in_bounds(next) && next != ROCKSLIDE_CELL && !visited[idx(next)] {
                visited[idx(next)] = true;
                parent[idx(next)] = Some(cur);
                queue.push_back(next);
            }
        }
    }
    if !visited[idx(goal)] {
        return from;
    }
    let mut step = goal;
    while let Some(prev) = parent[idx(step)] {
        if prev == from {
            return step;
        }
        step = prev;
    }
    from
}

fn build_sensor_mask(rovers: &[RoverRuntime]) -> Vec<bool> {
    let mut mask = vec![false; (WIDTH * HEIGHT) as usize];
    for y in 0..HEIGHT {
        for x in 0..WIDTH {
            let cell = Coord2::new(x, y);
            let seen = rovers.iter().any(|r| r.body.pos.chebyshev(cell) <= SENSOR_RADIUS);
            mask[(y * WIDTH + x) as usize] = seen;
        }
    }
    mask
}

fn build_rover_tree() -> BehaviorTree<RoverCond, RoverAction> {
    let mut b = BtBuilder::new();
    let shelter = b.action(RoverAction::SeekShelter);
    let branch_storm = b.guard(RoverCond::StormActive, shelter);

    let drive = b.action(RoverAction::DriveToSite);
    let service = b.action(RoverAction::ServiceSite);
    let mission_seq = b.sequence([drive, service]);
    let branch_mission = b.guard(RoverCond::HasAssignment, mission_seq);

    let standby = b.action(RoverAction::StandbyAtHub);
    let root = b.reactive_selector([branch_storm, branch_mission, standby]);
    b.build(root).expect("valid rover behavior tree")
}

struct RoverBody {
    id: AgentId,
    role: RoverRole,
    pos: Coord2,
    target: Option<ScopedHandle<SiteId>>,
    service_progress: u32,
    use_detour: bool,
    stuck: StuckMonitor,
}

struct RoverRuntime {
    body: RoverBody,
    bt_state: BtState,
}

impl RoverRuntime {
    fn new(id: AgentId, role: RoverRole, tree: &BehaviorTree<RoverCond, RoverAction>) -> Self {
        Self {
            body: RoverBody {
                id,
                role,
                pos: HUB_SHELTER,
                target: None,
                service_progress: 0,
                use_detour: false,
                stuck: StuckMonitor::new(),
            },
            bt_state: BtState::new(tree, 32),
        }
    }

    fn reset_world_body(&mut self, tick: SimTick) {
        self.body.pos = HUB_SHELTER;
        self.body.target = None;
        self.body.service_progress = 0;
        self.body.use_detour = false;
        self.body.stuck.reset(tick);
    }
}

struct RoverStepCtx<'a> {
    epoch: Epoch,
    storm_active: bool,
    body: &'a mut RoverBody,
    completed_sites: &'a mut Vec<SiteId>,
    detours_triggered: &'a mut usize,
}

#[derive(Default)]
struct RoverBtHandler {
    storm_preemptions: usize,
    condition_aborts: usize,
    reset_aborts: usize,
    actions: Vec<(SimTick, AgentId, RoverAction, Coord2)>,
}

impl BtHandler<RoverCond, RoverAction, RoverStepCtx<'_>> for RoverBtHandler {
    fn eval_condition(&mut self, cond: &RoverCond, ctx: &RoverStepCtx<'_>, _tick: SimTick) -> bool {
        match *cond {
            RoverCond::StormActive => ctx.storm_active,
            RoverCond::HasAssignment => ctx.body.target.is_some_and(|h| h.resolve(ctx.epoch).is_ok()),
        }
    }

    fn tick_action(&mut self, action: &RoverAction, ctx: &mut RoverStepCtx<'_>, tick: SimTick) -> BtStatus {
        let status = match *action {
            RoverAction::SeekShelter => {
                ctx.body.pos = detour_step(ctx.body.pos, HUB_SHELTER);
                if ctx.body.pos == HUB_SHELTER { BtStatus::Success } else { BtStatus::Running }
            }
            RoverAction::DriveToSite => {
                let Some(handle) = ctx.body.target else {
                    return BtStatus::Failure;
                };
                let Ok(site) = handle.resolve(ctx.epoch) else {
                    return BtStatus::Failure;
                };
                let goal = site_coord(site);
                ctx.body.pos = if ctx.body.use_detour {
                    detour_step(ctx.body.pos, goal)
                } else {
                    let prefer_y = ctx.body.role == RoverRole::Science;
                    direct_step(ctx.body.pos, goal, prefer_y)
                };
                let dist = ctx.body.pos.manhattan(goal) as i64;
                if ctx.body.stuck.observe(tick, dist, false, 3) && !ctx.body.use_detour {
                    ctx.body.use_detour = true;
                    *ctx.detours_triggered += 1;
                    ctx.body.stuck.reset(tick);
                }
                if ctx.body.pos == goal { BtStatus::Success } else { BtStatus::Running }
            }
            RoverAction::ServiceSite => {
                let Some(handle) = ctx.body.target else {
                    return BtStatus::Failure;
                };
                let Ok(site) = handle.resolve(ctx.epoch) else {
                    return BtStatus::Failure;
                };
                ctx.body.service_progress += 1;
                if ctx.body.service_progress >= 2 {
                    ctx.body.service_progress = 0;
                    if !ctx.completed_sites.contains(&site) {
                        ctx.completed_sites.push(site);
                    }
                    ctx.body.target = None;
                    BtStatus::Success
                } else {
                    BtStatus::Running
                }
            }
            RoverAction::StandbyAtHub => {
                ctx.body.pos = detour_step(ctx.body.pos, HUB_SHELTER);
                BtStatus::Success
            }
        };
        self.actions.push((tick, ctx.body.id, *action, ctx.body.pos));
        status
    }

    fn abort_action(&mut self, action: &RoverAction, ctx: &mut RoverStepCtx<'_>, reason: AbortReason, _tick: SimTick) {
        if *action == RoverAction::ServiceSite {
            ctx.body.service_progress = 0;
        }
        match reason {
            AbortReason::Preempted => self.storm_preemptions += 1,
            AbortReason::ConditionFailed => self.condition_aborts += 1,
            AbortReason::Reset => self.reset_aborts += 1,
            AbortReason::Timeout | AbortReason::Cancelled => {}
        }
    }
}

struct ExpeditionController {
    tree: BehaviorTree<RoverCond, RoverAction>,
    clock: DecisionClock,
    blackboard: Blackboard<BbKey, BbVal>,
    events: EventBus<DispatchEvent>,
    dispatch_cursor: EventCursor,
    audit_cursor: EventCursor,
    memory: MemoryStore<Coord2, FieldReading>,
    rovers: [RoverRuntime; 2],
}

impl Default for ExpeditionController {
    fn default() -> Self {
        Self::new()
    }
}

impl ExpeditionController {
    fn new() -> Self {
        let tree = build_rover_tree();
        let rovers = [
            RoverRuntime::new(AgentId(1), RoverRole::Science, &tree),
            RoverRuntime::new(AgentId(2), RoverRole::Maintenance, &tree),
        ];
        Self {
            tree,
            clock: DecisionClock::new(3).expect("valid decision interval"),
            blackboard: Blackboard::new(),
            events: EventBus::new(32).expect("valid event bus capacity"),
            dispatch_cursor: EventCursor::new(),
            audit_cursor: EventCursor::new(),
            memory: MemoryStore::new(16).expect("valid memory capacity"),
            rovers,
        }
    }

    fn assign_rover(
        &mut self,
        rover_idx: usize,
        epoch: Epoch,
        tick: SimTick,
        completed: &[SiteId],
        rng: &mut DecisionRng,
    ) -> bool {
        let rover_id = self.rovers[rover_idx].body.id;
        let role = self.rovers[rover_idx].body.role;
        let current = self.rovers[rover_idx].body.target.and_then(|h| h.resolve(epoch).ok());

        let reserved_by_other = |site: SiteId| {
            matches!(
                self.blackboard.get(&BbKey::SiteReservation(site), tick),
                Some(BbVal::ReservedBy(owner)) if *owner != rover_id
            )
        };

        let mut options = Vec::new();
        for site_num in 1..=3_u16 {
            let site = SiteId(site_num);
            if completed.contains(&site) || reserved_by_other(site) {
                options.push(ScoredOption::ineligible(site));
                continue;
            }
            let (band, score) = match (role, site_num) {
                (RoverRole::Science, 2) | (RoverRole::Maintenance, 1) => (2, 95),
                (RoverRole::Maintenance, 3) => (1, 75),
                (RoverRole::Science, 3) => (1, 70),
                _ => (1, 60),
            };
            options.push(ScoredOption::with_band(site, band, score));
        }

        let ranked = rank_options(&options);
        let mut used_weighted = false;
        let chosen = if ranked.is_empty() {
            if let Some(existing) = current.filter(|s| s.0 >= 4 && !completed.contains(s)) {
                Some(existing)
            } else {
                let sectors = [
                    WeightedOption::new(SiteId(4), 5),
                    WeightedOption::new(SiteId(5), 3),
                    WeightedOption::new(SiteId(6), 2),
                ];
                let mut rover_rng = rng.fork(rover_id.0.wrapping_add(tick));
                let picked = select_weighted(&sectors, &mut rover_rng);
                used_weighted = picked.is_some();
                picked
            }
        } else {
            select_with_hysteresis(current, 15, &options)
        };

        if let Some(site) = chosen {
            if current != Some(site) {
                self.rovers[rover_idx].body.target = Some(ScopedHandle::new(epoch, site));
                self.rovers[rover_idx].body.service_progress = 0;
                self.rovers[rover_idx].body.stuck.reset(tick);
            }
            self.blackboard.set(BbKey::SiteReservation(site), BbVal::ReservedBy(rover_id), tick, Some(6));
        }
        used_weighted
    }
}

struct EpochSummary {
    digest: u64,
    storm_preemptions: usize,
    condition_aborts: usize,
    reset_aborts: usize,
    detours_triggered: usize,
    weighted_picks: usize,
    priority_first_verified: bool,
    chronological_verified: bool,
    clock_skips: usize,
    blackboard_reset: bool,
    memory_reset: bool,
    completed_sites: Vec<SiteId>,
    sample_handle: ScopedHandle<SiteId>,
}

fn world_stimuli(tick: SimTick) -> Vec<Stimulus<Coord2, FieldReading>> {
    let mut out = vec![
        Stimulus {
            subject: SubjectId(501),
            channel: SenseChannel::Sight,
            position: ROCKSLIDE_CELL,
            payload: FieldReading::Rockslide,
            intensity: 90,
        },
        Stimulus {
            subject: SubjectId(502),
            channel: SenseChannel::Sight,
            position: site_coord(SiteId(2)),
            payload: FieldReading::CoreDeposit,
            intensity: 80,
        },
    ];
    if tick >= 2 {
        out.push(Stimulus {
            subject: SubjectId(503),
            channel: SenseChannel::Signal,
            position: site_coord(SiteId(1)),
            payload: FieldReading::BeaconFault,
            intensity: 95,
        });
    }
    out
}

fn run_epoch(ctrl: &mut ExpeditionController, epoch: Epoch, ticks: SimTick) -> EpochSummary {
    let mut rng = DecisionRng::new(MASTER_SEED, epoch);
    let mut completed_sites = Vec::new();
    let mut bt_handler = RoverBtHandler::default();
    let mut detours_triggered = 0_usize;
    let mut weighted_picks = 0_usize;
    let mut priority_first_verified = false;
    let mut chronological_verified = false;
    let mut clock_skips = 0_usize;
    let mut blackboard_reset = false;
    let mut memory_reset = false;
    let mut digest = Hasher64::new();

    for tick in 0..ticks {
        let bb_was_reset = ctrl.blackboard.sync(epoch, tick).expect("valid blackboard sync");
        if tick == 0 {
            blackboard_reset = bb_was_reset;
        }
        ctrl.blackboard.purge_expired(tick);

        let clock_action = ctrl.clock.poll(epoch, tick);
        if clock_action == ClockAction::ResetAndRun {
            for rover in &mut ctrl.rovers {
                rover.reset_world_body(tick);
            }
        } else if clock_action == ClockAction::Skip {
            clock_skips += 1;
        }

        if tick == 0 {
            ctrl.events
                .publish(epoch, tick, 4, None, DispatchEvent::BeaconDistress { site: SiteId(1) })
                .expect("publish distress");
        }
        if tick == 10 {
            ctrl.events
                .publish(epoch, tick, 2, Some(AgentId(1)), DispatchEvent::TelemetryPing { sector: 1 })
                .expect("publish telemetry");
            ctrl.events
                .publish(epoch, tick, 10, None, DispatchEvent::StormWarning { duration: 4 })
                .expect("publish storm");
        }

        let priority_events: Vec<DispatchEvent> =
            ctrl.events.read_by_priority(&mut ctrl.dispatch_cursor).into_iter().map(|e| e.payload).collect();
        let chrono_events: Vec<DispatchEvent> =
            ctrl.events.read(&mut ctrl.audit_cursor).into_iter().map(|e| e.payload).collect();
        if tick == 10 {
            priority_first_verified = matches!(
                priority_events.as_slice(),
                [DispatchEvent::StormWarning { .. }, DispatchEvent::TelemetryPing { .. }]
            );
            chronological_verified = matches!(
                chrono_events.as_slice(),
                [DispatchEvent::TelemetryPing { .. }, DispatchEvent::StormWarning { .. }]
            );
        }
        for ev in priority_events {
            if let DispatchEvent::StormWarning { duration } = ev {
                ctrl.blackboard.set(BbKey::StormActive, BbVal::Active, tick, Some(duration));
            }
        }
        ctrl.events.expire(tick, 12);

        let mask = build_sensor_mask(&ctrl.rovers);
        let vis = GridVisibility::new(WIDTH, HEIGHT, &mask).expect("valid sensor grid");
        let snapshot = PerceptionSnapshot::collect(epoch, tick, world_stimuli(tick), &|s: &Stimulus<
            Coord2,
            FieldReading,
        >| match s.channel {
            SenseChannel::Sight => vis.is_visible(s.position),
            SenseChannel::Signal => s.intensity >= 50,
            SenseChannel::Sound | SenseChannel::Damage | SenseChannel::Custom(_) => false,
        });
        let mem_report = ctrl.memory.ingest(&snapshot, |_| 30, |_| false).expect("valid memory ingest");
        if tick == 0 {
            memory_reset = mem_report.reset;
        }

        if matches!(clock_action, ClockAction::ResetAndRun | ClockAction::Run) {
            for rover_idx in 0..ctrl.rovers.len() {
                if ctrl.assign_rover(rover_idx, epoch, tick, &completed_sites, &mut rng) {
                    weighted_picks += 1;
                }
            }
        }

        let storm_active = ctrl.blackboard.get(&BbKey::StormActive, tick).is_some();
        for rover in &mut ctrl.rovers {
            let mut step_ctx = RoverStepCtx {
                epoch,
                storm_active,
                body: &mut rover.body,
                completed_sites: &mut completed_sites,
                detours_triggered: &mut detours_triggered,
            };
            let _status = rover
                .bt_state
                .tick(&ctrl.tree, &mut step_ctx, &mut bt_handler, epoch, tick)
                .expect("valid rover BT tick");
        }

        digest.mix_u64(tick);
        digest.mix_u64(ctrl.clock.digest());
        digest.mix_u64(ctrl.events.digest_with(|h, ev| ev.mix(h)));
        digest.mix_u64(ctrl.memory.digest_with(
            |h, pos| {
                h.mix_i32(pos.x);
                h.mix_i32(pos.y);
            },
            |h, reading| h.mix_u8(reading.code()),
        ));
        for (k, v) in ctrl.blackboard.iter(tick) {
            match *k {
                BbKey::StormActive => digest.mix_u8(1),
                BbKey::SiteReservation(site) => {
                    digest.mix_u8(2);
                    digest.mix_u32(u32::from(site.0));
                }
            }
            match *v {
                BbVal::Active => digest.mix_u8(1),
                BbVal::ReservedBy(agent) => {
                    digest.mix_u8(2);
                    digest.mix_u64(agent.0);
                }
            }
        }
        for rover in &ctrl.rovers {
            digest.mix_i32(rover.body.pos.x);
            digest.mix_i32(rover.body.pos.y);
            digest.mix_bool(rover.body.use_detour);
            digest.mix_u64(rover.bt_state.active_nodes().len() as u64);
        }
    }

    for &(tick, agent, action, pos) in &bt_handler.actions {
        digest.mix_u64(tick);
        digest.mix_u64(agent.0);
        digest.mix_u8(action.code());
        digest.mix_i32(pos.x);
        digest.mix_i32(pos.y);
    }

    EpochSummary {
        digest: digest.finish(),
        storm_preemptions: bt_handler.storm_preemptions,
        condition_aborts: bt_handler.condition_aborts,
        reset_aborts: bt_handler.reset_aborts,
        detours_triggered,
        weighted_picks,
        priority_first_verified,
        chronological_verified,
        clock_skips,
        blackboard_reset,
        memory_reset,
        completed_sites,
        sample_handle: ScopedHandle::new(epoch, SiteId(1)),
    }
}

fn main() {
    let mut ctrl_a = ExpeditionController::new();
    let ep1_a = run_epoch(&mut ctrl_a, 1, 26);
    let ep2_after_restart = run_epoch(&mut ctrl_a, 2, 16);

    let mut ctrl_b = ExpeditionController::new();
    let ep1_b = run_epoch(&mut ctrl_b, 1, 26);
    let ep2_replay = run_epoch(&mut ctrl_b, 2, 16);

    let mut cold_ctrl = ExpeditionController::new();
    let ep2_cold = run_epoch(&mut cold_ctrl, 2, 16);

    assert_eq!(ep1_a.digest, ep1_b.digest, "epoch 1 must replay deterministically");
    assert_eq!(ep2_after_restart.digest, ep2_replay.digest, "epoch 2 must replay deterministically");
    assert_eq!(ep2_after_restart.digest, ep2_cold.digest, "restart epoch 2 must leak zero state from epoch 1");

    assert!(ep1_a.storm_preemptions >= 1, "storm warning must preempt active hauling");
    assert!(ep1_a.condition_aborts >= 1, "storm end must abort sheltering cleanly");
    assert!(ep1_a.detours_triggered >= 1, "StuckMonitor must trigger rockslide detour");
    assert!(ep1_a.weighted_picks >= 1, "weighted survey selection must execute after primary tasks");
    assert!(ep1_a.priority_first_verified, "EventBus priority read must surface storm before telemetry");
    assert!(ep1_a.chronological_verified, "EventBus chronological read must preserve publish order");
    assert!(ep1_a.clock_skips > 0, "DecisionClock must throttle between intervals");
    assert!(ep1_a.completed_sites.contains(&SiteId(1)), "maintenance rover must finish beacon repair");
    assert!(ep1_a.completed_sites.contains(&SiteId(2)), "science rover must finish core sample");

    assert!(ep2_after_restart.blackboard_reset, "Blackboard must reset on epoch advance");
    assert!(ep2_after_restart.memory_reset, "MemoryStore must reset on epoch advance");
    assert!(ep2_after_restart.reset_aborts >= 1, "BtState must fire AbortReason::Reset across epoch restart");

    assert_eq!(
        ep1_a.sample_handle.resolve(2),
        Err(AiError::StaleEpoch { expected: 2, got: 1 }),
        "epoch 1 ScopedHandle must be rejected in epoch 2"
    );
    assert_eq!(ep2_after_restart.sample_handle.resolve(2), Ok(SiteId(1)));
    assert_eq!(ctrl_a.clock.poll(1, 0), ClockAction::StaleEpoch);
    assert_eq!(ctrl_a.blackboard.sync(1, 0), Err(AiError::StaleEpoch { expected: 2, got: 1 }));

    println!(
        "expedition_dispatch ep1_sites={} ep1_detours={} ep1_preempts={} ep2_reset_aborts={} ep1_digest={:016x} ep2_digest={:016x}",
        ep1_a.completed_sites.len(),
        ep1_a.detours_triggered,
        ep1_a.storm_preemptions,
        ep2_after_restart.reset_aborts,
        ep1_a.digest,
        ep2_after_restart.digest
    );
}
