//! Non-RTS Example 1: Facility Security Stealth Patrol.
//!
//! Demonstrates `simivo_ai` in a stealth/security gameplay domain (zero combat
//! units, economies, or factions):
//! - `GridVisibility` + `PerceptionSnapshot::collect` + `SenseChannel::{Sight, Sound, Signal}`
//! - Fog-safe `MemoryStore` (no `SubjectId` leakage, immediate empty-cell ghost disproof)
//! - `StateMachine` with explicit `can_transition` legality rules and strict enter/exit pairing
//! - `BehaviorTree` (`ReactiveSelector`, `Guard`, `Timeout`, `Cooldown`, `Repeat`, `Sequence`)
//!   with reactive preemption aborts and clean patrol resumption.

#![forbid(unsafe_code)]

use std::collections::{BTreeSet, VecDeque};

use simivo_ai::bt::{AbortReason, BehaviorTree, BtBuilder, BtHandler, BtState, BtStatus, CooldownPolicy};
use simivo_ai::fsm::{StateHandler, StateMachine, Transition};
use simivo_ai::memory::{MemoryFact, MemoryStore};
use simivo_ai::perception::{GridVisibility, PerceptionSnapshot, SenseChannel, Stimulus};
use simivo_ai::{Coord2, Epoch, Hasher64, SimTick, SubjectId};

const WIDTH: i32 = 12;
const HEIGHT: i32 = 7;
const VISION_RANGE: u64 = 4;
const HEARING_RANGE: u64 = 4;
const HOME_POST: Coord2 = Coord2::new(1, 1);
const INTRUDER_ID: SubjectId = SubjectId(9001);
const DOOR_SENSOR_ID: SubjectId = SubjectId(7001);
const WAYPOINTS: [Coord2; 4] = [Coord2::new(1, 4), Coord2::new(3, 4), Coord2::new(3, 1), Coord2::new(1, 1)];

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum SecurityTag {
    Intruder,
    Footstep,
    DoorAlarm,
}

impl SecurityTag {
    const fn code(self) -> u8 {
        match self {
            Self::Intruder => 1,
            Self::Footstep => 2,
            Self::DoorAlarm => 3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum AlertLevel {
    Patrol,
    Suspicious,
    Alert,
    Search,
    Return,
}

impl AlertLevel {
    const fn code(self) -> u8 {
        match self {
            Self::Patrol => 1,
            Self::Suspicious => 2,
            Self::Alert => 3,
            Self::Search => 4,
            Self::Return => 5,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum GuardCond {
    LiveIntruderSeen,
    HasMemoryLead,
    NeedsReturnToPost,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum GuardAction {
    BroadcastAlarm,
    InterceptVisible,
    InvestigateMemoryCell,
    ReturnToPost,
    MoveToWaypoint,
    ScanCorridor,
}

impl GuardAction {
    const fn code(self) -> u8 {
        match self {
            Self::BroadcastAlarm => 1,
            Self::InterceptVisible => 2,
            Self::InvestigateMemoryCell => 3,
            Self::ReturnToPost => 4,
            Self::MoveToWaypoint => 5,
            Self::ScanCorridor => 6,
        }
    }
}

fn in_bounds(cell: Coord2) -> bool {
    (0..WIDTH).contains(&cell.x) && (0..HEIGHT).contains(&cell.y)
}

fn is_wall(cell: Coord2) -> bool {
    cell.x == 4 && (1..=3).contains(&cell.y)
}

fn has_line_of_sight(from: Coord2, to: Coord2) -> bool {
    if !in_bounds(to) || is_wall(to) || from.chebyshev(to) > VISION_RANGE {
        return false;
    }
    let mut x = from.x;
    let mut y = from.y;
    let dx = (to.x - from.x).abs();
    let dy = -(to.y - from.y).abs();
    let sx = if from.x < to.x { 1 } else { -1 };
    let sy = if from.y < to.y { 1 } else { -1 };
    let mut err = dx + dy;
    while x != to.x || y != to.y {
        let prev_x = x;
        let prev_y = y;
        let e2 = 2 * err;
        let step_x = e2 >= dy;
        let step_y = e2 <= dx;
        if step_x {
            err += dy;
            x += sx;
        }
        if step_y {
            err += dx;
            y += sy;
        }
        if step_x && step_y && (is_wall(Coord2::new(x, prev_y)) || is_wall(Coord2::new(prev_x, y))) {
            return false;
        }
        if (x != to.x || y != to.y) && is_wall(Coord2::new(x, y)) {
            return false;
        }
    }
    true
}

fn build_visibility_mask(origin: Coord2) -> Vec<bool> {
    let mut mask = vec![false; (WIDTH * HEIGHT) as usize];
    for y in 0..HEIGHT {
        for x in 0..WIDTH {
            let cell = Coord2::new(x, y);
            mask[(y * WIDTH + x) as usize] = has_line_of_sight(origin, cell);
        }
    }
    mask
}

fn next_step_toward(from: Coord2, goal: Coord2) -> Coord2 {
    if from == goal || !in_bounds(goal) || is_wall(goal) {
        return from;
    }
    let cell_count = (WIDTH * HEIGHT) as usize;
    let idx = |c: Coord2| (c.y * WIDTH + c.x) as usize;
    let mut parent: Vec<Option<Coord2>> = vec![None; cell_count];
    let mut visited = vec![false; cell_count];
    let mut queue = VecDeque::new();
    visited[idx(from)] = true;
    queue.push_back(from);
    let dirs = [Coord2::new(1, 0), Coord2::new(-1, 0), Coord2::new(0, 1), Coord2::new(0, -1)];
    while let Some(cur) = queue.pop_front() {
        if cur == goal {
            break;
        }
        for d in dirs {
            let next = Coord2::new(cur.x + d.x, cur.y + d.y);
            if in_bounds(next) && !is_wall(next) && !visited[idx(next)] {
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

fn ttl_for_fact(fact: &MemoryFact<Coord2, SecurityTag>) -> u64 {
    match fact.channel {
        SenseChannel::Sight => 24,
        SenseChannel::Sound => 12,
        SenseChannel::Signal => 14,
        SenseChannel::Damage | SenseChannel::Custom(_) => 10,
    }
}

fn select_memory_lead(memory: &MemoryStore<Coord2, SecurityTag>) -> Option<Coord2> {
    memory
        .facts()
        .into_iter()
        .max_by_key(|fact| (fact.channel.precedence(), fact.last_seen, fact.intensity))
        .map(|fact| fact.position)
}

struct GuardContext {
    pos: Coord2,
    alert: AlertLevel,
    live_intruder: Option<Coord2>,
    memory_lead: Option<Coord2>,
    waypoint_idx: usize,
    scan_ticks: u32,
}

#[derive(Default)]
struct AlertFsmHandler;

#[derive(Default)]
struct FsmAudit {
    enter_count: usize,
    exit_count: usize,
    visited: BTreeSet<AlertLevel>,
}

impl StateHandler<AlertLevel, GuardContext, FsmAudit> for AlertFsmHandler {
    fn can_transition(&self, from: AlertLevel, to: AlertLevel) -> bool {
        matches!(
            (from, to),
            (AlertLevel::Patrol, AlertLevel::Suspicious | AlertLevel::Alert)
                | (
                    AlertLevel::Suspicious,
                    AlertLevel::Alert | AlertLevel::Search | AlertLevel::Return | AlertLevel::Patrol
                )
                | (AlertLevel::Alert, AlertLevel::Search | AlertLevel::Return)
                | (AlertLevel::Search, AlertLevel::Alert | AlertLevel::Return)
                | (AlertLevel::Return, AlertLevel::Patrol | AlertLevel::Suspicious | AlertLevel::Alert)
        )
    }

    fn interrupt(
        &mut self,
        state: AlertLevel,
        ctx: &GuardContext,
        _tick: SimTick,
        _dwell: u64,
    ) -> Option<Transition<AlertLevel>> {
        if ctx.live_intruder.is_some() && state != AlertLevel::Alert {
            return Some(Transition::new(AlertLevel::Alert, 100));
        }
        None
    }

    fn on_enter(
        &mut self,
        state: AlertLevel,
        _prev: Option<AlertLevel>,
        _ctx: &mut GuardContext,
        _tick: SimTick,
        out: &mut FsmAudit,
    ) {
        out.enter_count += 1;
        out.visited.insert(state);
    }

    fn on_step(
        &mut self,
        state: AlertLevel,
        ctx: &mut GuardContext,
        _tick: SimTick,
        _dwell: u64,
        _out: &mut FsmAudit,
    ) -> Option<Transition<AlertLevel>> {
        match state {
            AlertLevel::Patrol => ctx.memory_lead.map(|_| Transition::new(AlertLevel::Suspicious, 10)),
            AlertLevel::Suspicious => {
                if ctx.memory_lead.is_none() {
                    Some(Transition::new(AlertLevel::Return, 11))
                } else {
                    None
                }
            }
            AlertLevel::Alert => {
                if ctx.live_intruder.is_none() {
                    if ctx.memory_lead.is_some() {
                        Some(Transition::new(AlertLevel::Search, 20))
                    } else {
                        Some(Transition::new(AlertLevel::Return, 21))
                    }
                } else {
                    None
                }
            }
            AlertLevel::Search => {
                if ctx.memory_lead.is_none() {
                    Some(Transition::new(AlertLevel::Return, 30))
                } else {
                    None
                }
            }
            AlertLevel::Return => {
                if ctx.memory_lead.is_some() {
                    Some(Transition::new(AlertLevel::Suspicious, 40))
                } else if ctx.pos == HOME_POST {
                    Some(Transition::new(AlertLevel::Patrol, 41))
                } else {
                    None
                }
            }
        }
    }

    fn on_exit(
        &mut self,
        _state: AlertLevel,
        _next: AlertLevel,
        _ctx: &mut GuardContext,
        _tick: SimTick,
        out: &mut FsmAudit,
    ) {
        out.exit_count += 1;
    }
}

#[derive(Default)]
struct GuardBtHandler {
    preemption_aborts: usize,
    condition_aborts: usize,
    alarms_broadcast: usize,
    action_log: Vec<(SimTick, GuardAction, Coord2)>,
}

impl BtHandler<GuardCond, GuardAction, GuardContext> for GuardBtHandler {
    fn eval_condition(&mut self, cond: &GuardCond, ctx: &GuardContext, _tick: SimTick) -> bool {
        match *cond {
            GuardCond::LiveIntruderSeen => ctx.live_intruder.is_some(),
            GuardCond::HasMemoryLead => ctx.memory_lead.is_some(),
            GuardCond::NeedsReturnToPost => ctx.alert == AlertLevel::Return,
        }
    }

    fn tick_action(&mut self, action: &GuardAction, ctx: &mut GuardContext, tick: SimTick) -> BtStatus {
        let status = match *action {
            GuardAction::BroadcastAlarm => {
                self.alarms_broadcast += 1;
                BtStatus::Success
            }
            GuardAction::InterceptVisible => {
                if let Some(target) = ctx.live_intruder {
                    ctx.pos = next_step_toward(ctx.pos, target);
                    BtStatus::Running
                } else {
                    BtStatus::Failure
                }
            }
            GuardAction::InvestigateMemoryCell => {
                if let Some(target) = ctx.memory_lead {
                    ctx.pos = next_step_toward(ctx.pos, target);
                    if ctx.pos == target { BtStatus::Success } else { BtStatus::Running }
                } else {
                    BtStatus::Failure
                }
            }
            GuardAction::ReturnToPost => {
                ctx.pos = next_step_toward(ctx.pos, HOME_POST);
                if ctx.pos == HOME_POST { BtStatus::Success } else { BtStatus::Running }
            }
            GuardAction::MoveToWaypoint => {
                let target = WAYPOINTS[ctx.waypoint_idx];
                ctx.pos = next_step_toward(ctx.pos, target);
                if ctx.pos == target { BtStatus::Success } else { BtStatus::Running }
            }
            GuardAction::ScanCorridor => {
                ctx.scan_ticks += 1;
                if ctx.scan_ticks >= 2 {
                    ctx.scan_ticks = 0;
                    ctx.waypoint_idx = (ctx.waypoint_idx + 1) % WAYPOINTS.len();
                    BtStatus::Success
                } else {
                    BtStatus::Running
                }
            }
        };
        self.action_log.push((tick, *action, ctx.pos));
        status
    }

    fn abort_action(&mut self, action: &GuardAction, ctx: &mut GuardContext, reason: AbortReason, _tick: SimTick) {
        if *action == GuardAction::ScanCorridor {
            ctx.scan_ticks = 0;
        }
        match reason {
            AbortReason::Preempted => self.preemption_aborts += 1,
            AbortReason::ConditionFailed => self.condition_aborts += 1,
            AbortReason::Timeout | AbortReason::Cancelled | AbortReason::Reset => {}
        }
    }
}

fn build_guard_tree() -> BehaviorTree<GuardCond, GuardAction> {
    let mut b = BtBuilder::new();
    let broadcast = b.action(GuardAction::BroadcastAlarm);
    let broadcast_cd = b.cooldown(3, CooldownPolicy::OnSuccess, broadcast);
    let broadcast_ok = b.always_succeed(broadcast_cd);
    let intercept = b.action(GuardAction::InterceptVisible);
    let intercept_seq = b.sequence([broadcast_ok, intercept]);
    let branch_alert = b.guard(GuardCond::LiveIntruderSeen, intercept_seq);

    let investigate = b.action(GuardAction::InvestigateMemoryCell);
    let investigate_timeout = b.timeout(12, investigate);
    let branch_search = b.guard(GuardCond::HasMemoryLead, investigate_timeout);

    let return_act = b.action(GuardAction::ReturnToPost);
    let branch_return = b.guard(GuardCond::NeedsReturnToPost, return_act);

    let move_wp = b.action(GuardAction::MoveToWaypoint);
    let scan = b.action(GuardAction::ScanCorridor);
    let patrol_step = b.sequence([move_wp, scan]);
    let branch_patrol = b.repeat(4, patrol_step);

    let root = b.reactive_selector([branch_alert, branch_search, branch_return, branch_patrol]);
    b.build(root).expect("valid guard behavior tree")
}

fn scripted_stimuli(tick: SimTick, mutate_hidden_world: bool) -> Vec<Stimulus<Coord2, SecurityTag>> {
    let hidden_corner = if mutate_hidden_world { Coord2::new(11, 6) } else { Coord2::new(11, 0) };
    let mut stimuli = Vec::new();
    match tick {
        0..=2 => {
            stimuli.push(Stimulus {
                subject: INTRUDER_ID,
                channel: SenseChannel::Sight,
                position: hidden_corner,
                payload: SecurityTag::Intruder,
                intensity: 100,
            });
        }
        3 => {
            stimuli.push(Stimulus {
                subject: INTRUDER_ID,
                channel: SenseChannel::Sight,
                position: Coord2::new(6, 4),
                payload: SecurityTag::Intruder,
                intensity: 100,
            });
            stimuli.push(Stimulus {
                subject: DOOR_SENSOR_ID,
                channel: SenseChannel::Signal,
                position: Coord2::new(6, 4),
                payload: SecurityTag::DoorAlarm,
                intensity: 80,
            });
        }
        4 => {
            stimuli.push(Stimulus {
                subject: INTRUDER_ID,
                channel: SenseChannel::Sight,
                position: Coord2::new(5, 4),
                payload: SecurityTag::Intruder,
                intensity: 100,
            });
        }
        5 => {
            stimuli.push(Stimulus {
                subject: INTRUDER_ID,
                channel: SenseChannel::Sight,
                position: Coord2::new(5, 2),
                payload: SecurityTag::Intruder,
                intensity: 100,
            });
            stimuli.push(Stimulus {
                subject: INTRUDER_ID,
                channel: SenseChannel::Sound,
                position: Coord2::new(5, 2),
                payload: SecurityTag::Footstep,
                intensity: 75,
            });
        }
        _ => {
            stimuli.push(Stimulus {
                subject: INTRUDER_ID,
                channel: SenseChannel::Sight,
                position: hidden_corner,
                payload: SecurityTag::Intruder,
                intensity: 100,
            });
        }
    }
    if mutate_hidden_world {
        stimuli.push(Stimulus {
            subject: SubjectId(99002),
            channel: SenseChannel::Sight,
            position: Coord2::new(10, 1),
            payload: SecurityTag::Intruder,
            intensity: 95,
        });
        stimuli.push(Stimulus {
            subject: SubjectId(99003),
            channel: SenseChannel::Sound,
            position: Coord2::new(11, 5),
            payload: SecurityTag::Footstep,
            intensity: 90,
        });
    }
    stimuli
}

struct PatrolReport {
    digest: u64,
    preemption_aborts: usize,
    condition_aborts: usize,
    ghost_disproved: usize,
    alarms_broadcast: usize,
    enter_count: usize,
    exit_count: usize,
    visited_states: BTreeSet<AlertLevel>,
    memory_debug_redacted: bool,
    final_state: AlertLevel,
    final_pos: Coord2,
}

fn run_stealth_patrol(epoch: Epoch, ticks: SimTick, mutate_hidden_world: bool) -> PatrolReport {
    let tree = build_guard_tree();
    let mut bt_state = BtState::new(&tree, 64);
    let mut bt_handler = GuardBtHandler::default();
    let mut memory: MemoryStore<Coord2, SecurityTag> = MemoryStore::new(8).expect("valid memory capacity");
    let mut fsm = StateMachine::new(AlertLevel::Patrol, 4, 32).expect("valid FSM config");
    let mut fsm_handler = AlertFsmHandler;
    let mut fsm_audit = FsmAudit::default();
    let mut ctx = GuardContext {
        pos: HOME_POST,
        alert: AlertLevel::Patrol,
        live_intruder: None,
        memory_lead: None,
        waypoint_idx: 0,
        scan_ticks: 0,
    };

    let mut ghost_disproved = 0_usize;
    let mut memory_debug_redacted = true;
    let mut digest = Hasher64::new();

    for tick in 0..ticks {
        let mask = build_visibility_mask(ctx.pos);
        let vis = GridVisibility::new(WIDTH, HEIGHT, &mask).expect("valid visibility grid");
        let guard_pos = ctx.pos;
        let raw = scripted_stimuli(tick, mutate_hidden_world);
        let snapshot =
            PerceptionSnapshot::collect(epoch, tick, raw, &|stim: &Stimulus<Coord2, SecurityTag>| match stim.channel {
                SenseChannel::Sight => vis.is_visible(stim.position),
                SenseChannel::Sound => guard_pos.manhattan(stim.position) <= HEARING_RANGE,
                SenseChannel::Signal => stim.intensity >= 50,
                SenseChannel::Damage | SenseChannel::Custom(_) => false,
            });

        let mem_report = memory
            .ingest(&snapshot, ttl_for_fact, |fact| {
                vis.is_visible(fact.position)
                    && !snapshot.by_channel(SenseChannel::Sight).any(|s| s.position == fact.position)
            })
            .expect("valid memory ingest");
        ghost_disproved += mem_report.disproved;

        let debug_repr = format!("{memory:?}");
        if debug_repr.contains("9001") {
            memory_debug_redacted = false;
        }

        ctx.live_intruder = snapshot
            .by_channel(SenseChannel::Sight)
            .min_by_key(|s| (guard_pos.manhattan(s.position), s.position))
            .map(|s| s.position);
        ctx.memory_lead = select_memory_lead(&memory);

        let fsm_step = fsm.step(epoch, tick, &mut ctx, &mut fsm_handler, &mut fsm_audit).expect("valid FSM step");
        ctx.alert = fsm_step.state;

        let bt_status = bt_state.tick(&tree, &mut ctx, &mut bt_handler, epoch, tick).expect("valid BT tick");

        let snap_digest = snapshot.digest_with(
            |h, pos| {
                h.mix_i32(pos.x);
                h.mix_i32(pos.y);
            },
            |h, tag| h.mix_u8(tag.code()),
        );
        let mem_digest = memory.digest_with(
            |h, pos| {
                h.mix_i32(pos.x);
                h.mix_i32(pos.y);
            },
            |h, tag| h.mix_u8(tag.code()),
        );
        let fsm_digest = fsm.digest_with(|h, state| h.mix_u8(state.code()));

        digest.mix_u64(tick);
        digest.mix_u64(snap_digest);
        digest.mix_u64(mem_digest);
        digest.mix_u64(fsm_digest);
        digest.mix_u64(bt_state.digest());
        digest.mix_i32(ctx.pos.x);
        digest.mix_i32(ctx.pos.y);
        digest.mix_u8(match bt_status {
            BtStatus::Success => 1,
            BtStatus::Failure => 2,
            BtStatus::Running => 3,
        });
    }

    for &(tick, action, pos) in &bt_handler.action_log {
        digest.mix_u64(tick);
        digest.mix_u8(action.code());
        digest.mix_i32(pos.x);
        digest.mix_i32(pos.y);
    }

    PatrolReport {
        digest: digest.finish(),
        preemption_aborts: bt_handler.preemption_aborts,
        condition_aborts: bt_handler.condition_aborts,
        ghost_disproved,
        alarms_broadcast: bt_handler.alarms_broadcast,
        enter_count: fsm_audit.enter_count,
        exit_count: fsm_audit.exit_count,
        visited_states: fsm_audit.visited,
        memory_debug_redacted,
        final_state: ctx.alert,
        final_pos: ctx.pos,
    }
}

fn main() {
    let baseline = run_stealth_patrol(1, 24, false);
    let hidden_mutated = run_stealth_patrol(1, 24, true);

    assert_eq!(baseline.digest, hidden_mutated.digest, "hidden entities must not perturb guard behavior");
    assert!(baseline.preemption_aborts >= 2, "expected ReactiveSelector preemption aborts");
    assert!(baseline.condition_aborts >= 2, "expected Guard condition-failed aborts");
    assert!(baseline.ghost_disproved >= 1, "expected remembered empty cell to be disproved");
    assert!(baseline.alarms_broadcast >= 1, "expected alert broadcast on visual contact");
    assert!(baseline.memory_debug_redacted, "MemoryStore debug must never leak hidden SubjectId");
    assert_eq!(baseline.enter_count, baseline.exit_count + 1, "FSM enter/exit hooks must remain strictly paired");
    assert_eq!(baseline.visited_states.len(), 5, "expected patrol to visit all five alert levels");
    assert_eq!(baseline.final_state, AlertLevel::Patrol, "guard should return to routine patrol");

    println!(
        "stealth_patrol ticks=24 states={} preemptions={} disproved={} alarms={} final_pos=({},{}) digest={:016x}",
        baseline.visited_states.len(),
        baseline.preemption_aborts,
        baseline.ghost_disproved,
        baseline.alarms_broadcast,
        baseline.final_pos.x,
        baseline.final_pos.y,
        baseline.digest
    );
}
