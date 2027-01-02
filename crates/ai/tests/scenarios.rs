//! Black-box and counterexample integration tests for `simivo-ai`.
//!
//! Exercises ONLY the frozen public API of `simivo_ai` across two genuinely
//! distinct non-RTS gameplay domains (Facility Stealth Patrol and Planetary
//! Expedition Dispatch):
//! - Fog / anti-cheat paired counterexamples
//! - Hidden `SubjectId` redaction & immediate empty-cell ghost disproof
//! - Input permutation invariance (perception, memory, utility & weighted choices)
//! - FSM transition legality, self/same-tick re-entry rejection & hook pairing
//! - BT reactive preemption, innermost-first aborts, clean resume, timeout & cooldown reset
//! - Epoch restart, tick rewind, stale epoch rejection, `ScopedHandle`, and `u64::MAX` TTL safety.

#![forbid(unsafe_code)]

use std::collections::BTreeSet;

use simivo_ai::bt::{
    AbortReason, BehaviorTree, BtBuilder, BtHandler, BtState, BtStatus, BtTraceKind, CooldownPolicy, NodeId,
};
use simivo_ai::decision::{
    ClockAction, DecisionClock, DecisionRng, ScoredOption, WeightedOption, rank_options, select_best, select_weighted,
    select_with_hysteresis,
};
use simivo_ai::events::{EventBus, EventCursor};
use simivo_ai::fsm::{StateHandler, StateMachine, StuckMonitor, Transition};
use simivo_ai::memory::{Blackboard, MemoryFact, MemoryStore};
use simivo_ai::perception::{GridVisibility, PerceptionSnapshot, SenseChannel, Stimulus};
use simivo_ai::{API_VERSION, AgentId, AiError, Coord2, Footprint2, Hasher64, ScopedHandle, SimTick, SubjectId};

// ---------------------------------------------------------------------------
// Test 1: Stealth Patrol Fog / Anti-Cheat Paired Counterexample
// ---------------------------------------------------------------------------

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
    LiveSeen,
    HasLead,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum GuardAct {
    Chase,
    SearchLead,
    PatrolStep,
}

struct StealthPairRun {
    tick_digests: Vec<u64>,
    actions: Vec<(SimTick, GuardAct, Coord2)>,
    states: Vec<(SimTick, AlertLevel)>,
}

struct StealthCtx {
    pos: Coord2,
    live_pos: Option<Coord2>,
    lead_pos: Option<Coord2>,
}

struct StealthFsm;

impl StateHandler<AlertLevel, StealthCtx, Vec<(SimTick, AlertLevel)>> for StealthFsm {
    fn can_transition(&self, from: AlertLevel, to: AlertLevel) -> bool {
        matches!(
            (from, to),
            (AlertLevel::Patrol, AlertLevel::Suspicious | AlertLevel::Alert)
                | (AlertLevel::Suspicious, AlertLevel::Alert | AlertLevel::Search | AlertLevel::Return)
                | (AlertLevel::Alert, AlertLevel::Search | AlertLevel::Return)
                | (AlertLevel::Search, AlertLevel::Alert | AlertLevel::Return)
                | (AlertLevel::Return, AlertLevel::Patrol | AlertLevel::Alert | AlertLevel::Suspicious)
        )
    }

    fn interrupt(
        &mut self,
        state: AlertLevel,
        ctx: &StealthCtx,
        _tick: SimTick,
        _dwell: u64,
    ) -> Option<Transition<AlertLevel>> {
        if ctx.live_pos.is_some() && state != AlertLevel::Alert {
            Some(Transition::new(AlertLevel::Alert, 1))
        } else {
            None
        }
    }

    fn on_enter(
        &mut self,
        state: AlertLevel,
        _prev: Option<AlertLevel>,
        _ctx: &mut StealthCtx,
        tick: SimTick,
        out: &mut Vec<(SimTick, AlertLevel)>,
    ) {
        out.push((tick, state));
    }

    fn on_step(
        &mut self,
        state: AlertLevel,
        ctx: &mut StealthCtx,
        _tick: SimTick,
        _dwell: u64,
        _out: &mut Vec<(SimTick, AlertLevel)>,
    ) -> Option<Transition<AlertLevel>> {
        match state {
            AlertLevel::Patrol => ctx.lead_pos.map(|_| Transition::new(AlertLevel::Suspicious, 2)),
            AlertLevel::Suspicious => ctx.lead_pos.is_none().then_some(Transition::new(AlertLevel::Return, 3)),
            AlertLevel::Alert => ctx.live_pos.is_none().then_some(if ctx.lead_pos.is_some() {
                Transition::new(AlertLevel::Search, 4)
            } else {
                Transition::new(AlertLevel::Return, 5)
            }),
            AlertLevel::Search => ctx.lead_pos.is_none().then_some(Transition::new(AlertLevel::Return, 6)),
            AlertLevel::Return => (ctx.pos == Coord2::new(1, 1)).then_some(Transition::new(AlertLevel::Patrol, 7)),
        }
    }
}

#[derive(Default)]
struct StealthBt {
    emitted: Vec<(SimTick, GuardAct, Coord2)>,
}

impl BtHandler<GuardCond, GuardAct, StealthCtx> for StealthBt {
    fn eval_condition(&mut self, cond: &GuardCond, ctx: &StealthCtx, _tick: SimTick) -> bool {
        match *cond {
            GuardCond::LiveSeen => ctx.live_pos.is_some(),
            GuardCond::HasLead => ctx.lead_pos.is_some(),
        }
    }

    fn tick_action(&mut self, action: &GuardAct, ctx: &mut StealthCtx, tick: SimTick) -> BtStatus {
        let step_toward = |from: Coord2, to: Coord2| {
            if from.x != to.x {
                Coord2::new(from.x + (to.x - from.x).signum(), from.y)
            } else if from.y != to.y {
                Coord2::new(from.x, from.y + (to.y - from.y).signum())
            } else {
                from
            }
        };
        let status = match *action {
            GuardAct::Chase => {
                if let Some(target) = ctx.live_pos {
                    ctx.pos = step_toward(ctx.pos, target);
                    BtStatus::Running
                } else {
                    BtStatus::Failure
                }
            }
            GuardAct::SearchLead => {
                if let Some(target) = ctx.lead_pos {
                    ctx.pos = step_toward(ctx.pos, target);
                    if ctx.pos == target { BtStatus::Success } else { BtStatus::Running }
                } else {
                    BtStatus::Failure
                }
            }
            GuardAct::PatrolStep => {
                let goal = if tick % 6 < 3 { Coord2::new(1, 3) } else { Coord2::new(1, 1) };
                ctx.pos = step_toward(ctx.pos, goal);
                BtStatus::Running
            }
        };
        self.emitted.push((tick, *action, ctx.pos));
        status
    }
}

fn stealth_vis_mask(origin: Coord2) -> Vec<bool> {
    let mut mask = vec![false; 12 * 6];
    for y in 0..6_i32 {
        for x in 0..12_i32 {
            let cell = Coord2::new(x, y);
            // West wing (x < 6) is within sensor coverage up to Chebyshev distance 3;
            // East wing (x >= 7) is occluded behind a solid bulkhead at x == 6.
            let visible = x < 6 && origin.chebyshev(cell) <= 3;
            mask[(y * 12 + x) as usize] = visible;
        }
    }
    mask
}

fn run_stealth_pair(mutate_hidden: bool) -> StealthPairRun {
    let mut b = BtBuilder::new();
    let chase = b.action(GuardAct::Chase);
    let b1 = b.guard(GuardCond::LiveSeen, chase);
    let search = b.action(GuardAct::SearchLead);
    let b2 = b.guard(GuardCond::HasLead, search);
    let patrol = b.action(GuardAct::PatrolStep);
    let root = b.reactive_selector([b1, b2, patrol]);
    let tree = b.build(root).expect("valid tree");

    let mut bt_state = BtState::new(&tree, 32);
    let mut bt_handler = StealthBt::default();
    let mut memory: MemoryStore<Coord2, SecurityTag> = MemoryStore::new(8).expect("valid capacity");
    let mut fsm = StateMachine::new(AlertLevel::Patrol, 4, 32).expect("valid fsm");
    let mut fsm_handler = StealthFsm;
    let mut fsm_log = Vec::new();
    let mut ctx = StealthCtx { pos: Coord2::new(1, 1), live_pos: None, lead_pos: None };
    let mut tick_digests = Vec::new();

    for tick in 0..20_u64 {
        let mask = stealth_vis_mask(ctx.pos);
        let vis = GridVisibility::new(12, 6, &mask).expect("valid visibility");
        assert!(!vis.footprint_visible(Footprint2::square(Coord2::new(8, 1), 2)));

        let mut raw = Vec::new();
        if (4..=6).contains(&tick) {
            raw.push(Stimulus {
                subject: SubjectId(500),
                channel: SenseChannel::Sight,
                position: Coord2::new(3, 2),
                payload: SecurityTag::Intruder,
                intensity: 100,
            });
        }
        if tick == 8 {
            raw.push(Stimulus {
                subject: SubjectId(500),
                channel: SenseChannel::Sound,
                position: Coord2::new(5, 2),
                payload: SecurityTag::Footstep,
                intensity: 60,
            });
        }
        // Hidden entities strictly behind the x==6 bulkhead and outside hearing range.
        let hidden_pos = if mutate_hidden { Coord2::new(11, 5) } else { Coord2::new(8, 1) };
        raw.push(Stimulus {
            subject: SubjectId(777),
            channel: SenseChannel::Sight,
            position: hidden_pos,
            payload: SecurityTag::Intruder,
            intensity: if mutate_hidden { 999 } else { 50 },
        });
        if mutate_hidden {
            raw.push(Stimulus {
                subject: SubjectId(888),
                channel: SenseChannel::Sight,
                position: Coord2::new(10, 2),
                payload: SecurityTag::Intruder,
                intensity: 200,
            });
            raw.push(Stimulus {
                subject: SubjectId(889),
                channel: SenseChannel::Sound,
                position: Coord2::new(11, 4),
                payload: SecurityTag::Footstep,
                intensity: 200,
            });
        }

        let guard_pos = ctx.pos;
        let snap = PerceptionSnapshot::collect(1, tick, raw, &|s: &Stimulus<Coord2, SecurityTag>| match s.channel {
            SenseChannel::Sight => vis.is_visible(s.position),
            SenseChannel::Sound => guard_pos.manhattan(s.position) <= 4,
            SenseChannel::Signal | SenseChannel::Damage | SenseChannel::Custom(_) => false,
        });
        let _ = memory
            .ingest(
                &snap,
                |_| 15,
                |f| {
                    vis.is_visible(f.position)
                        && !snap.by_channel(SenseChannel::Sight).any(|s| s.position == f.position)
                },
            )
            .expect("valid ingest");

        ctx.live_pos = snap.by_channel(SenseChannel::Sight).next().map(|s| s.position);
        ctx.lead_pos = memory.facts().first().map(|f| f.position);

        let _ = fsm.step(1, tick, &mut ctx, &mut fsm_handler, &mut fsm_log).expect("valid fsm step");
        let _ = bt_state.tick(&tree, &mut ctx, &mut bt_handler, 1, tick).expect("valid bt tick");

        let mut h = Hasher64::new();
        h.mix_u64(snap.digest_with(
            |acc, p| {
                acc.mix_i32(p.x);
                acc.mix_i32(p.y);
            },
            |acc, tag| acc.mix_u8(tag.code()),
        ));
        h.mix_u64(memory.digest_with(
            |acc, p| {
                acc.mix_i32(p.x);
                acc.mix_i32(p.y);
            },
            |acc, tag| acc.mix_u8(tag.code()),
        ));
        h.mix_u64(fsm.digest_with(|acc, s| acc.mix_u8(s.code())));
        h.mix_u64(bt_state.digest());
        h.mix_i32(ctx.pos.x);
        h.mix_i32(ctx.pos.y);
        tick_digests.push(h.finish());
    }

    StealthPairRun { tick_digests, actions: bt_handler.emitted, states: fsm_log }
}

#[test]
fn stealth_fog_anti_cheat_paired_counterexample() {
    assert_eq!(API_VERSION, 1);
    let run_a = run_stealth_pair(false);
    let run_b = run_stealth_pair(true);

    assert_eq!(
        run_a.tick_digests, run_b.tick_digests,
        "per-tick perception/memory/FSM/BT digests must be fog-invariant"
    );
    assert_eq!(run_a.actions, run_b.actions, "emitted guard actions must be unaffected by hidden entities");
    assert_eq!(run_a.states, run_b.states, "FSM state transitions must be unaffected by hidden entities");
    assert!(run_a.states.iter().any(|&(_, s)| s == AlertLevel::Alert), "scenario must trigger real visible alert");
    assert!(run_a.actions.iter().any(|&(_, a, _)| a == GuardAct::Chase), "scenario must execute chase action");
}

// ---------------------------------------------------------------------------
// Test 2: Expedition Dispatch Fog / Anti-Cheat Paired Counterexample
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum SurveyTag {
    Beacon,
    Hazard,
}

impl SurveyTag {
    const fn code(self) -> u8 {
        match self {
            Self::Beacon => 1,
            Self::Hazard => 2,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RoverSimpleCond {
    HasTarget,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RoverSimpleAct {
    MoveToTarget,
    Idle,
}

struct RoverSimpleCtx {
    pos: Coord2,
    target: Option<Coord2>,
    stuck: StuckMonitor,
    reroutes: usize,
}

struct RoverSimpleHandler;

impl BtHandler<RoverSimpleCond, RoverSimpleAct, RoverSimpleCtx> for RoverSimpleHandler {
    fn eval_condition(&mut self, cond: &RoverSimpleCond, ctx: &RoverSimpleCtx, _tick: SimTick) -> bool {
        match *cond {
            RoverSimpleCond::HasTarget => ctx.target.is_some(),
        }
    }

    fn tick_action(&mut self, action: &RoverSimpleAct, ctx: &mut RoverSimpleCtx, tick: SimTick) -> BtStatus {
        match *action {
            RoverSimpleAct::MoveToTarget => {
                let Some(goal) = ctx.target else {
                    return BtStatus::Failure;
                };
                let next = if ctx.pos.x != goal.x {
                    Coord2::new(ctx.pos.x + (goal.x - ctx.pos.x).signum(), ctx.pos.y)
                } else if ctx.pos.y != goal.y {
                    Coord2::new(ctx.pos.x, ctx.pos.y + (goal.y - ctx.pos.y).signum())
                } else {
                    ctx.pos
                };
                ctx.pos = next;
                if ctx.stuck.observe(tick, ctx.pos.manhattan(goal) as i64, false, 4) {
                    ctx.reroutes += 1;
                    ctx.stuck.reset(tick);
                }
                if ctx.pos == goal { BtStatus::Success } else { BtStatus::Running }
            }
            RoverSimpleAct::Idle => BtStatus::Success,
        }
    }
}

fn run_expedition_pair(mutate_hidden: bool) -> (u64, Vec<Coord2>) {
    let mut b = BtBuilder::new();
    let move_act = b.action(RoverSimpleAct::MoveToTarget);
    let guarded = b.guard(RoverSimpleCond::HasTarget, move_act);
    let idle = b.action(RoverSimpleAct::Idle);
    let root = b.reactive_selector([guarded, idle]);
    let tree = b.build(root).expect("valid rover tree");

    let mut bt_state = BtState::new(&tree, 16);
    let mut bt_handler = RoverSimpleHandler;
    let mut clock = DecisionClock::new(2).expect("valid interval");
    let mut rng = DecisionRng::new(0x1234_5678, 1);
    let mut bb: Blackboard<u16, Coord2> = Blackboard::new();
    let mut memory: MemoryStore<Coord2, SurveyTag> = MemoryStore::new(8).expect("valid capacity");
    let mut ctx = RoverSimpleCtx { pos: Coord2::new(1, 1), target: None, stuck: StuckMonitor::new(), reroutes: 0 };

    let mut trajectory = Vec::new();
    let mut digest = Hasher64::new();

    for tick in 0..16_u64 {
        let _ = bb.sync(1, tick).expect("valid bb sync");
        let mut mask = vec![false; 10 * 10];
        for y in 0..10_i32 {
            for x in 0..10_i32 {
                mask[(y * 10 + x) as usize] = ctx.pos.chebyshev(Coord2::new(x, y)) <= 3;
            }
        }
        let vis = GridVisibility::new(10, 10, &mask).expect("valid vis");
        let mut raw = vec![Stimulus {
            subject: SubjectId(10),
            channel: SenseChannel::Sight,
            position: Coord2::new(3, 2),
            payload: SurveyTag::Beacon,
            intensity: 80,
        }];
        // Hidden anomaly strictly outside visibility (rover never goes past x=4, y=3).
        raw.push(Stimulus {
            subject: SubjectId(99),
            channel: SenseChannel::Sight,
            position: if mutate_hidden { Coord2::new(9, 9) } else { Coord2::new(8, 8) },
            payload: if mutate_hidden { SurveyTag::Hazard } else { SurveyTag::Beacon },
            intensity: if mutate_hidden { 500 } else { 10 },
        });
        if mutate_hidden {
            raw.push(Stimulus {
                subject: SubjectId(100),
                channel: SenseChannel::Sight,
                position: Coord2::new(9, 0),
                payload: SurveyTag::Hazard,
                intensity: 300,
            });
        }

        let snap =
            PerceptionSnapshot::collect(1, tick, raw, &|s: &Stimulus<Coord2, SurveyTag>| vis.is_visible(s.position));
        let _ = memory.ingest(&snap, |_| 20, |_| false).expect("valid memory ingest");

        if matches!(clock.poll(1, tick), ClockAction::ResetAndRun | ClockAction::Run) {
            let mut opts = vec![ScoredOption::with_band(1_u16, 1, 50), ScoredOption::with_band(2_u16, 1, 40)];
            if let Some(fact) = memory.facts().first() {
                bb.set(1, fact.position, tick, Some(6));
                opts.push(ScoredOption::with_band(3_u16, 2, 90));
            }
            let current = ctx.target.map(|_| 3_u16);
            let chosen = select_with_hysteresis(current, 10, &opts);
            ctx.target = match chosen {
                Some(3) => bb.get(&1, tick).copied(),
                Some(_) => {
                    let pick = select_weighted(&[WeightedOption::new(1_u8, 3), WeightedOption::new(2_u8, 1)], &mut rng);
                    Some(if pick == Some(1) { Coord2::new(2, 2) } else { Coord2::new(2, 1) })
                }
                None => None,
            };
        }

        let _ = bt_state.tick(&tree, &mut ctx, &mut bt_handler, 1, tick).expect("valid bt tick");
        trajectory.push(ctx.pos);

        digest.mix_u64(snap.digest_with(
            |h, p| {
                h.mix_i32(p.x);
                h.mix_i32(p.y);
            },
            |h, t| h.mix_u8(t.code()),
        ));
        digest.mix_u64(memory.digest_with(
            |h, p| {
                h.mix_i32(p.x);
                h.mix_i32(p.y);
            },
            |h, t| h.mix_u8(t.code()),
        ));
        digest.mix_u64(clock.digest());
        digest.mix_u64(bt_state.digest());
        digest.mix_i32(ctx.pos.x);
        digest.mix_i32(ctx.pos.y);
        digest.mix_u64(ctx.reroutes as u64);
    }

    (digest.finish(), trajectory)
}

#[test]
fn expedition_fog_anti_cheat_paired_counterexample() {
    let (digest_a, traj_a) = run_expedition_pair(false);
    let (digest_b, traj_b) = run_expedition_pair(true);
    assert_eq!(digest_a, digest_b, "hidden surface hazards must not alter expedition decisions");
    assert_eq!(traj_a, traj_b, "rover path must be bit-for-bit identical under hidden-world mutation");
    assert!(traj_a.contains(&Coord2::new(3, 2)), "rover must actually reach the observed beacon");
}

// ---------------------------------------------------------------------------
// Test 3: No Hidden Handle Leakage After Sight Loss & Ghost Disproof
// ---------------------------------------------------------------------------

#[test]
fn stealth_no_hidden_handle_leak_and_ghost_disproof() {
    let secret_subject = SubjectId(3_735_928_559); // 0xDEAD_BEEF
    let remembered_cell = Coord2::new(5, 4);
    let hidden_escape_cell = Coord2::new(11, 0);

    let mut memory: MemoryStore<Coord2, SecurityTag> = MemoryStore::new(4).expect("valid capacity");

    // Tick 1: cell (5, 4) is visible; both Sound and Sight arrive for the same subject.
    // Sight (precedence 5) must beat Sound (precedence 3) during consolidation.
    let mut mask_t1 = vec![false; 12 * 6];
    mask_t1[(remembered_cell.y * 12 + remembered_cell.x) as usize] = true;
    let vis_t1 = GridVisibility::new(12, 6, &mask_t1).expect("valid vis");
    assert!(vis_t1.is_visible(remembered_cell));
    assert!(!vis_t1.is_visible(hidden_escape_cell));

    let raw_t1 = [
        Stimulus {
            subject: secret_subject,
            channel: SenseChannel::Sound,
            position: Coord2::new(5, 3),
            payload: SecurityTag::Footstep,
            intensity: 999,
        },
        Stimulus {
            subject: secret_subject,
            channel: SenseChannel::Sight,
            position: remembered_cell,
            payload: SecurityTag::Intruder,
            intensity: 50,
        },
    ];
    let snap_t1 = PerceptionSnapshot::collect(1, 1, raw_t1, &|s: &Stimulus<Coord2, SecurityTag>| match s.channel {
        SenseChannel::Sight => vis_t1.is_visible(s.position),
        SenseChannel::Sound => true,
        _ => false,
    });
    let r1 = memory.ingest(&snap_t1, |_| 100, |_| false).expect("valid ingest");
    assert_eq!(r1.active, 1);

    let facts_t1 = memory.facts();
    assert_eq!(facts_t1.len(), 1);
    assert_eq!(facts_t1[0].position, remembered_cell);
    assert_eq!(facts_t1[0].channel, SenseChannel::Sight);

    // Verify Debug output of MemoryStore and MemoryFact never leaks SubjectId.
    let store_debug = format!("{memory:?}");
    let facts_debug = format!("{facts_t1:?}");
    assert!(store_debug.contains("<hidden>"), "internal key must be redacted in Debug");
    assert!(!store_debug.contains("3735928559"), "MemoryStore Debug must not leak SubjectId");
    assert!(!facts_debug.contains("3735928559"), "MemoryFact Debug must not leak SubjectId");

    // Tick 2: (5, 4) leaves visibility while intruder escapes to hidden cell (11, 0).
    let mask_t2 = vec![false; 12 * 6];
    let vis_t2 = GridVisibility::new(12, 6, &mask_t2).expect("valid vis");
    let raw_t2 = [Stimulus {
        subject: secret_subject,
        channel: SenseChannel::Sight,
        position: hidden_escape_cell,
        payload: SecurityTag::Intruder,
        intensity: 100,
    }];
    let snap_t2 =
        PerceptionSnapshot::collect(1, 2, raw_t2, &|s: &Stimulus<Coord2, SecurityTag>| vis_t2.is_visible(s.position));
    assert!(snap_t2.is_empty());

    let r2 = memory
        .ingest(&snap_t2, |_| 100, |f: &MemoryFact<Coord2, SecurityTag>| vis_t2.is_visible(f.position))
        .expect("valid ingest");
    assert_eq!(r2.disproved, 0);
    assert_eq!(r2.active, 1);
    // Guard only knows the remembered Coord2, never the intruder's new hidden location.
    assert_eq!(memory.facts()[0].position, remembered_cell);
    assert_eq!(memory.facts()[0].age(2), 1);

    // Tick 3: Guard walks up and re-illuminates (5, 4); intruder is still at hidden (11, 0).
    // Even though TTL is 100 ticks, illuminating the empty cell disproves the ghost immediately.
    let mut mask_t3 = vec![false; 12 * 6];
    mask_t3[(remembered_cell.y * 12 + remembered_cell.x) as usize] = true;
    let vis_t3 = GridVisibility::new(12, 6, &mask_t3).expect("valid vis");
    let snap_t3 =
        PerceptionSnapshot::collect(1, 3, raw_t2, &|s: &Stimulus<Coord2, SecurityTag>| vis_t3.is_visible(s.position));
    assert!(snap_t3.is_empty());

    let r3 = memory
        .ingest(
            &snap_t3,
            |_| 100,
            |f| {
                vis_t3.is_visible(f.position)
                    && !snap_t3.by_channel(SenseChannel::Sight).any(|s| s.position == f.position)
            },
        )
        .expect("valid ingest");
    assert_eq!(r3.disproved, 1, "illuminating empty remembered cell must disprove belief immediately");
    assert_eq!(r3.active, 0);
    assert!(memory.is_empty());

    // Footprint visibility helper checks (partial vs full visibility).
    let fp = Footprint2::rect(Coord2::new(5, 4), 2, 1);
    assert!(vis_t3.footprint_visible(fp));
    assert!(!vis_t3.footprint_fully_visible(fp));
    mask_t3[(4 * 12 + 6) as usize] = true;
    let vis_both = GridVisibility::new(12, 6, &mask_t3).expect("valid vis");
    assert!(vis_both.footprint_fully_visible(fp));
}

// ---------------------------------------------------------------------------
// Test 4: Input Permutation Invariance (Perception, Memory, Scored, Weighted)
// ---------------------------------------------------------------------------

fn permutations<T: Clone>(base: &[T]) -> Vec<Vec<T>> {
    let mut out = Vec::new();
    out.push(base.to_vec());

    let mut rev = base.to_vec();
    rev.reverse();
    out.push(rev);

    if base.len() > 2 {
        let mut rot = base.to_vec();
        rot.rotate_left(2);
        out.push(rot);

        let mut odd_even = Vec::with_capacity(base.len());
        for (i, item) in base.iter().enumerate() {
            if !i.is_multiple_of(2) {
                odd_even.push(item.clone());
            }
        }
        for (i, item) in base.iter().enumerate() {
            if i.is_multiple_of(2) {
                odd_even.push(item.clone());
            }
        }
        out.push(odd_even);
    }

    // Deterministic Fisher-Yates shuffle using DecisionRng.
    let mut rng = DecisionRng::new(0x9988_7766, 7);
    let mut shuffled = base.to_vec();
    for i in (1..shuffled.len()).rev() {
        let j = rng.next_bound((i + 1) as u64).expect("positive bound") as usize;
        shuffled.swap(i, j);
    }
    out.push(shuffled);
    out
}

#[test]
fn input_permutation_invariance_across_perception_memory_and_decisions() {
    // 1. Raw stimuli permutation invariance (with duplicate (subject, channel) & tie-breakers).
    let base_stimuli = [
        Stimulus {
            subject: SubjectId(3),
            channel: SenseChannel::Sight,
            position: Coord2::new(4, 2),
            payload: SecurityTag::Intruder,
            intensity: 80,
        },
        Stimulus {
            subject: SubjectId(3),
            channel: SenseChannel::Sight,
            position: Coord2::new(2, 2),
            payload: SecurityTag::Intruder,
            intensity: 80, // same intensity -> lowest position (2, 2) must win
        },
        Stimulus {
            subject: SubjectId(3),
            channel: SenseChannel::Sight,
            position: Coord2::new(9, 9),
            payload: SecurityTag::Intruder,
            intensity: 40, // lower intensity -> must lose
        },
        Stimulus {
            subject: SubjectId(1),
            channel: SenseChannel::Sound,
            position: Coord2::new(1, 5),
            payload: SecurityTag::Footstep,
            intensity: 60,
        },
        Stimulus {
            subject: SubjectId(2),
            channel: SenseChannel::Signal,
            position: Coord2::new(6, 1),
            payload: SecurityTag::DoorAlarm,
            intensity: 90,
        },
        Stimulus {
            subject: SubjectId(1),
            channel: SenseChannel::Sight,
            position: Coord2::new(1, 4),
            payload: SecurityTag::Intruder,
            intensity: 55,
        },
    ];

    let mut baseline_snap: Option<PerceptionSnapshot<Coord2, SecurityTag>> = None;
    let mut baseline_snap_digest = 0_u64;
    let mut baseline_mem_digest = 0_u64;
    let mut baseline_facts: Vec<MemoryFact<Coord2, SecurityTag>> = Vec::new();

    for perm in permutations(&base_stimuli) {
        let snap = PerceptionSnapshot::collect(1, 10, perm, &|_: &Stimulus<Coord2, SecurityTag>| true);
        let snap_digest = snap.digest_with(
            |h, p| {
                h.mix_i32(p.x);
                h.mix_i32(p.y);
            },
            |h, t| h.mix_u8(t.code()),
        );
        let mut mem: MemoryStore<Coord2, SecurityTag> = MemoryStore::new(8).expect("valid cap");
        let _ = mem.ingest(&snap, |_| 20, |_| false).expect("valid ingest");
        let mem_digest = mem.digest_with(
            |h, p| {
                h.mix_i32(p.x);
                h.mix_i32(p.y);
            },
            |h, t| h.mix_u8(t.code()),
        );
        let facts: Vec<_> = mem.facts().into_iter().cloned().collect();

        if let Some(ref expected) = baseline_snap {
            assert_eq!(&snap, expected, "PerceptionSnapshot must be invariant to stimulus order");
            assert_eq!(snap_digest, baseline_snap_digest);
            assert_eq!(mem_digest, baseline_mem_digest);
            assert_eq!(facts, baseline_facts);
        } else {
            assert_eq!(snap.len(), 4);
            baseline_snap = Some(snap);
            baseline_snap_digest = snap_digest;
            baseline_mem_digest = mem_digest;
            baseline_facts = facts;
        }
    }

    // 2. ScoredOption permutation invariance (bands, duplicate keys, ties, hysteresis).
    let base_scored = [
        ScoredOption::with_band(30_u16, 1, 50),
        ScoredOption::with_band(10_u16, 1, 50),
        ScoredOption::with_band(20_u16, 1, 60),
        ScoredOption::with_band(20_u16, 1, 45), // duplicate lower score
        ScoredOption::with_band(40_u16, 2, 10), // higher band wins over band 1
        ScoredOption::ineligible(5_u16),
    ];

    let expected_rank = [40_u16, 20, 10, 30];
    for perm in permutations(&base_scored) {
        assert_eq!(rank_options(&perm), expected_rank);
        assert_eq!(select_best(&perm), Some(40_u16));
        // Hysteresis within same band: 30 (+15 -> 65) beats 20 (60), but cannot beat higher band 40!
        assert_eq!(select_with_hysteresis(Some(30), 15, &perm), Some(40));
    }

    let same_band = [
        ScoredOption::with_band(1_u16, 1, 50),
        ScoredOption::with_band(2_u16, 1, 62),
        ScoredOption::with_band(3_u16, 1, 60),
    ];
    for perm in permutations(&same_band) {
        assert_eq!(select_with_hysteresis(Some(1), 15, &perm), Some(1), "margin 15 keeps current (65 > 62)");
        assert_eq!(select_with_hysteresis(Some(1), 10, &perm), Some(2), "margin 10 yields to rival (60 < 62)");
    }

    // 3. WeightedOption permutation invariance + u128 weight-sum overflow safety.
    let base_weighted = [
        WeightedOption::new(10_u16, 5),
        WeightedOption::new(20_u16, 0),
        WeightedOption::new(30_u16, 7),
        WeightedOption::new(10_u16, 3), // duplicate key sums to weight 8
        WeightedOption::new(40_u16, 2),
    ];

    let mut expected_draws: Option<Vec<Option<u16>>> = None;
    for perm in permutations(&base_weighted) {
        let mut rng = DecisionRng::new(0xCAFE_BABE, 3);
        let draws: Vec<Option<u16>> = (0..64).map(|_| select_weighted(&perm, &mut rng)).collect();
        assert!(draws.iter().all(|d| *d != Some(20)), "zero-weight option must never be selected");
        if let Some(ref base) = expected_draws {
            assert_eq!(&draws, base, "select_weighted must be invariant to input slice order");
        } else {
            expected_draws = Some(draws);
        }
    }

    let huge_weights = [WeightedOption::new(1_u8, u64::MAX), WeightedOption::new(2_u8, u64::MAX)];
    let mut rng_a = DecisionRng::new(42, 1);
    let mut rng_b = DecisionRng::new(42, 1);
    let pick_a = select_weighted(&huge_weights, &mut rng_a);
    let pick_b = select_weighted(&[huge_weights[1], huge_weights[0]], &mut rng_b);
    assert_eq!(pick_a, pick_b);
    assert!(pick_a.is_some());
}

// ---------------------------------------------------------------------------
// Test 5: FSM Legality, Self/Same-Tick Re-entry & Strict Hook Pairing
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FsmTestMode {
    Stay,
    RequestIllegal,
    RequestSelf,
    RequestPingPong,
    RequestLongChain,
}

#[derive(Default)]
struct HookAudit {
    enters: Vec<(SimTick, AlertLevel)>,
    exits: Vec<(SimTick, AlertLevel, AlertLevel)>,
}

struct StrictFsmHandler;

impl StateHandler<AlertLevel, FsmTestMode, HookAudit> for StrictFsmHandler {
    fn can_transition(&self, from: AlertLevel, to: AlertLevel) -> bool {
        matches!(
            (from, to),
            (AlertLevel::Patrol, AlertLevel::Suspicious)
                | (AlertLevel::Suspicious, AlertLevel::Patrol | AlertLevel::Alert)
                | (AlertLevel::Alert, AlertLevel::Search)
                | (AlertLevel::Search, AlertLevel::Return)
                | (AlertLevel::Return, AlertLevel::Patrol)
        )
    }

    fn on_enter(
        &mut self,
        state: AlertLevel,
        _prev: Option<AlertLevel>,
        _ctx: &mut FsmTestMode,
        tick: SimTick,
        out: &mut HookAudit,
    ) {
        out.enters.push((tick, state));
    }

    fn on_step(
        &mut self,
        state: AlertLevel,
        ctx: &mut FsmTestMode,
        _tick: SimTick,
        _dwell: u64,
        _out: &mut HookAudit,
    ) -> Option<Transition<AlertLevel>> {
        match *ctx {
            FsmTestMode::Stay => None,
            FsmTestMode::RequestIllegal => Some(Transition::new(AlertLevel::Search, 1)),
            FsmTestMode::RequestSelf => Some(Transition::new(state, 2)),
            FsmTestMode::RequestPingPong => match state {
                AlertLevel::Patrol => Some(Transition::new(AlertLevel::Suspicious, 3)),
                AlertLevel::Suspicious => Some(Transition::new(AlertLevel::Patrol, 4)),
                _ => None,
            },
            FsmTestMode::RequestLongChain => match state {
                AlertLevel::Patrol => Some(Transition::new(AlertLevel::Suspicious, 10)),
                AlertLevel::Suspicious => Some(Transition::new(AlertLevel::Alert, 11)),
                AlertLevel::Alert => Some(Transition::new(AlertLevel::Search, 12)),
                AlertLevel::Search => Some(Transition::new(AlertLevel::Return, 13)),
                AlertLevel::Return => None,
            },
        }
    }

    fn on_exit(
        &mut self,
        state: AlertLevel,
        next: AlertLevel,
        _ctx: &mut FsmTestMode,
        tick: SimTick,
        out: &mut HookAudit,
    ) {
        out.exits.push((tick, state, next));
    }
}

#[test]
fn fsm_legality_reentry_and_hook_pairing_counterexamples() {
    assert_eq!(StateMachine::new(AlertLevel::Patrol, 0, 8).unwrap_err(), AiError::InvalidThreshold);

    let mut fsm = StateMachine::new(AlertLevel::Patrol, 4, 16).expect("valid fsm");
    let mut handler = StrictFsmHandler;
    let mut audit = HookAudit::default();
    let mut mode = FsmTestMode::Stay;

    // Initial tick enters Patrol cleanly.
    let rep0 = fsm.step(1, 0, &mut mode, &mut handler, &mut audit).expect("initial step");
    assert_eq!(rep0.state, AlertLevel::Patrol);
    assert_eq!(audit.enters.len(), 1);
    assert_eq!(audit.exits.len(), 0);

    // 1. Illegal force_transition: Patrol -> Search is forbidden by can_transition.
    let err_illegal_force = fsm.force_transition(AlertLevel::Search, 9, &mut mode, &mut handler, 0, &mut audit);
    assert_eq!(err_illegal_force, Err(AiError::IllegalTransition));
    assert_eq!(fsm.state(), AlertLevel::Patrol);
    assert_eq!(audit.enters.len(), audit.exits.len() + 1);

    // 2. Self force_transition: Patrol -> Patrol is rejected as ReentrantTransition.
    let err_self_force = fsm.force_transition(AlertLevel::Patrol, 9, &mut mode, &mut handler, 0, &mut audit);
    assert_eq!(err_self_force, Err(AiError::ReentrantTransition));
    assert_eq!(fsm.state(), AlertLevel::Patrol);
    assert_eq!(audit.enters.len(), audit.exits.len() + 1);

    // 3. Illegal transition via step.
    mode = FsmTestMode::RequestIllegal;
    assert_eq!(fsm.step(1, 1, &mut mode, &mut handler, &mut audit), Err(AiError::IllegalTransition));
    assert_eq!(fsm.state(), AlertLevel::Patrol);
    assert_eq!(audit.enters.len(), audit.exits.len() + 1);

    // 4. Self-transition via step.
    mode = FsmTestMode::RequestSelf;
    assert_eq!(fsm.step(1, 2, &mut mode, &mut handler, &mut audit), Err(AiError::ReentrantTransition));
    assert_eq!(fsm.state(), AlertLevel::Patrol);
    assert_eq!(audit.enters.len(), audit.exits.len() + 1);

    // 5. Same-tick A -> B -> A re-entry: Patrol -> Suspicious (legal) -> Patrol (legal edge, same-tick revisit!).
    mode = FsmTestMode::RequestPingPong;
    assert_eq!(fsm.step(1, 3, &mut mode, &mut handler, &mut audit), Err(AiError::ReentrantTransition));
    assert_eq!(fsm.state(), AlertLevel::Suspicious, "first valid hop completed before re-entrant hop was rejected");
    assert_eq!(audit.enters.len(), audit.exits.len() + 1, "enter/exit pairing must remain exact after rejection");

    // Verify clean reset_with invokes on_exit for the active state.
    fsm.reset_with(2, 0, &mut mode, &mut handler, &mut audit);
    assert_eq!(audit.enters.len(), audit.exits.len(), "reset_with must pair exit for active state");

    // 6. Transition limit exceeded counterexample.
    let mut limited = StateMachine::new(AlertLevel::Patrol, 2, 16).expect("valid fsm");
    let mut audit_lim = HookAudit::default();
    let mut chain_mode = FsmTestMode::RequestLongChain;
    assert_eq!(
        limited.step(1, 0, &mut chain_mode, &mut handler, &mut audit_lim),
        Err(AiError::TransitionLimitExceeded { limit: 2 })
    );
    assert_eq!(audit_lim.enters.len(), audit_lim.exits.len() + 1);
}

// ---------------------------------------------------------------------------
// Test 6: BT Preemption, Innermost-First Abort, Clean Resume, Timeout, Cooldown
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PreemptCond {
    AlarmActive,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PreemptAct {
    HandleAlarm,
    StepA,
    StepB,
    LongScan,
    Ping,
}

struct PreemptCtx {
    alarm_active: bool,
    hold_step_b_after_first: bool,
    step_b_completions: usize,
    record_actions: bool,
    executed: Vec<PreemptAct>,
    aborted: Vec<(PreemptAct, AbortReason, SimTick)>,
    ping_count: usize,
}

struct PreemptHandler;

impl BtHandler<PreemptCond, PreemptAct, PreemptCtx> for PreemptHandler {
    fn eval_condition(&mut self, cond: &PreemptCond, ctx: &PreemptCtx, _tick: SimTick) -> bool {
        match *cond {
            PreemptCond::AlarmActive => ctx.alarm_active,
        }
    }

    fn tick_action(&mut self, action: &PreemptAct, ctx: &mut PreemptCtx, _tick: SimTick) -> BtStatus {
        if ctx.record_actions {
            ctx.executed.push(*action);
        }
        match *action {
            PreemptAct::HandleAlarm => BtStatus::Running,
            PreemptAct::StepA => BtStatus::Success,
            PreemptAct::StepB => {
                if ctx.hold_step_b_after_first && ctx.step_b_completions >= 1 {
                    BtStatus::Running
                } else {
                    ctx.step_b_completions += 1;
                    BtStatus::Success
                }
            }
            PreemptAct::LongScan => BtStatus::Running,
            PreemptAct::Ping => {
                ctx.ping_count += 1;
                BtStatus::Success
            }
        }
    }

    fn abort_action(&mut self, action: &PreemptAct, ctx: &mut PreemptCtx, reason: AbortReason, tick: SimTick) {
        ctx.aborted.push((*action, reason, tick));
    }
}

#[test]
fn bt_preemption_innermost_abort_and_clean_resume_counterexample() {
    let mut b = BtBuilder::new();
    let handle_alarm = b.action(PreemptAct::HandleAlarm);
    let alarm_branch = b.guard(PreemptCond::AlarmActive, handle_alarm);

    let step_a = b.action(PreemptAct::StepA);
    let step_b = b.action(PreemptAct::StepB);
    let seq = b.sequence([step_a, step_b]);
    let repeat = b.repeat(2, seq);

    let root = b.reactive_selector([alarm_branch, repeat]);
    let tree = b.build(root).expect("valid tree");

    let mut state = BtState::new(&tree, 128);
    let mut handler = PreemptHandler;
    let mut ctx = PreemptCtx {
        alarm_active: false,
        hold_step_b_after_first: true,
        step_b_completions: 0,
        record_actions: false,
        executed: Vec::new(),
        aborted: Vec::new(),
        ping_count: 0,
    };

    // Ticks 1..=2: Complete iteration 0 of Repeat(2) and pause inside iteration 1 at StepB (Running).
    assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 1), Ok(BtStatus::Running));
    assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 2), Ok(BtStatus::Running));
    assert_eq!(ctx.step_b_completions, 1);
    assert!(state.is_running(step_b), "StepB must be running before preemption");
    assert!(state.is_running(seq), "Sequence must be running before preemption");
    assert!(state.is_running(repeat), "Repeat must be running before preemption");

    // Tick 3: Alarm activates! ReactiveSelector must preempt Repeat/Sequence/StepB cleanly.
    ctx.alarm_active = true;
    assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 3), Ok(BtStatus::Running));
    assert_eq!(ctx.aborted, [(PreemptAct::StepB, AbortReason::Preempted, 3)]);
    assert!(!state.is_running(step_b), "StepB must not remain running after preemption");
    assert!(!state.is_running(seq), "Sequence must not remain running after preemption");
    assert!(!state.is_running(repeat), "Repeat must not remain running after preemption");
    assert!(state.is_running(handle_alarm));

    // Verify innermost-first post-order in trace if ancestors also emitted Aborted events on tick 3.
    let abort_nodes_t3: Vec<NodeId> = state
        .trace()
        .iter()
        .filter(|ev| ev.tick == 3 && ev.kind == BtTraceKind::Aborted(AbortReason::Preempted))
        .map(|ev| ev.node)
        .collect();
    if let (Some(pos_leaf), Some(pos_seq)) =
        (abort_nodes_t3.iter().position(|&n| n == step_b), abort_nodes_t3.iter().position(|&n| n == seq))
    {
        assert!(pos_leaf < pos_seq, "leaf action must abort before enclosing Sequence");
    }
    if let (Some(pos_seq), Some(pos_rep)) =
        (abort_nodes_t3.iter().position(|&n| n == seq), abort_nodes_t3.iter().position(|&n| n == repeat))
    {
        assert!(pos_seq < pos_rep, "Sequence must abort before enclosing Repeat");
    }

    // Tick 4+: Clear alarm and allow StepB to succeed. Resuming Repeat(2) must restart cleanly
    // from StepA and execute 2 full iterations (proving child_cursor == 0 and completed_runs == 0).
    ctx.alarm_active = false;
    ctx.hold_step_b_after_first = false;
    ctx.record_actions = true;

    let mut finished = false;
    for tick in 4..14_u64 {
        let status = state.tick(&tree, &mut ctx, &mut handler, 1, tick).expect("valid resume tick");
        if status == BtStatus::Success {
            finished = true;
            break;
        }
    }
    assert!(finished, "Repeat(2) must complete cleanly after resume");
    assert_eq!(
        ctx.executed,
        [PreemptAct::StepA, PreemptAct::StepB, PreemptAct::StepA, PreemptAct::StepB],
        "resuming preempted Repeat(Sequence) must restart at StepA with zero residual progress"
    );

    // Timeout abort verification.
    let mut tb = BtBuilder::new();
    let scan = tb.action(PreemptAct::LongScan);
    let timed = tb.timeout(3, scan);
    let timeout_tree = tb.build(timed).expect("valid timeout tree");
    let mut timeout_state = BtState::new(&timeout_tree, 32);
    ctx.aborted.clear();
    let mut timed_out = false;
    for tick in 0..=5_u64 {
        if timeout_state.tick(&timeout_tree, &mut ctx, &mut handler, 1, tick).expect("tick") == BtStatus::Failure {
            timed_out = true;
            break;
        }
    }
    assert!(timed_out, "Timeout(3) must fail after max_ticks");
    assert_eq!(ctx.aborted.len(), 1);
    assert_eq!(ctx.aborted[0].0, PreemptAct::LongScan);
    assert_eq!(ctx.aborted[0].1, AbortReason::Timeout);

    // Cooldown lockout & epoch-reset clearing verification.
    let mut cb = BtBuilder::new();
    let ping = cb.action(PreemptAct::Ping);
    let cd = cb.cooldown(5, CooldownPolicy::OnSuccess, ping);
    let cd_tree = cb.build(cd).expect("valid cooldown tree");
    let mut cd_state = BtState::new(&cd_tree, 16);
    assert_eq!(cd_state.tick(&cd_tree, &mut ctx, &mut handler, 1, 10), Ok(BtStatus::Success));
    assert_eq!(ctx.ping_count, 1);
    assert_eq!(cd_state.tick(&cd_tree, &mut ctx, &mut handler, 1, 12), Ok(BtStatus::Failure));
    assert_eq!(ctx.ping_count, 1, "action must remain locked out during cooldown");
    assert_eq!(cd_state.tick(&cd_tree, &mut ctx, &mut handler, 2, 0), Ok(BtStatus::Success));
    assert_eq!(ctx.ping_count, 2, "epoch reset must clear cooldown immediately");
}

// ---------------------------------------------------------------------------
// Test 7: BT Structural Validation & StateTreeMismatch Counterexamples
// ---------------------------------------------------------------------------

#[test]
fn bt_structural_validation_counterexamples() {
    // Empty composite rejected.
    let mut b_empty: BtBuilder<u8, u8> = BtBuilder::new();
    let seq = b_empty.sequence([]);
    assert_eq!(b_empty.build(seq), Err(AiError::EmptyComposite { node: seq }));

    // Out-of-bounds child node rejected.
    let mut b_oob: BtBuilder<u8, u8> = BtBuilder::new();
    let bad = b_oob.invert(NodeId(99));
    assert_eq!(b_oob.build(bad), Err(AiError::InvalidNode { node: NodeId(99) }));

    // Shared node (DAG) rejected.
    let mut b_shared: BtBuilder<u8, u8> = BtBuilder::new();
    let leaf = b_shared.action(1);
    let root = b_shared.sequence([leaf, leaf]);
    assert_eq!(b_shared.build(root), Err(AiError::SharedNode { node: leaf }));

    // Cycle rejected.
    let mut b_cycle: BtBuilder<u8, u8> = BtBuilder::new();
    let n0 = b_cycle.invert(NodeId(1));
    let _n1 = b_cycle.invert(n0);
    assert!(matches!(b_cycle.build(n0), Err(AiError::CycleDetected { .. })));

    // Zero duration / repeat count rejected.
    let mut b_dur: BtBuilder<u8, u8> = BtBuilder::new();
    let act = b_dur.action(1);
    let rep0 = b_dur.repeat(0, act);
    assert_eq!(b_dur.build(rep0), Err(AiError::InvalidDuration));

    // Invalid parallel threshold rejected.
    let mut b_par: BtBuilder<u8, u8> = BtBuilder::new();
    let a1 = b_par.action(1);
    let par = b_par.parallel([a1], 2, 1);
    assert_eq!(b_par.build(par), Err(AiError::InvalidThreshold));

    // Mismatched BtState length rejected without panic.
    let mut b_small: BtBuilder<PreemptCond, PreemptAct> = BtBuilder::new();
    let s0 = b_small.action(PreemptAct::StepA);
    let small_tree = b_small.build(s0).expect("valid small tree");

    let mut b_big: BtBuilder<PreemptCond, PreemptAct> = BtBuilder::new();
    let k0 = b_big.action(PreemptAct::StepA);
    let k1 = b_big.action(PreemptAct::StepB);
    let big_root = b_big.sequence([k0, k1]);
    let big_tree = b_big.build(big_root).expect("valid big tree");

    let mut small_state = BtState::new(&small_tree, 8);
    let mut handler = PreemptHandler;
    let mut ctx = PreemptCtx {
        alarm_active: false,
        hold_step_b_after_first: false,
        step_b_completions: 0,
        record_actions: false,
        executed: Vec::new(),
        aborted: Vec::new(),
        ping_count: 0,
    };
    assert_eq!(
        small_state.tick(&big_tree, &mut ctx, &mut handler, 1, 0),
        Err(AiError::StateTreeMismatch { expected_nodes: 3, state_nodes: 1 })
    );
}

// ---------------------------------------------------------------------------
// Test 8: Epoch Restart, Tick Rewind, Stale Epoch, ScopedHandle & u64::MAX TTL
// ---------------------------------------------------------------------------

fn build_running_and_cooldown_tree() -> BehaviorTree<PreemptCond, PreemptAct> {
    let mut b = BtBuilder::new();
    let ping = b.action(PreemptAct::Ping);
    let ping_cd = b.cooldown(100, CooldownPolicy::OnSuccess, ping);
    let ping_ok = b.always_succeed(ping_cd);
    let scan = b.action(PreemptAct::LongScan);
    let root = b.sequence([ping_ok, scan]);
    b.build(root).expect("valid tree")
}

#[test]
fn epoch_restart_tick_rewind_stale_epoch_and_u64_max_ttl_boundary() {
    // Part A: u64::MAX TTL boundary (no overflow panic, elapsed-tick semantics preserved).
    {
        let mut bb: Blackboard<u16, u32> = Blackboard::new();
        let _ = bb.sync(1, 10).expect("sync");
        bb.set(1, 100, 10, Some(u64::MAX));
        bb.set(2, 200, 10, Some(5));
        assert_eq!(bb.get(&1, 10), Some(&100));
        assert_eq!(bb.get(&1, u64::MAX - 1), Some(&100));
        assert_eq!(bb.get(&1, u64::MAX), Some(&100), "u64::MAX - 10 < u64::MAX must remain alive without overflow");
        assert_eq!(bb.get(&2, u64::MAX), None);
        assert_eq!(bb.purge_expired(u64::MAX), 1);
        assert_eq!(bb.len(), 1);

        let mut mem: MemoryStore<Coord2, SecurityTag> = MemoryStore::new(4).expect("valid cap");
        let stim = [Stimulus {
            subject: SubjectId(7),
            channel: SenseChannel::Sight,
            position: Coord2::new(2, 2),
            payload: SecurityTag::Intruder,
            intensity: 50,
        }];
        let snap10 = PerceptionSnapshot::collect(1, 10, stim, &|_: &Stimulus<Coord2, SecurityTag>| true);
        let _ = mem.ingest(&snap10, |_| u64::MAX, |_| false).expect("ingest 10");

        let empty_near_max =
            PerceptionSnapshot::collect(1, u64::MAX - 1, [], &|_: &Stimulus<Coord2, SecurityTag>| true);
        let rep_near = mem.ingest(&empty_near_max, |_| u64::MAX, |_| false).expect("ingest near max");
        assert_eq!(rep_near.expired, 0);
        assert_eq!(rep_near.active, 1);

        let empty_max = PerceptionSnapshot::collect(1, u64::MAX, [], &|_: &Stimulus<Coord2, SecurityTag>| true);
        let rep_max = mem.ingest(&empty_max, |_| u64::MAX, |_| false).expect("ingest max");
        assert_eq!(rep_max.expired, 0, "u64::MAX.saturating_sub(10) < u64::MAX must not expire or overflow");
        assert_eq!(rep_max.active, 1);

        let mut bus: EventBus<u32> = EventBus::new(4).expect("valid bus");
        let _ = bus.publish(1, 10, 5, None, 99).expect("publish");
        assert_eq!(bus.expire(u64::MAX, u64::MAX), 0);
        assert_eq!(bus.len(), 1);
    }

    // Part B: Tick rewind within same epoch wipes transient state cleanly.
    let tree = build_running_and_cooldown_tree();
    let mut mem: MemoryStore<Coord2, SecurityTag> = MemoryStore::new(4).expect("cap");
    let mut bb: Blackboard<u16, u32> = Blackboard::new();
    let mut bus: EventBus<u32> = EventBus::new(8).expect("cap");
    let mut cursor = EventCursor::new();
    let mut fsm = StateMachine::new(AlertLevel::Patrol, 4, 16).expect("fsm");
    let mut fsm_handler = StrictFsmHandler;
    let mut fsm_audit = HookAudit::default();
    let mut fsm_mode = FsmTestMode::Stay;
    let mut bt_state = BtState::new(&tree, 32);
    let mut bt_handler = PreemptHandler;
    let mut bt_ctx = PreemptCtx {
        alarm_active: false,
        hold_step_b_after_first: false,
        step_b_completions: 0,
        record_actions: false,
        executed: Vec::new(),
        aborted: Vec::new(),
        ping_count: 0,
    };
    let mut clock = DecisionClock::new(5).expect("interval");

    // Populate state in (epoch = 1, tick = 10..=20).
    let stim = [Stimulus {
        subject: SubjectId(11),
        channel: SenseChannel::Sight,
        position: Coord2::new(3, 3),
        payload: SecurityTag::Intruder,
        intensity: 80,
    }];
    let snap20 = PerceptionSnapshot::collect(1, 20, stim, &|_: &Stimulus<Coord2, SecurityTag>| true);
    let _ = mem.ingest(&snap20, |_| 50, |_| false).expect("ingest");
    let _ = bb.sync(1, 20).expect("bb sync");
    bb.set(1, 777, 20, Some(50));
    let _ = bus.publish(1, 20, 5, None, 1001).expect("publish");
    assert_eq!(bus.read(&mut cursor).len(), 1);
    let _ = fsm.step(1, 10, &mut fsm_mode, &mut fsm_handler, &mut fsm_audit).expect("fsm enter");
    fsm.force_transition(AlertLevel::Suspicious, 1, &mut fsm_mode, &mut fsm_handler, 20, &mut fsm_audit)
        .expect("force to suspicious");
    let _ = fsm.step(1, 20, &mut fsm_mode, &mut fsm_handler, &mut fsm_audit).expect("fsm tick 20");
    assert_eq!(bt_state.tick(&tree, &mut bt_ctx, &mut bt_handler, 1, 20), Ok(BtStatus::Running));
    assert_eq!(bt_ctx.ping_count, 1);
    assert_eq!(clock.poll(1, 20), ClockAction::ResetAndRun);

    // Rewind tick from 20 -> 5 in epoch 1.
    let empty5 = PerceptionSnapshot::collect(1, 5, [], &|_: &Stimulus<Coord2, SecurityTag>| true);
    let mem_rewind = mem.ingest(&empty5, |_| 50, |_| false).expect("mem rewind");
    assert!(mem_rewind.reset, "MemoryStore must reset on tick rewind");
    assert!(mem.is_empty());

    assert_eq!(bb.sync(1, 5), Ok(true), "Blackboard must reset on tick rewind");
    assert!(bb.is_empty());

    let _ = bus.publish(1, 5, 5, None, 2002).expect("bus rewind");
    assert_eq!(bus.len(), 1, "EventBus must wipe prior events on tick rewind");
    assert_eq!(bus.events()[0].payload, 2002);

    let fsm_rewind = fsm.step(1, 5, &mut fsm_mode, &mut fsm_handler, &mut fsm_audit).expect("fsm rewind");
    assert!(fsm_rewind.reset, "StateMachine must reset on tick rewind");
    assert_eq!(fsm.state(), AlertLevel::Patrol);
    assert!(fsm.history().is_empty());

    bt_ctx.aborted.clear();
    assert_eq!(bt_state.tick(&tree, &mut bt_ctx, &mut bt_handler, 1, 5), Ok(BtStatus::Running));
    assert!(
        bt_ctx.aborted.iter().any(|&(act, reason, _)| act == PreemptAct::LongScan && reason == AbortReason::Reset),
        "BtState must abort running actions with AbortReason::Reset on tick rewind"
    );
    assert_eq!(bt_ctx.ping_count, 2, "cooldown must be cleared on tick rewind");
    assert_eq!(clock.poll(1, 5), ClockAction::ResetAndRun);

    // Part C: Epoch advance (epoch 1 -> 2) wipes state & invalidates prior ScopedHandle.
    let snap15 = PerceptionSnapshot::collect(1, 15, stim, &|_: &Stimulus<Coord2, SecurityTag>| true);
    let _ = mem.ingest(&snap15, |_| 50, |_| false).expect("ep1 populate");
    bb.set(2, 888, 15, Some(50));
    let _ = bus.publish(1, 15, 5, None, 3003).expect("ep1 publish");
    cursor.reset();
    assert_eq!(bus.read(&mut cursor).len(), 2); // catches up cursor to epoch 1
    fsm.force_transition(AlertLevel::Suspicious, 2, &mut fsm_mode, &mut fsm_handler, 15, &mut fsm_audit)
        .expect("ep1 transition");
    assert_eq!(bt_state.tick(&tree, &mut bt_ctx, &mut bt_handler, 1, 15), Ok(BtStatus::Running));
    assert_eq!(clock.poll(1, 15), ClockAction::Run);

    let ep1_handle = ScopedHandle::new(1, AgentId(42));
    let ep2_handle = ScopedHandle::new(2, AgentId(42));
    assert_eq!(ep1_handle.resolve(1), Ok(AgentId(42)));
    assert_eq!(ep1_handle.resolve(2), Err(AiError::StaleEpoch { expected: 2, got: 1 }));
    assert_eq!(ep2_handle.resolve(2), Ok(AgentId(42)));

    let empty_ep2 = PerceptionSnapshot::collect(2, 0, [], &|_: &Stimulus<Coord2, SecurityTag>| true);
    let mem_ep2 = mem.ingest(&empty_ep2, |_| 50, |_| false).expect("mem ep2");
    assert!(mem_ep2.reset);
    assert!(mem.is_empty());

    assert_eq!(bb.sync(2, 0), Ok(true));
    assert!(bb.is_empty());

    let _ = bus.publish(2, 0, 8, None, 4004).expect("bus ep2");
    // Un-reset Epoch-1 EventCursor must auto-reset across epoch advance and read only Epoch-2 events.
    let ep2_events = bus.read(&mut cursor);
    assert_eq!(ep2_events.len(), 1);
    assert_eq!(ep2_events[0].payload, 4004);

    let fsm_ep2 = fsm.step(2, 0, &mut fsm_mode, &mut fsm_handler, &mut fsm_audit).expect("fsm ep2");
    assert!(fsm_ep2.reset);
    assert_eq!(fsm.state(), AlertLevel::Patrol);
    assert_eq!(fsm.epoch(), Some(2));

    bt_ctx.aborted.clear();
    let prev_pings = bt_ctx.ping_count;
    assert_eq!(bt_state.tick(&tree, &mut bt_ctx, &mut bt_handler, 2, 0), Ok(BtStatus::Running));
    assert!(
        bt_ctx.aborted.iter().any(|&(act, reason, _)| act == PreemptAct::LongScan && reason == AbortReason::Reset),
        "BtState must abort active nodes with AbortReason::Reset on epoch advance"
    );
    assert_eq!(bt_ctx.ping_count, prev_pings + 1, "epoch advance must clear cooldown");
    assert_eq!(clock.poll(2, 0), ClockAction::ResetAndRun);

    // Part D: Stale epoch (epoch 1 < active epoch 2) rejected everywhere without mutating Epoch-2 state.
    let ep2_stim = PerceptionSnapshot::collect(2, 1, stim, &|_: &Stimulus<Coord2, SecurityTag>| true);
    let _ = mem.ingest(&ep2_stim, |_| 50, |_| false).expect("ep2 mem entry");
    bb.set(9, 999, 1, Some(50));

    let stale_snap = PerceptionSnapshot::collect(1, 99, [], &|_: &Stimulus<Coord2, SecurityTag>| true);
    assert_eq!(mem.ingest(&stale_snap, |_| 50, |_| false), Err(AiError::StaleEpoch { expected: 2, got: 1 }));
    assert_eq!(mem.len(), 1, "stale epoch must not mutate MemoryStore");

    assert_eq!(bb.sync(1, 99), Err(AiError::StaleEpoch { expected: 2, got: 1 }));
    assert_eq!(bb.get(&9, 1), Some(&999), "stale epoch must not mutate Blackboard");

    assert_eq!(bus.publish(1, 99, 10, None, 5005), Err(AiError::StaleEpoch { expected: 2, got: 1 }));
    assert_eq!(bus.len(), 1, "stale epoch must not mutate EventBus");

    assert_eq!(
        fsm.step(1, 99, &mut fsm_mode, &mut fsm_handler, &mut fsm_audit),
        Err(AiError::StaleEpoch { expected: 2, got: 1 })
    );
    assert_eq!(fsm.epoch(), Some(2));

    assert_eq!(
        bt_state.tick(&tree, &mut bt_ctx, &mut bt_handler, 1, 99),
        Err(AiError::StaleEpoch { expected: 2, got: 1 })
    );
    assert_eq!(bt_state.epoch(), Some(2));

    assert_eq!(clock.poll(1, 99), ClockAction::StaleEpoch);
    assert_eq!(clock.epoch(), Some(2));
}

// ---------------------------------------------------------------------------
// Test 9: EventBus Priority Eviction & Independent Cursors
// ---------------------------------------------------------------------------

#[test]
fn event_bus_priority_eviction_and_independent_cursors() {
    assert_eq!(EventBus::<u16>::new(0).unwrap_err(), AiError::InvalidCapacity);

    let mut bus: EventBus<u16> = EventBus::new(2).expect("valid bus");
    assert!(bus.publish(1, 1, 1, Some(AgentId(1)), 101).expect("pub 1").is_some());
    assert!(bus.publish(1, 2, 5, Some(AgentId(2)), 102).expect("pub 2").is_some());

    // Capacity is 2: priority 9 evicts lowest-priority oldest (priority 1, payload 101).
    assert!(bus.publish(1, 3, 9, None, 103).expect("pub 3").is_some());
    assert_eq!(bus.len(), 2);
    assert!(bus.dropped_count() >= 1);

    // Priority 2 is lower than both stored priorities (5, 9), so incoming event is dropped.
    assert_eq!(bus.publish(1, 4, 2, None, 104).expect("pub 4"), None);
    assert_eq!(bus.len(), 2);

    let mut prio_cursor = EventCursor::new();
    let mut chrono_cursor = EventCursor::new();

    let by_prio: Vec<u16> = bus.read_by_priority(&mut prio_cursor).into_iter().map(|e| e.payload).collect();
    let by_time: Vec<u16> = bus.read(&mut chrono_cursor).into_iter().map(|e| e.payload).collect();

    assert_eq!(by_prio, [103, 102], "priority reader must receive priority 9 before priority 5");
    assert_eq!(by_time, [102, 103], "chronological reader must receive tick 2 before tick 3");
    assert!(bus.read_by_priority(&mut prio_cursor).is_empty());
    assert!(bus.read(&mut chrono_cursor).is_empty());

    // All visited AlertLevel variants helper sanity (no unused types).
    let set: BTreeSet<AlertLevel> =
        [AlertLevel::Patrol, AlertLevel::Suspicious, AlertLevel::Alert, AlertLevel::Search, AlertLevel::Return]
            .into_iter()
            .collect();
    assert_eq!(set.len(), 5);
}
