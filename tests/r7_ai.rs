//! Independent black-box and adversarial verification suite for `simivo-ai`.
//!
//! Exercises the public `simivo_ai` API contract across perception, belief memory,
//! blackboard, event bus, finite state machine, stuck monitor, behavior trees,
//! decision utilities, and two genuinely distinct gameplay harnesses.

#![forbid(unsafe_code)]

use std::collections::BTreeMap;

use simivo_ai::bt::{
    AbortReason, BehaviorTree, BtBuilder, BtHandler, BtNode, BtState, BtStatus, BtTraceKind, CooldownPolicy, NodeId,
};
use simivo_ai::decision::{
    ClockAction, DecisionClock, DecisionRng, ScoredOption, WeightedOption, rank_options, select_best, select_weighted,
    select_with_hysteresis,
};
use simivo_ai::events::{AiEvent, EventBus, EventCursor};
use simivo_ai::fsm::{FsmStepReport, StateHandler, StateMachine, StuckMonitor, Transition, TransitionRecord};
use simivo_ai::memory::{Blackboard, MemoryFact, MemoryStore};
use simivo_ai::perception::{GridVisibility, PerceptionSnapshot, SenseChannel, SensorFilter, Stimulus};
use simivo_ai::{API_VERSION, AgentId, AiError, Coord2, Epoch, Footprint2, Hasher64, ScopedHandle, SimTick, SubjectId};

fn assert_ai_err<T>(result: Result<T, AiError>, expected: AiError) {
    match result {
        Err(actual) => assert_eq!(actual, expected),
        Ok(_) => panic!("expected Err({expected:?}), got Ok"),
    }
}

fn mix_coord(h: &mut Hasher64, pos: Coord2) {
    h.mix_i32(pos.x);
    h.mix_i32(pos.y);
}

fn mix_u32(h: &mut Hasher64, payload: &u32) {
    h.mix_u32(*payload);
}

fn grid_idx(width: usize, x: usize, y: usize) -> usize {
    y * width + x
}

fn make_stimulus<T>(
    subject: u64,
    channel: SenseChannel,
    x: i32,
    y: i32,
    payload: T,
    intensity: u32,
) -> Stimulus<Coord2, T> {
    Stimulus { subject: SubjectId(subject), channel, position: Coord2::new(x, y), payload, intensity }
}

struct GridFilter<'a> {
    vis: GridVisibility<'a>,
}

impl SensorFilter<Coord2, u32> for GridFilter<'_> {
    fn accepts(&self, stimulus: &Stimulus<Coord2, u32>) -> bool {
        self.vis.is_visible(stimulus.position)
    }
}

// ============================================================================
// 1. Core Primitives & Perception (Twin-World Fog Parity & Order Invariance)
// ============================================================================

#[test]
fn core_primitives_and_scoped_handle_epoch_validation() {
    assert_eq!(API_VERSION, 1);

    let min_pt = Coord2::new(i32::MIN, i32::MIN);
    let max_pt = Coord2::new(i32::MAX, i32::MAX);
    let span = i32::MIN.abs_diff(i32::MAX) as u64;
    assert_eq!(min_pt.manhattan(max_pt), span * 2);
    assert_eq!(min_pt.chebyshev(max_pt), span);
    assert_eq!(Coord2::new(-3, 4).dist_sq(Coord2::new(0, 0)), 25);

    let fp = Footprint2::rect(Coord2::new(10, 20), 3, 2);
    assert!(fp.is_valid());
    assert!(fp.contains(Coord2::new(10, 20)));
    assert!(fp.contains(Coord2::new(12, 21)));
    assert!(!fp.contains(Coord2::new(13, 20)));
    assert!(!fp.contains(Coord2::new(10, 22)));
    assert_eq!(Coord2::new(50, 5).nearest_in(fp), Coord2::new(12, 20));

    let invalid_fp = Footprint2::rect(Coord2::new(5, 5), 0, 2);
    assert!(!invalid_fp.is_valid());
    assert!(!invalid_fp.contains(Coord2::new(5, 5)));
    assert_eq!(Coord2::new(1, 2).nearest_in(invalid_fp), Coord2::new(1, 2));

    let handle = ScopedHandle::new(3, SubjectId(42));
    assert_eq!(handle.resolve(3), Ok(SubjectId(42)));
    assert_ai_err(handle.resolve(4), AiError::StaleEpoch { expected: 4, got: 3 });
    assert_ai_err(handle.resolve(2), AiError::StaleEpoch { expected: 2, got: 3 });
}

#[test]
fn grid_visibility_rejects_invalid_inputs_and_distinguishes_footprint_modes() {
    let cells = [true; 12];
    assert!(GridVisibility::new(0, 3, &[]).is_none());
    assert!(GridVisibility::new(3, 0, &[]).is_none());
    assert!(GridVisibility::new(-2, 3, &cells).is_none());
    assert!(GridVisibility::new(2, -3, &cells).is_none());
    assert!(GridVisibility::new(i32::MAX, i32::MAX, &[]).is_none());
    assert!(GridVisibility::new(4, 3, &cells[..11]).is_none());
    assert!(GridVisibility::new(4, 3, &[true; 13]).is_none());

    // 4x3 row-major grid:
    // y=0: [F, T, T, F]
    // y=1: [T, T, T, F]
    // y=2: [F, F, T, T]
    let mask = [false, true, true, false, true, true, true, false, false, false, true, true];
    let vis = GridVisibility::new(4, 3, &mask).expect("valid 4x3 visibility mask");
    assert_eq!(vis.width(), 4);
    assert_eq!(vis.height(), 3);

    // Out-of-bounds queries must always return false.
    assert!(!vis.is_visible(Coord2::new(-1, 0)));
    assert!(!vis.is_visible(Coord2::new(0, -1)));
    assert!(!vis.is_visible(Coord2::new(4, 0)));
    assert!(!vis.is_visible(Coord2::new(0, 3)));
    assert!(!vis.is_visible(Coord2::new(i32::MAX, i32::MIN)));

    // Row-major layout check on non-square grid.
    assert!(!vis.is_visible(Coord2::new(0, 0)));
    assert!(vis.is_visible(Coord2::new(1, 0)));
    assert!(vis.is_visible(Coord2::new(0, 1)));
    assert!(!vis.is_visible(Coord2::new(3, 1)));
    assert!(vis.is_visible(Coord2::new(3, 2)));

    // Fully visible 2x2 at (1, 0): (1,0), (2,0), (1,1), (2,1) are all true.
    let full_fp = Footprint2::square(Coord2::new(1, 0), 2);
    assert!(vis.footprint_visible(full_fp));
    assert!(vis.footprint_fully_visible(full_fp));

    // Partially visible 2x2 at (0, 0): (0,0) is false, others are true.
    let partial_fp = Footprint2::square(Coord2::new(0, 0), 2);
    assert!(vis.footprint_visible(partial_fp));
    assert!(!vis.footprint_fully_visible(partial_fp));

    // Hidden 1x2 at (3, 0): (3,0) and (3,1) are both false.
    let hidden_fp = Footprint2::rect(Coord2::new(3, 0), 1, 2);
    assert!(!vis.footprint_visible(hidden_fp));
    assert!(!vis.footprint_fully_visible(hidden_fp));

    // Partially out-of-bounds footprint with visible in-bounds cell (3,2).
    let oob_right = Footprint2::square(Coord2::new(3, 2), 2);
    assert!(vis.footprint_visible(oob_right));
    assert!(!vis.footprint_fully_visible(oob_right));

    // Partially out-of-bounds on negative edge with visible in-bounds cell (0,1).
    let oob_left = Footprint2::rect(Coord2::new(-1, 1), 2, 1);
    assert!(vis.footprint_visible(oob_left));
    assert!(!vis.footprint_fully_visible(oob_left));

    // Invalid (zero/negative) footprints are never visible.
    assert!(!vis.footprint_visible(Footprint2::rect(Coord2::new(1, 0), 0, 1)));
    assert!(!vis.footprint_fully_visible(Footprint2::rect(Coord2::new(1, 0), 1, -1)));
}

#[test]
fn perception_twin_world_fog_parity_and_order_invariance() {
    // 4x4 grid where top-left 2x2 is visible and the rest is fogged.
    let mut mask = [false; 16];
    for y in 0..2 {
        for x in 0..2 {
            mask[grid_idx(4, x, y)] = true;
        }
    }
    let vis = GridVisibility::new(4, 4, &mask).expect("valid 4x4 visibility");
    let struct_filter = GridFilter { vis };
    let closure_filter = |s: &Stimulus<Coord2, u32>| vis.is_visible(s.position);

    // Visible stimuli shared by both twin worlds.
    let vis_a = make_stimulus(10, SenseChannel::Sight, 0, 0, 101, 50);
    let vis_b = make_stimulus(10, SenseChannel::Sound, 1, 0, 202, 30);
    let vis_c = make_stimulus(25, SenseChannel::Damage, 1, 1, 303, 90);

    // World A has one hidden subject in fog.
    let world_a = [vis_c, make_stimulus(500, SenseChannel::Sight, 3, 3, 999, 100), vis_a, vis_b];

    // World B has completely different hidden subjects, channels, positions, and reversed visible order.
    let world_b = [
        make_stimulus(1, SenseChannel::Sight, 2, 0, 777, 1000),
        vis_b,
        make_stimulus(9999, SenseChannel::Damage, 3, 2, 888, 500),
        make_stimulus(42, SenseChannel::Signal, 0, 3, 444, 250),
        vis_a,
        vis_c,
        make_stimulus(77, SenseChannel::Custom(9), 2, 2, 111, 12),
    ];

    let snap_a = PerceptionSnapshot::collect(1, 42, world_a, &struct_filter);
    let snap_b = PerceptionSnapshot::collect(1, 42, world_b, &closure_filter);

    assert_eq!(snap_a.epoch(), 1);
    assert_eq!(snap_a.tick(), 42);
    assert_eq!(snap_a.len(), 3);
    assert!(!snap_a.is_empty());
    assert_eq!(snap_a.stimuli(), snap_b.stimuli());
    assert_eq!(snap_a.digest_with(mix_coord, mix_u32), snap_b.digest_with(mix_coord, mix_u32));

    // Canonical order is (subject, channel).
    assert_eq!(snap_a.stimuli(), &[vis_a, vis_b, vis_c]);
    let sight_only: Vec<_> = snap_a.by_channel(SenseChannel::Sight).copied().collect();
    assert_eq!(sight_only, vec![vis_a]);
    assert_eq!(snap_a.by_channel(SenseChannel::Signal).count(), 0);
}

#[test]
fn perception_duplicate_subject_channel_collapse_is_order_invariant() {
    let accept_all = |_: &Stimulus<Coord2, u32>| true;

    // Duplicate (subject=7, Sight): highest intensity must win.
    let high_int = make_stimulus(7, SenseChannel::Sight, 5, 5, 99, 80);
    let low_int = make_stimulus(7, SenseChannel::Sight, 0, 0, 1, 40);

    // Duplicate (subject=8, Sound): tied intensity 50 -> lowest position wins.
    let pos_low = make_stimulus(8, SenseChannel::Sound, 1, 2, 99, 50);
    let pos_high = make_stimulus(8, SenseChannel::Sound, 1, 3, 1, 50);

    // Duplicate (subject=9, Signal): tied intensity 50 and position (2,2) -> lowest payload wins.
    let pay_low = make_stimulus(9, SenseChannel::Signal, 2, 2, 4, 50);
    let pay_high = make_stimulus(9, SenseChannel::Signal, 2, 2, 9, 50);

    // Same subject=7 with a different channel must NOT collapse against Sight.
    let other_chan = make_stimulus(7, SenseChannel::Damage, 6, 6, 12, 10);

    let permutations = [
        [high_int, low_int, pos_low, pos_high, pay_low, pay_high, other_chan],
        [other_chan, pay_high, pay_low, pos_high, pos_low, low_int, high_int],
        [low_int, pos_high, pay_high, other_chan, pay_low, pos_low, high_int],
        [pay_low, high_int, other_chan, pos_low, low_int, pay_high, pos_high],
    ];

    let baseline = PerceptionSnapshot::collect(2, 10, permutations[0], &accept_all);
    assert_eq!(baseline.stimuli(), &[high_int, other_chan, pos_low, pay_low]);
    let base_digest = baseline.digest_with(mix_coord, mix_u32);

    for perm in &permutations[1..] {
        let snap = PerceptionSnapshot::collect(2, 10, *perm, &accept_all);
        assert_eq!(snap.stimuli(), baseline.stimuli());
        assert_eq!(snap.digest_with(mix_coord, mix_u32), base_digest);
    }
}

// ============================================================================
// 2. MemoryStore, Redaction, Disproof, TTL Overflow & Blackboard
// ============================================================================

#[test]
fn memory_store_rejects_zero_capacity() {
    assert_ai_err(MemoryStore::<Coord2, u32>::new(0), AiError::InvalidCapacity);
}

#[test]
fn memory_store_redacts_hidden_ids_and_is_renumbering_invariant() {
    let accept_all = |_: &Stimulus<Coord2, u32>| true;
    let secret_ids_a = [77_712_345_u64, 88_898_765_u64, 99_954_321_u64];
    let secret_ids_b = [900_000_003_u64, 13_u64, 555_555_555_u64];

    let raw_a = [
        make_stimulus(secret_ids_a[0], SenseChannel::Sight, 4, 2, 10, 70),
        make_stimulus(secret_ids_a[1], SenseChannel::Sound, 1, 9, 20, 40),
        make_stimulus(secret_ids_a[2], SenseChannel::Damage, 4, 2, 5, 90),
    ];
    let raw_b = [
        make_stimulus(secret_ids_b[2], SenseChannel::Damage, 4, 2, 5, 90),
        make_stimulus(secret_ids_b[0], SenseChannel::Sight, 4, 2, 10, 70),
        make_stimulus(secret_ids_b[1], SenseChannel::Sound, 1, 9, 20, 40),
    ];

    let mut store_a = MemoryStore::new(8).expect("valid capacity");
    let mut store_b = MemoryStore::new(8).expect("valid capacity");

    let snap_a = PerceptionSnapshot::collect(1, 5, raw_a, &accept_all);
    let snap_b = PerceptionSnapshot::collect(1, 5, raw_b, &accept_all);

    store_a.ingest(&snap_a, |_| 100, |_| false).expect("ingest a");
    store_b.ingest(&snap_b, |_| 100, |_| false).expect("ingest b");

    let dbg_a = format!("{store_a:?}");
    assert!(dbg_a.contains("<hidden>"));
    for id in secret_ids_a {
        assert!(!dbg_a.contains(&id.to_string()), "leaked hidden id {id} in debug output: {dbg_a}");
    }

    let dbg_b = format!("{store_b:?}");
    assert!(dbg_b.contains("<hidden>"));
    for id in secret_ids_b {
        assert!(!dbg_b.contains(&id.to_string()), "leaked hidden id {id} in debug output: {dbg_b}");
    }

    // Facts order and digest must be completely invariant to hidden SubjectId renumbering.
    let facts_a = store_a.facts();
    let facts_b = store_b.facts();
    assert_eq!(facts_a, facts_b);
    assert_eq!(store_a.digest_with(mix_coord, mix_u32), store_b.digest_with(mix_coord, mix_u32));

    // Canonical facts() order is (position, channel, payload, last_seen, intensity).
    assert_eq!(facts_a.len(), 3);
    assert_eq!(facts_a[0].position, Coord2::new(1, 9));
    assert_eq!(facts_a[1].position, Coord2::new(4, 2));
    assert_eq!(facts_a[1].channel, SenseChannel::Sight);
    assert_eq!(facts_a[2].position, Coord2::new(4, 2));
    assert_eq!(facts_a[2].channel, SenseChannel::Damage);
}

#[test]
fn memory_store_disproof_precedes_live_insert_and_clears_building_footprints() {
    #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
    struct ContactPayload {
        kind: u8,
        footprint: Footprint2,
    }

    let mix_payload = |h: &mut Hasher64, p: &ContactPayload| {
        h.mix_u8(p.kind);
        mix_coord(h, p.footprint.origin);
        h.mix_i32(p.footprint.width);
        h.mix_i32(p.footprint.height);
    };

    let mobile_fp = Footprint2::square(Coord2::new(1, 1), 1);
    let structure_a_fp = Footprint2::square(Coord2::new(4, 4), 2);
    let structure_b_fp = Footprint2::square(Coord2::new(0, 4), 2);

    let mut store = MemoryStore::new(8).expect("valid capacity");

    // Tick 10: observe 3 subjects (1 mobile at (1,1), 2 structures at (4,4) and (0,4)).
    let initial_visible = [
        make_stimulus(1, SenseChannel::Sight, 1, 1, ContactPayload { kind: 1, footprint: mobile_fp }, 80),
        make_stimulus(2, SenseChannel::Sight, 4, 4, ContactPayload { kind: 2, footprint: structure_a_fp }, 100),
        make_stimulus(3, SenseChannel::Sight, 0, 4, ContactPayload { kind: 2, footprint: structure_b_fp }, 100),
    ];
    let r10 = store.observe(1, 10, &initial_visible, |_| 500, |_| false).expect("tick 10 observe");
    assert_eq!(r10.active, 3);
    assert_eq!(r10.disproved, 0);

    // Tick 15: illuminate ONLY (1,1) and the bottom-right corner (5,5) of structure_a (4,4..6,6).
    // Subject 1 is STILL live at (1,1) with updated payload/intensity!
    // Structure A (subject 2) is gone (not in live stimuli), while Structure B stays in fog.
    let mut mask = [false; 36]; // 6x6 grid
    mask[grid_idx(6, 1, 1)] = true; // (1, 1)
    mask[grid_idx(6, 5, 5)] = true; // (5, 5) corner of structure_a
    let vis = GridVisibility::new(6, 6, &mask).expect("valid 6x6 visibility");

    let live_t15 = [make_stimulus(1, SenseChannel::Sight, 1, 1, ContactPayload { kind: 1, footprint: mobile_fp }, 95)];
    let snap_t15 = PerceptionSnapshot::collect(1, 15, live_t15, &|s: &Stimulus<Coord2, ContactPayload>| {
        vis.is_visible(s.position)
    });

    // Disproof predicate checks if any cell of the remembered footprint is visible now.
    let r15 =
        store.ingest(&snap_t15, |_| 500, |fact| vis.footprint_visible(fact.payload.footprint)).expect("tick 15 ingest");

    // Both old beliefs at (1,1) and (4,4) were visible -> disproved BEFORE inserting live stimuli,
    // and live subject 1 MUST survive with fresh tick 15 and intensity 95!
    assert_eq!(r15.disproved, 2);
    assert_eq!(r15.active, 2);
    assert_eq!(store.len(), 2);

    let facts = store.facts();
    assert_eq!(facts[0].position, Coord2::new(0, 4));
    assert_eq!(facts[0].last_seen, 10); // Fogged structure_b retained intact.
    assert_eq!(facts[1].position, Coord2::new(1, 1));
    assert_eq!(facts[1].last_seen, 15); // Live stimulus survived disproof-before-insert.
    assert_eq!(facts[1].intensity, 95);

    // Tick 16: subject 1 moves from (1,1) to (3,3) while (1,1) goes back into fog.
    // Re-observing subject 1 at (3,3) must replace its old belief at (1,1) with zero ghost left behind.
    let moved_fp = Footprint2::square(Coord2::new(3, 3), 1);
    let moved_visible =
        [make_stimulus(1, SenseChannel::Sight, 3, 3, ContactPayload { kind: 1, footprint: moved_fp }, 90)];
    let r16 = store.observe(1, 16, &moved_visible, |_| 500, |_| false).expect("tick 16 observe");
    assert_eq!(r16.active, 2);
    assert!(store.facts().iter().all(|f| f.position != Coord2::new(1, 1)));
    assert!(store.facts().iter().any(|f| f.position == Coord2::new(3, 3) && f.last_seen == 16));
    assert_ne!(store.digest_with(mix_coord, mix_payload), 0);
}

#[test]
fn memory_store_ttl_u64_max_boundary_and_call_count_independence() {
    let mut store = MemoryStore::new(4).expect("valid capacity");
    let near_max = u64::MAX - 250;

    // Insert fact A at u64::MAX - 250 with TTL 250.
    let r0 = store
        .observe(
            1,
            near_max,
            &[make_stimulus(1, SenseChannel::Sight, 2, 2, 250_u32, 50)],
            |f| u64::from(f.payload),
            |_| false,
        )
        .expect("initial observe");
    assert_eq!(r0.active, 1);

    // Insert fact B at u64::MAX - 10 with TTL 250 (last_seen + ttl would overflow u64 if added naively!).
    let r1 = store
        .observe(
            1,
            u64::MAX - 10,
            &[make_stimulus(2, SenseChannel::Sight, 3, 3, 250_u32, 50)],
            |f| u64::from(f.payload),
            |_| false,
        )
        .expect("second observe");
    assert_eq!(r1.active, 2);

    // Calling observe repeatedly at u64::MAX - 1 must NOT expire fact A (age == 249 < 250),
    // proving expiry is strictly tick-based and independent of call count.
    for _ in 0..10 {
        let rep = store
            .observe(1, u64::MAX - 1, &[], |f| u64::from(f.payload), |_| false)
            .expect("repeated observe at u64::MAX - 1");
        assert_eq!(rep.expired, 0);
        assert_eq!(rep.active, 2);
    }
    assert_eq!(store.facts()[0].age(u64::MAX - 1), 249);

    // At u64::MAX: fact A has age 250 >= 250 (expired); fact B has age 10 < 250 (still alive!).
    let rep_max = store.observe(1, u64::MAX, &[], |f| u64::from(f.payload), |_| false).expect("observe at u64::MAX");
    assert_eq!(rep_max.expired, 1);
    assert_eq!(rep_max.active, 1);
    assert_eq!(store.facts().len(), 1);
    assert_eq!(store.facts()[0].position, Coord2::new(3, 3));
}

#[test]
fn memory_store_channel_consolidation_and_bounded_eviction() {
    let accept_all = |_: &Stimulus<Coord2, u32>| true;

    // Verify full precedence chain: Sight > Damage > Sound > Signal > Custom,
    // even when lower-precedence channels carry much higher intensity.
    let mut store = MemoryStore::new(8).expect("valid capacity");
    let raw = [
        // Subject 1: all 5 channels -> Sight must win.
        make_stimulus(1, SenseChannel::Custom(1), 1, 1, 5, 999),
        make_stimulus(1, SenseChannel::Signal, 1, 1, 4, 900),
        make_stimulus(1, SenseChannel::Sound, 1, 1, 3, 800),
        make_stimulus(1, SenseChannel::Damage, 1, 1, 2, 700),
        make_stimulus(1, SenseChannel::Sight, 1, 1, 1, 10),
        // Subject 2: Damage vs Sound vs Signal vs Custom -> Damage must win.
        make_stimulus(2, SenseChannel::Sound, 2, 2, 3, 800),
        make_stimulus(2, SenseChannel::Damage, 2, 2, 2, 10),
        // Subject 3: Sound vs Signal vs Custom -> Sound must win.
        make_stimulus(3, SenseChannel::Signal, 3, 3, 4, 800),
        make_stimulus(3, SenseChannel::Sound, 3, 3, 3, 10),
        // Subject 4: Signal vs Custom -> Signal must win.
        make_stimulus(4, SenseChannel::Custom(2), 4, 4, 5, 800),
        make_stimulus(4, SenseChannel::Signal, 4, 4, 4, 10),
        // Subject 5: Custom(1) vs Custom(2) -> tied precedence, higher intensity wins.
        make_stimulus(5, SenseChannel::Custom(1), 5, 5, 1, 25),
        make_stimulus(5, SenseChannel::Custom(2), 5, 5, 2, 75),
    ];
    let snap = PerceptionSnapshot::collect(1, 10, raw, &accept_all);
    store.ingest(&snap, |_| 100, |_| false).expect("consolidation ingest");

    let facts = store.facts();
    assert_eq!(facts.len(), 5);
    assert_eq!(facts[0].channel, SenseChannel::Sight);
    assert_eq!(facts[1].channel, SenseChannel::Damage);
    assert_eq!(facts[2].channel, SenseChannel::Sound);
    assert_eq!(facts[3].channel, SenseChannel::Signal);
    assert_eq!(facts[4].channel, SenseChannel::Custom(2));
    assert_eq!(facts[4].intensity, 75);

    // Eviction rule 1: oldest last_seen evicted before newer, even if older has higher intensity.
    let mut cap_store = MemoryStore::new(2).expect("cap 2");
    cap_store.observe(1, 10, &[make_stimulus(1, SenseChannel::Sight, 1, 0, 1, 999)], |_| 100, |_| false).expect("t10");
    cap_store.observe(1, 11, &[make_stimulus(2, SenseChannel::Sight, 2, 0, 2, 50)], |_| 100, |_| false).expect("t11");
    let ev1 = cap_store
        .observe(1, 12, &[make_stimulus(3, SenseChannel::Sight, 3, 0, 3, 1)], |_| 100, |_| false)
        .expect("t12");
    assert_eq!(ev1.evicted, 1);
    assert_eq!(ev1.active, 2);
    assert_eq!(cap_store.facts().iter().map(|f| f.last_seen).collect::<Vec<_>>(), vec![11, 12]);

    // Eviction rule 2: same last_seen -> lowest intensity evicted.
    let mut int_store = MemoryStore::new(2).expect("cap 2");
    let ev2 = int_store
        .observe(
            1,
            20,
            &[
                make_stimulus(1, SenseChannel::Sight, 1, 0, 1, 40),
                make_stimulus(2, SenseChannel::Sight, 2, 0, 2, 10),
                make_stimulus(3, SenseChannel::Sight, 3, 0, 3, 90),
            ],
            |_| 100,
            |_| false,
        )
        .expect("t20");
    assert_eq!(ev2.evicted, 1);
    assert_eq!(ev2.active, 2);
    let surviving_intensities: Vec<u32> = int_store.facts().iter().map(|f| f.intensity).collect();
    assert_eq!(surviving_intensities, vec![40, 90]);

    // Eviction rule 3: tied last_seen and intensity -> canonical fact key order,
    // strictly independent of hidden SubjectId assignment or input permutation.
    let id_perms = [[10_u64, 20, 30], [30, 20, 10], [999, 1, 500], [500, 999, 1]];
    let mut baseline_facts: Option<Vec<MemoryFact<Coord2, u32>>> = None;
    let mut baseline_digest = 0_u64;

    for ids in id_perms {
        let mut s = MemoryStore::new(2).expect("cap 2");
        let rep = s
            .observe(
                1,
                30,
                &[
                    make_stimulus(ids[0], SenseChannel::Sight, 1, 0, 10, 50),
                    make_stimulus(ids[1], SenseChannel::Sight, 2, 0, 20, 50),
                    make_stimulus(ids[2], SenseChannel::Sight, 3, 0, 30, 50),
                ],
                |_| 100,
                |_| false,
            )
            .expect("t30");
        assert_eq!(rep.evicted, 1);
        assert_eq!(rep.active, 2);
        let facts: Vec<_> = s.facts().into_iter().cloned().collect();
        // Middle canonical key (2,0) must never be evicted when evicting 1 of 3.
        assert!(facts.iter().any(|f| f.position == Coord2::new(2, 0)));
        let digest = s.digest_with(mix_coord, mix_u32);
        if let Some(ref expected) = baseline_facts {
            assert_eq!(&facts, expected);
            assert_eq!(digest, baseline_digest);
        } else {
            baseline_facts = Some(facts);
            baseline_digest = digest;
        }
    }
}

#[test]
fn memory_store_epoch_guard_and_rewind_reset() {
    let mut store = MemoryStore::new(4).expect("valid capacity");
    store
        .observe(2, 10, &[make_stimulus(1, SenseChannel::Sight, 1, 2, 7, 50)], |_| 100, |_| false)
        .expect("epoch 2 tick 10");
    assert_eq!(store.epoch(), Some(2));
    assert_eq!(store.last_tick(), 10);

    let facts_before: Vec<_> = store.facts().into_iter().cloned().collect();
    let digest_before = store.digest_with(mix_coord, mix_u32);

    // Stale epoch must return Err(StaleEpoch) and preserve exact state & digest.
    assert_ai_err(
        store.observe(1, 50, &[make_stimulus(2, SenseChannel::Sight, 9, 9, 9, 99)], |_| 100, |_| false),
        AiError::StaleEpoch { expected: 2, got: 1 },
    );
    assert_eq!(store.epoch(), Some(2));
    assert_eq!(store.last_tick(), 10);
    assert_eq!(store.facts().into_iter().cloned().collect::<Vec<_>>(), facts_before);
    assert_eq!(store.digest_with(mix_coord, mix_u32), digest_before);

    // Epoch advance resets store completely.
    let r_adv = store.observe(3, 5, &[], |_| 100, |_| false).expect("epoch advance");
    assert!(r_adv.reset);
    assert_eq!(r_adv.active, 0);
    assert!(store.is_empty());
    assert_eq!(store.epoch(), Some(3));
    assert_eq!(store.last_tick(), 5);

    // Populate in epoch 3, then rewind tick -> must reset store.
    store
        .observe(3, 20, &[make_stimulus(5, SenseChannel::Sound, 4, 4, 8, 30)], |_| 100, |_| false)
        .expect("epoch 3 tick 20");
    assert_eq!(store.len(), 1);

    let r_rew = store.observe(3, 19, &[], |_| 100, |_| false).expect("tick rewind");
    assert!(r_rew.reset);
    assert!(store.is_empty());
    assert_eq!(store.last_tick(), 19);
}

#[test]
fn blackboard_epoch_sync_rewind_and_ttl_boundaries() {
    let mut bb: Blackboard<&'static str, i64> = Blackboard::new();
    assert!(bb.is_empty());
    assert_eq!(bb.epoch(), None);

    bb.sync(2, 10).expect("initial sync");
    assert_eq!(bb.epoch(), Some(2));
    assert_eq!(bb.last_tick(), Some(10));

    bb.set("perm", 100, 10, None);
    bb.set("zero_ttl", 200, 10, Some(0));
    bb.set("timed", 300, 10, Some(5));

    // Monotonic sync in same epoch keeps entries and returns Ok(false).
    assert_eq!(bb.sync(2, 12), Ok(false));
    assert_eq!(bb.get(&"perm", 12), Some(&100));
    assert_eq!(bb.get(&"zero_ttl", 10), None);
    assert_eq!(bb.entry(&"zero_ttl", 10), None);
    assert_eq!(bb.get(&"timed", 14), Some(&300));
    assert_eq!(bb.entry(&"timed", 14).map(|e| e.updated_at), Some(10));
    assert_eq!(bb.get(&"timed", 15), None);
    assert_eq!(bb.entry(&"timed", 15), None);

    // iter(now) omits expired entries and preserves sorted key order.
    assert_eq!(bb.iter(14), vec![(&"perm", &100), (&"timed", &300)]);
    assert_eq!(bb.iter(15), vec![(&"perm", &100)]);

    // purge_expired removes zero_ttl + timed at tick 15.
    assert_eq!(bb.purge_expired(15), 2);
    assert_eq!(bb.len(), 1);
    assert_eq!(bb.get(&"perm", u64::MAX), Some(&100));

    // u64::MAX TTL boundary without overflow.
    let near_max = u64::MAX - 10;
    bb.set("max_exact", 400, near_max, Some(10));
    bb.set("max_overflow_guard", 500, near_max, Some(250));
    assert_eq!(bb.get(&"max_exact", u64::MAX - 1), Some(&400));
    assert_eq!(bb.get(&"max_exact", u64::MAX), None);
    assert_eq!(bb.get(&"max_overflow_guard", u64::MAX), Some(&500));
    assert_eq!(bb.purge_expired(u64::MAX), 1);

    // Stale epoch rejected without clearing entries.
    assert_ai_err(bb.sync(1, 999), AiError::StaleEpoch { expected: 2, got: 1 });
    assert_eq!(bb.epoch(), Some(2));
    assert_eq!(bb.get(&"perm", 12), Some(&100));

    // Tick rewind clears entries and returns Ok(true).
    assert_eq!(bb.sync(2, 11), Ok(true));
    assert!(bb.is_empty());
    assert_eq!(bb.last_tick(), Some(11));

    // Epoch advance clears entries and returns Ok(true).
    bb.set("carry", 42, 11, None);
    assert_eq!(bb.sync(3, 0), Ok(true));
    assert!(bb.is_empty());
    assert_eq!(bb.epoch(), Some(3));
    assert_eq!(bb.last_tick(), Some(0));

    // remove returns value when present.
    bb.set("temp", 7, 0, None);
    assert_eq!(bb.remove(&"temp"), Some(7));
    assert_eq!(bb.remove(&"temp"), None);
}

// ============================================================================
// 3. EventBus & EventCursor
// ============================================================================

#[test]
fn event_bus_rejects_zero_capacity() {
    assert_ai_err(EventBus::<u32>::new(0), AiError::InvalidCapacity);
}

#[test]
fn event_bus_capacity_eviction_and_incoming_drop_accounting() {
    let mut bus = EventBus::new(3).expect("cap 3");

    let s1 = bus.publish(1, 1, 5, Some(AgentId(1)), "p5_old").expect("p1");
    let s2 = bus.publish(1, 2, 10, Some(AgentId(2)), "p10_old").expect("p2");
    let s3 = bus.publish(1, 3, 5, Some(AgentId(3)), "p5_new").expect("p3");
    assert!(s1.is_some() && s2.is_some() && s3.is_some());
    assert_eq!(bus.len(), 3);

    // Incoming priority 5 equals lowest existing priority (5): evicts oldest p5 ("p5_old").
    let s4 = bus.publish(1, 4, 5, Some(AgentId(4)), "p5_newest").expect("p4");
    assert!(s4.is_some());
    assert_eq!(bus.len(), 3);
    let payloads: Vec<&str> = bus.events().iter().map(|e| e.payload).collect();
    assert!(!payloads.contains(&"p5_old"));
    assert!(payloads.contains(&"p10_old"));
    assert!(payloads.contains(&"p5_new"));
    assert!(payloads.contains(&"p5_newest"));

    // Incoming priority 20 > lowest (5): evicts oldest remaining p5 ("p5_new").
    let s5 = bus.publish(1, 5, 20, Some(AgentId(5)), "p20_urgent").expect("p5");
    assert!(s5.is_some());
    let payloads: Vec<&str> = bus.events().iter().map(|e| e.payload).collect();
    assert!(!payloads.contains(&"p5_new"));
    assert!(payloads.contains(&"p10_old"));
    assert!(payloads.contains(&"p5_newest"));
    assert!(payloads.contains(&"p20_urgent"));

    // Incoming priority 1 < lowest queued priority (5): dropped, Ok(None), dropped_count += 1.
    let dropped_before = bus.dropped_count();
    let snapshot_before: Vec<AiEvent<&str>> = bus.events().to_vec();
    let s6 = bus.publish(1, 6, 1, Some(AgentId(6)), "p1_dropped").expect("p6");
    assert_eq!(s6, None);
    assert_eq!(bus.dropped_count(), dropped_before + 1);
    assert_eq!(bus.events(), snapshot_before.as_slice());
}

#[test]
fn event_bus_chronological_priority_multi_cursor_and_epoch_auto_reset() {
    let mut bus = EventBus::new(8).expect("cap 8");
    bus.publish(1, 10, 2, Some(AgentId(1)), "low_t10").expect("e1");
    bus.publish(1, 10, 9, Some(AgentId(2)), "high_t10").expect("e2");
    bus.publish(1, 11, 9, Some(AgentId(3)), "high_t11").expect("e3");
    bus.publish(1, 12, 5, None, "mid_t12").expect("e4");

    let mut cur_chrono = EventCursor::new();
    let mut cur_prio = EventCursor::new();

    let chrono_first: Vec<&str> = bus.read(&mut cur_chrono).into_iter().map(|e| e.payload).collect();
    assert_eq!(chrono_first, vec!["low_t10", "high_t10", "high_t11", "mid_t12"]);
    assert!(bus.read(&mut cur_chrono).is_empty());

    let prio_first: Vec<&str> = bus.read_by_priority(&mut cur_prio).into_iter().map(|e| e.payload).collect();
    assert_eq!(prio_first, vec!["high_t10", "high_t11", "mid_t12", "low_t10"]);
    assert!(bus.read_by_priority(&mut cur_prio).is_empty());

    // Publishing one more event delivers only that event to both cursors.
    bus.publish(1, 13, 7, None, "t13").expect("e5");
    assert_eq!(bus.read(&mut cur_chrono).into_iter().map(|e| e.payload).collect::<Vec<_>>(), vec!["t13"]);
    assert_eq!(bus.read_by_priority(&mut cur_prio).into_iter().map(|e| e.payload).collect::<Vec<_>>(), vec!["t13"]);
    assert!(cur_chrono.next_seq() > 0);

    // Epoch advance resets bus sequence counters; existing cursors must auto-reset and read new events.
    bus.publish(2, 0, 4, None, "epoch2_first").expect("e6");
    assert_eq!(bus.epoch(), Some(2));
    assert_eq!(bus.len(), 1);
    assert_eq!(bus.read(&mut cur_chrono).into_iter().map(|e| e.payload).collect::<Vec<_>>(), vec!["epoch2_first"]);
    assert_eq!(
        bus.read_by_priority(&mut cur_prio).into_iter().map(|e| e.payload).collect::<Vec<_>>(),
        vec!["epoch2_first"]
    );
}

#[test]
fn event_bus_stale_epoch_rewind_and_expire_boundaries() {
    let mut bus = EventBus::new(8).expect("cap 8");
    bus.publish(2, 10, 5, None, 10_u32).expect("t10");
    bus.publish(2, 15, 5, None, 15_u32).expect("t15");

    let digest_before = bus.digest_with(mix_u32);
    let len_before = bus.len();

    // Stale epoch rejected with zero side effects.
    assert_ai_err(bus.publish(1, 99, 255, None, 99_u32), AiError::StaleEpoch { expected: 2, got: 1 });
    assert_eq!(bus.len(), len_before);
    assert_eq!(bus.digest_with(mix_u32), digest_before);

    // Expire boundary: event at t10 expires at now=15 with max_age=5 (age 5 >= 5),
    // but NOT at now=14 (age 4 < 5).
    assert_eq!(bus.expire(14, 5), 0);
    assert_eq!(bus.expire(15, 5), 1);
    assert_eq!(bus.len(), 1);
    assert_eq!(bus.events()[0].payload, 15);

    // u64::MAX expire boundary without overflow.
    bus.publish(2, u64::MAX - 5, 5, None, 50_u32).expect("near max");
    assert_eq!(bus.expire(u64::MAX - 1, 5), 1); // t15 expired, near_max (age 4) stays.
    assert_eq!(bus.len(), 1);
    assert_eq!(bus.expire(u64::MAX, 5), 1); // near_max (age 5) expires.
    assert!(bus.is_empty());

    // Tick rewind clears prior events and starts cleanly.
    bus.publish(2, 50, 3, None, 500_u32).expect("t50");
    bus.publish(2, 49, 4, None, 490_u32).expect("rewind t49");
    assert_eq!(bus.len(), 1);
    assert_eq!(bus.events()[0].payload, 490);

    let drained = bus.drain();
    assert_eq!(drained.len(), 1);
    assert!(bus.is_empty());
}

// ============================================================================
// 4. Finite State Machine & StuckMonitor
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TestState {
    Idle,
    Move,
    Work,
    Alert,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum HookEvent {
    Enter(TestState, Option<TestState>, SimTick),
    Step(TestState, SimTick, u64),
    Exit(TestState, TestState, SimTick),
}

fn assert_strictly_paired_hooks(log: &[HookEvent]) {
    let mut active: Option<TestState> = None;
    for &ev in log {
        match ev {
            HookEvent::Enter(st, prev, _) => {
                assert!(
                    active.is_none(),
                    "double on_enter without on_exit: active={active:?}, entering={st:?}, prev={prev:?}"
                );
                active = Some(st);
            }
            HookEvent::Step(st, _, _) => {
                assert_eq!(active, Some(st), "on_step ran outside active state");
            }
            HookEvent::Exit(from, _to, _) => {
                assert_eq!(active, Some(from), "unpaired or mismatched on_exit");
                active = None;
            }
        }
    }
}

struct ScriptedFsmCtx {
    interrupt_to: Option<Transition<TestState>>,
    step_transitions: BTreeMap<u8, Transition<TestState>>,
}

impl ScriptedFsmCtx {
    fn new() -> Self {
        Self { interrupt_to: None, step_transitions: BTreeMap::new() }
    }

    fn state_key(s: TestState) -> u8 {
        match s {
            TestState::Idle => 0,
            TestState::Move => 1,
            TestState::Work => 2,
            TestState::Alert => 3,
        }
    }
}

struct ScriptedFsmHandler;

impl StateHandler<TestState, ScriptedFsmCtx, Vec<HookEvent>> for ScriptedFsmHandler {
    fn can_transition(&self, from: TestState, to: TestState) -> bool {
        // Handler-level legality check is driven through fixed policy here; see separate handler for custom edge checks.
        let _ = (from, to);
        true
    }

    fn interrupt(
        &mut self,
        state: TestState,
        ctx: &ScriptedFsmCtx,
        _tick: SimTick,
        _dwell: u64,
    ) -> Option<Transition<TestState>> {
        ctx.interrupt_to.filter(|t| t.to != state)
    }

    fn on_enter(
        &mut self,
        state: TestState,
        prev: Option<TestState>,
        _ctx: &mut ScriptedFsmCtx,
        tick: SimTick,
        out: &mut Vec<HookEvent>,
    ) {
        out.push(HookEvent::Enter(state, prev, tick));
    }

    fn on_step(
        &mut self,
        state: TestState,
        ctx: &mut ScriptedFsmCtx,
        tick: SimTick,
        dwell: u64,
        out: &mut Vec<HookEvent>,
    ) -> Option<Transition<TestState>> {
        out.push(HookEvent::Step(state, tick, dwell));
        ctx.step_transitions.remove(&ScriptedFsmCtx::state_key(state))
    }

    fn on_exit(
        &mut self,
        state: TestState,
        next: TestState,
        _ctx: &mut ScriptedFsmCtx,
        tick: SimTick,
        out: &mut Vec<HookEvent>,
    ) {
        out.push(HookEvent::Exit(state, next, tick));
    }
}

struct GuardedFsmHandler {
    forbidden: (TestState, TestState),
    forced_request: Option<Transition<TestState>>,
}

impl StateHandler<TestState, (), Vec<HookEvent>> for GuardedFsmHandler {
    fn can_transition(&self, from: TestState, to: TestState) -> bool {
        (from, to) != self.forbidden
    }

    fn on_enter(
        &mut self,
        state: TestState,
        prev: Option<TestState>,
        _ctx: &mut (),
        tick: SimTick,
        out: &mut Vec<HookEvent>,
    ) {
        out.push(HookEvent::Enter(state, prev, tick));
    }

    fn on_step(
        &mut self,
        state: TestState,
        _ctx: &mut (),
        tick: SimTick,
        dwell: u64,
        out: &mut Vec<HookEvent>,
    ) -> Option<Transition<TestState>> {
        out.push(HookEvent::Step(state, tick, dwell));
        self.forced_request.take()
    }

    fn on_exit(&mut self, state: TestState, next: TestState, _ctx: &mut (), tick: SimTick, out: &mut Vec<HookEvent>) {
        out.push(HookEvent::Exit(state, next, tick));
    }
}

fn mix_test_state(h: &mut Hasher64, s: TestState) {
    h.mix_u8(ScriptedFsmCtx::state_key(s));
}

#[test]
fn fsm_rejects_zero_transition_limit() {
    assert_ai_err(StateMachine::new(TestState::Idle, 0, 8), AiError::InvalidThreshold);
}

#[test]
fn fsm_initial_enter_paired_hooks_interrupt_and_force_transition() {
    let mut fsm = StateMachine::new(TestState::Idle, 3, 2).expect("valid fsm");
    let mut ctx = ScriptedFsmCtx::new();
    let mut handler = ScriptedFsmHandler;
    let mut log = Vec::new();

    // Tick 0: initial on_enter fires once, followed by on_step.
    let r0 = fsm.step(1, 0, &mut ctx, &mut handler, &mut log).expect("t0");
    assert_eq!(r0.state, TestState::Idle);
    assert!(!r0.transitioned);
    assert_eq!(r0.transitions, 0);
    assert_eq!(r0.dwell, 0);
    assert_eq!(log, vec![HookEvent::Enter(TestState::Idle, None, 0), HookEvent::Step(TestState::Idle, 0, 0),]);

    // Tick 3: initial on_enter does NOT repeat; dwell advances to 3; reset is false.
    let r3 = fsm.step(1, 3, &mut ctx, &mut handler, &mut log).expect("t3");
    assert_eq!(
        r3,
        FsmStepReport { state: TestState::Idle, transitioned: false, transitions: 0, dwell: 3, reset: false }
    );
    assert_eq!(fsm.dwell(3), 3);

    // Tick 4: normal transition Idle -> Move via on_step.
    ctx.step_transitions.insert(ScriptedFsmCtx::state_key(TestState::Idle), Transition::new(TestState::Move, 11));
    let r4 = fsm.step(1, 4, &mut ctx, &mut handler, &mut log).expect("t4");
    assert_eq!(r4.state, TestState::Move);
    assert!(r4.transitioned);
    assert_eq!(r4.transitions, 1);
    assert_eq!(fsm.previous(), Some(TestState::Idle));

    // Tick 6: interrupt preempts Move -> Alert BEFORE on_step(Move) runs!
    let log_len_before_t6 = log.len();
    ctx.interrupt_to = Some(Transition::new(TestState::Alert, 99));
    let r6 = fsm.step(1, 6, &mut ctx, &mut handler, &mut log).expect("t6");
    assert_eq!(r6.state, TestState::Alert);
    assert!(r6.transitioned);
    assert_eq!(
        &log[log_len_before_t6..],
        &[
            HookEvent::Exit(TestState::Move, TestState::Alert, 6),
            HookEvent::Enter(TestState::Alert, Some(TestState::Move), 6),
            HookEvent::Step(TestState::Alert, 6, 0),
        ]
    );
    ctx.interrupt_to = None;

    // Force transition Alert -> Work outside step, maintaining strict exit/enter pairing.
    let log_len_before_force = log.len();
    fsm.force_transition(TestState::Work, 77, &mut ctx, &mut handler, 8, &mut log).expect("force transition");
    assert_eq!(fsm.state(), TestState::Work);
    assert_eq!(fsm.entered_at(), 8);
    assert_eq!(
        &log[log_len_before_force..],
        &[
            HookEvent::Exit(TestState::Alert, TestState::Work, 8),
            HookEvent::Enter(TestState::Work, Some(TestState::Alert), 8),
        ]
    );

    assert_strictly_paired_hooks(&log);
    assert_eq!(fsm.total_transitions(), 3);
    // history_limit == 2 retains the 2 most recent transitions.
    assert_eq!(
        fsm.history(),
        &[
            TransitionRecord { tick: 6, from: TestState::Move, to: TestState::Alert, reason: 99 },
            TransitionRecord { tick: 8, from: TestState::Alert, to: TestState::Work, reason: 77 },
        ]
    );
}

#[test]
fn fsm_rejects_illegal_reentrant_and_excess_transitions_without_breaking_hooks() {
    // 1. Illegal transition rejected with zero unpaired hooks and unchanged state.
    let mut fsm_illegal = StateMachine::new(TestState::Idle, 3, 8).expect("valid fsm");
    let mut h_illegal = GuardedFsmHandler {
        forbidden: (TestState::Idle, TestState::Alert),
        forced_request: Some(Transition::new(TestState::Alert, 1)),
    };
    let mut log_illegal = Vec::new();
    assert_ai_err(fsm_illegal.step(1, 0, &mut (), &mut h_illegal, &mut log_illegal), AiError::IllegalTransition);
    assert_eq!(fsm_illegal.state(), TestState::Idle);
    assert!(fsm_illegal.history().is_empty());
    assert_strictly_paired_hooks(&log_illegal);

    // force_transition also rejects forbidden edges and self-transitions.
    assert_ai_err(
        fsm_illegal.force_transition(TestState::Alert, 2, &mut (), &mut h_illegal, 1, &mut log_illegal),
        AiError::IllegalTransition,
    );
    assert_ai_err(
        fsm_illegal.force_transition(TestState::Idle, 3, &mut (), &mut h_illegal, 1, &mut log_illegal),
        AiError::ReentrantTransition,
    );
    assert_strictly_paired_hooks(&log_illegal);

    // 2. Self-transition A -> A inside step rejected with ReentrantTransition.
    let mut fsm_self = StateMachine::new(TestState::Idle, 3, 8).expect("valid fsm");
    let mut ctx_self = ScriptedFsmCtx::new();
    let mut h_script = ScriptedFsmHandler;
    let mut log_self = Vec::new();
    ctx_self.step_transitions.insert(ScriptedFsmCtx::state_key(TestState::Idle), Transition::new(TestState::Idle, 5));
    assert_ai_err(fsm_self.step(1, 0, &mut ctx_self, &mut h_script, &mut log_self), AiError::ReentrantTransition);
    assert_eq!(fsm_self.state(), TestState::Idle);
    assert_strictly_paired_hooks(&log_self);

    // 3. Same-tick revisit A -> B -> A rejected with ReentrantTransition and balanced hooks.
    let mut fsm_revisit = StateMachine::new(TestState::Idle, 4, 8).expect("valid fsm");
    let mut ctx_revisit = ScriptedFsmCtx::new();
    let mut log_revisit = Vec::new();
    ctx_revisit
        .step_transitions
        .insert(ScriptedFsmCtx::state_key(TestState::Idle), Transition::new(TestState::Move, 10));
    ctx_revisit
        .step_transitions
        .insert(ScriptedFsmCtx::state_key(TestState::Move), Transition::new(TestState::Idle, 11));
    assert_ai_err(
        fsm_revisit.step(1, 0, &mut ctx_revisit, &mut h_script, &mut log_revisit),
        AiError::ReentrantTransition,
    );
    assert_eq!(fsm_revisit.state(), TestState::Move);
    assert_strictly_paired_hooks(&log_revisit);

    // 4. Exceeding max_transitions_per_tick returns TransitionLimitExceeded with balanced hooks.
    let mut fsm_lim = StateMachine::new(TestState::Idle, 2, 8).expect("valid fsm");
    let mut ctx_lim = ScriptedFsmCtx::new();
    let mut log_lim = Vec::new();
    ctx_lim.step_transitions.insert(ScriptedFsmCtx::state_key(TestState::Idle), Transition::new(TestState::Move, 1));
    ctx_lim.step_transitions.insert(ScriptedFsmCtx::state_key(TestState::Move), Transition::new(TestState::Work, 2));
    ctx_lim.step_transitions.insert(ScriptedFsmCtx::state_key(TestState::Work), Transition::new(TestState::Alert, 3));
    assert_ai_err(
        fsm_lim.step(1, 0, &mut ctx_lim, &mut h_script, &mut log_lim),
        AiError::TransitionLimitExceeded { limit: 2 },
    );
    assert_eq!(fsm_lim.state(), TestState::Work);
    assert_strictly_paired_hooks(&log_lim);
}

#[test]
fn fsm_epoch_guard_rewind_and_reset_with_cleanup() {
    let mut fsm = StateMachine::new(TestState::Idle, 2, 8).expect("valid fsm");
    let mut ctx = ScriptedFsmCtx::new();
    let mut handler = ScriptedFsmHandler;
    let mut log = Vec::new();

    // Calling reset_with before initial enter should NOT emit a spurious on_exit.
    fsm.reset_with(2, 0, &mut ctx, &mut handler, &mut log);
    assert!(log.is_empty());

    // Enter Idle and transition to Move in epoch 2, tick 10.
    ctx.step_transitions.insert(ScriptedFsmCtx::state_key(TestState::Idle), Transition::new(TestState::Move, 4));
    fsm.step(2, 10, &mut ctx, &mut handler, &mut log).expect("t10");
    assert_eq!(fsm.state(), TestState::Move);
    assert_eq!(fsm.epoch(), Some(2));
    let hist_before = fsm.history().to_vec();
    let digest_before = fsm.digest_with(mix_test_state);
    let log_len_before = log.len();

    // Stale epoch rejected with zero hooks and unchanged state/history/digest.
    assert_ai_err(fsm.step(1, 50, &mut ctx, &mut handler, &mut log), AiError::StaleEpoch { expected: 2, got: 1 });
    assert_eq!(fsm.state(), TestState::Move);
    assert_eq!(fsm.history(), hist_before.as_slice());
    assert_eq!(fsm.digest_with(mix_test_state), digest_before);
    assert_eq!(log.len(), log_len_before);

    // reset_with fires on_exit cleanly and resets to initial.
    fsm.reset_with(2, 12, &mut ctx, &mut handler, &mut log);
    assert_eq!(fsm.state(), TestState::Idle);
    assert!(fsm.history().is_empty());
    assert_eq!(log.last(), Some(&HookEvent::Exit(TestState::Move, TestState::Idle, 12)));

    // Next step enters initial cleanly.
    let rep_after_reset_with = fsm.step(2, 13, &mut ctx, &mut handler, &mut log).expect("t13");
    assert_eq!(rep_after_reset_with.state, TestState::Idle);
    assert_strictly_paired_hooks(&log);

    // Transition to Work, then test epoch advance reset.
    ctx.step_transitions.insert(ScriptedFsmCtx::state_key(TestState::Idle), Transition::new(TestState::Work, 5));
    fsm.step(2, 14, &mut ctx, &mut handler, &mut log).expect("t14");
    assert_eq!(fsm.state(), TestState::Work);

    let rep_epoch = fsm.step(3, 5, &mut ctx, &mut handler, &mut log).expect("epoch 3");
    assert!(rep_epoch.reset);
    assert_eq!(rep_epoch.state, TestState::Idle);
    assert_eq!(fsm.epoch(), Some(3));
    assert!(fsm.history().is_empty());

    // Transition to Move in epoch 3, then test tick rewind reset.
    ctx.step_transitions.insert(ScriptedFsmCtx::state_key(TestState::Idle), Transition::new(TestState::Move, 6));
    fsm.step(3, 10, &mut ctx, &mut handler, &mut log).expect("t10");
    assert_eq!(fsm.state(), TestState::Move);

    let rep_rewind = fsm.step(3, 9, &mut ctx, &mut handler, &mut log).expect("rewind t9");
    assert!(rep_rewind.reset);
    assert_eq!(rep_rewind.state, TestState::Idle);
    assert!(fsm.history().is_empty());

    // Explicit reset without hooks.
    fsm.reset(4, 0);
    assert_eq!(fsm.epoch(), Some(4));
    assert_eq!(fsm.state(), TestState::Idle);
}

#[test]
fn stuck_monitor_exact_limit_progress_engaged_and_reset() {
    let mut mon = StuckMonitor::new();
    assert_eq!(mon.stalled_ticks(10), 0);
    assert_eq!(mon.best_metric(), i64::MAX);

    // Initial observation establishes baseline metric 100 at tick 10.
    assert!(!mon.observe(10, 100, false, 5));
    assert_eq!(mon.best_metric(), 100);
    assert_eq!(mon.stalled_ticks(10), 0);

    // No improvement up to tick 14 (stalled 4 < 5): not stuck.
    assert!(!mon.observe(14, 100, false, 5));
    assert_eq!(mon.stalled_ticks(14), 4);

    // Exact limit tick 15 (stalled 5 >= 5): stuck!
    assert!(mon.observe(15, 100, false, 5));
    assert_eq!(mon.stalled_ticks(15), 5);

    // limit == 0 never reports stuck.
    assert!(!mon.observe(15, 100, false, 0));

    // Metric improves (95 < 100): resets stall timer.
    assert!(!mon.observe(16, 95, false, 5));
    assert_eq!(mon.best_metric(), 95);
    assert_eq!(mon.stalled_ticks(16), 0);

    // Engaged == true resets stall timer even when metric worsens.
    assert!(!mon.observe(20, 120, false, 5));
    assert!(!mon.observe(21, 120, true, 5));
    assert_eq!(mon.stalled_ticks(21), 0);
    assert!(!mon.observe(25, 120, false, 5));
    assert!(mon.observe(26, 120, false, 5));

    // Explicit reset clears best_metric and anchors progress tick.
    mon.reset(30);
    assert_eq!(mon.best_metric(), i64::MAX);
    assert_eq!(mon.stalled_ticks(30), 0);
    assert!(!mon.observe(34, 500, false, 5));
    assert_eq!(mon.best_metric(), 500);
}

// ============================================================================
// 5. Behavior Tree (Validation, Preemption, Interrupts & Cooldowns)
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum BtCond {
    Emergency,
    PowerOk,
    GuardOk,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum BtAct {
    Emergency,
    Step0,
    InnerPrep,
    Work,
    Fast,
    Slow,
    Burst,
    Fallback,
    LeafA,
    LeafB,
    LeafC,
}

struct TestBtCtx {
    emergency: bool,
    power_ok: bool,
    guard_ok: bool,
    fast_status: BtStatus,
    slow_status: BtStatus,
    burst_status: BtStatus,
    step0_calls: u32,
    prep_calls: u32,
    work_step: u32,
    work_completions: u32,
    burst_calls: u32,
    slow_ticks: u32,
    aborts: Vec<(BtAct, AbortReason, SimTick)>,
}

impl TestBtCtx {
    fn new() -> Self {
        Self {
            emergency: false,
            power_ok: true,
            guard_ok: true,
            fast_status: BtStatus::Running,
            slow_status: BtStatus::Running,
            burst_status: BtStatus::Success,
            step0_calls: 0,
            prep_calls: 0,
            work_step: 0,
            work_completions: 0,
            burst_calls: 0,
            slow_ticks: 0,
            aborts: Vec::new(),
        }
    }
}

struct TestBtHandler;

impl BtHandler<BtCond, BtAct, TestBtCtx> for TestBtHandler {
    fn eval_condition(&mut self, cond: &BtCond, ctx: &TestBtCtx, _tick: SimTick) -> bool {
        match cond {
            BtCond::Emergency => ctx.emergency,
            BtCond::PowerOk => ctx.power_ok,
            BtCond::GuardOk => ctx.guard_ok,
        }
    }

    fn tick_action(&mut self, action: &BtAct, ctx: &mut TestBtCtx, _tick: SimTick) -> BtStatus {
        match action {
            BtAct::Emergency => BtStatus::Success,
            BtAct::Step0 => {
                ctx.step0_calls += 1;
                BtStatus::Success
            }
            BtAct::InnerPrep => {
                ctx.prep_calls += 1;
                ctx.work_step = 0;
                BtStatus::Success
            }
            BtAct::Work => {
                ctx.work_step += 1;
                if ctx.work_step >= 3 {
                    ctx.work_completions += 1;
                    BtStatus::Success
                } else {
                    BtStatus::Running
                }
            }
            BtAct::Fast => ctx.fast_status,
            BtAct::Slow => {
                ctx.slow_ticks += 1;
                ctx.slow_status
            }
            BtAct::Burst => {
                ctx.burst_calls += 1;
                ctx.burst_status
            }
            BtAct::Fallback | BtAct::LeafA | BtAct::LeafB | BtAct::LeafC => BtStatus::Running,
        }
    }

    fn abort_action(&mut self, action: &BtAct, ctx: &mut TestBtCtx, reason: AbortReason, tick: SimTick) {
        if *action == BtAct::Work {
            ctx.work_step = 0;
        }
        ctx.aborts.push((*action, reason, tick));
    }
}

#[test]
fn bt_builder_rejects_all_malformed_tree_shapes() {
    // Empty composites.
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let n = b.sequence([]);
        assert_ai_err(b.build(n), AiError::EmptyComposite { node: n });
    }
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let n = b.reactive_sequence([]);
        assert_ai_err(b.build(n), AiError::EmptyComposite { node: n });
    }
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let n = b.selector([]);
        assert_ai_err(b.build(n), AiError::EmptyComposite { node: n });
    }
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let n = b.reactive_selector([]);
        assert_ai_err(b.build(n), AiError::EmptyComposite { node: n });
    }
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let n = b.parallel([], 1, 1);
        match b.build(n) {
            Err(AiError::EmptyComposite { node }) => assert_eq!(node, n),
            Err(AiError::InvalidThreshold) => {}
            other => panic!("expected EmptyComposite or InvalidThreshold for empty Parallel, got {other:?}"),
        }
    }

    // InvalidNode: missing root, missing composite child, missing decorator child.
    {
        let b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        assert_ai_err(b.build(NodeId(0)), AiError::InvalidNode { node: NodeId(0) });
    }
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let seq = b.sequence([NodeId(42)]);
        assert_ai_err(b.build(seq), AiError::InvalidNode { node: NodeId(42) });
    }
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let inv = b.invert(NodeId(9));
        assert_ai_err(b.build(inv), AiError::InvalidNode { node: NodeId(9) });
    }

    // CycleDetected: self-cycle and 2-node cycle.
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let self_node = b.invert(NodeId(0));
        assert_eq!(self_node, NodeId(0));
        assert_ai_err(b.build(self_node), AiError::CycleDetected { node: NodeId(0) });
    }
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let n0 = b.invert(NodeId(1));
        let n1 = b.always_succeed(n0);
        match b.build(n0) {
            Err(AiError::CycleDetected { node }) => assert!(node == n0 || node == n1),
            other => panic!("expected CycleDetected for 2-node cycle, got {other:?}"),
        }
    }

    // SharedNode: diamond DAG and duplicate child inside one composite.
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let leaf = b.action(BtAct::Fast);
        let left = b.invert(leaf);
        let right = b.always_succeed(leaf);
        let root = b.selector([left, right]);
        assert_ai_err(b.build(root), AiError::SharedNode { node: leaf });
    }
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let leaf = b.action(BtAct::Fast);
        let root = b.sequence([leaf, leaf]);
        assert_ai_err(b.build(root), AiError::SharedNode { node: leaf });
    }

    // InvalidThreshold on Parallel (0 or > children.len()).
    for (succ, fail) in [(0, 1), (1, 0), (3, 1), (1, 3)] {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let a = b.action(BtAct::Fast);
        let c = b.action(BtAct::Slow);
        let par = b.parallel([a, c], succ, fail);
        assert_ai_err(b.build(par), AiError::InvalidThreshold);
    }

    // InvalidDuration: 0 for Timeout, Cooldown, and Repeat.
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let a = b.action(BtAct::Fast);
        let t = b.timeout(0, a);
        assert_ai_err(b.build(t), AiError::InvalidDuration);
    }
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let a = b.action(BtAct::Fast);
        let c = b.cooldown(0, CooldownPolicy::OnSuccess, a);
        assert_ai_err(b.build(c), AiError::InvalidDuration);
    }
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let a = b.action(BtAct::Fast);
        let r = b.repeat(0, a);
        assert_ai_err(b.build(r), AiError::InvalidDuration);
    }
}

#[test]
fn bt_state_rejects_mismatched_tree_size() {
    let mut b_small: BtBuilder<BtCond, BtAct> = BtBuilder::new();
    let leaf = b_small.action(BtAct::Fast);
    let tree_small = b_small.build(leaf).expect("small tree");

    let mut b_large: BtBuilder<BtCond, BtAct> = BtBuilder::new();
    let c = b_large.condition(BtCond::PowerOk);
    let a = b_large.action(BtAct::Fast);
    let root = b_large.sequence([c, a]);
    let tree_large = b_large.build(root).expect("large tree");

    let mut state = BtState::new(&tree_small, 16);
    let mut ctx = TestBtCtx::new();
    let mut handler = TestBtHandler;

    assert_ai_err(
        state.tick(&tree_large, &mut ctx, &mut handler, 1, 0),
        AiError::StateTreeMismatch { expected_nodes: tree_large.len(), state_nodes: tree_small.len() },
    );
}

#[test]
fn bt_reactive_selector_preemption_cleans_nested_state_in_post_order() {
    // Part A: Nested Sequence -> Repeat(3) -> Sequence([InnerPrep, Work]) preempted mid-run,
    // verifying zero stale cursors or repeat counters upon later resumption.
    let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
    let c_emg = b.condition(BtCond::Emergency);
    let a_emg = b.action(BtAct::Emergency);
    let high_branch = b.sequence([c_emg, a_emg]);

    let a_step0 = b.action(BtAct::Step0);
    let a_prep = b.action(BtAct::InnerPrep);
    let a_work = b.action(BtAct::Work);
    let inner_seq = b.sequence([a_prep, a_work]);
    let repeat_node = b.repeat(3, inner_seq);
    let low_branch = b.sequence([a_step0, repeat_node]);

    let root = b.reactive_selector([high_branch, low_branch]);
    let tree = b.build(root).expect("valid reactive tree");
    assert_eq!(tree.root(), root);
    assert!(matches!(tree.node(repeat_node), Some(BtNode::Repeat { times: 3, .. })));

    let mut state = BtState::new(&tree, 128);
    let mut ctx = TestBtCtx::new();
    let mut handler = TestBtHandler;

    // Run ticks 0..=3 with emergency=false so 1 full repeat finishes and iteration 2 is Running.
    for tick in 0..=3 {
        let st = state.tick(&tree, &mut ctx, &mut handler, 1, tick).expect("normal tick");
        assert_eq!(st, BtStatus::Running);
    }
    assert_eq!(ctx.step0_calls, 1);
    assert_eq!(ctx.work_completions, 1);
    assert_eq!(ctx.prep_calls, 2);
    assert!(state.is_running(low_branch));
    assert!(state.is_running(repeat_node));
    assert!(state.is_running(inner_seq));
    assert!(state.is_running(a_work));

    // Tick 4: emergency preempts low_branch!
    ctx.emergency = true;
    state.clear_trace();
    let st4 = state.tick(&tree, &mut ctx, &mut handler, 1, 4).expect("preempt tick");
    assert_eq!(st4, BtStatus::Success);
    assert_eq!(ctx.aborts, vec![(BtAct::Work, AbortReason::Preempted, 4)]);
    assert!(state.active_nodes().is_empty());
    assert!(!state.is_running(low_branch));
    assert!(!state.is_running(repeat_node));
    assert!(!state.is_running(inner_seq));
    assert!(!state.is_running(a_work));

    // Verify innermost-first post-order among any aborted nodes recorded in trace.
    let aborted_order: Vec<NodeId> = state
        .trace()
        .iter()
        .filter(|e| e.tick == 4 && e.kind == BtTraceKind::Aborted(AbortReason::Preempted))
        .map(|e| e.node)
        .collect();
    let nested_chain = [a_work, inner_seq, repeat_node, low_branch];
    for pair in nested_chain.windows(2) {
        if let (Some(inner_pos), Some(outer_pos)) =
            (aborted_order.iter().position(|&n| n == pair[0]), aborted_order.iter().position(|&n| n == pair[1]))
        {
            assert!(inner_pos < outer_pos, "abort trace must be innermost-first: {aborted_order:?}");
        }
    }

    // Resume low_branch from tick 5: must restart at Step0 and complete ALL 3 repeat iterations!
    ctx.emergency = false;
    ctx.step0_calls = 0;
    ctx.prep_calls = 0;
    ctx.work_completions = 0;
    ctx.work_step = 0;

    let mut finished_tick = None;
    for tick in 5..=20 {
        let st = state.tick(&tree, &mut ctx, &mut handler, 1, tick).expect("resume tick");
        if tick == 5 {
            assert_eq!(ctx.step0_calls, 1, "low_branch cursor must restart at step 0");
            assert_eq!(ctx.prep_calls, 1, "inner_seq cursor must restart at prep");
        }
        if st == BtStatus::Success {
            finished_tick = Some(tick);
            break;
        }
    }
    assert!(finished_tick.is_some(), "resumed Repeat(3) should complete");
    assert_eq!(ctx.step0_calls, 1);
    assert_eq!(ctx.prep_calls, 3);
    assert_eq!(ctx.work_completions, 3, "repeat counter must have been cleared on abort");

    // Part B: Nested Parallel preemption verifies every active leaf is aborted once in post-order.
    let mut b2: BtBuilder<BtCond, BtAct> = BtBuilder::new();
    let c_int = b2.condition(BtCond::Emergency);
    let l_a = b2.action(BtAct::LeafA);
    let l_b = b2.action(BtAct::LeafB);
    let l_c = b2.action(BtAct::LeafC);
    let inner_par = b2.parallel([l_b, l_c], 2, 1);
    let inner_wrap = b2.sequence([inner_par]);
    let outer_par = b2.parallel([l_a, inner_wrap], 2, 1);
    let root2 = b2.reactive_selector([c_int, outer_par]);
    let tree2 = b2.build(root2).expect("nested parallel tree");

    let mut state2 = BtState::new(&tree2, 128);
    let mut ctx2 = TestBtCtx::new();
    assert_eq!(state2.tick(&tree2, &mut ctx2, &mut handler, 1, 0).expect("par tick 0"), BtStatus::Running);
    assert!(state2.is_running(l_a) && state2.is_running(l_b) && state2.is_running(l_c));

    ctx2.emergency = true;
    state2.clear_trace();
    assert_eq!(state2.tick(&tree2, &mut ctx2, &mut handler, 1, 1).expect("par preempt"), BtStatus::Success);
    assert!(state2.active_nodes().is_empty());
    assert_eq!(ctx2.aborts.len(), 3);
    for expected_leaf in [BtAct::LeafA, BtAct::LeafB, BtAct::LeafC] {
        assert_eq!(
            ctx2.aborts
                .iter()
                .filter(|&&(a, r, t)| a == expected_leaf && r == AbortReason::Preempted && t == 1)
                .count(),
            1
        );
    }

    let par_aborts: Vec<NodeId> = state2
        .trace()
        .iter()
        .filter(|e| e.tick == 1 && e.kind == BtTraceKind::Aborted(AbortReason::Preempted))
        .map(|e| e.node)
        .collect();
    for (child, parent) in
        [(l_b, inner_par), (l_c, inner_par), (inner_par, inner_wrap), (inner_wrap, outer_par), (l_a, outer_par)]
    {
        if let (Some(c_pos), Some(p_pos)) =
            (par_aborts.iter().position(|&n| n == child), par_aborts.iter().position(|&n| n == parent))
        {
            assert!(c_pos < p_pos, "expected child {child:?} aborted before parent {parent:?}");
        }
    }
}

#[test]
fn bt_reactive_sequence_guard_timeout_parallel_and_subtree_interrupt() {
    let mut handler = TestBtHandler;

    // 1. ReactiveSequence: earlier condition fails while later action is Running -> ConditionFailed.
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let c = b.condition(BtCond::PowerOk);
        let a = b.action(BtAct::Slow);
        let root = b.reactive_sequence([c, a]);
        let tree = b.build(root).expect("reactive sequence");
        let mut state = BtState::new(&tree, 32);
        let mut ctx = TestBtCtx::new();

        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 0).expect("t0"), BtStatus::Running);
        assert_eq!(ctx.slow_ticks, 1);

        ctx.power_ok = false;
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 1).expect("t1"), BtStatus::Failure);
        assert_eq!(ctx.slow_ticks, 1, "aborted leaf must not tick on failing tick");
        assert_eq!(ctx.aborts, vec![(BtAct::Slow, AbortReason::ConditionFailed, 1)]);
        assert!(state.active_nodes().is_empty());
    }

    // 2. Guard: condition fails while child is Running -> ConditionFailed.
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let a = b.action(BtAct::Slow);
        let root = b.guard(BtCond::GuardOk, a);
        let tree = b.build(root).expect("guard tree");
        let mut state = BtState::new(&tree, 32);
        let mut ctx = TestBtCtx::new();

        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 0).expect("t0"), BtStatus::Running);
        ctx.guard_ok = false;
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 1).expect("t1"), BtStatus::Failure);
        assert_eq!(ctx.aborts, vec![(BtAct::Slow, AbortReason::ConditionFailed, 1)]);
        assert!(state.active_nodes().is_empty());
    }

    // 3. Timeout: child exceeding max_ticks -> AbortReason::Timeout and Failure, then clean retry.
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let a = b.action(BtAct::Slow);
        let root = b.timeout(3, a);
        let tree = b.build(root).expect("timeout tree");
        let mut state = BtState::new(&tree, 32);
        let mut ctx = TestBtCtx::new();

        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 10).expect("t10"), BtStatus::Running);
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 11).expect("t11"), BtStatus::Running);
        assert!(ctx.aborts.is_empty());

        let mut timed_out_at = None;
        for tick in [12_u64, 13] {
            let st = state.tick(&tree, &mut ctx, &mut handler, 1, tick).expect("timeout tick");
            if st == BtStatus::Failure {
                timed_out_at = Some(tick);
                break;
            }
            assert_eq!(st, BtStatus::Running);
        }
        let t_out = timed_out_at.expect("timeout must trigger at elapsed 2 or 3 ticks");
        assert_eq!(ctx.aborts, vec![(BtAct::Slow, AbortReason::Timeout, t_out)]);
        assert!(state.active_nodes().is_empty());

        // Subsequent run starts a fresh timeout window and succeeds before timing out.
        ctx.aborts.clear();
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, t_out + 1).expect("retry 1"), BtStatus::Running);
        ctx.slow_status = BtStatus::Success;
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, t_out + 2).expect("retry 2"), BtStatus::Success);
        assert!(ctx.aborts.is_empty());
    }

    // 4. Parallel: hitting success_threshold or failure_threshold aborts still-running sibling with Cancelled.
    for (succ_t, fail_t, next_fast, expected_root) in
        [(1, 2, BtStatus::Success, BtStatus::Success), (2, 1, BtStatus::Failure, BtStatus::Failure)]
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let fast = b.action(BtAct::Fast);
        let slow = b.action(BtAct::Slow);
        let root = b.parallel([fast, slow], succ_t, fail_t);
        let tree = b.build(root).expect("parallel tree");
        let mut state = BtState::new(&tree, 32);
        let mut ctx = TestBtCtx::new();

        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 0).expect("p0"), BtStatus::Running);
        ctx.fast_status = next_fast;
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 1).expect("p1"), expected_root);
        assert_eq!(ctx.aborts, vec![(BtAct::Slow, AbortReason::Cancelled, 1)]);
        assert!(state.active_nodes().is_empty());
    }

    // 5. Invert, AlwaysSucceed, non-reactive Selector, and isolated interrupt_subtree.
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let c_false = b.condition(BtCond::Emergency);
        let inv = b.invert(c_false);
        let c_false_2 = b.condition(BtCond::Emergency);
        let always = b.always_succeed(c_false_2);
        let la = b.action(BtAct::LeafA);
        let lb = b.action(BtAct::LeafB);
        let par = b.parallel([la, lb], 2, 1);
        let root = b.sequence([inv, always, par]);
        let tree = b.build(root).expect("decorators + subtree tree");
        let mut state = BtState::new(&tree, 32);
        let mut ctx = TestBtCtx::new();

        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 0).expect("t0"), BtStatus::Running);
        assert!(state.is_running(la) && state.is_running(lb));

        // Interrupting ONLY `la` leaves `lb` untouched.
        state.interrupt_subtree(&tree, la, &mut ctx, &mut handler, AbortReason::Cancelled, 1);
        assert!(!state.is_running(la));
        assert!(state.is_running(lb));
        assert_eq!(ctx.aborts, vec![(BtAct::LeafA, AbortReason::Cancelled, 1)]);
    }
    {
        // Non-reactive Selector resumes its running child without re-evaluating earlier children.
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let c_first = b.condition(BtCond::Emergency);
        let a_second = b.action(BtAct::Slow);
        let root = b.selector([c_first, a_second]);
        let tree = b.build(root).expect("non-reactive selector");
        let mut state = BtState::new(&tree, 32);
        let mut ctx = TestBtCtx::new();

        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 0).expect("s0"), BtStatus::Running);
        // Flipping earlier condition to true does NOT preempt non-reactive Selector.
        ctx.emergency = true;
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 1).expect("s1"), BtStatus::Running);
        assert!(ctx.aborts.is_empty());
        assert_eq!(ctx.slow_ticks, 2);
    }
}

#[test]
fn bt_cooldown_policies_interrupt_vs_reset_and_stale_epoch() {
    let mut handler = TestBtHandler;

    // 1. CooldownPolicy::OnSuccess does NOT lock out after Failure, DOES lock out after Success.
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let a_burst = b.action(BtAct::Burst);
        let cd = b.cooldown(5, CooldownPolicy::OnSuccess, a_burst);
        let a_fb = b.action(BtAct::Fallback);
        let root = b.reactive_selector([cd, a_fb]);
        let tree = b.build(root).expect("on-success cooldown tree");
        let mut state = BtState::new(&tree, 64);
        let mut ctx = TestBtCtx::new();

        // Tick 10: Burst fails -> no cooldown started, Fallback becomes Running.
        ctx.burst_status = BtStatus::Failure;
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 10).expect("t10"), BtStatus::Running);
        assert_eq!(ctx.burst_calls, 1);

        // Tick 11: Burst runs again and succeeds -> cooldown locks ticks 12..15, opens at 16.
        ctx.burst_status = BtStatus::Success;
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 11).expect("t11"), BtStatus::Success);
        assert_eq!(ctx.burst_calls, 2);
        assert_eq!(ctx.aborts, vec![(BtAct::Fallback, AbortReason::Preempted, 11)]);

        // Tick 12: locked out -> Burst NOT called, Fallback runs.
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 12).expect("t12"), BtStatus::Running);
        assert_eq!(ctx.burst_calls, 2);

        // interrupt(Cancelled) aborts Fallback but PRESERVES cooldown!
        ctx.aborts.clear();
        state.interrupt(&tree, &mut ctx, &mut handler, AbortReason::Cancelled, 12);
        assert_eq!(ctx.aborts, vec![(BtAct::Fallback, AbortReason::Cancelled, 12)]);
        assert!(state.active_nodes().is_empty());

        // Tick 13: still locked out!
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 13).expect("t13"), BtStatus::Running);
        assert_eq!(ctx.burst_calls, 2);

        // Stale epoch 0 rejected with ZERO mutation to active_nodes, trace, or digest!
        let active_before = state.active_nodes();
        let trace_before = state.trace().to_vec();
        let digest_before = state.digest();
        assert_ai_err(state.tick(&tree, &mut ctx, &mut handler, 0, 99), AiError::StaleEpoch { expected: 1, got: 0 });
        assert_eq!(state.active_nodes(), active_before);
        assert_eq!(state.trace(), trace_before.as_slice());
        assert_eq!(state.digest(), digest_before);

        // interrupt(Reset) aborts Fallback with Reset AND clears cooldown!
        ctx.aborts.clear();
        state.interrupt(&tree, &mut ctx, &mut handler, AbortReason::Reset, 14);
        assert_eq!(ctx.aborts, vec![(BtAct::Fallback, AbortReason::Reset, 14)]);
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 14).expect("t14"), BtStatus::Success);
        assert_eq!(ctx.burst_calls, 3, "Reset must clear cooldown");

        // Enter cooldown again (tick 14..19), Fallback runs at tick 15.
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 15).expect("t15"), BtStatus::Running);
        assert_eq!(ctx.burst_calls, 3);

        // Epoch advance (1 -> 2): aborts Fallback with Reset AND clears cooldown!
        ctx.aborts.clear();
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 2, 0).expect("e2 t0"), BtStatus::Success);
        assert_eq!(ctx.aborts, vec![(BtAct::Fallback, AbortReason::Reset, 0)]);
        assert_eq!(ctx.burst_calls, 4);

        // Lock out at (epoch 2, tick 0..5), Fallback runs at tick 1, then rewind to tick 0!
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 2, 1).expect("e2 t1"), BtStatus::Running);
        assert_eq!(ctx.burst_calls, 4);
        ctx.aborts.clear();
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 2, 0).expect("e2 rewind"), BtStatus::Success);
        assert_eq!(ctx.aborts, vec![(BtAct::Fallback, AbortReason::Reset, 0)]);
        assert_eq!(ctx.burst_calls, 5);
    }

    // 2. CooldownPolicy::OnFinish locks out even after Failure, unlocking at exact tick boundary.
    {
        let mut b: BtBuilder<BtCond, BtAct> = BtBuilder::new();
        let a_burst = b.action(BtAct::Burst);
        let root = b.cooldown(4, CooldownPolicy::OnFinish, a_burst);
        let tree = b.build(root).expect("on-finish cooldown tree");
        let mut state = BtState::new(&tree, 32);
        let mut ctx = TestBtCtx::new();
        ctx.burst_status = BtStatus::Failure;

        // Tick 10: Burst runs and fails -> cooldown locked until tick 14.
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 10).expect("t10"), BtStatus::Failure);
        assert_eq!(ctx.burst_calls, 1);

        // Ticks 11..=13: locked out without invoking Burst.
        for tick in 11..=13 {
            assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, tick).expect("locked"), BtStatus::Failure);
            assert_eq!(ctx.burst_calls, 1);
        }

        // Tick 14: cooldown expired -> Burst invoked again and succeeds.
        ctx.burst_status = BtStatus::Success;
        assert_eq!(state.tick(&tree, &mut ctx, &mut handler, 1, 14).expect("t14"), BtStatus::Success);
        assert_eq!(ctx.burst_calls, 2);
    }
}

// ============================================================================
// 6. Decision (Clock, SplitMix64 RNG, Utility Ranking, Hysteresis & Weights)
// ============================================================================

#[test]
fn decision_clock_cadence_epoch_rewind_and_zero_interval() {
    assert_ai_err(DecisionClock::new(0), AiError::InvalidInterval);

    let mut clock = DecisionClock::new(10).expect("valid interval");
    assert_eq!(clock.interval(), 10);
    assert_eq!(clock.epoch(), None);
    assert_eq!(clock.last_run(), None);

    assert_eq!(clock.poll(2, 0), ClockAction::ResetAndRun);
    assert_eq!(clock.epoch(), Some(2));
    assert_eq!(clock.last_run(), Some(0));

    assert_eq!(clock.poll(2, 9), ClockAction::Skip);
    assert_eq!(clock.last_run(), Some(0));
    assert_eq!(clock.poll(2, 10), ClockAction::Run);
    assert_eq!(clock.last_run(), Some(10));

    // Stale epoch leaves state and digest untouched.
    let digest_before = clock.digest();
    assert_eq!(clock.poll(1, 500), ClockAction::StaleEpoch);
    assert_eq!(clock.epoch(), Some(2));
    assert_eq!(clock.last_run(), Some(10));
    assert_eq!(clock.digest(), digest_before);

    // Tick rewind triggers ResetAndRun.
    assert_eq!(clock.poll(2, 4), ClockAction::ResetAndRun);
    assert_eq!(clock.last_run(), Some(4));
    assert_eq!(clock.poll(2, 13), ClockAction::Skip);
    assert_eq!(clock.poll(2, 14), ClockAction::Run);

    // Epoch advance triggers ResetAndRun.
    assert_eq!(clock.poll(3, 1), ClockAction::ResetAndRun);
    assert_eq!(clock.epoch(), Some(3));
    assert_eq!(clock.last_run(), Some(1));

    // u64::MAX boundary without overflow.
    assert_eq!(clock.poll(3, u64::MAX - 10), ClockAction::Run);
    assert_eq!(clock.poll(3, u64::MAX - 1), ClockAction::Skip);
    assert_eq!(clock.poll(3, u64::MAX), ClockAction::Run);

    clock.reset();
    assert_eq!(clock.epoch(), None);
    assert_eq!(clock.last_run(), None);
    assert_eq!(clock.poll(1, 0), ClockAction::ResetAndRun);
}

#[test]
fn decision_rng_determinism_bound_and_non_mutating_fork() {
    let mut a = DecisionRng::new(0x1234_5678_9abc_def0, 7);
    let mut b = DecisionRng::new(0x1234_5678_9abc_def0, 7);
    let mut diff_stream = DecisionRng::new(0x1234_5678_9abc_def0, 8);

    assert_eq!(a.digest(), b.digest());
    for _ in 0..32 {
        assert_eq!(a.next_u64(), b.next_u64());
    }
    assert_eq!(a.state(), b.state());
    assert_ne!(a.next_u64(), diff_stream.next_u64());

    // next_bound(0) == None, next_bound(1) == Some(0), non-power-of-two bounds stay in range.
    assert_eq!(a.next_bound(0), None);
    assert_eq!(a.next_bound(1), Some(0));
    for _ in 0..64 {
        let v = a.next_bound(7).expect("positive bound");
        assert!(v < 7);
    }

    // fork leaves parent untouched and yields distinct child streams per salt.
    let parent_before = a.state();
    let mut child_1 = a.fork(1);
    let mut child_2 = a.fork(2);
    assert_eq!(a.state(), parent_before);
    let mut parent_clone = DecisionRng::from_state(parent_before);
    assert_eq!(a.next_u64(), parent_clone.next_u64());
    assert_ne!(child_1.next_u64(), child_2.next_u64());
}

#[test]
fn decision_utility_hysteresis_saturation_and_order_invariant_weighted_choice() {
    // 1. rank_options & select_best: bands, tie-breaking, duplicate key collapsing, order invariance.
    let opts_a = [
        ScoredOption::with_band("patrol", 0, 100),
        ScoredOption::with_band("escort", 0, 100),
        ScoredOption::with_band("defend", 1, -50),
        ScoredOption::with_band("patrol", 0, 120), // duplicate key with higher score wins
        ScoredOption::ineligible("blocked"),
        ScoredOption { key: "disabled_high", band: 99, score: i64::MAX, eligible: false },
    ];
    let opts_b = [opts_a[5], opts_a[3], opts_a[0], opts_a[4], opts_a[2], opts_a[1]];
    assert_eq!(rank_options(&opts_a), vec!["defend", "patrol", "escort"]);
    assert_eq!(rank_options(&opts_a), rank_options(&opts_b));
    assert_eq!(select_best(&opts_a), Some("defend"));
    assert_eq!(select_best(&opts_b), Some("defend"));
    assert_eq!(select_best::<u32>(&[]), None);
    assert_eq!(select_best(&[ScoredOption::ineligible(1_u32)]), None);

    // Equal band and score breaks by lowest key.
    let tied = [ScoredOption::new(9_u32, 50), ScoredOption::new(3_u32, 50)];
    assert_eq!(select_best(&tied), Some(3));

    // 2. select_with_hysteresis: margin holds current within band, saturates cleanly at i64::MAX / i64::MIN.
    let choices = [ScoredOption::with_band("alpha", 0, 115), ScoredOption::with_band("beta", 0, 100)];
    assert_eq!(select_with_hysteresis(Some("beta"), 20, &choices), Some("beta"));
    assert_eq!(select_with_hysteresis(Some("beta"), 10, &choices), Some("alpha"));

    // Higher band still beats current even with huge margin.
    let cross_band = [ScoredOption::with_band("urgent", 1, -1_000), ScoredOption::with_band("current", 0, i64::MAX)];
    assert_eq!(select_with_hysteresis(Some("current"), 1_000, &cross_band), Some("urgent"));

    // i64::MAX saturation: current (MAX - 5) + 100 saturates to MAX (does NOT wrap negative!).
    let sat_max = [ScoredOption::new("alpha", i64::MAX - 1), ScoredOption::new("zeta", i64::MAX - 5)];
    assert_eq!(select_with_hysteresis(Some("zeta"), 100, &sat_max), Some("zeta"));

    // Tied at saturated i64::MAX breaks by lowest key ("alpha" < "zeta").
    let sat_tie = [ScoredOption::new("alpha", i64::MAX), ScoredOption::new("zeta", i64::MAX - 5)];
    assert_eq!(select_with_hysteresis(Some("zeta"), 100, &sat_tie), Some("alpha"));

    // i64::MIN saturation with negative margin must not wrap positive.
    let sat_min = [ScoredOption::new("keep", i64::MIN + 2), ScoredOption::new("other", 0)];
    assert_eq!(select_with_hysteresis(Some("keep"), -100, &sat_min), Some("other"));

    // 3. select_weighted: empty, zero weights, u64::MAX/2 sum overflow safety, duplicate collapse, order invariance.
    let mut rng_empty = DecisionRng::new(1, 0);
    assert_eq!(select_weighted::<u32>(&[], &mut rng_empty), None);
    assert_eq!(select_weighted(&[WeightedOption::new(1_u32, 0), WeightedOption::new(2_u32, 0)], &mut rng_empty), None);

    let huge = u64::MAX / 2;
    let w_perm_1 = [
        WeightedOption::new(3_u32, huge),
        WeightedOption::new(1_u32, huge),
        WeightedOption::new(2_u32, 0),
        WeightedOption::new(1_u32, huge), // duplicate key 1 sums in u128 to huge * 2
    ];
    let w_perm_2 = [
        WeightedOption::new(1_u32, huge),
        WeightedOption::new(2_u32, 0),
        WeightedOption::new(1_u32, huge),
        WeightedOption::new(3_u32, huge),
    ];
    let w_collapsed = [WeightedOption::new(1_u32, huge.saturating_mul(2)), WeightedOption::new(3_u32, huge)];

    let mut rng1 = DecisionRng::new(0xdead_beef, 11);
    let mut rng2 = DecisionRng::new(0xdead_beef, 11);
    let mut rng3 = DecisionRng::new(0xdead_beef, 11);
    let mut count_1 = 0_u32;
    let mut count_3 = 0_u32;

    for _ in 0..64 {
        let p1 = select_weighted(&w_perm_1, &mut rng1).expect("huge weight draw 1");
        let p2 = select_weighted(&w_perm_2, &mut rng2).expect("huge weight draw 2");
        let p3 = select_weighted(&w_collapsed, &mut rng3).expect("collapsed weight draw");
        assert_eq!(p1, p2);
        assert_eq!(p1, p3);
        assert_eq!(rng1.state(), rng2.state());
        assert_eq!(rng1.state(), rng3.state());
        assert_ne!(p1, 2, "zero-weight option must never be selected");
        if p1 == 1 {
            count_1 += 1;
        } else if p1 == 3 {
            count_3 += 1;
        }
    }
    assert!(count_1 > 0 && count_3 > 0, "both positive-weight options should appear");
}

// ============================================================================
// 7. Dual-Gameplay End-to-End API Harnesses
// ============================================================================

// --- Harness A: Tactical Fog Scout & Reactive Base-Defense Controller ---

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum TacticalContact {
    Raider,
    Relay,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TacticalPosture {
    Scout,
    Defend,
    Regroup,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TacticalCond {
    ThreatNearOutpost,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TacticalAct {
    EngageIntruder,
    MoveToBeacon,
    ScanSector,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TacticalCommand {
    Hold,
    DefendAt(Coord2),
    MoveTo(Coord2),
    Scan(Coord2),
}

struct TacticalCtx {
    outpost: Coord2,
    threat_pos: Option<Coord2>,
    beacon: Coord2,
    scan_progress: u32,
    command: TacticalCommand,
    bt_aborts: Vec<(TacticalAct, AbortReason, SimTick)>,
}

struct TacticalFsmHandler;

impl StateHandler<TacticalPosture, TacticalCtx, Vec<(TacticalPosture, TacticalPosture, SimTick)>>
    for TacticalFsmHandler
{
    fn interrupt(
        &mut self,
        state: TacticalPosture,
        ctx: &TacticalCtx,
        _tick: SimTick,
        _dwell: u64,
    ) -> Option<Transition<TacticalPosture>> {
        if ctx.threat_pos.is_some() && state != TacticalPosture::Defend {
            Some(Transition::new(TacticalPosture::Defend, 1))
        } else {
            None
        }
    }

    fn on_step(
        &mut self,
        state: TacticalPosture,
        ctx: &mut TacticalCtx,
        _tick: SimTick,
        dwell: u64,
        _out: &mut Vec<(TacticalPosture, TacticalPosture, SimTick)>,
    ) -> Option<Transition<TacticalPosture>> {
        match state {
            TacticalPosture::Defend if ctx.threat_pos.is_none() => Some(Transition::new(TacticalPosture::Regroup, 2)),
            TacticalPosture::Regroup if dwell >= 1 => Some(Transition::new(TacticalPosture::Scout, 3)),
            _ => None,
        }
    }

    fn on_exit(
        &mut self,
        state: TacticalPosture,
        next: TacticalPosture,
        _ctx: &mut TacticalCtx,
        tick: SimTick,
        out: &mut Vec<(TacticalPosture, TacticalPosture, SimTick)>,
    ) {
        out.push((state, next, tick));
    }
}

struct TacticalBtHandler;

impl BtHandler<TacticalCond, TacticalAct, TacticalCtx> for TacticalBtHandler {
    fn eval_condition(&mut self, cond: &TacticalCond, ctx: &TacticalCtx, _tick: SimTick) -> bool {
        match cond {
            TacticalCond::ThreatNearOutpost => ctx.threat_pos.is_some_and(|p| p.manhattan(ctx.outpost) <= 4),
        }
    }

    fn tick_action(&mut self, action: &TacticalAct, ctx: &mut TacticalCtx, _tick: SimTick) -> BtStatus {
        match action {
            TacticalAct::EngageIntruder => {
                let target = ctx.threat_pos.unwrap_or(ctx.outpost);
                ctx.command = TacticalCommand::DefendAt(target);
                BtStatus::Success
            }
            TacticalAct::MoveToBeacon => {
                ctx.command = TacticalCommand::MoveTo(ctx.beacon);
                BtStatus::Success
            }
            TacticalAct::ScanSector => {
                ctx.command = TacticalCommand::Scan(ctx.beacon);
                ctx.scan_progress += 1;
                if ctx.scan_progress >= 3 {
                    ctx.scan_progress = 0;
                    BtStatus::Success
                } else {
                    BtStatus::Running
                }
            }
        }
    }

    fn abort_action(&mut self, action: &TacticalAct, ctx: &mut TacticalCtx, reason: AbortReason, tick: SimTick) {
        if *action == TacticalAct::ScanSector {
            ctx.scan_progress = 0;
        }
        ctx.bt_aborts.push((*action, reason, tick));
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct TacticalRunOutput {
    commands: Vec<(Epoch, SimTick, TacticalPosture, TacticalCommand)>,
    aborts: Vec<(TacticalAct, AbortReason, SimTick)>,
    fsm_exits: Vec<(TacticalPosture, TacticalPosture, SimTick)>,
    final_mem_digest: u64,
    final_bt_digest: u64,
    final_fsm_digest: u64,
    final_bus_digest: u64,
    epoch1_handle: Option<ScopedHandle<SubjectId>>,
}

fn build_tactical_tree() -> BehaviorTree<TacticalCond, TacticalAct> {
    let mut b = BtBuilder::new();
    let cond_threat = b.condition(TacticalCond::ThreatNearOutpost);
    let act_engage = b.action(TacticalAct::EngageIntruder);
    let defense_branch = b.sequence([cond_threat, act_engage]);

    let act_move = b.action(TacticalAct::MoveToBeacon);
    let act_scan = b.action(TacticalAct::ScanSector);
    let rep_scan = b.repeat(2, act_scan);
    let scout_branch = b.sequence([act_move, rep_scan]);

    let root = b.reactive_selector([defense_branch, scout_branch]);
    b.build(root).expect("valid tactical tree")
}

fn run_tactical_harness(extra_fog_decoys: bool) -> TacticalRunOutput {
    let tree = build_tactical_tree();
    let mut bt_state = BtState::new(&tree, 128);
    let mut memory: MemoryStore<Coord2, TacticalContact> = MemoryStore::new(16).expect("mem cap");
    let mut bb: Blackboard<&'static str, Coord2> = Blackboard::new();
    let mut bus: EventBus<Coord2> = EventBus::new(16).expect("bus cap");
    let mut cursor = EventCursor::new();
    let mut fsm = StateMachine::new(TacticalPosture::Scout, 3, 16).expect("fsm");
    let mut clock = DecisionClock::new(1).expect("clock");
    let mut stuck = StuckMonitor::new();

    let mut fsm_handler = TacticalFsmHandler;
    let mut bt_handler = TacticalBtHandler;
    let mut fsm_exits = Vec::new();
    let mut commands = Vec::new();
    let mut all_aborts = Vec::new();
    let mut epoch1_handle = None;

    let mix_contact = |h: &mut Hasher64, c: &TacticalContact| {
        h.mix_u8(match c {
            TacticalContact::Raider => 1,
            TacticalContact::Relay => 2,
        });
    };
    let mix_posture = |h: &mut Hasher64, p: TacticalPosture| {
        h.mix_u8(match p {
            TacticalPosture::Scout => 1,
            TacticalPosture::Defend => 2,
            TacticalPosture::Regroup => 3,
        });
    };

    let mut ctx = TacticalCtx {
        outpost: Coord2::new(1, 1),
        threat_pos: None,
        beacon: Coord2::new(3, 1),
        scan_progress: 0,
        command: TacticalCommand::Hold,
        bt_aborts: Vec::new(),
    };

    // Run 3 epochs (initial session + 2 full session restarts: 1 -> 2 -> 3).
    let mut epoch2_trace = Vec::new();
    let mut epoch3_trace = Vec::new();

    for epoch in 1_u64..=3 {
        stuck.reset(0);
        ctx.threat_pos = None;
        ctx.beacon = Coord2::new(3, 1);
        ctx.scan_progress = 0;

        for tick in 0_u64..=7 {
            let action = clock.poll(epoch, tick);
            assert!(matches!(action, ClockAction::ResetAndRun | ClockAction::Run));
            bb.sync(epoch, tick).expect("bb sync");

            // 6x6 map: top-left 4x4 visible on ticks 0..=4; on tick 5..=6 (2,2) goes to fog;
            // on tick 7 (2,2) is re-illuminated to disprove stale Raider belief.
            let mut mask = [false; 36];
            for y in 0..4 {
                for x in 0..4 {
                    mask[grid_idx(6, x, y)] = true;
                }
            }
            if tick == 5 || tick == 6 {
                mask[grid_idx(6, 2, 2)] = false;
            }
            let vis = GridVisibility::new(6, 6, &mask).expect("6x6 vis");

            let mut raw = Vec::new();
            // Visible Raider approaches on ticks 2..=4.
            if (2..=4).contains(&tick) {
                let raider_id = if extra_fog_decoys { 90_001 } else { 101 };
                raw.push(make_stimulus(raider_id, SenseChannel::Sight, 2, 2, TacticalContact::Raider, 90));
            }
            // Twin-world divergence strictly inside fogged region (x >= 4 or y >= 4).
            if extra_fog_decoys {
                raw.push(make_stimulus(77_001, SenseChannel::Sight, 5, 5, TacticalContact::Raider, 100));
                raw.push(make_stimulus(77_002, SenseChannel::Damage, 4, 5, TacticalContact::Relay, 200));
                raw.reverse();
            } else {
                raw.push(make_stimulus(55_001, SenseChannel::Sound, 5, 0, TacticalContact::Relay, 40));
            }

            let snap = PerceptionSnapshot::collect(epoch, tick, raw, &|s: &Stimulus<Coord2, TacticalContact>| {
                vis.is_visible(s.position)
            });

            // Capture a live ScopedHandle in epoch 1 tick 2 and test its resolution across epochs.
            if epoch == 1 && tick == 2 {
                let live = snap.stimuli().first().expect("raider visible at tick 2");
                let h = ScopedHandle::new(epoch, live.subject);
                assert_eq!(h.resolve(1), Ok(live.subject));
                epoch1_handle = Some(h);
            }
            if epoch > 1 {
                let stale = epoch1_handle.expect("captured in epoch 1");
                assert_ai_err(stale.resolve(epoch), AiError::StaleEpoch { expected: epoch, got: 1 });
            }

            let mem_rep = memory.ingest(&snap, |_| 10, |fact| vis.is_visible(fact.position)).expect("mem ingest");
            if epoch > 1 && tick == 0 {
                assert!(mem_rep.reset);
            }

            // Publish alert event when Raider belief is present in memory; clear defense_target on disproof.
            let remembered_raider =
                memory.facts().into_iter().find(|f| f.payload == TacticalContact::Raider).map(|f| f.position);
            if let Some(pos) = remembered_raider {
                bus.publish(epoch, tick, 10, Some(AgentId(1)), pos).expect("publish alert");
                bb.set("defense_target", pos, tick, Some(2));
            } else {
                bb.remove(&"defense_target");
            }

            let alerts = bus.read_by_priority(&mut cursor);
            let active_threat =
                alerts.first().map(|ev| ev.payload).or_else(|| bb.get(&"defense_target", tick).copied());
            ctx.threat_pos = active_threat;

            // Choose patrol beacon using hysteresis (outpost-relative priority).
            let beacon_pick = select_with_hysteresis(
                Some(ctx.beacon),
                5,
                &[ScoredOption::new(Coord2::new(3, 1), 50), ScoredOption::new(Coord2::new(1, 3), 52)],
            )
            .expect("beacon");
            ctx.beacon = beacon_pick;

            let fsm_rep = fsm.step(epoch, tick, &mut ctx, &mut fsm_handler, &mut fsm_exits).expect("fsm step");
            if epoch > 1 && tick == 0 {
                assert!(fsm_rep.reset);
            }

            let _bt_status = bt_state.tick(&tree, &mut ctx, &mut bt_handler, epoch, tick).expect("bt tick");

            let dist = ctx.outpost.manhattan(ctx.threat_pos.unwrap_or(ctx.beacon)) as i64;
            let _ = stuck.observe(tick, dist, ctx.threat_pos.is_some(), 4);

            // Stale epoch probe mid-session must fail cleanly with zero side effects.
            if epoch == 2 && tick == 3 {
                assert_ai_err(
                    memory.observe(1, 99, &[], |_| 10, |_| false),
                    AiError::StaleEpoch { expected: 2, got: 1 },
                );
                assert_ai_err(bb.sync(1, 99), AiError::StaleEpoch { expected: 2, got: 1 });
                assert_ai_err(
                    bus.publish(1, 99, 1, None, Coord2::new(0, 0)),
                    AiError::StaleEpoch { expected: 2, got: 1 },
                );
                assert_ai_err(
                    fsm.step(1, 99, &mut ctx, &mut fsm_handler, &mut fsm_exits),
                    AiError::StaleEpoch { expected: 2, got: 1 },
                );
                assert_ai_err(
                    bt_state.tick(&tree, &mut ctx, &mut bt_handler, 1, 99),
                    AiError::StaleEpoch { expected: 2, got: 1 },
                );
                assert_eq!(clock.poll(1, 99), ClockAction::StaleEpoch);
            }

            let entry = (epoch, tick, fsm_rep.state, ctx.command);
            commands.push(entry);
            if epoch == 2 {
                epoch2_trace.push((tick, fsm_rep.state, ctx.command));
            } else if epoch == 3 {
                epoch3_trace.push((tick, fsm_rep.state, ctx.command));
            }
        }

        // Verify memory disproof cleared the Raider belief when (2,2) was re-illuminated at tick 7.
        assert!(
            memory.facts().iter().all(|f| f.payload != TacticalContact::Raider),
            "re-illuminating (2,2) at tick 7 must disprove stale Raider belief"
        );
        all_aborts.append(&mut ctx.bt_aborts);
    }

    // Session restart parity: epoch 2 and epoch 3 replayed identical scenarios -> identical traces!
    assert_eq!(epoch2_trace, epoch3_trace);

    TacticalRunOutput {
        commands,
        aborts: all_aborts,
        fsm_exits,
        final_mem_digest: memory.digest_with(mix_coord, mix_contact),
        final_bt_digest: bt_state.digest(),
        final_fsm_digest: fsm.digest_with(mix_posture),
        final_bus_digest: bus.digest_with(|h, pos| mix_coord(h, *pos)),
        epoch1_handle,
    }
}

#[test]
fn harness_a_tactical_fog_scout_and_reactive_base_defense() {
    let run_a = run_tactical_harness(false);
    let run_b = run_tactical_harness(true);

    // Twin-world fog parity: different hidden contacts & shifted hidden IDs produce 100% identical outputs.
    assert_eq!(run_a.commands, run_b.commands);
    assert_eq!(run_a.aborts, run_b.aborts);
    assert_eq!(run_a.fsm_exits, run_b.fsm_exits);
    assert_eq!(run_a.final_mem_digest, run_b.final_mem_digest);
    assert_eq!(run_a.final_bt_digest, run_b.final_bt_digest);
    assert_eq!(run_a.final_fsm_digest, run_b.final_fsm_digest);
    assert_eq!(run_a.final_bus_digest, run_b.final_bus_digest);

    // Confirm reactive preemption aborted the running ScanSector action at tick 2 in every epoch.
    for expected_epoch_idx in 0..3 {
        let defend_entry = run_a.commands[expected_epoch_idx * 8 + 2];
        assert_eq!(defend_entry.2, TacticalPosture::Defend);
        assert_eq!(defend_entry.3, TacticalCommand::DefendAt(Coord2::new(2, 2)));
    }
    assert!(
        run_a.aborts.iter().any(|&(act, reason, tick)| act == TacticalAct::ScanSector
            && reason == AbortReason::Preempted
            && tick == 2),
        "reactive defense must preempt running ScanSector with AbortReason::Preempted"
    );
    assert_eq!(
        run_a
            .aborts
            .iter()
            .filter(|&&(act, reason, tick)| act == TacticalAct::ScanSector && reason == AbortReason::Reset && tick == 0)
            .count(),
        2,
        "epoch restarts 1->2 and 2->3 must reset running ScanSector with AbortReason::Reset"
    );

    // Confirm epoch 1 ScopedHandle rejects epochs 2 and 3.
    let h = run_a.epoch1_handle.expect("epoch 1 handle recorded");
    assert_ai_err(h.resolve(2), AiError::StaleEpoch { expected: 2, got: 1 });
    assert_ai_err(h.resolve(3), AiError::StaleEpoch { expected: 3, got: 1 });
}

// --- Harness B: Non-Combat Warehouse / Patrol Logistics Courier ---

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum WarehouseItem {
    Parcel(u16),
    BlockedAisle,
    SpillHazard,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CourierMode {
    Idle,
    Fetching,
    Delivering,
    Recharging,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CourierCond {
    LowBatteryOrHazard,
    HasJob,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CourierAct {
    DockAndCharge,
    ScanDispatch,
    CarryParcel,
    PatrolAisle,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CourierDirective {
    Charge,
    DeliverToBay(u16),
    Patrol,
}

struct CourierCtx {
    battery_pct: u8,
    hazard_nearby: bool,
    assigned_bay: Option<u16>,
    carry_ticks: u32,
    directive: CourierDirective,
    aborts: Vec<(CourierAct, AbortReason, SimTick)>,
}

struct CourierFsmHandler;

impl StateHandler<CourierMode, CourierCtx, Vec<CourierMode>> for CourierFsmHandler {
    fn interrupt(
        &mut self,
        state: CourierMode,
        ctx: &CourierCtx,
        _tick: SimTick,
        _dwell: u64,
    ) -> Option<Transition<CourierMode>> {
        if (ctx.battery_pct <= 20 || ctx.hazard_nearby) && state != CourierMode::Recharging {
            Some(Transition::new(CourierMode::Recharging, 10))
        } else {
            None
        }
    }

    fn on_enter(
        &mut self,
        state: CourierMode,
        _prev: Option<CourierMode>,
        _ctx: &mut CourierCtx,
        _tick: SimTick,
        out: &mut Vec<CourierMode>,
    ) {
        out.push(state);
    }

    fn on_step(
        &mut self,
        state: CourierMode,
        ctx: &mut CourierCtx,
        _tick: SimTick,
        _dwell: u64,
        _out: &mut Vec<CourierMode>,
    ) -> Option<Transition<CourierMode>> {
        match state {
            CourierMode::Idle if ctx.assigned_bay.is_some() => Some(Transition::new(CourierMode::Fetching, 1)),
            CourierMode::Fetching if ctx.carry_ticks > 0 => Some(Transition::new(CourierMode::Delivering, 2)),
            CourierMode::Delivering if ctx.assigned_bay.is_none() => Some(Transition::new(CourierMode::Idle, 3)),
            CourierMode::Recharging if ctx.battery_pct >= 80 && !ctx.hazard_nearby => {
                Some(Transition::new(CourierMode::Idle, 4))
            }
            _ => None,
        }
    }
}

struct CourierBtHandler;

impl BtHandler<CourierCond, CourierAct, CourierCtx> for CourierBtHandler {
    fn eval_condition(&mut self, cond: &CourierCond, ctx: &CourierCtx, _tick: SimTick) -> bool {
        match cond {
            CourierCond::LowBatteryOrHazard => ctx.battery_pct <= 20 || ctx.hazard_nearby,
            CourierCond::HasJob => ctx.assigned_bay.is_some(),
        }
    }

    fn tick_action(&mut self, action: &CourierAct, ctx: &mut CourierCtx, _tick: SimTick) -> BtStatus {
        match action {
            CourierAct::DockAndCharge => {
                ctx.directive = CourierDirective::Charge;
                ctx.battery_pct = 90;
                BtStatus::Success
            }
            CourierAct::ScanDispatch => BtStatus::Success,
            CourierAct::CarryParcel => {
                let bay = ctx.assigned_bay.unwrap_or(0);
                ctx.directive = CourierDirective::DeliverToBay(bay);
                ctx.carry_ticks += 1;
                if ctx.carry_ticks >= 3 {
                    ctx.carry_ticks = 0;
                    ctx.assigned_bay = None;
                    BtStatus::Success
                } else {
                    BtStatus::Running
                }
            }
            CourierAct::PatrolAisle => {
                ctx.directive = CourierDirective::Patrol;
                BtStatus::Success
            }
        }
    }

    fn abort_action(&mut self, action: &CourierAct, ctx: &mut CourierCtx, reason: AbortReason, tick: SimTick) {
        if *action == CourierAct::CarryParcel {
            ctx.carry_ticks = 0;
        }
        ctx.aborts.push((*action, reason, tick));
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ShiftRecord {
    epoch: Epoch,
    tick: SimTick,
    mode: CourierMode,
    directive: CourierDirective,
    sector: u8,
    beliefs: usize,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct WarehouseShiftOutput {
    trace: Vec<ShiftRecord>,
    aborts: Vec<(CourierAct, AbortReason, SimTick)>,
    fsm_enters: Vec<CourierMode>,
    mem_digest: u64,
    bt_digest: u64,
    fsm_digest: u64,
}

fn build_courier_tree() -> BehaviorTree<CourierCond, CourierAct> {
    let mut b = BtBuilder::new();
    let c_safety = b.condition(CourierCond::LowBatteryOrHazard);
    let a_charge = b.action(CourierAct::DockAndCharge);
    let safety_branch = b.sequence([c_safety, a_charge]);

    let a_scan = b.action(CourierAct::ScanDispatch);
    let cd_scan = b.cooldown(2, CooldownPolicy::OnSuccess, a_scan);
    let a_carry = b.action(CourierAct::CarryParcel);
    let timed_carry = b.timeout(5, a_carry);
    let delivery_seq = b.sequence([cd_scan, timed_carry]);
    let delivery_branch = b.guard(CourierCond::HasJob, delivery_seq);

    let a_patrol = b.action(CourierAct::PatrolAisle);
    let root = b.reactive_selector([safety_branch, delivery_branch, a_patrol]);
    b.build(root).expect("valid courier tree")
}

fn run_warehouse_shift(reverse_sensor_order: bool) -> WarehouseShiftOutput {
    let tree = build_courier_tree();
    let mut bt_state = BtState::new(&tree, 128);
    let mut memory: MemoryStore<Coord2, WarehouseItem> = MemoryStore::new(16).expect("mem cap");
    let mut bb: Blackboard<&'static str, u16> = Blackboard::new();
    let mut bus: EventBus<u16> = EventBus::new(16).expect("bus cap");
    let mut cursor = EventCursor::new();
    let mut fsm = StateMachine::new(CourierMode::Idle, 3, 16).expect("fsm");
    let mut clock = DecisionClock::new(1).expect("clock");
    let mut stuck = StuckMonitor::new();
    let rng = DecisionRng::new(0x5a5a_1234, 3);

    let mut fsm_handler = CourierFsmHandler;
    let mut bt_handler = CourierBtHandler;
    let mut fsm_enters = Vec::new();
    let mut trace = Vec::new();
    let mut all_aborts = Vec::new();

    let mix_item = |h: &mut Hasher64, item: &WarehouseItem| match *item {
        WarehouseItem::Parcel(bay) => {
            h.mix_u8(1);
            h.mix_u32(u32::from(bay));
        }
        WarehouseItem::BlockedAisle => h.mix_u8(2),
        WarehouseItem::SpillHazard => h.mix_u8(3),
    };
    let mix_mode = |h: &mut Hasher64, m: CourierMode| {
        h.mix_u8(match m {
            CourierMode::Idle => 0,
            CourierMode::Fetching => 1,
            CourierMode::Delivering => 2,
            CourierMode::Recharging => 3,
        });
    };

    let mut ctx = CourierCtx {
        battery_pct: 90,
        hazard_nearby: false,
        assigned_bay: None,
        carry_ticks: 0,
        directive: CourierDirective::Patrol,
        aborts: Vec::new(),
    };

    let mut shift1_parcel_handle: Option<ScopedHandle<SubjectId>> = None;

    for epoch in 1_u64..=2 {
        ctx.battery_pct = 90;
        ctx.hazard_nearby = false;
        ctx.assigned_bay = None;
        ctx.carry_ticks = 0;
        let mut active_sector = 1_u8;
        stuck.reset(0);
        // Derive an independent per-shift RNG stream without mutating parent rng.
        let mut shift_rng = rng.fork(epoch);

        for tick in 0_u64..=7 {
            let act = clock.poll(epoch, tick);
            assert!(matches!(act, ClockAction::ResetAndRun | ClockAction::Run));
            bb.sync(epoch, tick).expect("bb sync");

            // 5x5 warehouse floor: corridor y=0..3 visible, aisle (4,4) visible only on tick 0 and tick 5.
            let mut mask = [false; 25];
            for y in 0..3 {
                for x in 0..5 {
                    mask[grid_idx(5, x, y)] = true;
                }
            }
            if tick == 0 || tick == 5 {
                mask[grid_idx(5, 4, 4)] = true;
            }
            let vis = GridVisibility::new(5, 5, &mask).expect("5x5 warehouse vis");

            let mut raw = vec![
                make_stimulus(10, SenseChannel::Sight, 1, 1, WarehouseItem::Parcel(101), 60),
                make_stimulus(11, SenseChannel::Signal, 2, 1, WarehouseItem::Parcel(202), 50),
            ];
            if tick == 0 {
                // Temporary blockage sighted at (4,4) on tick 0; cleared by tick 5 re-scan.
                raw.push(make_stimulus(20, SenseChannel::Sight, 4, 4, WarehouseItem::BlockedAisle, 80));
            }
            if tick == 2 {
                // Battery drops critically low & spill alarm heard in fogged aisle (4,3) (TTL=2).
                ctx.battery_pct = 15;
                raw.push(make_stimulus(30, SenseChannel::Sound, 4, 3, WarehouseItem::SpillHazard, 90));
                bus.publish(epoch, tick, 25, Some(AgentId(9)), 999).expect("safety stop");
            }
            if reverse_sensor_order {
                raw.reverse();
            }

            let snap = PerceptionSnapshot::collect(epoch, tick, raw, &|s: &Stimulus<Coord2, WarehouseItem>| {
                vis.is_visible(s.position) || s.channel == SenseChannel::Sound
            });

            if epoch == 1 && tick == 0 {
                let first_subj = snap.stimuli()[0].subject;
                let h = ScopedHandle::new(epoch, first_subj);
                assert_eq!(h.resolve(1), Ok(first_subj));
                shift1_parcel_handle = Some(h);
            }
            if epoch == 2 && tick == 0 {
                let stale = shift1_parcel_handle.expect("shift 1 parcel handle");
                assert_ai_err(stale.resolve(2), AiError::StaleEpoch { expected: 2, got: 1 });
            }

            memory
                .ingest(
                    &snap,
                    |fact| match fact.payload {
                        WarehouseItem::SpillHazard => 2,
                        WarehouseItem::BlockedAisle => 20,
                        WarehouseItem::Parcel(_) => 5,
                    },
                    |fact| vis.is_visible(fact.position),
                )
                .expect("warehouse mem ingest");

            // At tick 4, the fogged SpillHazard from tick 2 must have expired by exact tick TTL (age 2 >= 2).
            if tick == 4 {
                assert!(
                    memory.facts().iter().all(|f| f.payload != WarehouseItem::SpillHazard),
                    "SpillHazard must expire by tick TTL at tick 4"
                );
            }

            // Check hazard presence from memory or priority safety bus.
            let safety_events = bus.read_by_priority(&mut cursor);
            let saw_spill = memory.facts().iter().any(|f| f.payload == WarehouseItem::SpillHazard);
            ctx.hazard_nearby = saw_spill || safety_events.iter().any(|e| e.priority >= 20);

            // Pick a delivery bay via order-invariant weighted selection when unassigned (ticks 0..7).
            if tick < 7 && ctx.assigned_bay.is_none() && !ctx.hazard_nearby && ctx.battery_pct > 20 {
                let mut candidates = [
                    WeightedOption::new(101_u16, 30),
                    WeightedOption::new(202_u16, 70),
                    WeightedOption::new(303_u16, 0),
                ];
                if reverse_sensor_order {
                    candidates.reverse();
                }
                let picked = select_weighted(&candidates, &mut shift_rng).expect("bay pick");
                bb.set("bay", picked, tick, Some(6));
                ctx.assigned_bay = bb.get(&"bay", tick).copied();
            }

            // Corridor sector assignment uses hysteresis to avoid oscillating between equal-value aisles.
            active_sector = select_with_hysteresis(
                Some(active_sector),
                10,
                &[ScoredOption::new(1_u8, 40), ScoredOption::new(2_u8, 45)],
            )
            .expect("sector");

            let fsm_rep = fsm.step(epoch, tick, &mut ctx, &mut fsm_handler, &mut fsm_enters).expect("courier fsm step");
            let _bt_res = bt_state.tick(&tree, &mut ctx, &mut bt_handler, epoch, tick).expect("courier bt tick");

            let _stalled = stuck.observe(tick, i64::from(ctx.carry_ticks), ctx.hazard_nearby, 4);

            // After tick 5 re-scans (4,4), the stale BlockedAisle belief must be disproved.
            if tick == 5 {
                assert!(
                    memory.facts().iter().all(|f| f.payload != WarehouseItem::BlockedAisle),
                    "re-scanning cleared aisle (4,4) must disprove BlockedAisle belief"
                );
            }

            trace.push(ShiftRecord {
                epoch,
                tick,
                mode: fsm_rep.state,
                directive: ctx.directive,
                sector: active_sector,
                beliefs: memory.len(),
            });
        }

        all_aborts.append(&mut ctx.aborts);
    }

    WarehouseShiftOutput {
        trace,
        aborts: all_aborts,
        fsm_enters,
        mem_digest: memory.digest_with(mix_coord, mix_item),
        bt_digest: bt_state.digest(),
        fsm_digest: fsm.digest_with(mix_mode),
    }
}

#[test]
fn harness_b_warehouse_logistics_courier_non_combat() {
    let normal = run_warehouse_shift(false);
    let reversed = run_warehouse_shift(true);

    // Order invariance: reversing raw stimuli and weighted candidates yields identical traces & digests.
    assert_eq!(normal, reversed);

    // Low-battery / spill hazard at tick 2 must preempt the running CarryParcel action cleanly.
    assert_eq!(
        normal
            .aborts
            .iter()
            .filter(|&&(act, reason, tick)| act == CourierAct::CarryParcel
                && reason == AbortReason::Preempted
                && tick == 2)
            .count(),
        2,
        "safety/battery interrupt must preempt running CarryParcel at tick 2 in both shifts"
    );

    // Courier must enter Recharging, recover to Delivering, complete delivery, and return to Patrol.
    assert!(normal.fsm_enters.contains(&CourierMode::Recharging));
    assert!(normal.fsm_enters.contains(&CourierMode::Delivering));
    assert!(normal.trace.iter().any(|r| r.tick == 2 && r.directive == CourierDirective::Charge));
    assert!(normal.trace.iter().any(|r| matches!(r.directive, CourierDirective::DeliverToBay(_))));
    assert!(normal.trace.iter().any(|r| r.tick == 7 && r.directive == CourierDirective::Patrol));
}
