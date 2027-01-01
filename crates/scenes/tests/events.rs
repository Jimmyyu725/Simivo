use simivo_scenes::{FrameStamp, ImpactEvent, MAX_BATCH_STEPS, Metrics, SNAPSHOT_VERSION, STEP, Scenario, Simulation};
use std::collections::HashSet;

const BATTLE: Scenario = Scenario::Battle { side: 128, dense: true };
const DISPERSED: Scenario = Scenario::Battle { side: 16, dense: false };
const CITY: Scenario = Scenario::City { entities: 4096, vehicles: 410 };
const SANDBOX: Scenario = Scenario::Sandbox { units: 64 };
const STEP_NS: u64 = STEP.as_nanos() as u64;

fn step_and_collect(sim: &mut Simulation, steps: u8) -> Vec<ImpactEvent> {
    let mut events = Vec::new();
    for _ in 0..steps {
        sim.step();
        let m = sim.metrics();
        for (ordinal, effect) in sim.impacts().iter().enumerate() {
            let [x, y] = effect.pos.map(|v| v as usize / 16);
            events.push(ImpactEvent {
                world_generation: m.generation,
                tick: m.tick,
                ordinal: ordinal as u32,
                pos: effect.pos,
                team: effect.team,
                visible: sim.fog()[y * 128 + x] != 0,
            });
        }
    }
    events
}

fn assert_same_world(actual: &Simulation, expected: &Simulation, generation: u64) {
    assert_eq!(actual.scenario(), expected.scenario());
    assert_eq!(actual.metrics(), Metrics { generation, ..expected.metrics() });
    assert_eq!(actual.frame_stamp(), FrameStamp { world_generation: generation, ..expected.frame_stamp() });
    assert_eq!(actual.selection_hash(), expected.selection_hash());
    assert!(actual.actors() == expected.actors());
    assert!(actual.motion() == expected.motion());
    assert!(actual.fog() == expected.fog());
    assert!(actual.queues() == expected.queues());
    assert_eq!(actual.projectiles(), expected.projectiles());
    assert_eq!(actual.impacts(), expected.impacts());
}

fn check_batch_keys(
    events: &[ImpactEvent],
    generation: u64,
    start_tick: u64,
    end_tick: u64,
    seen: &mut HashSet<(u64, u64, u32)>,
) {
    let mut prev: Option<(u64, u32)> = None;
    for e in events {
        assert_eq!(e.world_generation, generation);
        assert!((start_tick + 1..=end_tick).contains(&e.tick));
        match prev {
            Some((tick, ordinal)) if e.tick == tick => assert_eq!(e.ordinal, ordinal + 1),
            Some((tick, _)) => {
                assert!(e.tick > tick);
                assert_eq!(e.ordinal, 0);
            }
            None => assert_eq!(e.ordinal, 0),
        }
        prev = Some((e.tick, e.ordinal));
        assert!(seen.insert((e.world_generation, e.tick, e.ordinal)), "duplicate event key {e:?}");
    }
}

#[test]
fn advance_zero_through_eight_matches_single_step_and_keeps_all_events() {
    let mut single = Simulation::new(BATTLE).unwrap();
    let mut batch = Simulation::new(BATTLE).unwrap();
    let mut seen = HashSet::new();
    let mut saw_multi_tick = false;
    let mut saw_same_pos = false;
    let mut checked_zero = false;

    for _ in 0..8 {
        for steps in 0..=MAX_BATCH_STEPS {
            let start_tick = batch.metrics().tick;
            let expected = step_and_collect(&mut single, steps);
            let events = batch.advance(steps).unwrap();
            assert_eq!(events, expected);
            assert_same_world(&batch, &single, 1);
            check_batch_keys(&events, 1, start_tick, batch.metrics().tick, &mut seen);

            if steps == 0 {
                assert!(events.is_empty());
                continue;
            }
            let end_tick = batch.metrics().tick;
            let tail: Vec<_> = events.iter().filter(|e| e.tick == end_tick).collect();
            assert_eq!(tail.len(), batch.impacts().len());
            for (event, raw) in tail.iter().zip(batch.impacts()) {
                assert_eq!((event.pos, event.team), (raw.pos, raw.team));
            }
            if !tail.is_empty() && events.len() > tail.len() {
                saw_multi_tick = true;
            }
            let unique_pos: HashSet<_> = events.iter().map(|e| e.pos.map(f32::to_bits)).collect();
            if unique_pos.len() < events.len() {
                saw_same_pos = true;
            }
            if !batch.impacts().is_empty() && !checked_zero {
                assert!(batch.advance(0).unwrap().is_empty());
                assert!(batch.advance(0).unwrap().is_empty());
                assert_same_world(&batch, &single, 1);
                checked_zero = true;
            }
        }
    }
    assert!(!seen.is_empty());
    assert!(saw_multi_tick, "expected a batch retaining earlier-step impacts alongside the final step");
    assert!(saw_same_pos, "expected a batch retaining multiple impacts at one location");
    assert!(checked_zero, "expected non-empty impacts to check zero-step non-reemission");

    for scenario in [CITY, SANDBOX] {
        let mut single = Simulation::new(scenario).unwrap();
        let mut batch = Simulation::new(scenario).unwrap();
        for steps in 0..=MAX_BATCH_STEPS {
            let expected = step_and_collect(&mut single, steps);
            let events = batch.advance(steps).unwrap();
            assert!(expected.is_empty() && events.is_empty());
            assert_same_world(&batch, &single, 1);
        }
        assert_eq!(batch.frame_stamp().previous_tick, 35);
        assert_eq!(batch.frame_stamp().tick, 36);
        assert_eq!(batch.frame_stamp().time_ns, 36 * STEP_NS);
    }
}

#[test]
fn intermediate_impacts_use_their_own_fog_and_survive_final_step() {
    let mut probe = Simulation::new(DISPERSED).unwrap();
    let (death_tick, dead_pos) = (1..=400)
        .find_map(|_| {
            probe.step();
            probe.actors().iter().find(|a| a.team == 0 && a.hp == 0).map(|a| (probe.metrics().tick, a.pos))
        })
        .expect("expected a team-A casualty in dispersed battle");

    let mut single = Simulation::new(DISPERSED).unwrap();
    let mut batch = Simulation::new(DISPERSED).unwrap();
    for _ in 0..death_tick - 1 {
        single.step();
        batch.step();
    }

    let expected = step_and_collect(&mut single, 2);
    let events = batch.advance(2).unwrap();
    assert_eq!(events, expected);
    assert_same_world(&batch, &single, 1);

    let [cx, cy] = dead_pos.map(|v| v as usize / 16);
    assert_eq!(batch.fog()[cy * 128 + cx], 0, "fog should clear on the tick after a solo sector loss");

    let at_death: Vec<_> = events.iter().filter(|e| e.tick == death_tick && e.pos == dead_pos).collect();
    assert!(at_death.len() >= 2, "expected both hit and casualty at {dead_pos:?}: {at_death:?}");
    assert!(at_death.iter().all(|e| e.world_generation == 1 && e.visible));
    assert!(at_death.iter().any(|e| e.team == 0) && at_death.iter().any(|e| e.team == 1));
    let ordinals: HashSet<_> = at_death.iter().map(|e| e.ordinal).collect();
    assert_eq!(ordinals.len(), at_death.len());

    assert!(batch.impacts().iter().all(|e| e.pos != dead_pos), "final step should not keep prior-step casualty");
    assert!(batch.advance(0).unwrap().is_empty());
    assert_same_world(&batch, &single, 1);
}

#[test]
fn batch_over_limit_is_rejected_without_mutating_state() {
    for scenario in [BATTLE, CITY, SANDBOX] {
        let mut sim = Simulation::new(scenario).unwrap();
        let mut control = Simulation::new(scenario).unwrap();
        assert!(sim.advance(MAX_BATCH_STEPS + 1).is_err());
        assert!(sim.advance(u8::MAX).is_err());
        assert_same_world(&sim, &control, 1);

        if scenario == BATTLE {
            for _ in 0..200 {
                sim.step();
                control.step();
                if !sim.impacts().is_empty() {
                    break;
                }
            }
            assert!(!sim.impacts().is_empty(), "expected battle impacts before over-limit check");
        } else {
            for _ in 0..3 {
                sim.step();
                control.step();
            }
        }
        assert_same_world(&sim, &control, 1);

        for bad in [MAX_BATCH_STEPS + 1, u8::MAX] {
            assert!(sim.advance(bad).is_err(), "{scenario:?} accepted batch of {bad}");
            assert_same_world(&sim, &control, 1);
        }

        // A valid follow-up batch proves internal engine state was also untouched.
        let expected = step_and_collect(&mut control, 4);
        let events = sim.advance(4).unwrap();
        assert_eq!(events, expected);
        assert_same_world(&sim, &control, 1);
    }
}

#[test]
fn scene_switch_resets_clock_events_and_advances_world_generation() {
    let mut sim = Simulation::new(BATTLE).unwrap();
    let mut seen = HashSet::new();
    let mut gen1_events = Vec::new();
    let mut rounds = 0_usize;
    for round in 1_usize..=25 {
        let start = sim.metrics().tick;
        let events = sim.advance(MAX_BATCH_STEPS).unwrap();
        check_batch_keys(&events, 1, start, sim.metrics().tick, &mut seen);
        gen1_events.extend(events);
        if !gen1_events.is_empty() {
            rounds = round;
            break;
        }
    }
    assert!(rounds > 0 && !gen1_events.is_empty(), "expected battle events in generation 1");

    let reset_stamp = |scene_id, world_generation| FrameStamp {
        version: SNAPSHOT_VERSION,
        scene_id,
        world_generation,
        previous_tick: 0,
        tick: 0,
        previous_ns: 0,
        time_ns: 0,
    };

    for (index, (scenario, scene_id, steps)) in [(CITY, 1, 5), (SANDBOX, 3, 4)].into_iter().enumerate() {
        let generation = (index + 2) as u64;
        sim.reset(scenario).unwrap();
        let mut fresh = Simulation::new(scenario).unwrap();
        assert_eq!(sim.frame_stamp(), reset_stamp(scene_id, generation));
        assert!(sim.impacts().is_empty() && sim.projectiles().is_empty() && sim.fog().is_empty());
        assert_eq!(sim.queues().is_empty(), scenario == SANDBOX);
        assert!(sim.motion().iter().all(|m| !m.continuous));
        assert!(sim.advance(0).unwrap().is_empty());
        assert_same_world(&sim, &fresh, generation);

        let expected = step_and_collect(&mut fresh, steps);
        let events = sim.advance(steps).unwrap();
        assert!(expected.is_empty() && events.is_empty());
        assert_same_world(&sim, &fresh, generation);
        let end = u64::from(steps);
        assert_eq!(sim.frame_stamp().previous_tick, end - 1);
        assert_eq!(sim.frame_stamp().tick, end);
        assert_eq!(sim.frame_stamp().previous_ns, (end - 1) * STEP_NS);
        assert_eq!(sim.frame_stamp().time_ns, end * STEP_NS);
    }

    sim.reset(BATTLE).unwrap();
    let mut fresh = Simulation::new(BATTLE).unwrap();
    assert_eq!(sim.frame_stamp(), reset_stamp(2, 4));
    assert!(sim.impacts().is_empty() && sim.projectiles().is_empty() && sim.fog().len() == 128 * 128);
    assert!(sim.motion().iter().all(|m| !m.continuous));
    assert!(sim.advance(0).unwrap().is_empty());
    assert_same_world(&sim, &fresh, 4);

    let mut gen4_events = Vec::new();
    for _ in 0..rounds {
        let start = sim.metrics().tick;
        let expected = step_and_collect(&mut fresh, MAX_BATCH_STEPS);
        let events = sim.advance(MAX_BATCH_STEPS).unwrap();
        check_batch_keys(&events, 4, start, sim.metrics().tick, &mut seen);
        assert_eq!(events.len(), expected.len());
        for (actual, base) in events.iter().zip(&expected) {
            assert_eq!(*actual, ImpactEvent { world_generation: 4, ..*base });
        }
        gen4_events.extend(events);
    }
    assert_same_world(&sim, &fresh, 4);
    assert_eq!(gen4_events.len(), gen1_events.len());
    for (first, fourth) in gen1_events.iter().zip(&gen4_events) {
        assert_eq!((first.world_generation, fourth.world_generation), (1, 4));
        assert_eq!(*fourth, ImpactEvent { world_generation: 4, ..*first });
    }

    // Same-scenario reset still increments generation and clears battle effects; failed reset does not.
    sim.reset(BATTLE).unwrap();
    let fresh = Simulation::new(BATTLE).unwrap();
    assert_eq!(sim.frame_stamp(), reset_stamp(2, 5));
    assert!(sim.impacts().is_empty() && sim.projectiles().is_empty());
    assert!(sim.advance(0).unwrap().is_empty());
    assert_same_world(&sim, &fresh, 5);

    assert!(sim.reset(Scenario::Battle { side: 0, dense: true }).is_err());
    assert_same_world(&sim, &fresh, 5);
}
