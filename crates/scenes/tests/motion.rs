//! Independent regression checks for FrameStamp, slot Motion continuity and batched advance.
use simivo_scenes::{
    Actor, Command, FrameStamp, MAX_BATCH_STEPS, Metrics, Motion, SNAPSHOT_VERSION, STEP, Scenario, Simulation,
};

const STEP_NS: u64 = STEP.as_nanos() as u64;
const CITY: Scenario = Scenario::City { entities: 4096, vehicles: 410 };
const BATTLE: Scenario = Scenario::Battle { side: 128, dense: true };
const BATTLE_FOG: Scenario = Scenario::Battle { side: 32, dense: true };
const BATTLE_SMALL: Scenario = Scenario::Battle { side: 64, dense: true };
const SANDBOX: Scenario = Scenario::Sandbox { units: 256 };

struct Snapshot {
    stamp: FrameStamp,
    metrics: Metrics,
    actors: Vec<Actor>,
    motion: Vec<Motion>,
    selection_hash: u64,
}

impl Snapshot {
    fn capture(sim: &Simulation) -> Self {
        Self {
            stamp: sim.frame_stamp(),
            metrics: sim.metrics(),
            actors: sim.actors().to_vec(),
            motion: sim.motion().to_vec(),
            selection_hash: sim.selection_hash(),
        }
    }

    fn assert_matches(&self, sim: &Simulation, context: &str) {
        assert_eq!(sim.frame_stamp(), self.stamp, "{context}");
        assert_eq!(sim.metrics(), self.metrics, "{context}");
        assert_eq!(sim.actors(), self.actors.as_slice(), "{context}");
        assert_eq!(sim.motion(), self.motion.as_slice(), "{context}");
        assert_eq!(sim.selection_hash(), self.selection_hash, "{context}");
    }
}

fn scene_id(scenario: Scenario) -> u8 {
    match scenario {
        Scenario::City { .. } => 1,
        Scenario::Battle { .. } => 2,
        Scenario::Sandbox { .. } => 3,
        Scenario::Evacuation { .. } => 4,
    }
}

fn expected_stamp(scenario: Scenario, world_generation: u64, tick: u64) -> FrameStamp {
    let previous_tick = tick.saturating_sub(1);
    FrameStamp {
        version: SNAPSHOT_VERSION,
        scene_id: scene_id(scenario),
        world_generation,
        previous_tick,
        tick,
        previous_ns: previous_tick * STEP_NS,
        time_ns: tick * STEP_NS,
    }
}

fn select_all(sim: &mut Simulation) -> usize {
    sim.apply(Command::Select { a: [0.0; 2], b: [sim.extent(); 2] }).unwrap()
}

fn has_continuous_movement(sim: &Simulation) -> bool {
    sim.actors().iter().zip(sim.motion()).any(|(a, m)| m.continuous && m.previous != a.pos)
}

fn assert_initial_frame(sim: &Simulation, generation: u64) {
    assert_eq!(sim.frame_stamp(), expected_stamp(sim.scenario(), generation, 0));
    assert_eq!(sim.motion().len(), sim.actors().len());
    for (slot, (actor, motion)) in sim.actors().iter().zip(sim.motion()).enumerate() {
        assert_eq!(*motion, Motion { previous: actor.pos, continuous: false }, "{:?} slot {slot}", sim.scenario());
    }
}

fn assert_parity(actual: &Simulation, expected: &Simulation, context: &str) {
    assert_eq!(actual.frame_stamp(), expected.frame_stamp(), "{context}");
    assert_eq!(actual.metrics(), expected.metrics(), "{context}");
    assert_eq!(actual.actors(), expected.actors(), "{context}");
    assert_eq!(actual.motion(), expected.motion(), "{context}");
    assert_eq!(actual.queues(), expected.queues(), "{context}");
    assert_eq!(actual.fog(), expected.fog(), "{context}");
    assert_eq!(actual.selection_hash(), expected.selection_hash(), "{context}");
}

fn assert_battle_motion(before: &[Actor], sim: &Simulation, tick: u64) {
    assert_eq!(sim.motion().len(), sim.actors().len());
    assert_eq!(before.len(), sim.actors().len());
    for (slot, ((old, now), motion)) in before.iter().zip(sim.actors()).zip(sim.motion()).enumerate() {
        let same = now.visible && old.visible && old.hp != 0 && old.generation == now.generation;
        let corner =
            old.pos[0] as i32 / 16 != now.pos[0] as i32 / 16 && old.pos[1] as i32 / 16 != now.pos[1] as i32 / 16;
        let within = (old.pos[0] - now.pos[0]).abs() <= 3.0 && (old.pos[1] - now.pos[1]).abs() <= 3.0;
        let continuous = same && !corner && within;
        let expected = Motion { previous: if continuous { old.pos } else { now.pos }, continuous };
        assert_eq!(*motion, expected, "battle tick {tick} slot {slot}: old={old:?} now={now:?}");
    }
}

fn advance_to_with_final_batch(sim: &mut Simulation, target: u64, min_final: u64) -> u8 {
    assert!(target >= min_final);
    let max_batch = u64::from(MAX_BATCH_STEPS);
    let mut last = 0;
    while sim.metrics().tick < target {
        let remaining = target - sim.metrics().tick;
        let step = if remaining <= max_batch { remaining } else { (remaining - min_final).min(max_batch) };
        last = step as u8;
        assert!(sim.advance(last).unwrap().is_empty());
    }
    last
}

#[test]
fn initial_and_reset_frames_cut_every_slot_and_advance_world_generation() {
    for scene in [CITY, BATTLE_SMALL, SANDBOX] {
        let sim = Simulation::new(scene).unwrap();
        assert_initial_frame(&sim, 1);
    }

    let mut sim = Simulation::new(SANDBOX).unwrap();
    let mut generation = 1;
    for next in [CITY, BATTLE_SMALL, SANDBOX, SANDBOX] {
        let current = sim.scenario();
        sim.step();
        assert_eq!(sim.frame_stamp(), expected_stamp(current, generation, 1));
        sim.advance(1).unwrap();
        assert_eq!(sim.frame_stamp(), expected_stamp(current, generation, 2));
        assert!(has_continuous_movement(&sim), "{current:?} produced no continuous movement before reset");

        // A rejected reset must leave the live stamp, metrics, actors and motion intact.
        let saved = Snapshot::capture(&sim);
        assert!(sim.reset(Scenario::Sandbox { units: 0 }).is_err());
        saved.assert_matches(&sim, "rejected reset");

        sim.reset(next).unwrap();
        generation += 1;
        assert_initial_frame(&sim, generation);
    }
    sim.step();
    assert_eq!(sim.frame_stamp(), expected_stamp(SANDBOX, generation, 1));
}

#[test]
fn zero_step_batch_preserves_motion_allows_selection_and_rejects_oversized_batches() {
    for scene in [SANDBOX, CITY, BATTLE_SMALL] {
        let mut sim = Simulation::new(scene).unwrap();
        for tick in 0..=1_u64 {
            if tick == 1 {
                sim.advance(1).unwrap();
                assert_eq!(sim.frame_stamp(), expected_stamp(scene, 1, 1));
                assert!(has_continuous_movement(&sim), "{scene:?} tick 1 had no continuous movement");
            }
            let saved = Snapshot::capture(&sim);

            assert!(sim.advance(0).unwrap().is_empty(), "{scene:?} tick {tick}");
            saved.assert_matches(&sim, "zero-step no-op");

            let selected = select_all(&mut sim);
            assert!(selected > 0, "{scene:?} tick {tick} empty selection");
            let hash = sim.selection_hash();
            assert_ne!(hash, saved.selection_hash, "{scene:?} tick {tick} selection hash did not change");
            assert!(sim.advance(0).unwrap().is_empty(), "{scene:?} tick {tick} after select");
            assert_eq!(sim.frame_stamp(), saved.stamp);
            assert_eq!(sim.motion(), saved.motion.as_slice());
            assert_eq!(sim.metrics().selected, selected);
            assert_eq!(sim.metrics().state_hash, saved.metrics.state_hash);
            assert_eq!(sim.metrics().moving, saved.metrics.moving);
            assert_eq!(sim.selection_hash(), hash);
            assert_eq!(sim.actors().iter().filter(|a| a.selected).count(), selected);
            assert!(sim.actors().iter().zip(&saved.actors).all(|(a, b)| a.pos == b.pos));

            assert_eq!(sim.apply(Command::Clear), Ok(selected));
            assert!(sim.advance(0).unwrap().is_empty(), "{scene:?} tick {tick} after clear");
            saved.assert_matches(&sim, "zero-step after clear");

            if tick == 1 {
                for bad in [MAX_BATCH_STEPS + 1, u8::MAX] {
                    assert!(sim.advance(bad).is_err(), "{scene:?} accepted oversized batch {bad}");
                    saved.assert_matches(&sim, "rejected oversized batch");
                }
            }
        }
    }
}

#[test]
fn battle_death_and_respawn_cut_motion_then_resume_continuity() {
    let mut sim = Simulation::new(BATTLE).unwrap();
    let mut saw_living_move = false;
    let mut saw_death = false;
    let mut saw_dead_hold = false;
    let mut saw_visible_respawn = false;
    let mut saw_respawn_resumed = false;

    for tick in 1..=220 {
        let before = sim.actors().to_vec();
        sim.step();
        assert_eq!(sim.frame_stamp(), expected_stamp(BATTLE, 1, tick));
        assert_battle_motion(&before, &sim, tick);

        for ((old, now), motion) in before.iter().zip(sim.actors()).zip(sim.motion()) {
            if old.hp > 0 && now.hp > 0 && motion.continuous && motion.previous != now.pos {
                saw_living_move = true;
            }
            if old.hp > 0 && now.hp == 0 {
                assert!(!now.visible && !motion.continuous && motion.previous == now.pos);
                saw_death = true;
            } else if old.hp == 0 && now.hp == 0 {
                assert!(!now.visible && !motion.continuous && motion.previous == now.pos);
                saw_dead_hold = true;
            } else if old.hp == 0 && now.hp > 0 && now.generation == old.generation + 1 && now.visible {
                assert!(!motion.continuous && motion.previous == now.pos);
                saw_visible_respawn = true;
            }
            if old.generation > 0
                && now.generation == old.generation
                && old.hp > 0
                && now.hp > 0
                && motion.continuous
                && motion.previous == old.pos
            {
                saw_respawn_resumed = true;
            }
        }
        if saw_living_move && saw_death && saw_dead_hold && saw_visible_respawn && saw_respawn_resumed {
            break;
        }
    }

    assert!(saw_living_move, "never observed continuous living battle motion");
    assert!(saw_death, "never observed a battle death cut");
    assert!(saw_dead_hold, "never observed a dead slot staying cut");
    assert!(saw_visible_respawn, "never observed a visible respawn cut");
    assert!(saw_respawn_resumed, "never observed a respawned slot resume continuity");
}

#[test]
fn battle_fog_transitions_cut_motion_in_both_directions() {
    let mut sim = Simulation::new(BATTLE_FOG).unwrap();
    assert!(sim.actors().iter().any(|a| a.team == 1 && a.visible), "expected visible enemy at tick 0");

    assert!(select_all(&mut sim) > 0);
    sim.apply(Command::Move { to: [650.0, 1024.0] }).unwrap();

    let mut saw_vanish = false;
    let mut saw_stay_hidden = false;
    for _ in 0..220 {
        let before = sim.actors().to_vec();
        sim.step();
        assert_battle_motion(&before, &sim, sim.metrics().tick);

        let mut friendly_respawned = false;
        for ((old, now), motion) in before.iter().zip(sim.actors()).zip(sim.motion()) {
            if now.team == 0 && now.hp > 0 && now.generation != old.generation {
                friendly_respawned = true;
            }
            if old.team == 1 && old.hp > 0 && now.hp > 0 && old.generation == now.generation {
                if old.visible && !now.visible {
                    assert!(!motion.continuous && motion.previous == now.pos);
                    saw_vanish = true;
                } else if !old.visible && !now.visible {
                    assert!(!motion.continuous && motion.previous == now.pos);
                    saw_stay_hidden = true;
                }
            }
        }
        if friendly_respawned {
            select_all(&mut sim);
            sim.apply(Command::Move { to: [650.0, 1024.0] }).unwrap();
        }
        if saw_vanish && saw_stay_hidden && sim.actors().iter().all(|a| a.team == 0 || !a.visible) {
            break;
        }
    }
    assert!(saw_vanish, "never observed a living enemy vanish into fog");
    assert!(saw_stay_hidden, "never observed a hidden living enemy remain cut");

    assert!(select_all(&mut sim) > 0);
    sim.apply(Command::Move { to: [960.0, 1024.0] }).unwrap();

    let mut reappeared = vec![false; sim.actors().len()];
    let mut saw_reappear = false;
    let mut saw_reappeared_continuous = false;
    for _ in 0..220 {
        let before = sim.actors().to_vec();
        sim.step();
        assert_battle_motion(&before, &sim, sim.metrics().tick);

        for (slot, ((old, now), motion)) in before.iter().zip(sim.actors()).zip(sim.motion()).enumerate() {
            if old.team == 1 && old.hp > 0 && now.hp > 0 && old.generation == now.generation {
                if !old.visible && now.visible {
                    assert!(!motion.continuous && motion.previous == now.pos);
                    reappeared[slot] = true;
                    saw_reappear = true;
                } else if reappeared[slot] && old.visible && now.visible && motion.continuous {
                    assert_eq!(motion.previous, old.pos);
                    saw_reappeared_continuous = true;
                }
            }
        }
        if saw_reappear && saw_reappeared_continuous {
            break;
        }
    }
    assert!(saw_reappear, "never observed a living enemy reappear from fog");
    assert!(saw_reappeared_continuous, "reappeared enemy never resumed continuous motion");
}

#[test]
fn sandbox_cuts_only_edge_wraps_and_keeps_legal_moves_continuous() {
    let mut sim = Simulation::new(SANDBOX).unwrap();
    let extent = sim.extent();
    let mut wrapped_prev = vec![false; sim.actors().len()];
    let mut saw_wrap_high_to_low = false;
    let mut saw_wrap_low_to_high = false;
    let mut saw_wrap_recovery = false;
    let mut saw_normal_drive = false;

    for tick in 1..=80 {
        let before = sim.actors().to_vec();
        sim.step();
        assert_eq!(sim.frame_stamp(), expected_stamp(SANDBOX, 1, tick));

        for (slot, ((old, now), motion)) in before.iter().zip(sim.actors()).zip(sim.motion()).enumerate() {
            let dx = (now.pos[0] - old.pos[0]).abs();
            let dy = (now.pos[1] - old.pos[1]).abs();
            let wrapped = dx > 10.001 || dy > 10.001;
            if wrapped {
                let x_wrap = dx > extent - 16.0 && now.pos[1] == old.pos[1];
                let y_wrap = dy > extent - 16.0 && now.pos[0] == old.pos[0];
                assert!(x_wrap || y_wrap, "sandbox tick {tick} slot {slot} unexpected jump: {old:?} -> {now:?}");
                assert_eq!(*motion, Motion { previous: now.pos, continuous: false }, "tick {tick} slot {slot}");
                if (x_wrap && old.pos[0] > now.pos[0]) || (y_wrap && old.pos[1] > now.pos[1]) {
                    saw_wrap_high_to_low = true;
                } else {
                    saw_wrap_low_to_high = true;
                }
            } else {
                assert_eq!(*motion, Motion { previous: old.pos, continuous: true }, "tick {tick} slot {slot}");
                if old.pos != now.pos {
                    saw_normal_drive = true;
                    if wrapped_prev[slot] {
                        saw_wrap_recovery = true;
                    }
                }
            }
            wrapped_prev[slot] = wrapped;
        }
    }
    assert!(saw_wrap_high_to_low, "never observed high-to-low edge wrap");
    assert!(saw_wrap_low_to_high, "never observed low-to-high edge wrap");
    assert!(saw_wrap_recovery, "wrapped sandbox unit did not recover continuity on the next tick");
    assert!(saw_normal_drive, "never observed normal sandbox driving");

    // Express jam approach, return and full-speed ordered diagonal travel must never false-cut.
    let mut saw_jam_express = false;
    let mut saw_ordered_express = false;
    for step in 0..30 {
        match step {
            0 => {
                sim.apply(Command::Jam(true)).unwrap();
            }
            10 => {
                sim.apply(Command::Jam(false)).unwrap();
            }
            15 => {
                assert_eq!(select_all(&mut sim), 256);
                assert_eq!(sim.apply(Command::Move { to: [32.0, 32.0] }), Ok(256));
            }
            _ => {}
        }
        let before = sim.actors().to_vec();
        sim.step();
        for (slot, ((old, now), motion)) in before.iter().zip(sim.actors()).zip(sim.motion()).enumerate() {
            assert_eq!(*motion, Motion { previous: old.pos, continuous: true }, "step {step} slot {slot}");
            let dx = (now.pos[0] - old.pos[0]).abs();
            let dy = (now.pos[1] - old.pos[1]).abs();
            if step < 10 && (dx >= 9.99 || dy >= 9.99) {
                saw_jam_express = true;
            } else if step >= 15 && dx.hypot(dy) >= 9.99 && dx > 1.0 && dy > 1.0 {
                saw_ordered_express = true;
            }
        }
    }
    assert!(saw_jam_express, "never observed express-speed jam approach");
    assert!(saw_ordered_express, "never observed diagonal express ordered movement");
}

#[test]
fn city_vehicles_and_pedestrians_never_false_cut() {
    let mut sim = Simulation::new(CITY).unwrap();
    let mut saw_vehicle_edge_step = false;
    let mut saw_free_pedestrian_move = false;
    let mut saw_ordered_pedestrian_max_step = false;

    for tick in 1..=20 {
        if tick == 11 {
            assert_eq!(select_all(&mut sim), 4096);
            assert_eq!(sim.apply(Command::Move { to: [0.0, 0.0] }), Ok(4096 - 410));
        } else if tick == 15 {
            sim.apply(Command::Jam(true)).unwrap();
        }
        let before = sim.actors().to_vec();
        sim.step();
        assert_eq!(sim.frame_stamp(), expected_stamp(CITY, 1, tick));
        for (slot, ((old, now), motion)) in before.iter().zip(sim.actors()).zip(sim.motion()).enumerate() {
            assert_eq!(*motion, Motion { previous: old.pos, continuous: true }, "city tick {tick} slot {slot}");
            let dx = (now.pos[0] as i32 - old.pos[0] as i32).abs();
            let dy = (now.pos[1] as i32 - old.pos[1] as i32).abs();
            if now.vehicle && ((dx == 32 && dy == 0) || (dx == 0 && dy == 32)) {
                saw_vehicle_edge_step = true;
            }
            if !now.vehicle && tick <= 10 && (dx > 0 || dy > 0) {
                saw_free_pedestrian_move = true;
            }
            if !now.vehicle && tick > 10 && dx == 64 && dy == 64 {
                saw_ordered_pedestrian_max_step = true;
            }
        }
    }

    assert!(saw_vehicle_edge_step, "never observed a 32-unit city vehicle road step");
    assert!(saw_free_pedestrian_move, "never observed autonomous city pedestrian motion");
    assert!(saw_ordered_pedestrian_max_step, "never observed a 64x64 ordered city pedestrian step");
}

#[test]
fn batched_advance_two_to_eight_matches_step_by_step_last_adjacent_pair() {
    for scene in [CITY, SANDBOX, BATTLE_SMALL] {
        let mut batched = Simulation::new(scene).unwrap();
        let mut stepped = Simulation::new(scene).unwrap();

        for steps in 2..=MAX_BATCH_STEPS {
            match (scene, steps) {
                (CITY, 3) => {
                    for world in [&mut batched, &mut stepped] {
                        select_all(world);
                        world.apply(Command::Move { to: [0.0, 0.0] }).unwrap();
                    }
                }
                (SANDBOX, 3) => {
                    let left = Command::Select { a: [0.0, 0.0], b: [1024.0, 2048.0] };
                    let count = batched.apply(left).unwrap();
                    assert_eq!(stepped.apply(left).unwrap(), count);
                    assert!(count > 0 && count < 256);
                    for world in [&mut batched, &mut stepped] {
                        world.apply(Command::Move { to: [1900.0, 1900.0] }).unwrap();
                    }
                }
                (BATTLE_SMALL, 3) => {
                    for world in [&mut batched, &mut stepped] {
                        select_all(world);
                        world.apply(Command::Move { to: [960.0, 1024.0] }).unwrap();
                    }
                }
                (CITY | SANDBOX, 6) => {
                    for world in [&mut batched, &mut stepped] {
                        world.apply(Command::Jam(true)).unwrap();
                    }
                }
                (CITY | SANDBOX, 7) => {
                    for world in [&mut batched, &mut stepped] {
                        world.apply(Command::Jam(false)).unwrap();
                    }
                }
                _ => {}
            }

            let before_batch: Vec<[f32; 2]> = batched.actors().iter().map(|a| a.pos).collect();
            let events = batched.advance(steps).unwrap();
            if scene != BATTLE_SMALL {
                assert!(events.is_empty(), "{scene:?} batch {steps} emitted unexpected impacts");
            }

            let mut penultimate = Vec::new();
            for i in 0..steps {
                stepped.step();
                if i + 2 == steps {
                    penultimate = stepped.actors().iter().map(|a| a.pos).collect();
                }
            }

            let context = format!("{scene:?} batch {steps}");
            assert_parity(&batched, &stepped, &context);
            assert_eq!(batched.frame_stamp(), expected_stamp(scene, 1, stepped.metrics().tick), "{context}");

            let mut saw_last_pair_only = false;
            for (slot, ((actor, motion), (&start, &prev))) in
                batched.actors().iter().zip(batched.motion()).zip(before_batch.iter().zip(&penultimate)).enumerate()
            {
                if motion.continuous {
                    assert_eq!(motion.previous, prev, "{context} slot {slot}");
                    if prev != start && prev != actor.pos {
                        saw_last_pair_only = true;
                    }
                } else {
                    assert_eq!(motion.previous, actor.pos, "{context} slot {slot}");
                }
            }
            assert!(saw_last_pair_only, "{context} did not reflect the final adjacent pair");
        }
    }

    // Verify Sandbox edge wraps both on the final step and on an intermediate step of a batch.
    let mut stepped = Simulation::new(SANDBOX).unwrap();
    stepped.step();
    let mut found = None;
    for tick in 2..=80_u64 {
        stepped.step();
        let slots: Vec<usize> =
            stepped.motion().iter().enumerate().filter_map(|(slot, m)| (!m.continuous).then_some(slot)).collect();
        if !slots.is_empty() {
            found = Some((tick, slots));
            break;
        }
    }
    let (wrap_tick, wrapped_slots) = found.expect("sandbox did not wrap by tick 80");
    let wrap_positions: Vec<[f32; 2]> = stepped.actors().iter().map(|a| a.pos).collect();

    let mut end_wrap = Simulation::new(SANDBOX).unwrap();
    let end_batch = advance_to_with_final_batch(&mut end_wrap, wrap_tick, 2);
    assert!((2..=MAX_BATCH_STEPS).contains(&end_batch));
    assert_parity(&end_wrap, &stepped, "sandbox wrap on final batch step");
    for &slot in &wrapped_slots {
        assert_eq!(end_wrap.motion()[slot], Motion { previous: end_wrap.actors()[slot].pos, continuous: false });
    }

    stepped.step();
    let mut mid_wrap = Simulation::new(SANDBOX).unwrap();
    let mid_batch = advance_to_with_final_batch(&mut mid_wrap, wrap_tick + 1, 3);
    assert!((3..=MAX_BATCH_STEPS).contains(&mid_batch));
    assert_parity(&mid_wrap, &stepped, "sandbox wrap on intermediate batch step");
    for &slot in &wrapped_slots {
        assert_eq!(mid_wrap.motion()[slot], Motion { previous: wrap_positions[slot], continuous: true });
        assert_ne!(mid_wrap.actors()[slot].pos, wrap_positions[slot]);
    }
}
