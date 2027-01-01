use simivo_scenes::Command::{Attack, Clear, Jam, Move, Select};
use simivo_scenes::{Command, Formation, Metrics, STEP, Scenario, Simulation};
use std::time::Duration;

const SANDBOX: Scenario = Scenario::Sandbox { units: 9 };
const CITY: Scenario = Scenario::City { entities: 4096, vehicles: 410 };
const BATTLE: Scenario = Scenario::Battle { side: 128, dense: true };

fn select_all(sim: &mut Simulation) -> usize {
    sim.apply(Select { a: [sim.extent(); 2], b: [0.0; 2] }).unwrap()
}

fn advance(sim: &mut Simulation, ticks: usize) {
    for _ in 0..ticks {
        sim.step();
    }
}

#[test]
fn resets_isolate_commands_even_when_reusing_the_same_slots() {
    assert_eq!(STEP, Duration::from_millis(20));
    let mut sim = Simulation::new(SANDBOX).unwrap();
    assert_eq!(sim.metrics().generation, 1);
    for next in [CITY, BATTLE, SANDBOX, SANDBOX] {
        select_all(&mut sim);
        sim.apply(Command::Formation(Formation::Line)).unwrap();
        sim.apply(Move { to: [100.0; 2] }).unwrap();
        if sim.scenario() != BATTLE {
            sim.apply(Jam(true)).unwrap();
        }
        sim.step();
        let old = sim.metrics().generation;
        sim.reset(next).unwrap();
        let generation = old + 1;
        let mut fresh = Simulation::new(next).unwrap();
        assert_eq!(sim.scenario(), next);
        assert_eq!(sim.metrics(), Metrics { generation, ..fresh.metrics() }, "{next:?}");
        assert_eq!(sim.selection_hash(), fresh.selection_hash());
        assert!(sim.actors() == fresh.actors(), "{next:?} retained actors");
        assert!(sim.fog() == fresh.fog() && sim.queues() == fresh.queues(), "{next:?} retained overlays");
        assert!(sim.projectiles().is_empty() && sim.impacts().is_empty());

        let all = Select { a: [sim.extent(); 2], b: [0.0; 2] };
        assert_eq!(sim.apply_at(generation, all).unwrap(), select_all(&mut fresh));
        assert!(sim.apply_at(old, Clear).is_err(), "{next:?} accepted stale clear");
        for world in [&mut sim, &mut fresh] {
            world.apply(Move { to: [900.0; 2] }).unwrap();
        }
        assert!(sim.apply_at(old, Move { to: [0.0; 2] }).is_err(), "{next:?} accepted stale move");
        sim.step();
        fresh.step();
        assert_eq!(sim.metrics(), Metrics { generation, ..fresh.metrics() }, "{next:?} tick 1");
        assert!(sim.actors() == fresh.actors(), "{next:?} inherited an order");
    }
}

#[test]
fn rejected_resets_and_coordinates_preserve_the_live_order() {
    let mut sim = Simulation::new(Scenario::Sandbox { units: 1 }).unwrap();
    sim.step();
    let p = sim.actors()[0].pos;
    assert_eq!(sim.apply(Select { a: p, b: p }), Ok(1));
    let edge = sim.extent();
    let goal = [0.0, edge - 1.0];
    assert_eq!(sim.apply(Move { to: goal }), Ok(1));
    let before = sim.metrics();
    for bad in [
        Scenario::Sandbox { units: 0 },
        Scenario::City { entities: 4096, vehicles: 4096 },
        Scenario::Battle { side: 25_001, dense: true },
    ] {
        assert!(sim.reset(bad).is_err(), "accepted {bad:?}");
        assert_eq!(sim.metrics(), before, "{bad:?}");
    }
    for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        for cmd in
            [Select { a: [v, 0.0], b: p }, Select { a: p, b: [0.0, v] }, Move { to: [v, 0.0] }, Move { to: [0.0, v] }]
        {
            assert!(sim.apply(cmd).is_err(), "accepted {cmd:?}");
            assert!(sim.actors()[0].selected, "lost selection after {cmd:?}");
        }
    }
    for to in [[-0.01, 0.0], [0.0, -1.0], [edge, 0.0], [0.0, edge]] {
        assert!(sim.apply(Move { to }).is_err(), "accepted {to:?}");
    }
    assert_eq!(sim.metrics(), before);
    assert_eq!(sim.apply(Select { a: [edge; 2], b: [edge + 1.0; 2] }), Ok(0));
    assert_eq!(sim.apply(Move { to: [1.0; 2] }), Ok(0));
    advance(&mut sim, 300);
    assert_eq!(sim.actors()[0].pos, goal);
}

#[test]
fn all_three_formations_fit_the_corner_without_collapsing_slots() {
    for shape in [Formation::Box, Formation::Line, Formation::Wedge] {
        let mut sim = Simulation::new(SANDBOX).unwrap();
        assert_eq!(select_all(&mut sim), 9);
        assert_eq!(sim.apply(Command::Formation(shape)), Ok(9));
        assert_eq!(sim.apply(Move { to: [0.0; 2] }), Ok(9));
        assert_eq!(sim.apply(Clear), Ok(9));
        advance(&mut sim, 300);
        assert_eq!(sim.metrics().moving, 0, "{shape:?}");
        // Slot assignment can minimize crossings; inspect geometry, not ID order.
        let mut units = sim.actors().to_vec();
        units.sort_by(|a, b| a.pos[1].total_cmp(&b.pos[1]).then(a.pos[0].total_cmp(&b.pos[0])));
        for (i, a) in units.iter().enumerate() {
            assert!(!a.selected && a.pos.iter().all(|v| (0.0..64.0).contains(v)), "{shape:?}: {a:?}");
            assert!(units[..i].iter().all(|b| b.pos != a.pos), "{shape:?} duplicate slot {i}");
        }
        let [top, middle, bottom] = [0_usize, 3, 6].map(|i| units[i].pos);
        match shape {
            Formation::Line => assert!(units.iter().all(|a| a.pos[1] == top[1]), "line: {units:?}"),
            Formation::Box => assert!(top[0] == middle[0] && middle[0] == bottom[0], "box: {units:?}"),
            Formation::Wedge => assert!(top[0] == bottom[0] && middle[0] < top[0], "wedge: {units:?}"),
        }
    }
}

#[test]
fn city_moves_only_pedestrians_in_a_mixed_selection() {
    let mut ordered = Simulation::new(CITY).unwrap();
    let mut control = Simulation::new(CITY).unwrap();
    for sim in [&mut ordered, &mut control] {
        sim.step();
        assert_eq!(select_all(sim), 4096);
    }
    assert_eq!(ordered.apply(Move { to: [0.0; 2] }), Ok(4096 - 410));
    // Starting at tick 31, changed pedestrian density can legitimately reroute traffic.
    for tick in 2..=30 {
        ordered.step();
        control.step();
        for id in 0..410 {
            assert_eq!(ordered.actors()[id], control.actors()[id], "tick {tick} car {id}");
        }
        assert!(ordered.queues() == control.queues(), "tick {tick} FIFO mismatch");
    }
    let distance = |sim: &Simulation| sim.actors()[410..].iter().map(|a| a.pos[0] + a.pos[1]).sum::<f32>();
    assert!(distance(&ordered) < distance(&control), "pedestrians did not approach the corner");
}

#[test]
fn jam_is_idempotent_and_changes_real_traffic() {
    for (scene, ticks) in [(Scenario::Sandbox { units: 512 }, 300), (CITY, 10)] {
        let mut sim = Simulation::new(scene).unwrap();
        let mut control = Simulation::new(scene).unwrap();
        assert!(sim.apply(Attack { target: 0 }).is_err());
        assert_eq!(sim.apply(Jam(true)), Ok(1));
        assert_eq!(sim.apply(Jam(true)), Ok(0));
        assert!(sim.metrics().jam);
        advance(&mut sim, ticks);
        advance(&mut control, ticks);
        let waiting = sim.metrics().queued;
        assert!(waiting > control.metrics().queued, "{scene:?} jam did not increase the queue: {waiting}");
        assert_eq!(sim.apply(Jam(false)), Ok(1));
        assert_eq!(sim.apply(Jam(false)), Ok(0));
        assert!(!sim.metrics().jam);
        sim.step();
        assert!(sim.metrics().queued < waiting, "{scene:?} queue did not drain: {waiting} -> {:?}", sim.metrics());
    }
}

#[test]
fn battle_rejects_hidden_and_friendly_targets_and_honors_visible_orders() {
    let mut sim = Simulation::new(Scenario::Battle { side: 16, dense: false }).unwrap();
    sim.step();
    assert_eq!(select_all(&mut sim), 16);
    assert!(sim.actors().iter().all(|a| a.selected == (a.team == 0)));
    let hidden = sim.actors().iter().find(|a| a.team == 1 && !a.visible).expect("no hidden opponent").id;
    for target in [0, hidden, u32::MAX] {
        assert!(sim.apply(Attack { target }).is_err(), "accepted target {target}");
    }
    assert!(sim.apply(Jam(true)).is_err());
    assert_eq!(sim.metrics().selected, 16);

    sim.reset(BATTLE).unwrap();
    let mut control = Simulation::new(BATTLE).unwrap();
    let mut moved = Simulation::new(BATTLE).unwrap();
    for world in [&mut sim, &mut control, &mut moved] {
        world.step();
        assert_eq!(select_all(world), 128);
    }
    assert_eq!(sim.metrics().state_hash, control.metrics().state_hash, "diverged before the attack");
    let target = sim.actors().iter().find(|a| a.team == 1 && a.visible).expect("no visible opponent").id;
    assert_eq!(sim.apply(Attack { target }), Ok(128));
    assert_eq!(moved.apply(Move { to: [100.0; 2] }), Ok(128));
    advance(&mut sim, 12);
    advance(&mut control, 12);
    advance(&mut moved, 12);
    let changed = moved.actors()[..128].iter().zip(control.actors()).any(|(a, b)| a.pos != b.pos);
    assert!(changed, "move had no effect on friendly positions");
    assert_ne!(sim.metrics().state_hash, control.metrics().state_hash, "attack on {target} had no effect");
}

#[test]
fn battle_damage_follows_flight_and_reinforcements_do_not_inherit_selection() {
    let mut sim = Simulation::new(BATTLE).unwrap();
    assert_eq!(select_all(&mut sim), 128);
    let initial = sim.selection_hash();
    for tick in 1..=200 {
        let in_flight = !sim.projectiles().is_empty();
        let hp: Vec<_> = sim.actors().iter().map(|a| a.hp).collect();
        sim.step();
        for effect in sim.projectiles().iter().chain(sim.impacts()) {
            let inside = effect.pos.iter().all(|v| (0.0..sim.extent()).contains(v));
            assert!(effect.team < 2 && inside, "tick {tick}: {effect:?}");
        }
        let hurt = sim.actors().iter().zip(hp).any(|(a, before)| a.hp < before);
        assert_eq!(hurt, !sim.impacts().is_empty(), "damage/impact mismatch at tick {tick}");
        assert!(!hurt || in_flight, "damage without a previous flight at tick {tick}");
        let Some(&dead) = sim.actors().iter().find(|a| a.team == 0 && a.hp == 0) else {
            continue;
        };
        assert!(!sim.impacts().is_empty(), "death without impact at tick {tick}: {dead:?}");
        assert!(!dead.selected && !dead.visible, "tick {tick}: {dead:?}");
        assert_ne!(sim.selection_hash(), initial);
        advance(&mut sim, 7);
        assert_eq!(sim.actors()[dead.id as usize].hp, 0, "early replacement of {dead:?}");
        sim.step();
        let replacement = sim.actors()[dead.id as usize];
        assert_eq!((replacement.id, replacement.generation, replacement.hp), (dead.id, dead.generation + 1, 100));
        assert!(!replacement.selected, "selection leaked from {dead:?} to {replacement:?}");
        let survivors = sim.actors().iter().filter(|a| a.team == 0 && a.hp > 0 && a.generation == 0).count();
        assert_eq!(sim.metrics().selected, survivors);
        assert_eq!(sim.apply(Move { to: [200.0; 2] }), Ok(survivors));
        assert_eq!(sim.apply(Clear), Ok(survivors));
        return;
    }
    panic!("no friendly casualty by tick 200");
}

#[test]
fn selection_digest_follows_replacements_even_on_the_same_tick() {
    let mut sim = Simulation::new(CITY).unwrap();
    let empty = sim.selection_hash();
    let all = Select { a: [3200., 0.], b: [0., 3200.] };
    assert_eq!(sim.apply(all), Ok(4096));
    let full = sim.selection_hash();
    assert_ne!(full, empty);
    let first = sim.actors()[0].pos;
    let last = sim.actors().last().unwrap().pos;
    let mut digests = vec![];
    for p in [first, last] {
        sim.apply(Select { a: p, b: p }).unwrap();
        let ids: Vec<_> = sim.actors().iter().filter(|a| a.selected).map(|a| a.id).collect();
        assert!(!ids.is_empty() && ids.len() < 4096);
        let expected = ids.iter().fold(0xcbf29ce484222325u64, |h, &id| (h ^ id as u64).wrapping_mul(0x100000001b3));
        assert_eq!(sim.selection_hash(), expected);
        digests.push(expected);
    }
    assert_ne!(digests[0], digests[1]);
    for _ in 0..2 {
        assert_eq!(sim.apply(all), Ok(4096));
        assert_eq!(sim.selection_hash(), full);
        assert!(sim.actors().iter().all(|a| a.selected));
    }
    assert_eq!(sim.apply(Clear), Ok(4096));
    assert_eq!((sim.metrics().tick, sim.selection_hash()), (0, empty));
}
