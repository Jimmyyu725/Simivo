//! Integration, determinism, anti-tunneling, and replay tests for the
//! non-combat Evacuation & Rescue scenario (`Scenario::Evacuation`).

use simivo_core::Tick;
use simivo_physics::{Pose2, QueryFilter};
use simivo_scenes::evacuation::{
    CivilianState, EvacuationWorld, FIELD_DEBRIS, FIELD_EXIT, FIELD_HAZARD, FIELD_WALL, GRID_CELLS, GRID_DIM,
    LAYER_DEBRIS, LAYER_WALL,
};
use simivo_scenes::replay::{Recorder, replay};
use simivo_scenes::{Command, MAX_BATCH_STEPS, STEP, Scenario, Simulation};

const EVAC_STANDARD: Scenario = Scenario::Evacuation { civilians: 48, rescuers: 12 };

fn select_all(sim: &mut Simulation) -> usize {
    sim.apply(Command::Select { a: [0.0; 2], b: [sim.extent(); 2] }).unwrap()
}

fn count_field_bits(field: &[u8], mask: u8) -> usize {
    field.iter().filter(|&&b| (b & mask) != 0).count()
}

#[test]
fn evacuation_validation_and_non_combat_contract() {
    for bad in [
        Scenario::Evacuation { civilians: 3, rescuers: 2 },
        Scenario::Evacuation { civilians: 10_001, rescuers: 2 },
        Scenario::Evacuation { civilians: 4, rescuers: 1 },
        Scenario::Evacuation { civilians: 4, rescuers: 2_001 },
    ] {
        assert!(Simulation::new(bad).is_err(), "accepted invalid scenario {bad:?}");
    }

    let mut sim = Simulation::new(EVAC_STANDARD).unwrap();
    assert_eq!(sim.extent(), 2048.0);
    assert_eq!(sim.frame_stamp().scene_id, 4);
    assert_eq!(sim.frame_stamp().world_generation, 1);
    assert!(sim.fog().is_empty(), "fog must stay empty outside battle");
    assert!(sim.queues().is_empty() && sim.projectiles().is_empty() && sim.impacts().is_empty());
    assert_eq!(sim.evacuation_field().len(), GRID_CELLS);
    assert_eq!(sim.actors().len(), 60);

    for actor in &sim.actors()[..12] {
        assert_eq!((actor.team, actor.vehicle, actor.hp, actor.visible), (0, true, 100, true));
    }
    for actor in &sim.actors()[12..] {
        assert_eq!((actor.team, actor.vehicle, actor.hp, actor.visible), (1, false, 100, true));
    }

    // Selection picks rescuers (team 0) only, never civilians.
    assert_eq!(select_all(&mut sim), 12);
    assert!(sim.actors()[..12].iter().all(|a| a.selected));
    assert!(sim.actors()[12..].iter().all(|a| !a.selected));

    // Combat attacks are explicitly rejected.
    for target in [0_u32, 12, 59, u32::MAX] {
        assert_eq!(sim.apply(Command::Attack { target }), Err("evacuation is a non-combat scenario".into()));
    }

    // Aftershock toggle via Jam is idempotent.
    assert_eq!(sim.apply(Command::Jam(true)), Ok(1));
    assert_eq!(sim.apply(Command::Jam(true)), Ok(0));
    assert!(sim.metrics().jam);
    assert_eq!(sim.apply(Command::Jam(false)), Ok(1));
    assert_eq!(sim.apply(Command::Jam(false)), Ok(0));
    assert!(!sim.metrics().jam);

    // Move order routes selected rescuers differently from an unordered control world.
    let mut ordered = Simulation::new(EVAC_STANDARD).unwrap();
    let mut control = Simulation::new(EVAC_STANDARD).unwrap();
    assert_eq!(select_all(&mut ordered), 12);
    assert_eq!(ordered.apply(Command::Move { to: [1024.0, 1024.0] }), Ok(12));
    for _ in 0..20 {
        ordered.step();
        control.step();
    }
    let rescuer_diff = ordered.actors()[..12].iter().zip(&control.actors()[..12]).any(|(a, b)| a.pos != b.pos);
    assert!(rescuer_diff, "rescuer move order had no effect on rescuer positions");
}

#[test]
fn evacuation_two_fresh_simulations_bit_exact_across_200_ticks() {
    let mut a = Simulation::new(EVAC_STANDARD).unwrap();
    let mut b = Simulation::new(EVAC_STANDARD).unwrap();

    assert_eq!(a.metrics(), b.metrics());
    assert_eq!(a.actors(), b.actors());
    assert_eq!(a.evacuation_field(), b.evacuation_field());

    for tick in 1..=200_u64 {
        a.step();
        b.step();
        assert_ne!(a.metrics().state_hash, 0, "tick {tick} zero hash");
        assert_eq!(a.metrics(), b.metrics(), "metrics diverged at tick {tick}");
        assert_eq!(a.actors(), b.actors(), "actors diverged at tick {tick}");
        assert_eq!(a.motion(), b.motion(), "motion diverged at tick {tick}");
        assert_eq!(a.evacuation_field(), b.evacuation_field(), "field diverged at tick {tick}");
        assert_eq!(a.metrics().state_hash, b.metrics().state_hash, "hash diverged at tick {tick}");
        assert_eq!(a.frame_stamp(), b.frame_stamp(), "stamp diverged at tick {tick}");
    }

    // Batched advance (1..=MAX_BATCH_STEPS) matches single-step evolution bit-for-bit.
    let mut single = Simulation::new(EVAC_STANDARD).unwrap();
    let mut batched = Simulation::new(EVAC_STANDARD).unwrap();
    for steps in 1..=MAX_BATCH_STEPS {
        for _ in 0..steps {
            single.step();
        }
        let events = batched.advance(steps).unwrap();
        assert!(events.is_empty(), "evacuation emitted unexpected combat impact events");
        assert_eq!(batched.metrics(), single.metrics(), "batch {steps} metrics mismatch");
        assert_eq!(batched.actors(), single.actors(), "batch {steps} actors mismatch");
        assert_eq!(batched.motion(), single.motion(), "batch {steps} motion mismatch");
        assert_eq!(batched.evacuation_field(), single.evacuation_field(), "batch {steps} field mismatch");
        assert_eq!(batched.frame_stamp(), single.frame_stamp(), "batch {steps} stamp mismatch");
    }
}

#[test]
fn evacuation_progression_debris_clearing_and_aftershock_disruption() {
    let mut sim = Simulation::new(EVAC_STANDARD).unwrap();
    assert_eq!(sim.metrics().engaged, [4, 0], "expected 4 initial debris barricades");
    assert_eq!(sim.metrics().arrived, 0);

    // Live 128x128 field encodes walls, active debris, baseline smoke, exits, and civilian density.
    let init_field = sim.evacuation_field();
    assert!(count_field_bits(init_field, FIELD_WALL) > 0);
    assert!(count_field_bits(init_field, FIELD_DEBRIS) > 0);
    assert!(count_field_bits(init_field, FIELD_HAZARD) > 0);
    assert!(count_field_bits(init_field, FIELD_EXIT) > 0);
    assert!(init_field.iter().any(|&cell| (cell >> 4) > 0), "expected non-zero civilian density nibble");

    let mut saw_sheltering = false;
    for _ in 0..180 {
        sim.step();
        if sim.metrics().queued > 0 {
            saw_sheltering = true;
        }
    }

    assert!(saw_sheltering, "expected trapped refuge civilians to shelter and call for rescue");
    assert!(sim.metrics().engaged[1] > 0, "rescuers cleared no debris barricades: {:?}", sim.metrics().engaged);
    assert!(sim.metrics().arrived > 0, "no civilians evacuated by tick 180");

    // Evacuated civilians vanish cleanly and never respawn.
    let hidden_civilians = sim.actors()[12..].iter().filter(|a| !a.visible && a.hp == 0).count();
    assert_eq!(hidden_civilians, sim.metrics().arrived);

    // Aftershock (Jam(true)) increases debris & hazard coverage and triggers sheltering/detouring.
    let mut calm = Simulation::new(EVAC_STANDARD).unwrap();
    let mut aftershock = Simulation::new(EVAC_STANDARD).unwrap();
    for _ in 0..10 {
        calm.step();
        aftershock.step();
    }
    assert_eq!(aftershock.apply(Command::Jam(true)), Ok(1));
    calm.step();
    aftershock.step();

    assert!(
        aftershock.metrics().engaged[0] > calm.metrics().engaged[0],
        "aftershock did not add debris barricades: {} vs {}",
        aftershock.metrics().engaged[0],
        calm.metrics().engaged[0]
    );
    let aftershock_hazard_cells = count_field_bits(aftershock.evacuation_field(), FIELD_HAZARD);
    let calm_hazard_cells = count_field_bits(calm.evacuation_field(), FIELD_HAZARD);
    assert!(
        aftershock_hazard_cells > calm_hazard_cells,
        "aftershock did not expand smoke hazards: {aftershock_hazard_cells} vs {calm_hazard_cells}"
    );

    let mut max_calm_sheltering = calm.metrics().queued;
    let mut max_aftershock_sheltering = aftershock.metrics().queued;
    let mut saw_detouring = false;
    for _ in 0..24 {
        calm.step();
        aftershock.step();
        max_calm_sheltering = max_calm_sheltering.max(calm.metrics().queued);
        max_aftershock_sheltering = max_aftershock_sheltering.max(aftershock.metrics().queued);
        if aftershock.actors()[12..].iter().any(|a| a.visible && a.hp == CivilianState::Detouring.hp_encoding()) {
            saw_detouring = true;
        }
    }
    assert!(
        max_aftershock_sheltering > max_calm_sheltering,
        "aftershock did not increase sheltering: {max_aftershock_sheltering} vs {max_calm_sheltering}"
    );
    assert!(saw_detouring, "expected civilians to enter detouring state under smoke hazard exposure");

    // Disabling aftershock recedes the temporary smoke surge.
    assert_eq!(aftershock.apply(Command::Jam(false)), Ok(1));
    aftershock.step();
    let receded_hazard_cells = count_field_bits(aftershock.evacuation_field(), FIELD_HAZARD);
    assert!(
        receded_hazard_cells < aftershock_hazard_cells,
        "disabling aftershock did not recede smoke hazards: {receded_hazard_cells} vs {aftershock_hazard_cells}"
    );
}

#[test]
fn evacuation_zero_wall_tunneling_and_stale_handle_hygiene() {
    let mut world = EvacuationWorld::new(48, 12, 1).unwrap();
    let wall_filter = QueryFilter::solids(LAYER_WALL);
    let debris_filter = QueryFilter::solids(LAYER_DEBRIS);
    let rescuer_shape = EvacuationWorld::rescuer_shape();
    let civ_shape = EvacuationWorld::civilian_shape();

    let assert_no_solid_overlaps = |w: &EvacuationWorld, tick: u64| {
        let cw = w.collision_world();
        let field = w.field();
        for (idx, pos) in w.rescuer_positions().enumerate() {
            let pose = Pose2::from_translation(pos);
            let wall_hits = cw.query_shape(rescuer_shape, pose, wall_filter).unwrap();
            assert!(wall_hits.is_empty(), "tick {tick}: rescuer {idx} overlapped static wall at {pos:?}");
            let debris_hits = cw.query_shape(rescuer_shape, pose, debris_filter).unwrap();
            assert!(debris_hits.is_empty(), "tick {tick}: rescuer {idx} overlapped debris at {pos:?}");
            let cx = ((pos.x / 16.0).floor() as usize).min(GRID_DIM as usize - 1);
            let cy = ((pos.y / 16.0).floor() as usize).min(GRID_DIM as usize - 1);
            assert_eq!(field[cy * GRID_DIM as usize + cx] & FIELD_WALL, 0, "tick {tick}: rescuer {idx} in wall cell");
        }
        for (idx, (pos, state)) in w.civilian_views().enumerate() {
            if state == CivilianState::Evacuated {
                continue;
            }
            let pose = Pose2::from_translation(pos);
            let wall_hits = cw.query_shape(civ_shape, pose, wall_filter).unwrap();
            assert!(wall_hits.is_empty(), "tick {tick}: civilian {idx} overlapped static wall at {pos:?}");
            let debris_hits = cw.query_shape(civ_shape, pose, debris_filter).unwrap();
            assert!(debris_hits.is_empty(), "tick {tick}: civilian {idx} overlapped debris at {pos:?}");
            let cx = ((pos.x / 16.0).floor() as usize).min(GRID_DIM as usize - 1);
            let cy = ((pos.y / 16.0).floor() as usize).min(GRID_DIM as usize - 1);
            assert_eq!(field[cy * GRID_DIM as usize + cx] & FIELD_WALL, 0, "tick {tick}: civilian {idx} in wall cell");
        }
    };

    assert_no_solid_overlaps(&world, 0);
    for tick in 1..=160_u64 {
        match tick {
            40 => world.set_aftershock(true),
            55 => world.order_rescuers(&[0, 1, 2, 3], [1024.0, 1024.0]),
            90 => world.set_aftershock(false),
            _ => {}
        }
        world.step(Tick { index: tick, step: STEP });
        assert_no_solid_overlaps(&world, tick);
    }

    // Cleared debris handles must all be stale in CollisionWorld.
    assert!(!world.cleared_debris_handles().is_empty(), "expected at least one cleared debris barricade");
    for &handle in world.cleared_debris_handles() {
        assert!(!world.collision_world().is_handle_valid(handle), "cleared debris handle remained valid");
        assert!(world.collision_world().get_handle(handle).is_err(), "stale debris handle resolved");
    }

    // Generation reset advances NavGrid, CollisionWorld, and simivo-ai epochs cleanly.
    assert!(world.reset_for_generation(1).is_err());
    world.reset_for_generation(2).unwrap();
    assert_eq!(world.nav_grid().world_generation(), 2);
    assert_eq!(world.collision_world().world_generation(), 2);
    assert_eq!(world.evacuated_count(), 0);
    assert_eq!(world.cleared_debris_count(), 0);
    assert!(!world.aftershock());
    assert_no_solid_overlaps(&world, 0);
}

#[test]
fn evacuation_deterministic_replay_with_orders_aftershock_and_reset() {
    let mut rec = Recorder::new(EVAC_STANDARD).unwrap();
    for _ in 0..15 {
        rec.step().unwrap();
    }
    assert_eq!(rec.apply(Command::Select { a: [0.0; 2], b: [2048.0; 2] }), Ok(12));
    assert_eq!(rec.apply(Command::Move { to: [1024.0, 720.0] }), Ok(12));
    for _ in 0..20 {
        rec.step().unwrap();
    }
    assert_eq!(rec.apply(Command::Jam(true)), Ok(1));
    for _ in 0..25 {
        rec.step().unwrap();
    }
    assert_eq!(rec.apply(Command::Jam(false)), Ok(1));
    for _ in 0..20 {
        rec.step().unwrap();
    }

    // Cross-generation Evacuation reset inside the same replay tape.
    let gen1 = rec.simulation().metrics().generation;
    rec.reset(Scenario::Evacuation { civilians: 24, rescuers: 6 }).unwrap();
    assert_eq!(rec.simulation().metrics().generation, gen1 + 1);
    assert_eq!(rec.apply(Command::Select { a: [0.0; 2], b: [2048.0; 2] }), Ok(6));
    assert_eq!(rec.apply(Command::Move { to: [640.0, 1024.0] }), Ok(6));
    assert_eq!(rec.apply(Command::Jam(true)), Ok(1));
    for _ in 0..25 {
        rec.step().unwrap();
    }

    // Cross-scenario reset to Sandbox and back to Evacuation.
    rec.reset(Scenario::Sandbox { units: 16 }).unwrap();
    for _ in 0..5 {
        rec.step().unwrap();
    }
    rec.reset(Scenario::Evacuation { civilians: 16, rescuers: 4 }).unwrap();
    for _ in 0..15 {
        rec.step().unwrap();
    }

    let (tape, trace) = rec.finish().unwrap();
    assert!(trace.contains(",evacuation,"), "expected evacuation rows in replay trace");
    assert!(trace.lines().all(|line| line.split(',').count() == 16), "CSV column count changed");
    assert_eq!(replay(&tape).unwrap(), trace);

    // Delayed commands referencing an older generation are rejected after reset.
    let mut sim = Simulation::new(EVAC_STANDARD).unwrap();
    let old_gen = sim.metrics().generation;
    sim.step();
    sim.reset(EVAC_STANDARD).unwrap();
    let new_gen = sim.metrics().generation;
    assert_eq!(new_gen, old_gen + 1);
    assert!(sim.apply_at(old_gen, Command::Jam(true)).is_err());
    assert!(sim.apply_at(old_gen, Command::Select { a: [0.0; 2], b: [2048.0; 2] }).is_err());
    assert_eq!(sim.apply_at(new_gen, Command::Select { a: [0.0; 2], b: [2048.0; 2] }), Ok(12));
}
