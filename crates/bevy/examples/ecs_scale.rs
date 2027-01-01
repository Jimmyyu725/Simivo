//! Reproducible fixed-step movement on real ECS entities. See docs/SCALE.md.
//! Arguments: mode, entities, measured ticks. The warm-up also advances the simulation.

use bevy_ecs::prelude::{Component, World};
use simivo_bevy::batch::BatchUpdate;
use simivo_core::{Schedule, Tick};
use std::time::{Duration, Instant};
use std::{num::NonZeroUsize, sync::Arc};

const WARMUP: u32 = 8;
const SEED: u32 = 0x051a_17e5;

#[derive(Component, Debug, PartialEq, Clone, Copy)]
struct Position([u32; 2]);

#[derive(Component, Debug, PartialEq, Clone, Copy)]
struct Motion {
    id: u32,
    delta: [u32; 2],
}

// The generator guarantees byte-sized velocities. Measuring this layout
// separately keeps payload savings distinct from scheduler speedups.
#[derive(Component, Clone, Copy)]
struct CompactMotion {
    id: u32,
    delta: [u8; 2],
}

impl From<Motion> for CompactMotion {
    fn from(m: Motion) -> Self {
        Self { id: m.id, delta: m.delta.map(|d| u8::try_from(d).unwrap()) }
    }
}

impl From<CompactMotion> for Motion {
    fn from(m: CompactMotion) -> Self {
        Self { id: m.id, delta: m.delta.map(u32::from) }
    }
}

fn spawn(id: u32) -> (Position, Motion) {
    let seed = SEED.wrapping_add(id.wrapping_mul(2_654_435_761));
    let delta = [seed.rotate_left(11) & 255, seed.rotate_right(13) & 255];
    (Position([seed, seed.rotate_left(15)]), Motion { id, delta })
}

// One tick of integer motion on a wrapping plane with a shared, time-dependent drift.
fn step(pos: &mut Position, motion: &Motion, tick: Tick) {
    pos.0[0] = pos.0[0].wrapping_add(motion.delta[0]).wrapping_add(tick.index as u32);
    pos.0[1] = pos.0[1].wrapping_add(motion.delta[1]);
}

// Validate every ID and both coordinates by a closed form, independently of traversal order.
fn verify(rows: impl Iterator<Item = (Position, Motion)>, count: u32, steps: u32) -> u64 {
    let mut seen = vec![false; count as usize];
    let mut digest = 0_u64;
    let drift = (u64::from(steps) * (u64::from(steps) + 1) / 2) as u32;
    for (p, motion) in rows {
        let id = motion.id;
        assert!(!std::mem::replace(&mut seen[id as usize], true), "duplicate entity {id}");
        let (initial, original) = spawn(id);
        assert_eq!(motion, original);
        let [x, y] = initial.0;
        assert_eq!(p.0[0], x.wrapping_add(steps.wrapping_mul(original.delta[0])).wrapping_add(drift));
        assert_eq!(p.0[1], y.wrapping_add(steps.wrapping_mul(original.delta[1])));
        let packed = (u64::from(p.0[0]) << 32) | u64::from(p.0[1]);
        digest = digest.wrapping_add(packed.rotate_left(id & 63));
    }
    assert!(seen.into_iter().all(|v| v));
    digest
}

fn measure<S>(sim: &mut Schedule<S>, state: &mut S, ticks: u32) -> (u128, u128, u128) {
    sim.run_ticks(state, WARMUP).unwrap();
    let mut samples = Vec::with_capacity(ticks as usize);
    for _ in 0..ticks {
        let start = Instant::now();
        sim.run_ticks(state, 1).unwrap();
        samples.push(start.elapsed().as_nanos());
    }
    assert_eq!(sim.completed_ticks(), u64::from(ticks + WARMUP));
    samples.sort_unstable();
    let percentile = |p: usize| samples[(samples.len() * p).div_ceil(100) - 1];
    (samples.iter().sum(), percentile(50), percentile(95))
}

fn run(mode: &str, count: u32, ticks: u32) -> u64 {
    assert!((1..=2_000_000).contains(&count) && (1..=10_000).contains(&ticks));
    if mode == "compact" {
        simulate::<CompactMotion>(mode, count, ticks)
    } else {
        simulate::<Motion>(mode, count, ticks)
    }
}

fn simulate<M: Component + Copy + From<Motion> + Into<Motion>>(mode: &str, count: u32, ticks: u32) -> u64 {
    let start = Instant::now();
    let mut world = World::new();
    let entities = (0..count).map(spawn).map(|(p, m)| (p, M::from(m)));
    assert_eq!(world.spawn_batch(entities).count(), count as usize);
    let payload_bytes = (size_of::<Position>() + size_of::<M>()) * count as usize;
    let chunk = NonZeroUsize::new(16_384).unwrap();
    let use_pool = matches!(mode, "parallel" | "compact") && count as usize / chunk >= 2;
    let workers = if use_pool { 4 } else { 1 };
    let mut sim = Schedule::<World>::new(Duration::from_millis(20), 4).unwrap();
    sim.add_module(|world: &mut World, _: Tick| world.clear_trackers());
    match mode {
        "serial" => {
            let mut query = world.query::<(&mut Position, &M)>();
            sim.add_module(move |world: &mut World, tick: Tick| {
                for (mut p, m) in query.iter_mut(world) {
                    step(&mut p, &(*m).into(), tick);
                }
            });
        }
        "dense" | "parallel" | "compact" => {
            let mut batch = BatchUpdate::<Position, M>::new(&mut world);
            if use_pool {
                let pool = rayon::ThreadPoolBuilder::new().num_threads(workers).build().unwrap();
                batch = batch.with_pool(Arc::new(pool), chunk);
            }
            sim.add_module(move |world: &mut World, tick: Tick| {
                let stats = batch.for_each(world, |p, m| step(p, &(*m).into(), tick));
                assert_eq!(if use_pool { stats.parallel } else { stats.serial }, count as usize);
            });
        }
        _ => panic!("unknown mode: {mode}"),
    }
    let setup_ns = start.elapsed().as_nanos();
    let (elapsed_ns, p50_ns, p95_ns) = measure(&mut sim, &mut world, ticks);
    let mut audit = world.query::<(&Position, &M)>();
    let rows = audit.iter(&world).map(|(p, m)| (*p, (*m).into()));
    let checksum = verify(rows, count, ticks + WARMUP);
    println!(
        "mode={mode} entities={count} workers={workers} payload_bytes={payload_bytes} seed={SEED} warmup={WARMUP} ticks={ticks} setup_ns={setup_ns} elapsed_ns={elapsed_ns} p50_ns={p50_ns} p95_ns={p95_ns} checksum={checksum:016x}"
    );
    checksum
}

fn main() {
    let mut args = std::env::args().skip(1);
    let mode = args.next().unwrap_or_else(|| "serial".into());
    let count = args.next().map_or(1_000_000, |s| s.parse().expect("entity count"));
    let ticks = args.next().map_or(128, |s| s.parse().expect("tick count"));
    assert!(args.next().is_none(), "usage: ecs_scale [mode] [entities] [ticks]");
    run(&mode, count, ticks);
}

#[test]
fn serial_matches_closed_form() {
    run("serial", 1003, 23);
}

#[test]
fn all_paths_preserve_the_same_trajectory() {
    let expected = run("serial", 65_539, 11);
    for path in ["dense", "parallel", "compact"] {
        assert_eq!(run(path, 65_539, 11), expected);
    }
}

#[test]
fn every_tick_matches_the_independent_trajectory() {
    let mut world = World::new();
    let count = 1027;
    assert_eq!(world.spawn_batch((0..count).map(spawn)).count(), count as usize);
    let pool = Arc::new(rayon::ThreadPoolBuilder::new().num_threads(4).build().unwrap());
    let mut batch = BatchUpdate::<Position, Motion>::new(&mut world).with_pool(pool, NonZeroUsize::new(64).unwrap());
    let mut schedule = Schedule::new(Duration::from_millis(20), 2).unwrap();
    schedule.add_module(move |world: &mut World, tick: Tick| {
        batch.for_each(world, |p, m| step(p, m, tick));
    });
    let mut audit = world.query::<(&Position, &Motion)>();
    for n in 1..=32 {
        schedule.run_ticks(&mut world, 1).unwrap();
        verify(audit.iter(&world).map(|(p, m)| (*p, *m)), count, n);
    }
}
