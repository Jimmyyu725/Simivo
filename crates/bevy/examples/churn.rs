//! cargo run --locked --release -p simivo-bevy --example churn
//!
//! Replace 1% before each update, plus a disjoint 10% every 60th tick.
//! Step time includes selection, tracker maintenance, churn and the ECS update.
//! Audits, process memory sampling and output are outside the measured step.

#![forbid(unsafe_code)]

use bevy_ecs::entity::{EntityGeneration, EntityIndex};
use bevy_ecs::prelude::{Component, Entity, World};
use std::collections::HashMap;
use std::time::Instant;

const ACTIVE: usize = 100_000;
const TICKS: u32 = 600;
const BURST_EVERY: u32 = 60;
const SEED: u64 = 0x1357_9bdf;

#[derive(Component)]
struct Actor {
    id: u32,
    updates: u32,
}

// A roster position survives replacement. Neither the actor ID nor its Bevy handle does.
struct Member {
    entity: Entity,
    id: u32,
    first_tick: u32,
}

fn spawn(world: &mut World, id: u32, first_tick: u32) -> Member {
    let entity = world.spawn(Actor { id, updates: 0 }).id();
    Member { entity, id, first_tick }
}

fn select(slots: &mut [usize], count: usize, seed: &mut u64) {
    // Partial Fisher-Yates: no duplicate victims, including on burst ticks.
    for i in 0..count {
        *seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        let offset = (*seed >> 32) as usize % (slots.len() - i);
        slots.swap(i, i + offset);
    }
}

fn check_handles(
    world: &World,
    retired: &mut HashMap<EntityIndex, Entity>,
    removed: &[Entity],
    spawned: impl Iterator<Item = Entity>,
) -> usize {
    // Freed indices can remain buffered across ticks. Match by actual index, never by spawn order.
    for &old in removed {
        assert!(world.get_entity(old).is_err(), "stale handle {old} still resolves");
        assert!(retired.insert(old.index(), old).is_none());
    }
    let mut reused = 0;
    for new in spawned {
        if let Some(old) = retired.remove(&new.index()) {
            assert_eq!(new.generation(), old.generation().after_versions(1));
            assert!(world.get_entity(old).is_err(), "stale handle {old} aliases {new}");
            reused += 1;
        } else {
            assert_eq!(new.generation(), EntityGeneration::FIRST);
        }
    }
    reused
}

fn audit(world: &World, roster: &[Member], tick: u32, mut digest: u64) -> u64 {
    // Verify every lifetime independently, even if a missed update and a duplicate cancel out.
    // Fold in logical order, independent of table swaps, allocator order and wall time.
    for member in roster {
        let actor = world.get::<Actor>(member.entity).expect("missing live actor");
        assert_eq!(actor.id, member.id, "wrong actor at tick {tick}");
        assert_eq!(
            actor.updates,
            tick - member.first_tick + 1,
            "incorrect updates for actor {} at tick {tick}",
            actor.id
        );
        let state = (u64::from(actor.id) << 32) | u64::from(actor.updates);
        digest = (digest ^ state).wrapping_mul(0x0100_0000_01b3);
    }
    digest
}

struct Sample {
    tick: u32,
    replaced: usize,
    remaining: usize,
    live: usize,
    reused: usize,
    updated: usize,
    digest: u64,
    despawn_ns: u128,
    spawn_ns: u128,
    update_ns: u128,
    step_ns: u128,
    audit_ns: u128,
}

fn run(active: usize, ticks: u32, mut observe: impl FnMut(&Sample)) -> Vec<Sample> {
    let mut world = World::new();
    // This Bevy revision also represents built-in resources as entities.
    let background = world.entity_count() as usize;
    let mut roster: Vec<_> = (0..active as u32).map(|id| spawn(&mut world, id, 1)).collect();
    assert_eq!(world.entity_count() as usize, background + active);
    let mut next_id = active as u32;
    let mut query = world.query::<&mut Actor>();
    let mut slots: Vec<_> = (0..active).collect();
    let mut removed = Vec::with_capacity(active / 100 + active / 10);
    let mut retired = HashMap::with_capacity(removed.capacity());
    let mut seed = SEED;
    let mut digest = SEED;
    let mut samples = Vec::with_capacity(ticks as usize);

    for tick in 1..=ticks {
        let start = Instant::now();
        world.clear_trackers();
        let replaced = active / 100 + if tick.is_multiple_of(BURST_EVERY) { active / 10 } else { 0 };
        select(&mut slots, replaced, &mut seed);
        let victims = &slots[..replaced];
        removed.clear();
        removed.extend(victims.iter().map(|&slot| roster[slot].entity));

        let despawn_start = Instant::now();
        for &entity in &removed {
            assert!(world.despawn(entity), "failed to despawn {entity}");
        }
        let despawn_ns = despawn_start.elapsed().as_nanos();
        let remaining = world.entity_count() as usize - background;

        let spawn_start = Instant::now();
        for &slot in victims {
            roster[slot] = spawn(&mut world, next_id, tick);
            next_id += 1;
        }
        let spawn_ns = spawn_start.elapsed().as_nanos();

        let update_start = Instant::now();
        let mut updated = 0;
        for mut actor in query.iter_mut(&mut world) {
            actor.updates += 1;
            updated += 1;
        }
        let update_ns = update_start.elapsed().as_nanos();
        let step_ns = start.elapsed().as_nanos();

        let audit_start = Instant::now();
        let live = world.entity_count() as usize - background;
        assert_eq!(remaining, active - replaced, "wrong population after despawn at tick {tick}");
        assert_eq!(live, active, "wrong population after refill at tick {tick}");
        assert_eq!(updated, live, "wrong update count at tick {tick}");
        let spawned = victims.iter().map(|&slot| roster[slot].entity);
        let reused = check_handles(&world, &mut retired, &removed, spawned);
        digest = audit(&world, &roster, tick, digest);
        let audit_ns = audit_start.elapsed().as_nanos();
        let sample = Sample {
            tick,
            replaced,
            remaining,
            live,
            reused,
            updated,
            digest,
            despawn_ns,
            spawn_ns,
            update_ns,
            step_ns,
            audit_ns,
        };
        observe(&sample);
        samples.push(sample);
    }
    samples
}

fn memory_kib() -> (String, String) {
    let status = if cfg!(target_os = "linux") {
        std::fs::read_to_string("/proc/self/status").unwrap_or_default()
    } else {
        String::new()
    };
    let field = |key: &str| {
        status
            .lines()
            .find_map(|line| {
                let mut parts = line.strip_prefix(key)?.split_ascii_whitespace();
                let value = parts.next()?.parse::<u64>().ok()?;
                (parts.next()? == "kB").then(|| value.to_string())
            })
            .unwrap_or_else(|| "unavailable".to_owned())
    };
    (field("VmRSS:"), field("VmHWM:"))
}

fn trace(s: &Sample) {
    let (rss, hwm) = memory_kib();
    println!(
        "tick={} replaced={} remaining={} live={} reused={} updated={} digest={:016x} \
         despawn_ns={} spawn_ns={} update_ns={} step_ns={} audit_ns={} rss_kib={rss} hwm_kib={hwm}",
        s.tick,
        s.replaced,
        s.remaining,
        s.live,
        s.reused,
        s.updated,
        s.digest,
        s.despawn_ns,
        s.spawn_ns,
        s.update_ns,
        s.step_ns,
        s.audit_ns,
    );
}

fn report(name: &str, samples: &[Sample], measure: impl Fn(&Sample) -> u128) {
    let mut times: Vec<_> = samples.iter().map(|s| (measure(s), s.tick)).collect();
    times.sort_unstable();
    let percentile = |p: usize| times[(times.len() * p).div_ceil(100) - 1].0;
    let (max_ns, max_tick) = times.last().unwrap();
    println!(
        "metric={name} p50_ns={} p95_ns={} p99_ns={} max_ns={max_ns} max_tick={max_tick}",
        percentile(50),
        percentile(95),
        percentile(99),
    );
}

fn main() {
    let samples = run(ACTIVE, TICKS, trace);
    let replaced: usize = samples.iter().map(|s| s.replaced).sum();
    let reused: usize = samples.iter().map(|s| s.reused).sum();
    assert!(reused > 0, "no index reuse observed");
    report("despawn", &samples, |s| s.despawn_ns);
    report("spawn", &samples, |s| s.spawn_ns);
    report("update", &samples, |s| s.update_ns);
    report("step", &samples, |s| s.step_ns);
    println!(
        "seed={SEED} active={ACTIVE} ticks={TICKS} burst_every={BURST_EVERY} despawned={replaced} \
         spawned={replaced} stale_checked={replaced} reused={reused} digest={:016x}",
        samples.last().unwrap().digest,
    );
}

#[test]
fn replay_covers_deferred_reuse_and_burst_recovery() {
    let samples = run(300, 61, |_| {});
    assert_eq!(samples[58].remaining, 297);
    assert_eq!(samples[59].remaining, 267);
    assert_eq!(samples[60].remaining, 297);
    assert!(samples.iter().any(|s| s.reused > 0));
    let replay = run(300, 61, |_| {});
    for (a, b) in samples.iter().zip(replay) {
        assert_eq!((a.live, a.updated), (300, 300));
        assert_eq!(a.digest, b.digest);
    }
}

#[test]
#[should_panic(expected = "incorrect updates")]
fn audit_rejects_a_missed_update() {
    let mut world = World::new();
    let member = spawn(&mut world, 0, 1);
    audit(&world, &[member], 1, SEED);
}
