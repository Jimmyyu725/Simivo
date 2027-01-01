//! A fixed population. Nothing spawns, despawns or changes archetype after setup.
use bevy_ecs::prelude::{Component, QueryState, World};
use simivo::bevy::batch::BatchUpdate;
use simivo::spatial::Point;
use std::{num::NonZeroUsize, sync::Arc};

#[derive(Component)]
struct Position(Point);

#[derive(Component)]
struct Resident {
    id: usize,
    home: Point,
    offset: Point,
}

fn scramble(mut v: u32) -> u32 {
    v ^= v >> 16;
    v = v.wrapping_mul(0x7feb352d);
    v ^= v >> 15;
    v = v.wrapping_mul(0x846ca68b);
    v ^ (v >> 16)
}

fn spawn(id: usize, seed: u32) -> (Position, Resident) {
    let x = scramble(seed ^ id as u32);
    let y = scramble(x ^ 0xa076_1d65);
    let home = Point::new(24 + (x % 3152) as i32, 24 + (y % 3152) as i32);
    let offset = Point::new(((x >> 16) % 95) as i32 - 47, ((y >> 16) % 95) as i32 - 47);
    (Position(home), Resident { id, home, offset })
}

fn place(p: &mut Position, actor: &Resident, cars: &[u32], tick: u64, hub: Option<i32>) {
    if let Some(&node) = cars.get(actor.id) {
        // Sub-cell offsets separate markers without changing their road node.
        p.0 = Point::new(
            (node % 100) as i32 * 32 + (actor.id % 32) as i32,
            (node / 100) as i32 * 32 + (actor.id / 32 % 32) as i32,
        );
        return;
    }
    // The same quarter of pedestrians converges on two consecutive hubs, then
    // disperses. Approach the target from the previous position, never teleport.
    let target = match hub {
        Some(center) if actor.id % 4 == 0 => Point::new(center + actor.offset.x, center + actor.offset.y),
        _ => actor.home,
    };
    let approach = |current: i32, goal: i32, phase: u64| {
        let wave = ((tick.wrapping_add(phase) & 63) as i32 - 32).abs() - 16;
        current + (goal + wave - current).clamp(-64, 64)
    };
    p.0.x = approach(p.0.x, target.x, actor.id as u64);
    p.0.y = approach(p.0.y, target.y, (actor.id as u64).wrapping_mul(17));
}

type ReadActors = QueryState<(&'static Position, &'static Resident)>;

pub struct Population {
    world: World,
    batch: BatchUpdate<Position, Resident>,
    read: ReadActors,
    pub points: Vec<Point>,
}

impl Population {
    pub fn new(size: usize, seed: u32, parallel: bool) -> Result<Self, String> {
        let mut world = World::new();
        assert_eq!(world.spawn_batch((0..size).map(|id| spawn(id, seed))).count(), size);
        let mut batch = BatchUpdate::new(&mut world);
        if parallel && size >= 32_768 {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(4).build().map_err(|e| e.to_string())?;
            batch = batch.with_pool(Arc::new(pool), NonZeroUsize::new(16_384).unwrap());
        }
        let read = world.query();
        Ok(Self { world, batch, read, points: vec![Point::default(); size] })
    }

    pub fn step(&mut self, tick: u64, nodes: &[u32]) {
        let hub = match (tick - 1) % 300 {
            120..180 => Some(25 * 32 + 16),
            180..240 => Some(75 * 32 + 16),
            _ => None,
        };
        self.world.clear_trackers();
        let counts = self.batch.for_each(&mut self.world, |pos, actor| place(pos, actor, nodes, tick, hub));
        assert_eq!(counts.serial + counts.parallel, self.points.len());
        for (pos, actor) in self.read.iter(&self.world) {
            self.points[actor.id] = pos.0;
        }
    }

    pub fn verify(&mut self, nodes: &[u32]) {
        let mut seen = vec![false; self.points.len()];
        for (p, actor) in self.read.iter(&self.world) {
            assert!(!std::mem::replace(&mut seen[actor.id], true));
            assert_eq!(p.0, self.points[actor.id]);
            if let Some(&node) = nodes.get(actor.id) {
                assert_eq!(node, (p.0.y / 32 * 100 + p.0.x / 32) as u32);
            }
        }
        assert!(seen.iter().all(|s| *s));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crowd_migrates_and_returns_to_the_original_neighborhood() {
        let mut pop = Population::new(4096, 100, false).unwrap();
        let mut start = None;
        for tick in 1..=300 {
            pop.step(tick, &[9001]);
            pop.verify(&[9001]);
            let p = pop.points[4];
            match tick {
                60 => start = Some(p),
                180 | 240 => {
                    let hub = if tick == 180 { 816 } else { 2416 };
                    assert!((p.x - hub).abs() <= 63 && (p.y - hub).abs() <= 63);
                }
                300 => {
                    let first = start.unwrap();
                    assert!((p.x - first.x).abs() <= 32 && (p.y - first.y).abs() <= 32);
                }
                _ => {}
            }
        }
    }
}
