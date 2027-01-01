//! Persistent, source-metered traffic on the bidirectional city grid.

use rayon::prelude::*;
use simivo::spatial::{Road, RoadNetwork, RouteTree};
use std::sync::Arc;
use std::time::Instant;

const SIDE: u32 = 100;
const NODES: usize = (SIDE * SIDE) as usize;
const NONE: u32 = u32::MAX;
const DISTRICTS: [u32; 4] = [2525, 2575, 7525, 7575];
const HUBS: [[u32; 4]; 5] =
    [DISTRICTS, [4949, 4950, 5049, 5050], [2525, 2727, 5454, 5757], [7575, 7373, 4646, 4343], DISTRICTS];

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// Denied a departure slot, excluding vehicles newly entering a queue.
    pub queued: usize,
    /// Crossed an edge without reaching the assigned hub.
    pub moving: usize,
    /// Crossed the last edge of a trip on this tick.
    pub arrived: usize,
    /// Largest FIFO after all transfers.
    pub max_queue: usize,
    pub trees: usize,
    /// Includes comparison queries against the previous snapshot.
    pub lookups: usize,
    /// Released vehicles whose next hop changed at identical origin and goal.
    pub rerouted: usize,
}

// Intrusive queues keep storage bounded even if a crowd visits every node.
#[derive(Clone, Copy)]
#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
struct Queue {
    first: u32,
    last: u32,
    len: u32,
}

const EMPTY: Queue = Queue { first: NONE, last: NONE, len: 0 };

#[cfg_attr(test, derive(Debug, PartialEq, Eq))]
struct Car {
    next: u32,
    goal: u8,
}

pub struct Traffic {
    tick: u64,
    timings: [u64; 3],
    hold_recovery: bool,
    jam: bool,
    nodes: Vec<u32>,
    cars: Vec<Car>,
    queues: Vec<Queue>,
    transfers: Vec<(u32, u32)>,
    trees: Vec<RouteTree>,
    pool: Option<Arc<rayon::ThreadPool>>,
    roads: Vec<Road>,
    cost_digest: u64,
}

fn mix(state: u64, word: u64) -> u64 {
    (state ^ word).wrapping_mul(0x0100_0000_01b3)
}

fn hop(tree: &RouteTree, from: u32) -> u32 {
    tree.route_from(from).expect("valid node").expect("connected grid").next_hop.expect("trip has a distinct goal")
}

impl Traffic {
    pub fn new(vehicles: usize, seed: u32) -> Self {
        let count = u32::try_from(vehicles).expect("vehicle IDs must fit in u32");
        let mut traffic = Self {
            tick: 0,
            timings: [0; 3],
            hold_recovery: false,
            jam: false,
            nodes: vec![0; vehicles],
            cars: Vec::with_capacity(vehicles),
            queues: vec![EMPTY; NODES],
            transfers: Vec::with_capacity(vehicles),
            trees: Vec::new(),
            pool: None,
            roads: Vec::new(),
            cost_digest: 0,
        };
        let mut state = seed;
        for id in 0..count {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let node = ((u64::from(state) * NODES as u64) >> 32) as u32;
            traffic.cars.push(Car { next: NONE, goal: (id % 4) as u8 });
            traffic.enqueue(id, node);
        }
        traffic
    }

    /// Use the caller's pool for route searches and retain road scratch between rebuilds.
    pub fn set_pool(&mut self, pool: Arc<rayon::ThreadPool>) {
        self.pool = Some(pool);
    }

    /// Last tick's wall time in nanoseconds: roads and four trees (zero if skipped),
    /// dispatch and FIFO selection including lookups, then transfers and the max-queue scan.
    /// Excludes tick setup and disposal of the previous trees.
    pub fn timings(&self) -> [u64; 3] {
        self.timings
    }

    /// Keep recovery departure quotas during normal traffic after the first cycle.
    pub fn hold_recovery(&mut self, enabled: bool) {
        self.hold_recovery = enabled;
    }

    /// Apply additional intersection throttling until disabled.
    pub fn set_jam(&mut self, enabled: bool) {
        self.jam = enabled;
    }

    pub fn jam(&self) -> bool {
        self.jam
    }

    pub fn nodes(&self) -> &[u32] {
        &self.nodes
    }

    /// Current FIFO occupancy for every junction in row-major order.
    pub fn queues(&self) -> impl Iterator<Item = u32> {
        self.queues.iter().map(|queue| queue.len)
    }

    fn enqueue(&mut self, id: u32, node: u32) {
        let queue = &mut self.queues[node as usize];
        if queue.last == NONE {
            queue.first = id;
        } else {
            self.cars[queue.last as usize].next = id;
        }
        queue.last = id;
        queue.len += 1;
        self.cars[id as usize].next = NONE;
        self.nodes[id as usize] = node;
    }

    fn rebuild(&mut self, hubs: [u32; 4], density: &[u32]) -> Vec<RouteTree> {
        // Each directed edge pays the entry cost of its downstream junction.
        let mut local = Vec::new();
        let roads = if self.pool.is_some() { &mut self.roads } else { &mut local };
        roads.clear();
        roads.reserve(4 * NODES);
        self.cost_digest = 0xcbf2_9ce4_8422_2325;
        for (i, (&people, queue)) in density.iter().zip(&self.queues).enumerate() {
            let to = i as u32;
            let cost = 32 + u64::from(people) + 4 * u64::from(queue.len);
            self.cost_digest = mix(self.cost_digest, cost);
            if !to.is_multiple_of(SIDE) {
                roads.push(Road::new(to - 1, to, cost));
            }
            if to % SIDE != SIDE - 1 {
                roads.push(Road::new(to + 1, to, cost));
            }
            if to >= SIDE {
                roads.push(Road::new(to - SIDE, to, cost));
            }
            if to + SIDE < NODES as u32 {
                roads.push(Road::new(to + SIDE, to, cost));
            }
        }
        let grid = RoadNetwork::new(NODES as u32, roads).expect("valid grid");
        let build = |hub| grid.routes_to(hub).expect("valid hub");
        let trees = if let Some(pool) = &self.pool {
            // Indexed collection keeps goal slots stable regardless of completion order.
            pool.install(|| hubs.into_par_iter().map(build).collect())
        } else {
            hubs.map(build).into()
        };
        std::mem::replace(&mut self.trees, trees)
    }

    fn dispatch(&mut self, phase: usize, changed: bool) {
        let hot = matches!(phase, 2 | 3);
        for (id, (car, &node)) in self.cars.iter_mut().zip(&self.nodes).enumerate() {
            if changed {
                // Three quarters head to the event. Keep a rotating quarter
                // on central trips: the two events are 100 edges apart.
                car.goal = if !hot {
                    (id % 4) as u8
                } else if id % 4 == phase {
                    2 + ((id / 4) % 2) as u8
                } else {
                    0
                };
            }
            // Reassign in place, including arrivals still waiting for service.
            if HUBS[phase][car.goal as usize] == node {
                if hot {
                    car.goal ^= 1;
                } else {
                    car.goal = (car.goal + 1 + (id % 3) as u8) % 4;
                }
            }
        }
    }

    pub fn tick(&mut self, tick: u64, density: &[u32]) -> Stats {
        assert_eq!(self.tick.checked_add(1), Some(tick));
        assert_eq!(density.len(), NODES);
        self.tick = tick;
        let step = (tick - 1) % 300;
        let phase = (step / 60) as usize;
        let hubs = HUBS[phase];
        let mut stats = Stats::default();
        let mut rebuild_ns = 0;
        let previous = if step.is_multiple_of(30) {
            let start = Instant::now();
            let old = self.rebuild(hubs, density);
            rebuild_ns = start.elapsed().as_nanos() as u64;
            stats.trees = self.trees.len();
            old
        } else {
            Vec::new()
        };
        let selection_start = Instant::now();
        // District trips continue across the cycle boundary.
        self.dispatch(phase, step != 0 && step.is_multiple_of(60));

        let lanes = self.cars.len().div_ceil(256);
        let quota_phase = if self.hold_recovery && tick > 300 && phase == 0 { 4 } else { phase };
        for (source, queue) in self.queues.iter_mut().enumerate() {
            if queue.len == 0 {
                continue;
            }
            let from = source as u32;
            let terminal = hubs.contains(&from);
            let quota = if self.jam {
                let offset = 2 * (from % SIDE + from / SIDE);
                let green = step % 5 == u64::from(offset % 5);
                if quota_phase == 1 {
                    // Throttle already-congested green lights to half cadence and capacity.
                    if green && (step / 5 + u64::from(from)).is_multiple_of(2) { lanes.div_ceil(24) } else { 0 }
                } else if green {
                    lanes.div_ceil(12)
                } else {
                    0
                }
            } else {
                match quota_phase {
                    0 if terminal => 4 * lanes,
                    0 => 2 * lanes,
                    1 => {
                        // Staggered one-in-five green lights work even for sparse traffic.
                        let offset = 2 * (from % SIDE + from / SIDE);
                        if step % 5 == u64::from(offset % 5) { lanes.div_ceil(12) } else { 0 }
                    }
                    2 | 3 if terminal => lanes,
                    2 | 3 => 3 * lanes,
                    _ => 24 * lanes,
                }
            };
            let release = quota.min(queue.len as usize);
            queue.len -= release as u32;
            stats.queued += queue.len as usize;
            for _ in 0..release {
                let id = queue.first;
                let car = &self.cars[id as usize];
                queue.first = car.next;
                let slot = car.goal as usize;
                let goal = hubs[slot];
                let to = hop(&self.trees[slot], from);
                stats.lookups += 1;
                if let Some(old) = previous.get(slot).filter(|tree| tree.destination() == goal) {
                    stats.rerouted += usize::from(hop(old, from) != to);
                    stats.lookups += 1;
                }
                stats.arrived += usize::from(to == goal);
                self.transfers.push((id, to));
            }
            if queue.len == 0 {
                queue.last = NONE;
            }
        }

        let commit_start = Instant::now();
        // No enqueue until every source has selected its original FIFO prefix.
        // Append in source order, preserving FIFO order within each prefix.
        stats.moving = self.transfers.len() - stats.arrived;
        for i in 0..self.transfers.len() {
            let (id, to) = self.transfers[i];
            self.enqueue(id, to);
        }
        self.transfers.clear();
        stats.max_queue = self.queues.iter().map(|q| q.len as usize).max().unwrap_or(0);
        let end = Instant::now();
        self.timings =
            [rebuild_ns, (commit_start - selection_start).as_nanos() as u64, (end - commit_start).as_nanos() as u64];
        stats
    }

    pub fn verify(&self) {
        assert!(self.transfers.is_empty());
        assert_eq!(self.queues.len(), NODES);
        assert_eq!(self.nodes.len(), self.cars.len());
        let mut seen = vec![false; self.cars.len()];
        for (node, queue) in self.queues.iter().enumerate() {
            let mut id = queue.first;
            let mut last = NONE;
            let mut count = 0;
            while id != NONE {
                let i = id as usize;
                assert!(!std::mem::replace(&mut seen[i], true), "duplicate vehicle {id}");
                assert_eq!(self.nodes[i] as usize, node);
                assert!(self.cars[i].goal < 4);
                count += 1;
                last = id;
                id = self.cars[i].next;
            }
            assert_eq!((count, last), (queue.len, queue.last));
        }
        assert!(seen.into_iter().all(|present| present));
    }

    pub fn digest(&self) -> u64 {
        // The fixed topology, entry costs and hub IDs determine all four trees.
        let mut hash = mix(self.cost_digest, self.tick);
        for tree in &self.trees {
            hash = mix(hash, u64::from(tree.destination()));
        }
        for queue in &self.queues {
            hash = mix(hash, u64::from(queue.first) | (u64::from(queue.last) << 32));
            hash = mix(hash, u64::from(queue.len));
        }
        // The successor links encode the exact FIFO permutation in ID order.
        for (&node, car) in self.nodes.iter().zip(&self.cars) {
            hash = mix(hash, u64::from(car.next) | (u64::from(node) << 32) | (u64::from(car.goal) << 48));
        }
        if self.jam {
            hash = mix(hash, 1);
        }
        hash
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recovery_hold_preserves_the_first_cycle_then_changes_only_departure_quotas() {
        let mut normal = Traffic::new(257, 42);
        let mut held = Traffic::new(257, 42);
        held.hold_recovery(true);
        let density = vec![0; NODES];
        assert_eq!(normal.timings(), [0; 3]);
        for tick in 1..=300 {
            let stats = normal.tick(tick, &density);
            assert_eq!(held.tick(tick, &density), stats, "tick {tick}");
            assert_eq!(held.digest(), normal.digest(), "tick {tick}");
            if stats.trees == 0 {
                assert_eq!(held.timings()[0], 0, "tick {tick}");
            }
        }

        // Saturate one ordinary source and one terminal on the same two-lane snapshot.
        // Both prefixes travel east; only the first prefix arrives at its goal.
        for (traffic, ordinary, terminal) in [(&mut normal, 4, 8), (&mut held, 48, 48)] {
            traffic.queues.fill(EMPTY);
            for id in 0..257 {
                traffic.cars[id as usize].goal = u8::from(id >= 128);
                traffic.enqueue(id, if id < 128 { 2524 } else { 2525 });
            }
            let stats = traffic.tick(301, &density);
            traffic.verify();
            assert_eq!((stats.arrived, stats.moving), (ordinary, terminal));
            assert_eq!(stats.queued, 257 - ordinary - terminal);
            // All four destinations persist, so each release also queries its previous tree.
            assert_eq!((stats.trees, stats.lookups), (4, 2 * (ordinary + terminal)));
            for (id, (&node, car)) in traffic.nodes().iter().zip(&traffic.cars).enumerate() {
                let (from, released) = if id < 128 { (2524, id < ordinary) } else { (2525, id - 128 < terminal) };
                assert_eq!(car.goal, u8::from(id >= 128));
                assert_eq!(node, from + u32::from(released), "vehicle {id}");
            }
        }
        assert_eq!(held.cost_digest, normal.cost_digest);
    }

    #[test]
    fn recovery_hold_can_be_disabled_and_never_overrides_congestion_signals() {
        let mut traffic = Traffic::new(25, 1);
        let density = vec![0; NODES];
        traffic.tick = 300;
        for tick in 301..=361 {
            traffic.hold_recovery(tick != 302);
            traffic.queues.fill(EMPTY);
            for id in 0..25 {
                traffic.enqueue(id, 0);
            }
            let stats = traffic.tick(tick, &density);
            let released = match tick {
                302 => 2,
                361 => 1, // The first congestion signal is green at node zero.
                _ => 24,
            };
            assert_eq!(stats.queued, 25 - released, "tick {tick}");
        }
    }

    #[test]
    fn fifo_prefixes_merge_in_source_order_and_arrivals_depart_next_tick() {
        let mut traffic = Traffic::new(6, 1);
        traffic.queues.fill(EMPTY);
        for id in [0, 5, 4, 3, 2, 1] {
            traffic.cars[id as usize].goal = 0;
            traffic.enqueue(id, if id < 2 { 2526 } else { 2524 });
        }
        let density = vec![0; NODES];
        let stats = traffic.tick(1, &density);
        traffic.verify();
        assert_eq!((stats.queued, stats.moving, stats.arrived, stats.max_queue), (2, 0, 4, 4));
        assert_eq!(traffic.nodes(), &[2525, 2525, 2524, 2524, 2525, 2525]);
        assert_eq!(traffic.queues[2524].first, 3);
        assert_eq!(traffic.queues[2525].first, 5);
        assert_eq!((traffic.cars[5].next, traffic.cars[4].next, traffic.cars[0].next), (4, 0, 1));
        // Swap only interior members; all queue metadata and positions stay fixed.
        let digest = traffic.digest();
        traffic.queues[2525] = EMPTY;
        for id in [5, 0, 4, 1] {
            traffic.enqueue(id, 2525);
        }
        traffic.verify();
        assert_ne!(traffic.digest(), digest);
        let stats = traffic.tick(2, &density);
        assert_eq!((stats.queued, stats.moving, stats.arrived), (0, 4, 2));
        traffic.verify();
    }

    #[test]
    fn downstream_density_changes_equal_length_routes() {
        let mut traffic = Traffic::new(1, 0);
        traffic.queues.fill(EMPTY);
        traffic.enqueue(0, 0);
        traffic.cars[0].goal = 1;
        let mut density = vec![0; NODES];
        for tick in 1..=30 {
            assert_eq!(traffic.tick(tick, &density).lookups, 1);
        }
        assert_eq!(traffic.nodes(), &[30]);
        density[31] = 100;
        let stats = traffic.tick(31, &density);
        assert_eq!(traffic.nodes(), &[130]);
        assert_eq!((stats.trees, stats.lookups, stats.rerouted), (4, 2, 1));
    }

    #[test]
    fn pooled_rebuilds_match_serial_routes_and_fifos_across_a_cycle() {
        let mut serial = Traffic::new(6, 1);
        let mut pooled = Traffic::new(6, 1);
        pooled.set_pool(Arc::new(rayon::ThreadPoolBuilder::new().num_threads(4).build().unwrap()));
        for traffic in [&mut serial, &mut pooled] {
            traffic.queues.fill(EMPTY);
            for id in [5, 0, 4, 1, 3, 2] {
                traffic.cars[id as usize].goal = 1;
                traffic.enqueue(id, 0);
            }
        }
        let mut density = vec![0; NODES];
        for tick in 1..=301 {
            // Divert the leading pair at the first same-goal rebuild.
            density[31] = if tick == 31 { 100 } else { 0 };
            let stats = serial.tick(tick, &density);
            assert_eq!(pooled.tick(tick, &density), stats, "tick {tick}");
            if tick == 31 {
                assert!(stats.rerouted > 0);
            }
            assert_eq!(pooled.digest(), serial.digest(), "tick {tick}");
            assert_eq!(pooled.nodes(), serial.nodes(), "tick {tick}");
            assert_eq!(pooled.queues, serial.queues, "tick {tick}");
            assert_eq!(pooled.cars, serial.cars, "tick {tick}");
            if stats.trees != 0 {
                assert_eq!(stats.trees, 4);
                for (actual, expected) in pooled.trees.iter().zip(&serial.trees) {
                    assert_eq!(actual.destination(), expected.destination());
                    for from in 0..NODES as u32 {
                        assert_eq!(actual.route_from(from), expected.route_from(from), "tick {tick}, node {from}");
                    }
                }
            }
        }
    }

    #[test]
    fn sparse_fleet_replays_congestion_both_events_and_recovery_without_reset() {
        let mut a = Traffic::new(410, 42);
        let mut b = Traffic::new(410, 42);
        let density = vec![0; NODES];
        let mut waiting = [0; 5];
        let mut visited = [false; 2];
        let mut before = a.nodes().to_vec();
        for tick in 1..=301 {
            let stats = a.tick(tick, &density);
            assert_eq!(stats, b.tick(tick, &density));
            assert_eq!(a.digest(), b.digest());
            assert_eq!(stats.queued + stats.moving + stats.arrived, 410);
            assert_eq!(stats.trees, if (tick - 1).is_multiple_of(30) { 4 } else { 0 });
            let phase = ((tick - 1) % 300 / 60) as usize;
            waiting[phase] += stats.queued;
            if matches!(phase, 2 | 3) && a.nodes().contains(&HUBS[phase][0]) {
                visited[phase - 2] = true;
            }
            let mut stopped = 0;
            for (&from, &to) in before.iter().zip(a.nodes()) {
                let distance = (from / SIDE).abs_diff(to / SIDE) + (from % SIDE).abs_diff(to % SIDE);
                assert!(distance <= 1);
                stopped += usize::from(distance == 0);
            }
            assert_eq!(stopped, stats.queued);
            before.copy_from_slice(a.nodes());
            a.verify();
        }
        assert_eq!(visited, [true, true]);
        assert!(waiting[1] > waiting[0] && waiting[1] > waiting[4]);
    }

    #[test]
    fn jam_throttles_every_phase_and_restores_original_quotas() {
        let mut normal = Traffic::new(1000, 42);
        let mut jammed = Traffic::new(1000, 42);
        let queues: Vec<u32> = normal.queues().collect();
        assert_eq!(queues.len(), NODES);
        assert_eq!(queues.iter().sum::<u32>(), 1000);
        assert!(!jammed.jam());

        let density = vec![0; NODES];
        // Toggling jam on then off before stepping leaves normal execution untouched.
        jammed.set_jam(true);
        jammed.set_jam(false);
        assert!(!jammed.jam());
        for tick in 1..=10 {
            assert_eq!(jammed.tick(tick, &density), normal.tick(tick, &density));
            assert_eq!(jammed.digest(), normal.digest());
        }

        jammed.set_jam(true);
        assert!(jammed.jam());
        let mut normal_q = 0;
        let mut jammed_q = 0;
        let mut last_jammed_q = 0;
        for tick in 11..=35 {
            normal_q += normal.tick(tick, &density).queued;
            let stats = jammed.tick(tick, &density);
            jammed.verify();
            jammed_q += stats.queued;
            last_jammed_q = stats.queued;
            assert_eq!(jammed.queues().sum::<u32>(), 1000);
            assert_eq!(jammed.queues().max().unwrap_or(0) as usize, stats.max_queue);
        }
        assert!(jammed_q > normal_q);
        assert_ne!(jammed.digest(), normal.digest());

        // Disabling jam restores the original phase-0 quotas immediately.
        jammed.set_jam(false);
        assert!(!jammed.jam());
        let after_release_q = jammed.tick(36, &density).queued;
        assert!(after_release_q < last_jammed_q);
        for tick in 37..=60 {
            jammed.tick(tick, &density);
            jammed.verify();
        }

        // Exact saturated-junction quota check: jam throttles on tick 1, then off restores 4 + 8 = 12.
        let mut sat = Traffic::new(257, 42);
        sat.set_jam(true);
        sat.queues.fill(EMPTY);
        for id in 0..257 {
            sat.cars[id as usize].goal = u8::from(id >= 128);
            sat.enqueue(id, if id < 128 { 2524 } else { 2525 });
        }
        let s1 = sat.tick(1, &density);
        sat.verify();
        assert_eq!((s1.arrived, s1.moving, s1.queued), (0, 1, 256));
        sat.set_jam(false);
        sat.queues.fill(EMPTY);
        for id in 0..257 {
            sat.cars[id as usize].goal = u8::from(id >= 128);
            sat.enqueue(id, if id < 128 { 2524 } else { 2525 });
        }
        let s2 = sat.tick(2, &density);
        sat.verify();
        assert_eq!((s2.arrived, s2.moving, s2.queued), (4, 8, 245));

        // During natural congestion (phase 1), jam still adds extra throttling.
        let mut phase1_normal = Traffic::new(410, 7);
        let mut phase1_jammed = Traffic::new(410, 7);
        for tick in 1..=60 {
            phase1_normal.tick(tick, &density);
            phase1_jammed.tick(tick, &density);
        }
        phase1_jammed.set_jam(true);
        let mut base_congestion = 0;
        let mut extra_congestion = 0;
        for tick in 61..=120 {
            base_congestion += phase1_normal.tick(tick, &density).queued;
            extra_congestion += phase1_jammed.tick(tick, &density).queued;
            phase1_jammed.verify();
        }
        assert!(extra_congestion > base_congestion);
    }
}
