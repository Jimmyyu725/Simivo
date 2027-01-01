//! Queueing example, not a lane simulation. Compare scanning every junction
//! against processing only active junctions, with identical FIFO merge order.
//! cargo run --release --locked --no-default-features --example commute

use simivo::prelude::*;
use std::collections::VecDeque;
use std::time::{Duration, Instant};

const SIDE: u32 = 100;
const NODES: u32 = SIDE * SIDE;
const HUB: u32 = (NODES + SIDE) / 2;
const CARS: usize = 100_000;
const CAPACITY: usize = 32;

fn network() -> RoadNetwork {
    let mut edges = Vec::new();
    for node in 0..NODES {
        let mut connect = |other| {
            edges.push(RoadEdge::new(node, other, 1));
            edges.push(RoadEdge::new(other, node, 1));
        };
        if node % SIDE != 0 {
            connect(node - 1);
        }
        if node >= SIDE {
            connect(node - SIDE);
        }
    }
    RoadNetwork::new(NODES, &edges).unwrap()
}

struct Commute {
    queues: Vec<VecDeque<usize>>,
    // A shared-destination tree turns each transfer into a single next-hop lookup.
    next_hop: Vec<usize>,
    active: Vec<usize>,
    next_active: Vec<usize>,
    transfers: Vec<(usize, usize)>,
    arrived_at: Vec<u64>,
    remaining: usize,
    visits: u64,
    hops: u64,
}

impl Commute {
    fn new(tree: &RouteTree, cars: usize, sparse: bool) -> Self {
        let mut queues = vec![VecDeque::new(); NODES as usize];
        for id in 0..cars {
            let node = id % (NODES - 1) as usize;
            let origin = if node >= HUB as usize { node + 1 } else { node };
            queues[origin].push_back(id);
        }
        let next_hop =
            (0..NODES).map(|n| tree.route_from(n).unwrap().unwrap().next_hop.unwrap_or(HUB) as usize).collect();
        let active = (0..queues.len()).filter(|&n| !sparse || !queues[n].is_empty()).collect();
        Self {
            queues,
            next_hop,
            active,
            next_active: Vec::with_capacity(NODES as usize),
            transfers: Vec::with_capacity(cars),
            arrived_at: vec![0; cars],
            remaining: cars,
            visits: 0,
            hops: 0,
        }
    }

    fn advance(&mut self, tick: Tick, sparse: bool) {
        // Admit up to CAPACITY per origin before delivering any transfers.
        // This prevents a car crossing multiple links in the same tick.
        self.visits += self.active.len() as u64;
        for &node in &self.active {
            let queue = &mut self.queues[node];
            let take = CAPACITY.min(queue.len());
            let next = self.next_hop[node];
            self.transfers.extend(queue.drain(..take).map(|id| (next, id)));
            if sparse && !queue.is_empty() {
                self.next_active.push(node);
            }
        }
        self.hops += self.transfers.len() as u64;
        for (node, id) in self.transfers.drain(..) {
            if node == HUB as usize {
                assert_eq!(self.arrived_at[id], 0);
                self.arrived_at[id] = tick.index;
                self.remaining -= 1;
            } else {
                let queue = &mut self.queues[node];
                if sparse && queue.is_empty() {
                    self.next_active.push(node);
                }
                queue.push_back(id);
            }
        }
        if sparse {
            // Incoming queues merge in ascending origin ID, then FIFO order.
            self.next_active.sort_unstable();
            std::mem::swap(&mut self.active, &mut self.next_active);
            self.next_active.clear();
        }
    }
}

fn simulate(tree: &RouteTree, cars: usize, sparse: bool) -> Vec<u64> {
    let mut state = Commute::new(tree, cars, sparse);
    let mut sim = Schedule::new(Duration::from_secs(1), 1).unwrap();
    sim.add_module(move |s: &mut Commute, tick: Tick| s.advance(tick, sparse));
    let start = Instant::now();
    while state.remaining != 0 {
        assert!(sim.completed_ticks() < 10_000, "queues did not drain");
        sim.run_ticks(&mut state, 1).unwrap();
    }
    let elapsed_ns = start.elapsed().as_nanos();

    // Check every arrival against the Manhattan lower bound, independently
    // of the pathfinder, and account for every link traversal.
    let mut expected_hops = 0;
    for (id, &arrival) in state.arrived_at.iter().enumerate() {
        let n = id as u32 % (NODES - 1);
        let n = n + u32::from(n >= HUB);
        let distance = (n / SIDE).abs_diff(HUB / SIDE) + (n % SIDE).abs_diff(HUB % SIDE);
        assert!(arrival >= u64::from(distance));
        expected_hops += u64::from(distance);
    }
    assert_eq!(state.hops, expected_hops);
    assert!(state.queues.iter().all(VecDeque::is_empty));
    println!(
        "active_only={sparse} nodes={NODES} arrived={cars} ticks={} visits={} hops={} elapsed_ns={elapsed_ns}",
        sim.completed_ticks(),
        state.visits,
        state.hops
    );
    state.arrived_at
}

fn main() {
    let tree = network().routes_to(HUB).unwrap();
    let reference = simulate(&tree, CARS, false);
    assert_eq!(reference, simulate(&tree, CARS, true));
}

#[test]
fn activation_preserves_per_vehicle_arrival_ticks() {
    let tree = network().routes_to(HUB).unwrap();
    assert_eq!(simulate(&tree, 2003, false), simulate(&tree, 2003, true));
}
