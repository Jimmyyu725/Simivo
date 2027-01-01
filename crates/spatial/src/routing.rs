use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::mem::size_of_val;

use crate::{Buckets, MAX_BUCKETS, SpatialError};

/// One directed edge between dense, zero-based node IDs. Costs may be zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Road {
    pub from: u32,
    pub to: u32,
    pub cost: u64,
}

impl Road {
    pub const fn new(from: u32, to: u32, cost: u64) -> Self {
        Self { from, to, cost }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Incoming {
    from: u32,
    cost: u64,
}

fn validate_node(node: u32, node_count: u32) -> Result<(), SpatialError> {
    if node >= node_count {
        return Err(SpatialError::InvalidNode { node, node_count });
    }
    Ok(())
}

/// Compact incoming adjacency. No reverse road is implied by a forward road.
#[derive(Debug)]
pub struct RoadNetwork {
    incoming: Buckets<Incoming>,
}

impl RoadNetwork {
    /// Accepts parallel roads, self-loops and isolated nodes. Both endpoints
    /// must be in `0..node_count`. At most [`MAX_BUCKETS`] nodes and `u32::MAX`
    /// directed roads can be represented.
    pub fn new(node_count: u32, roads: &[Road]) -> Result<Self, SpatialError> {
        if node_count > MAX_BUCKETS {
            return Err(SpatialError::TooManyNodes);
        }
        for road in roads {
            validate_node(road.from, node_count)?;
            validate_node(road.to, node_count)?;
        }
        let incoming = Buckets::build(
            node_count as usize,
            roads,
            |road| road.to as usize,
            |_, road| Incoming { from: road.from, cost: road.cost },
        )?;
        Ok(Self { incoming })
    }

    /// Run one reverse Dijkstra search for all origins. Minimize total cost,
    /// then road count, then next node ID, regardless of road insertion order.
    /// Hop count strictly decreases on the selected path, even in zero-cost cycles.
    pub fn routes_to(&self, destination: u32) -> Result<RouteTree, SpatialError> {
        let count = self.incoming.offsets.len() - 1;
        validate_node(destination, count as u32)?;
        let mut distances = vec![u128::MAX; count];
        let mut hops = vec![u32::MAX; count];
        let mut next = vec![u32::MAX; count];
        distances[destination as usize] = 0;
        hops[destination as usize] = 0;
        let mut queue = BinaryHeap::new();
        queue.push(Reverse((0_u128, 0_u32, destination)));

        while let Some(Reverse((distance, steps, node))) = queue.pop() {
            let index = node as usize;
            if (distance, steps) != (distances[index], hops[index]) {
                continue;
            }
            for road in self.incoming.rows(index..index + 1) {
                let from = road.from as usize;
                // A settled path is simple. Even with one extra edge, at most
                // MAX_BUCKETS u64 costs are added, well below the u128 sentinel.
                let candidate = (distance + u128::from(road.cost), steps + 1);
                let current = (distances[from], hops[from]);
                if candidate < current {
                    (distances[from], hops[from]) = candidate;
                    next[from] = node;
                    queue.push(Reverse((candidate.0, candidate.1, road.from)));
                } else if candidate == current {
                    // Predecessors depend only on distance and hop count.
                    next[from] = next[from].min(node);
                }
            }
        }
        Ok(RouteTree { destination, distances: distances.into_boxed_slice(), next: next.into_boxed_slice() })
    }

    /// Retained adjacency payload, excluding allocator overhead and search scratch.
    pub fn storage_bytes(&self) -> usize {
        self.incoming.storage_bytes()
    }
}

/// A reachable origin's exact total cost and first step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    /// Wider than an edge so paths exceeding `u64::MAX` remain distinguishable.
    pub distance: u128,
    /// Absent only at the destination.
    pub next_hop: Option<u32>,
}

/// An owned snapshot with constant-time lookups. It does not borrow the network.
#[derive(Debug)]
pub struct RouteTree {
    destination: u32,
    distances: Box<[u128]>,
    next: Box<[u32]>,
}

impl RouteTree {
    pub fn destination(&self) -> u32 {
        self.destination
    }

    /// Invalid IDs are errors; unreachable origins yield `Ok(None)`.
    pub fn route_from(&self, origin: u32) -> Result<Option<Route>, SpatialError> {
        validate_node(origin, self.distances.len() as u32)?;
        let distance = self.distances[origin as usize];
        if distance == u128::MAX {
            return Ok(None);
        }
        let next_hop = (origin != self.destination).then_some(self.next[origin as usize]);
        Ok(Some(Route { distance, next_hop }))
    }

    /// Preserve request order and duplicates. An invalid origin fails the batch.
    pub fn routes_from(&self, origins: &[u32]) -> Result<Vec<Option<Route>>, SpatialError> {
        let mut routes = Vec::new();
        self.routes_into(origins, &mut routes)?;
        Ok(routes)
    }

    /// Reuse an output buffer for repeated batches. On error its prior contents
    /// are unchanged. For individual requests, use [`Self::route_from`] instead.
    pub fn routes_into(&self, origins: &[u32], routes: &mut Vec<Option<Route>>) -> Result<(), SpatialError> {
        let count = self.distances.len() as u32;
        for &origin in origins {
            validate_node(origin, count)?;
        }
        let extra = origins.len().saturating_sub(routes.len());
        routes.try_reserve_exact(extra).map_err(|_| SpatialError::CapacityExceeded)?;
        routes.clear();
        for &origin in origins {
            routes.push(self.route_from(origin)?);
        }
        Ok(())
    }

    /// Retained distance and next-hop payload, excluding allocator overhead.
    pub fn storage_bytes(&self) -> usize {
        size_of_val(&self.distances[..]) + size_of_val(&self.next[..])
    }
}
