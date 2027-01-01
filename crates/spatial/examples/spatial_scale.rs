//! Run: cargo run --release -p simivo-spatial --example spatial_scale
//!
//! Each line is a set of space-separated key=value fields. Only the indicated
//! prefix is compared to the baseline, by full equality before hashing. Sample
//! and full candidate times are separate runs, both excluding construction.
//! Byte counts are slice payloads, not process RSS or temporary search storage.

#[path = "../reference.rs"]
mod reference;

use std::mem::size_of_val;
use std::time::Instant;

use simivo_spatial::{Point, PointGrid, Road, RoadNetwork, Route};

const SEED: u64 = 0x53_49_4d_49_56_4f;
const POINTS: usize = 1_000_000;
const CELL_SIZE: u32 = 128;
const QUERIES: usize = 10_000;
const CHECK_DISKS: usize = 64;
const SIDE: u32 = 100;
const NODES: u32 = SIDE * SIDE;
const DESTINATION: u32 = SIDE * (SIDE / 2) + SIDE / 2;
const REQUESTS: usize = 100_000;
const CHECK_ROUTES: usize = 32;

struct Generator(u64);

impl Generator {
    fn below(&mut self, bound: u32) -> u32 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        ((self.0 >> 32) as u32) % bound
    }

    fn point(&mut self) -> Point {
        Point::new(self.below(65_536) as i32 - 32_768, self.below(65_536) as i32 - 32_768)
    }
}

fn timed<T>(work: impl FnOnce() -> T) -> (T, u128) {
    let start = Instant::now();
    let result = work();
    (result, start.elapsed().as_nanos())
}

fn mix(state: u64, value: u64) -> u64 {
    (state ^ value).wrapping_mul(0x0100_0000_01b3)
}

// Prefix each result with its length; query boundaries affect both equality and checksum.
fn disks(queries: &[(Point, u32)], query: impl Fn(Point, u32, &mut Vec<u32>)) -> Vec<u32> {
    let mut results = Vec::new();
    let mut hits = Vec::new();
    for &(center, radius) in queries {
        query(center, radius, &mut hits);
        results.push(hits.len() as u32);
        results.extend_from_slice(&hits);
    }
    results
}

fn disk_checksum(results: &[u32]) -> u64 {
    results.iter().fold(SEED, |state, &word| mix(state, u64::from(word)))
}

fn point_workload() {
    let mut rng = Generator(SEED);
    let points: Vec<_> = (0..POINTS).map(|_| rng.point()).collect();
    let mut queries: Vec<_> = (0..QUERIES).map(|_| (rng.point(), rng.below(257))).collect();
    queries[0] = (points[0], 0);
    queries[1] = (Point::new(-32_769, 0), 256);
    let sample = &queries[..CHECK_DISKS];
    let (baseline, scan_ns) = timed(|| disks(sample, |c, r, hits| reference::scan(&points, c, r, hits)));
    let lo = Point::new(-32_768, -32_768);
    let hi = Point::new(32_767, 32_767);
    let (grid, build_ns) = timed(|| PointGrid::new(lo, hi, CELL_SIZE, &points).unwrap());
    let query = |c, r, hits: &mut Vec<u32>| grid.query_radius(c, r, hits);
    let (indexed, sample_ns) = timed(|| disks(sample, query));
    let (all, full_ns) = timed(|| disks(&queries, query));
    assert_eq!(baseline, indexed);
    assert_eq!(baseline.as_slice(), &all[..baseline.len()]);
    println!(
        "metric=spatial_radius baseline=linear_scan seed={SEED} points={POINTS} cells={} cell_size={CELL_SIZE} queries={QUERIES} \
         hits={} check=prefix_exact checked_queries={CHECK_DISKS} baseline_sample_checksum={} \
         grid_sample_checksum={} grid_full_checksum={} baseline_sample_ns={scan_ns} grid_build_ns={build_ns} \
         grid_sample_ns={sample_ns} grid_full_ns={full_ns} grid_build_plus_queries_ns={} input_points_bytes={} grid_bytes={}",
        grid.cell_count(),
        all.len() - QUERIES,
        disk_checksum(&baseline),
        disk_checksum(&indexed),
        disk_checksum(&all),
        build_ns + full_ns,
        size_of_val(points.as_slice()),
        grid.storage_bytes(),
    );
}

fn route_checksum(routes: &[Option<Route>]) -> u64 {
    let mut state = SEED;
    for route in routes {
        if let Some(route) = route {
            state = mix(state, u64::from(route.next_hop.unwrap_or(u32::MAX)));
            state = mix(state, route.distance as u64);
            state = mix(state, (route.distance >> 64) as u64);
        } else {
            state = mix(state, u64::MAX);
        }
    }
    state
}

fn road_workload() {
    let mut rng = Generator(SEED);
    let mut roads = Vec::new();
    // Independently priced directions on a lattice, with the last node isolated.
    for node in 0..NODES - 1 {
        if !node.is_multiple_of(SIDE) {
            roads.push(Road::new(node - 1, node, u64::from(rng.below(17))));
            roads.push(Road::new(node, node - 1, u64::from(rng.below(17))));
        }
        if node >= SIDE {
            roads.push(Road::new(node - SIDE, node, u64::from(rng.below(17))));
            roads.push(Road::new(node, node - SIDE, u64::from(rng.below(17))));
        }
    }
    let mut origins: Vec<_> = (0..REQUESTS).map(|_| rng.below(NODES)).collect();
    origins[..3].copy_from_slice(&[DESTINATION, NODES - 1, 0]);
    let sample = &origins[..CHECK_ROUTES];
    let route = |&origin: &u32| reference::shortest_path(NODES, &roads, origin, DESTINATION);
    let (baseline, search_ns) = timed(|| sample.iter().map(route).collect::<Vec<_>>());
    let (network, build_ns) = timed(|| RoadNetwork::new(NODES, &roads).unwrap());
    let (tree, tree_ns) = timed(|| network.routes_to(DESTINATION).unwrap());
    let (indexed, sample_ns) = timed(|| tree.routes_from(sample).unwrap());
    let (all, full_ns) = timed(|| tree.routes_from(&origins).unwrap());
    assert_eq!(baseline, indexed);
    assert_eq!(baseline.as_slice(), &all[..CHECK_ROUTES]);
    let mut reused = all.clone();
    reused.fill(None);
    let (_, reuse_ns) = timed(|| tree.routes_into(&origins, &mut reused).unwrap());
    assert_eq!(all, reused);
    println!(
        "metric=spatial_routes baseline=bellman_ford shared_destinations=1 seed={SEED} nodes={NODES} roads={} destination={DESTINATION} requests={REQUESTS} \
         reachable={} check=prefix_exact checked_requests={CHECK_ROUTES} baseline_sample_checksum={} \
         tree_sample_checksum={} tree_full_checksum={} baseline_sample_ns={search_ns} network_build_ns={build_ns} \
         tree_build_ns={tree_ns} tree_sample_ns={sample_ns} tree_full_ns={full_ns} reused_batch_ns={reuse_ns} network_tree_and_batch_ns={} input_roads_bytes={} \
         network_bytes={} tree_bytes={} batch_bytes={}",
        roads.len(),
        all.iter().flatten().count(),
        route_checksum(&baseline),
        route_checksum(&indexed),
        route_checksum(&all),
        build_ns + tree_ns + full_ns,
        size_of_val(roads.as_slice()),
        network.storage_bytes(),
        tree.storage_bytes(),
        size_of_val(all.as_slice()),
    );
}

fn main() {
    point_workload();
    road_workload();
}
