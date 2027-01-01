//! Independent baselines for the integration tests and scale example only.
//! Inputs are valid by construction; neither algorithm uses the candidate indexes.

use simivo_spatial::{Point, Road, Route};

/// Scan in input order. Signed 128-bit arithmetic covers even opposite i32 corners.
pub fn scan(points: &[Point], center: Point, radius: u32, hits: &mut Vec<u32>) {
    hits.clear();
    let limit = i128::from(radius).pow(2);
    for (index, point) in points.iter().enumerate() {
        let dx = i128::from(point.x) - i128::from(center.x);
        let dy = i128::from(point.y) - i128::from(center.y);
        if dx * dx + dy * dy <= limit {
            hits.push(index as u32);
        }
    }
}

/// Forward Bellman-Ford, starting from scratch for each request. Compare complete
/// (distance, number of roads, first step) labels, including on zero-cost paths.
pub fn shortest_path(node_count: u32, roads: &[Road], origin: u32, destination: u32) -> Option<Route> {
    let mut best = vec![None; node_count as usize];
    best[origin as usize] = Some((0_u128, 0_u32, origin));
    for _ in 1..node_count {
        let mut changed = false;
        for road in roads {
            let Some((distance, hops, first)) = best[road.from as usize] else {
                continue;
            };
            let first = if hops == 0 { road.to } else { first };
            let candidate = (distance + u128::from(road.cost), hops + 1, first);
            let current = &mut best[road.to as usize];
            if current.is_none_or(|known| candidate < known) {
                *current = Some(candidate);
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    let (distance, hops, first) = best[destination as usize]?;
    Some(Route { distance, next_hop: (hops != 0).then_some(first) })
}
