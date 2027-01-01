#[path = "../reference.rs"]
mod reference;

use simivo_spatial::{MAX_BUCKETS, Point, PointGrid, Road, RoadNetwork, Route, SpatialError};

#[test]
fn disk_is_closed_and_returns_original_indices_even_for_duplicates() {
    let points = [
        Point::new(3, 4),
        Point::new(-3, 4),
        Point::new(4, 4),
        Point::new(0, 0),
        Point::new(-5, 0),
        Point::new(0, 0),
        Point::new(4, -3),
    ];
    let grid = PointGrid::new(Point::new(-5, -5), Point::new(5, 5), 4, &points).unwrap();
    assert_eq!(grid.cell_count(), 9);
    let mut hits = vec![100];
    grid.query_radius(Point::new(0, 0), 5, &mut hits);
    assert_eq!(hits, [0, 1, 3, 4, 5, 6]);
    grid.query_radius(Point::new(0, 0), 0, &mut hits);
    assert_eq!(hits, [3, 5]);
    grid.query_radius(Point::new(-10, 0), 5, &mut hits);
    assert_eq!(hits, [4]);
    grid.query_radius(Point::new(i32::MAX, 0), 1, &mut hits);
    assert!(hits.is_empty());
}

#[test]
fn singleton_bounds_and_empty_snapshots_are_valid() {
    let p = Point::new(-11, 14);
    let mut hits = vec![42];
    let empty = PointGrid::new(p, p, 1, &[]).unwrap();
    assert_eq!(empty.cell_count(), 1);
    assert_eq!(empty.storage_bytes(), 8);
    empty.query_radius(p, u32::MAX, &mut hits);
    assert!(hits.is_empty());
    PointGrid::new(p, p, 1, &[p]).unwrap().query_radius(p, 0, &mut hits);
    assert_eq!(hits, [0]);
}

#[test]
fn grid_rejects_invalid_geometry_and_reports_the_first_bad_index() {
    let p = Point::new(0, 0);
    let q = Point::new(0, 1);
    assert_eq!(PointGrid::new(q, p, 1, &[]).unwrap_err(), SpatialError::InvalidBounds);
    assert_eq!(PointGrid::new(p, q, 0, &[]).unwrap_err(), SpatialError::ZeroCellSize);
    assert_eq!(PointGrid::new(p, p, 1, &[p, q, q]).unwrap_err(), SpatialError::PointOutOfBounds { index: 1 });
    let lo = Point::new(i32::MIN, i32::MIN);
    let hi = Point::new(i32::MAX, i32::MAX);
    assert_eq!(PointGrid::new(lo, hi, 1, &[]).unwrap_err(), SpatialError::TooManyCells);
    assert_eq!(PointGrid::new(p, hi, 2, &[]).unwrap_err(), SpatialError::TooManyCells);
}

#[test]
fn opposite_corners_require_more_than_64_bits_for_the_sum_of_squares() {
    let lo = Point::new(i32::MIN, i32::MIN);
    let hi = Point::new(i32::MAX, i32::MAX);
    let points = [lo, hi, Point::new(hi.x, lo.y), Point::new(lo.x, hi.y), Point::new(0, 0)];
    let grid = PointGrid::new(lo, hi, u32::MAX, &points).unwrap();
    assert_eq!(grid.cell_count(), 4);
    let mut hits = Vec::new();
    grid.query_radius(lo, u32::MAX, &mut hits);
    assert_eq!(hits, [0, 2, 3, 4]);
    grid.query_radius(hi, u32::MAX, &mut hits);
    assert_eq!(hits, [1, 2, 3, 4]);
    grid.query_radius(hi, 0, &mut hits);
    assert_eq!(hits, [1]);
}

#[test]
fn clipped_disks_match_linear_scan_across_cell_sizes() {
    let mut points = Vec::new();
    for x in (-3..=4).rev() {
        for y in -4..=3 {
            points.push(Point::new(x, y));
        }
    }
    let mut expected = Vec::new();
    let mut actual = Vec::new();
    for size in [1, 2, 3, 5, 17, u32::MAX] {
        let grid = PointGrid::new(Point::new(-3, -4), Point::new(4, 3), size, &points).unwrap();
        for x in -6..=6 {
            for y in -6..=6 {
                let center = Point::new(x, y);
                for radius in [0, 1, 2, 3, 4, 5, 9, u32::MAX] {
                    reference::scan(&points, center, radius, &mut expected);
                    grid.query_radius(center, radius, &mut actual);
                    assert_eq!(actual, expected, "size={size} center={center:?} radius={radius}");
                }
            }
        }
    }
}

#[test]
fn endpoint_errors_are_distinct_from_unreachable_nodes() {
    let invalid = SpatialError::InvalidNode { node: 2, node_count: 2 };
    for road in [Road::new(0, 2, 1), Road::new(2, 0, 1)] {
        assert_eq!(RoadNetwork::new(2, &[road]).unwrap_err(), invalid);
    }
    assert_eq!(RoadNetwork::new(MAX_BUCKETS + 1, &[]).unwrap_err(), SpatialError::TooManyNodes);
    let empty = RoadNetwork::new(0, &[]).unwrap();
    assert_eq!(empty.routes_to(0).unwrap_err(), SpatialError::InvalidNode { node: 0, node_count: 0 });
    let network = RoadNetwork::new(2, &[Road::new(0, 1, 0)]).unwrap();
    assert_eq!(network.routes_to(2).unwrap_err(), invalid);
    let tree = network.routes_to(0).unwrap();
    assert_eq!(tree.route_from(1), Ok(None));
    assert_eq!(tree.route_from(2), Err(invalid));
    assert_eq!(tree.routes_from(&[0, 2, 1]), Err(invalid));
    assert!(tree.routes_from(&[]).unwrap().is_empty());
}

#[test]
fn equal_costs_prefer_fewer_roads_then_lower_next_id_in_both_input_orders() {
    let mut roads = [
        Road::new(0, 2, 5),
        Road::new(0, 1, 2),
        Road::new(1, 4, 6),
        Road::new(1, 4, 3),
        Road::new(2, 3, 0),
        Road::new(3, 2, 0),
        Road::new(2, 2, 0),
        Road::new(2, 4, 0),
        Road::new(3, 4, 0),
        Road::new(5, 2, 5),
        Road::new(5, 4, 5),
    ];
    // Node 2 settles before node 1; discovery order must not decide the tie.
    let via_one = Some(Route { distance: 5, next_hop: Some(1) });
    let direct = Some(Route { distance: 5, next_hop: Some(4) });
    let free = Some(Route { distance: 0, next_hop: Some(4) });
    let arrived = Some(Route { distance: 0, next_hop: None });
    for _ in 0..2 {
        let tree = RoadNetwork::new(7, &roads).unwrap().routes_to(4).unwrap();
        assert_eq!(tree.destination(), 4);
        let routes = tree.routes_from(&[0, 5, 6, 2, 3, 4, 0]).unwrap();
        assert_eq!(routes, [via_one, direct, None, free, free, arrived, via_one]);
        roads.reverse();
    }
}

#[test]
fn full_width_costs_never_wrap_saturate_or_alias_unreachable() {
    let max = u64::MAX;
    let roads =
        [Road::new(0, 1, max), Road::new(1, 2, max), Road::new(2, 3, max), Road::new(4, 1, 2), Road::new(4, 3, max)];
    let tree = RoadNetwork::new(6, &roads).unwrap().routes_to(3).unwrap();
    let long = Route { distance: 3 * u128::from(max), next_hop: Some(1) };
    let short = Route { distance: u128::from(max), next_hop: Some(3) };
    assert_eq!(tree.route_from(0), Ok(Some(long)));
    assert_eq!(tree.route_from(4), Ok(Some(short)));
    assert_eq!(tree.route_from(5), Ok(None));
}

#[test]
fn every_three_node_digraph_with_absent_free_or_unit_edges_matches_forward_search() {
    for code in 0..3_u32.pow(6) {
        let mut digits = code;
        let mut roads = Vec::new();
        for from in 0..3 {
            for to in 0..3 {
                if from != to {
                    let edge = digits % 3;
                    digits /= 3;
                    if edge != 0 {
                        roads.push(Road::new(from, to, u64::from(edge - 1)));
                    }
                }
            }
        }
        let network = RoadNetwork::new(3, &roads).unwrap();
        for destination in 0..3 {
            let tree = network.routes_to(destination).unwrap();
            for origin in 0..3 {
                let expected = reference::shortest_path(3, &roads, origin, destination);
                let actual = tree.route_from(origin).unwrap();
                assert_eq!(actual, expected, "code={code} {origin}->{destination}");
                if actual.is_some() {
                    let mut node = origin;
                    for _ in 0..2 {
                        if node == destination {
                            break;
                        }
                        node = tree.route_from(node).unwrap().unwrap().next_hop.unwrap();
                    }
                    assert_eq!(node, destination, "cycle in code={code} {origin}->{destination}");
                }
            }
        }
    }
}

#[test]
fn a_reused_batch_keeps_capacity_and_rejects_invalid_origins_atomically() {
    let tree = RoadNetwork::new(3, &[Road::new(1, 2, 5)]).unwrap().routes_to(2).unwrap();
    let mut output = tree.routes_from(&[0, 2, 1, 1]).unwrap();
    let initial = output.clone();
    let allocation = output.as_ptr();
    assert!(tree.routes_into(&[1, 3, 0], &mut output).is_err());
    assert_eq!(output, initial);
    tree.routes_into(&[1, 0], &mut output).unwrap();
    assert_eq!(output, [initial[2], None]);
    assert_eq!(allocation, output.as_ptr());
    tree.routes_into(&[], &mut output).unwrap();
    assert!(output.is_empty());
    assert_eq!(allocation, output.as_ptr());
}
