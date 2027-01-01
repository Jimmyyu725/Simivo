//! Public API only: query a fixed-tick traffic snapshot and route to a common exit.
use simivo::prelude::*;
use std::time::Duration;

#[test]
fn paused_and_manual_ticks_feed_the_same_spatial_snapshot() {
    let mut traffic = Traffic::new(TrafficMode::Tiered);
    let cars = [Vehicle { cell: 0, speed: 0 }, Vehicle { cell: 6, speed: 0 }];
    traffic.add_ring(12, 2, &cars).unwrap();
    let mut schedule = Schedule::new(Duration::from_millis(50), 4).unwrap();
    schedule.add_module(|t: &mut Traffic, _: Tick| t.advance(1).unwrap());
    schedule.advance(&mut traffic, Duration::from_millis(125)).unwrap();
    schedule.pause();
    schedule.advance(&mut traffic, Duration::from_secs(1)).unwrap();
    schedule.run_ticks(&mut traffic, 1).unwrap();

    let mut reference = Traffic::new(TrafficMode::Full);
    reference.add_ring(12, 2, &cars).unwrap();
    reference.advance(3).unwrap();
    assert_eq!(traffic.checksum(), reference.checksum());

    let points: Vec<_> = traffic.roads()[0].vehicles().map(|v| Point::new(i32::from(v.cell), 0)).collect();
    let grid = PointGrid::new(Point::new(0, 0), Point::new(11, 0), 3, &points).unwrap();
    let mut hits = Vec::new();
    grid.query_radius(Point::new(6, 0), 1, &mut hits);
    assert_eq!(hits, [0]);

    let edges: Vec<_> = (0..12).map(|i| RoadEdge::new(i, (i + 1) % 12, 1)).collect();
    let routes = RoadNetwork::new(12, &edges).unwrap().routes_to(7).unwrap();
    let origin = points[hits[0] as usize].x as u32;
    assert_eq!(routes.route_from(origin).unwrap(), Some(Route { distance: 2, next_hop: Some(6) }));
}
