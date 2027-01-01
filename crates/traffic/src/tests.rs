use super::*;

const MODES: [Mode; 3] = [Mode::Full, Mode::Compact, Mode::Tiered];

fn car(cell: u16, speed: u8) -> Vehicle {
    Vehicle { cell, speed }
}

fn ring(mode: Mode, cells: u16, limit: u8, cars: &[Vehicle]) -> Traffic {
    let mut sim = Traffic::new(mode);
    assert_eq!(sim.add_ring(cells, limit, cars), Ok(0));
    sim
}

fn assert_equivalent(reference: &Traffic, candidate: &Traffic) {
    let expected = reference.metrics();
    let actual = candidate.metrics();
    assert_eq!(actual.ticks, expected.ticks);
    assert_eq!(actual.vehicle_ticks, expected.vehicle_ticks);
    assert_eq!(actual.distance_cells, expected.distance_cells);
    assert_eq!(actual.stopped_vehicle_ticks, expected.stopped_vehicle_ticks);
    assert_eq!(actual.vehicle_ticks, actual.vehicle_updates + actual.cruise_vehicle_ticks + actual.wave_vehicle_ticks);
    assert_eq!(reference.vehicle_count(), candidate.vehicle_count());
    assert_eq!(reference.roads().len(), candidate.roads().len());
    for (a, b) in reference.roads().iter().zip(candidate.roads()) {
        assert_eq!(a.vehicles().collect::<Vec<_>>(), b.vehicles().collect::<Vec<_>>());
    }
    assert_eq!(reference.checksum(), candidate.checksum());
}

#[test]
fn a_queue_restarts_one_vehicle_at_a_time_and_wraps_in_id_order() {
    for mode in MODES {
        let mut sim = ring(mode, 12, 4, &[car(0, 3), car(1, 1), car(10, 4)]);
        for expected in
            [[car(0, 0), car(3, 2), car(11, 1)], [car(1, 1), car(6, 3), car(11, 0)], [car(3, 2), car(10, 4), car(0, 1)]]
        {
            sim.advance(1).unwrap();
            let road = &sim.roads()[0];
            assert_eq!(road.vehicles().collect::<Vec<_>>(), expected);
            assert_eq!(road.vehicle(usize::MAX), None);
            assert_eq!((road.cells(), road.speed_limit()), (12, 4));
        }
        assert_eq!(sim.metrics().distance_cells, 14);
        assert_eq!(sim.metrics().stopped_vehicle_ticks, 2);
    }
}

#[test]
fn exhaustive_small_rings_match_every_vehicle_and_flow_total() {
    // Base four: empty or one vehicle at speed 0, 1 or 2. Includes singletons,
    // full rings, initial speeds greater than headway and the wraparound pair.
    for cells in 1..=6_u16 {
        for layout in 1..4_u32.pow(u32::from(cells)) {
            let mut cars = Vec::new();
            for cell in 0..cells {
                let digit = ((layout >> (2 * cell)) & 3) as u8;
                if digit > 0 {
                    cars.push(car(cell, digit - 1));
                }
            }
            let [mut full, mut compact, mut tiered] = MODES.map(|mode| ring(mode, cells, 2, &cars));
            for ticks in [0, 1, 1, 1, 5, 17] {
                full.advance(ticks).unwrap();
                compact.advance(ticks).unwrap();
                tiered.advance(ticks).unwrap();
                assert_equivalent(&full, &compact);
                assert_equivalent(&full, &tiered);
                assert_eq!(full.metrics(), compact.metrics());
                let work = u128::from(full.vehicle_count()) * u128::from(full.metrics().ticks);
                assert_eq!(full.metrics().vehicle_updates, work);
            }
        }
    }
}

#[test]
fn a_wave_rotates_identity_and_preserves_distance_and_stops() {
    let cars = [car(0, 0), car(1, 0), car(3, 1), car(6, 0)];
    let mut sim = ring(Mode::Tiered, 8, 3, &cars);
    sim.advance(6).unwrap();
    assert_eq!(sim.roads()[0].vehicles().collect::<Vec<_>>(), [car(5, 1), car(0, 2), car(2, 1), car(3, 0)]);
    let m = sim.metrics();
    assert_eq!((m.vehicle_ticks, m.vehicle_updates, m.wave_vehicle_ticks, m.wave_jumps), (24, 4, 20, 1));
    assert_eq!((m.distance_cells, m.stopped_vehicle_ticks), (24, 6));

    // The wave repeats every eight ticks; exercise large shifts without a long run.
    sim.advance(u32::MAX).unwrap();
    let mut equivalent = ring(Mode::Full, 8, 3, &cars);
    equivalent.advance(5).unwrap();
    assert!(sim.roads()[0].vehicles().eq(equivalent.roads()[0].vehicles()));
    let elapsed = u128::from(u32::MAX) + 6;
    assert_eq!(sim.metrics().distance_cells, 4 * elapsed);
    assert_eq!(sim.metrics().stopped_vehicle_ticks, elapsed);
}

#[test]
fn consuming_all_gaps_does_not_prove_a_wave_if_acceleration_would_fail() {
    // The rise from the last car back to the first is three, not one.
    let mut sim = ring(Mode::Tiered, 5, 3, &[car(0, 2), car(4, 0)]);
    sim.advance(2).unwrap();
    assert_eq!(sim.roads()[0].vehicles().collect::<Vec<_>>(), [car(3, 0), car(0, 1)]);
    assert_eq!(sim.metrics().vehicle_updates, 4);
    assert_eq!(sim.metrics().wave_jumps, 0);
}

#[test]
fn cruise_only_starts_after_acceleration_and_counts_each_batch() {
    let cars = [car(0, 0), car(8, 1), car(20, 3)];
    let [mut full, _, mut tiered] = MODES.map(|mode| ring(mode, 30, 3, &cars));
    full.advance(10).unwrap();
    for ticks in [2, 3, 0, 5] {
        tiered.advance(ticks).unwrap();
    }
    assert_equivalent(&full, &tiered);
    let m = tiered.metrics();
    assert_eq!((m.vehicle_updates, m.cruise_vehicle_ticks, m.cruise_jumps), (9, 21, 2));
    assert_eq!((m.distance_cells, m.stopped_vehicle_ticks), (86, 0));
}

#[test]
fn maximum_length_and_speed_do_not_overflow_at_wraparound() {
    let cars = [car(u16::MAX - 1, u8::MAX)];
    let [mut full, mut compact, mut tiered] = MODES.map(|mode| ring(mode, u16::MAX, u8::MAX, &cars));
    full.advance(3).unwrap();
    compact.advance(3).unwrap();
    tiered.advance(3).unwrap();
    assert_equivalent(&full, &compact);
    assert_equivalent(&full, &tiered);
    tiered.advance(u32::MAX).unwrap();
    let distance = (u128::from(u32::MAX) + 3) * 255;
    let cell = (distance + u128::from(cars[0].cell)) % u128::from(u16::MAX);
    assert_eq!(tiered.roads()[0].vehicle(0), Some(car(cell as u16, 255)));
    assert_eq!(tiered.metrics().distance_cells, distance);
}

#[test]
fn gap_sum_vehicle_count_and_elapsed_time_are_conserved() {
    for mode in MODES {
        let mut sim = Traffic::new(mode);
        sim.advance(3).unwrap();
        sim.add_ring(1, 5, &[car(0, 2)]).unwrap();
        sim.advance(7).unwrap();
        let cars = [car(0, 2), car(1, 0), car(6, 2), car(9, 1), car(14, 5), car(26, 0)];
        assert_eq!(sim.add_ring(27, 5, &cars), Ok(1));
        let bytes = sim.heap_bytes();
        let mut distance = 0;
        let mut stops = 7;
        for _ in 0..100 {
            sim.advance(1).unwrap();
            for road in sim.roads() {
                let mut gaps = 0;
                let cells = u32::from(road.cells());
                for (i, vehicle) in road.vehicles().enumerate() {
                    let leader = road.vehicle((i + 1) % road.vehicle_count()).unwrap();
                    let gap = (u32::from(leader.cell) + cells - u32::from(vehicle.cell) - 1) % cells;
                    gaps += gap;
                    distance += u128::from(vehicle.speed);
                    stops += u128::from(vehicle.speed == 0);
                    assert!(vehicle.cell < road.cells() && vehicle.speed <= road.speed_limit());
                }
                assert_eq!(gaps + road.vehicle_count() as u32, cells);
            }
        }
        assert_eq!(sim.heap_bytes(), bytes);
        assert_eq!(sim.vehicle_count(), 7);
        let m = sim.metrics();
        assert_eq!((m.ticks, m.vehicle_ticks), (110, 707));
        assert_eq!((m.distance_cells, m.stopped_vehicle_ticks), (distance, stops));
    }
}

#[test]
fn invalid_insertions_and_tick_overflow_are_atomic() {
    use TrafficError::*;
    for mode in MODES {
        let mut sim = ring(mode, 4, 2, &[car(0, 0)]);
        sim.metrics.ticks = u64::MAX - 1;
        let before = sim.checksum();
        assert_eq!(sim.add_ring(0, 1, &[]), Err(ZeroLength));
        assert_eq!(sim.add_ring(1, 0, &[]), Err(ZeroLimit));
        assert_eq!(sim.add_ring(1, 1, &[]), Err(EmptyRing));
        assert_eq!(sim.add_ring(1, 1, &[car(0, 0), car(1, 0)]), Err(TooManyVehicles));
        assert_eq!(sim.add_ring(3, 3, &[car(3, 0)]), Err(CellOutOfBounds(0)));
        assert_eq!(sim.add_ring(3, 3, &[car(2, 0), car(2, 1)]), Err(CellsNotIncreasing(1)));
        assert_eq!(sim.add_ring(3, 3, &[car(2, 0), car(0, 1)]), Err(CellsNotIncreasing(1)));
        assert_eq!(sim.add_ring(3, 3, &[car(0, 4)]), Err(SpeedAboveLimit(0)));
        assert_eq!(sim.advance(2), Err(TickOverflow));
        assert_eq!(sim.checksum(), before);
        assert_eq!(sim.vehicle_count(), 1);
        assert_eq!(sim.metrics().vehicle_updates, 0);
        sim.advance(1).unwrap();
        assert_eq!(sim.metrics().ticks, u64::MAX);
    }
}

#[test]
fn compact_payload_uses_three_bytes_per_vehicle_and_needs_no_scratch() {
    let cars: Vec<_> = (0..256).map(|cell| car(cell, 0)).collect();
    let [full, compact, tiered] = MODES.map(|mode| ring(mode, 300, 4, &cars));
    assert_eq!(compact.heap_bytes(), tiered.heap_bytes());
    let expected_savings = cars.len() * (2 * size_of::<Vehicle>() - 3);
    assert_eq!(full.heap_bytes() - compact.heap_bytes(), expected_savings);
}
