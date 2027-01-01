//! Single-threaded, independent rings only. Emit one JSON line per mode and round.
//! The timer excludes generation, allocation, checksumming and cross-checks.
//! Heap bytes describe the measured simulation, not the whole process.

#![forbid(unsafe_code)]

use simivo_traffic::{Mode, Traffic, Vehicle};
use std::time::Instant;

const ROADS: usize = 400;
const CARS_PER_ROAD: usize = 250;
const SEED: u64 = 0x5eed_2027;
const BATCH_TICKS: u32 = 8;
const BATCHES: u32 = 128;

fn generate(mode: Mode) -> Traffic {
    // Fixed-width generator and fixed draw order across targets and modes.
    let mut seed = SEED;
    let mut draw = |bound: u16| {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        (seed >> 32) as u16 % bound
    };
    let mut sim = Traffic::new(mode);
    let mut cars = Vec::with_capacity(CARS_PER_ROAD);
    for road in 0..ROADS {
        let limit = 5 + draw(3);
        let mut cell = 0;
        cars.clear();
        for _ in 0..CARS_PER_ROAD {
            let speed = draw(limit + 1) as u8;
            cars.push(Vehicle { cell, speed });
            // Dense queues, mixed headways, near capacity and sparse traffic.
            let gap = match road % 4 {
                0 => draw(2),
                1 => draw(6),
                2 => draw(2 * limit + 1),
                _ => limit + draw(10),
            };
            cell += gap + 1;
        }
        sim.add_ring(cell, limit as u8, &cars).unwrap();
    }
    assert_eq!(sim.vehicle_count(), 100_000);
    sim
}

fn measure(mode: Mode, input: u64, round: usize) -> Traffic {
    let mut sim = generate(mode);
    assert_eq!(sim.checksum(), input);
    let bytes = sim.heap_bytes();
    let start = Instant::now();
    for _ in 0..BATCHES {
        sim.advance(BATCH_TICKS).unwrap();
    }
    let elapsed_ns = start.elapsed().as_nanos();
    let checksum = sim.checksum();
    let m = sim.metrics();
    assert_eq!(bytes, sim.heap_bytes());
    assert_eq!(m.ticks, u64::from(BATCH_TICKS * BATCHES));
    assert_eq!(m.vehicle_ticks, u128::from(sim.vehicle_count()) * u128::from(m.ticks));
    assert_eq!(m.vehicle_ticks, m.vehicle_updates + m.cruise_vehicle_ticks + m.wave_vehicle_ticks);
    if mode == Mode::Tiered {
        assert!(m.cruise_vehicle_ticks > 0 && m.wave_vehicle_ticks > 0);
    } else {
        assert_eq!(m.vehicle_ticks, m.vehicle_updates);
    }
    println!(
        "{{\"round\":{round},\"model\":\"single_lane_rings\",\"mode\":\"{mode:?}\",\"seed\":{SEED},\"roads\":{ROADS},\
         \"vehicles\":{},\"ticks\":{},\"batch_ticks\":{BATCH_TICKS},\"vehicle_ticks\":{},\
         \"vehicle_updates\":{},\"cruise_vehicle_ticks\":{},\"wave_vehicle_ticks\":{},\
         \"cruise_jumps\":{},\"wave_jumps\":{},\"distance_cells\":{},\"stopped_vehicle_ticks\":{},\
         \"heap_bytes\":{bytes},\"input_checksum\":\"{input:016x}\",\"checksum\":\"{checksum:016x}\",\
         \"elapsed_ns\":{elapsed_ns}}}",
        sim.vehicle_count(),
        m.ticks,
        m.vehicle_ticks,
        m.vehicle_updates,
        m.cruise_vehicle_ticks,
        m.wave_vehicle_ticks,
        m.cruise_jumps,
        m.wave_jumps,
        m.distance_cells,
        m.stopped_vehicle_ticks,
    );
    sim
}

fn compare(sim: &Traffic, full: &Traffic) {
    let m = sim.metrics();
    let checksum = sim.checksum();
    assert_eq!(checksum, full.checksum());
    assert_eq!(m.distance_cells, full.metrics().distance_cells);
    assert_eq!(m.stopped_vehicle_ticks, full.metrics().stopped_vehicle_ticks);
    assert_eq!(sim.roads().len(), full.roads().len());
    for (actual, expected) in sim.roads().iter().zip(full.roads()) {
        assert!(actual.vehicles().eq(expected.vehicles()));
    }
}

fn main() {
    let input = generate(Mode::Full).checksum();
    // Rotate the order across rounds. Compare all snapshots after timing so
    // the reference does not have to run first.
    let mut order = [Mode::Full, Mode::Compact, Mode::Tiered];
    for round in 1..=3 {
        let results = order.map(|mode| measure(mode, input, round));
        let index = order.iter().position(|&mode| mode == Mode::Full).unwrap();
        for (i, sim) in results.iter().enumerate() {
            if i != index {
                compare(sim, &results[index]);
            }
        }
        order.rotate_left(1);
    }
}
