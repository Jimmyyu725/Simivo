//! Independent, closed, one-lane roads. Each vehicle occupies one cell and
//! moves towards increasing cell numbers. There are no junctions or lane changes.
//! One tick accelerates by one, then caps speed at the road limit and the
//! **old** number of empty cells to the leader. All vehicles move simultaneously.
//! Even a stopped leader cannot be hit: no car reaches its leader's old cell.
//!
//! ```
//! use simivo_traffic::{Mode, Traffic, Vehicle};
//!
//! let mut traffic = Traffic::new(Mode::Tiered);
//! let road = traffic.add_ring(20, 4, &[Vehicle { cell: 0, speed: 0 }, Vehicle { cell: 1, speed: 2 }])?;
//! traffic.advance(1)?;
//! assert_eq!(traffic.roads()[road].vehicle(0), Some(Vehicle { cell: 0, speed: 0 }));
//! assert_eq!(traffic.metrics().stopped_vehicle_ticks, 1);
//! # Ok::<(), simivo_traffic::TrafficError>(())
//! ```

#![forbid(unsafe_code)]

use std::fmt;
use std::mem::{size_of, size_of_val, swap};

mod compact;
use compact::Compact;

#[cfg(test)]
mod tests;

/// All modes preserve vehicle identity, individual tick semantics and flow totals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Reference: two snapshots, explicit leader lookups and modular arithmetic.
    Full,
    /// Single-buffer positions and speeds; still evaluate every vehicle every tick.
    Compact,
    /// As in Compact, but advance certified cruise and congestion waves analytically.
    Tiered,
}

/// Cell indices start at zero. Speed is the distance moved in the last tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vehicle {
    pub cell: u16,
    pub speed: u8,
}

/// Cumulative since creation. Vehicle-ticks include vehicles present at each tick,
/// even when a ring was added after time zero. Work is accounted for exactly:
/// `vehicle_ticks = vehicle_updates + cruise_vehicle_ticks + wave_vehicle_ticks`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Metrics {
    pub ticks: u64,
    pub vehicle_ticks: u128,
    pub distance_cells: u128,
    /// Number of zero-distance moves, not a snapshot of the current queue.
    pub stopped_vehicle_ticks: u128,
    /// Individual car-following evaluations, including certification ticks.
    pub vehicle_updates: u128,
    /// Vehicle-ticks covered by exact translations at the speed limit.
    pub cruise_vehicle_ticks: u128,
    /// Vehicle-ticks covered by exact backwards propagation of the gap pattern.
    pub wave_vehicle_ticks: u128,
    /// One jump is one constant-time update of an entire ring for one or more ticks.
    pub cruise_jumps: u128,
    pub wave_jumps: u128,
}

impl Metrics {
    fn record_tick(&mut self, count: usize, distance: u32, stopped: u32) {
        self.vehicle_updates += count as u128;
        self.distance_cells += u128::from(distance);
        self.stopped_vehicle_ticks += u128::from(stopped);
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrafficError {
    ZeroLength,
    ZeroLimit,
    EmptyRing,
    TooManyVehicles,
    CellOutOfBounds(usize),
    CellsNotIncreasing(usize),
    SpeedAboveLimit(usize),
    TickOverflow,
}

impl fmt::Display for TrafficError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ZeroLength => f.write_str("a ring needs at least one cell"),
            Self::ZeroLimit => f.write_str("the speed limit must be positive"),
            Self::EmptyRing => f.write_str("a ring needs at least one vehicle"),
            Self::TooManyVehicles => f.write_str("vehicle count exceeds ring or simulation capacity"),
            Self::CellOutOfBounds(i) => write!(f, "vehicle {i} starts outside the ring"),
            Self::CellsNotIncreasing(i) => write!(f, "vehicle {i} must start strictly after its predecessor"),
            Self::SpeedAboveLimit(i) => write!(f, "vehicle {i} starts above the speed limit"),
            Self::TickOverflow => f.write_str("the tick index would exceed u64::MAX"),
        }
    }
}

impl std::error::Error for TrafficError {}

/// Read-only view of a ring. Vehicle IDs are insertion indices, not ranks by
/// current cell: they remain valid across wraparound and analytical jumps.
pub struct Road {
    cells: u16,
    limit: u8,
    storage: Storage,
}

enum Storage {
    Full { current: Box<[Vehicle]>, next: Box<[Vehicle]> },
    Compact(Compact),
}

impl Road {
    pub fn cells(&self) -> u16 {
        self.cells
    }

    pub fn speed_limit(&self) -> u8 {
        self.limit
    }

    pub fn vehicle_count(&self) -> usize {
        match &self.storage {
            Storage::Full { current, .. } => current.len(),
            Storage::Compact(state) => state.len(),
        }
    }

    /// Constant-time lookup, including on a ring in the wave tier.
    pub fn vehicle(&self, id: usize) -> Option<Vehicle> {
        match &self.storage {
            Storage::Full { current, .. } => current.get(id).copied(),
            Storage::Compact(state) => state.vehicle(id, self.cells),
        }
    }

    /// Iterate in permanent ID order, starting with vehicle zero.
    pub fn vehicles(&self) -> impl ExactSizeIterator<Item = Vehicle> + '_ {
        (0..self.vehicle_count()).map(|id| self.vehicle(id).expect("ID is within the ring"))
    }

    fn heap_bytes(&self) -> usize {
        match &self.storage {
            Storage::Full { current, next } => size_of_val(current.as_ref()) + size_of_val(next.as_ref()),
            Storage::Compact(state) => state.heap_bytes(),
        }
    }
}

/// A host-driven traffic clock. Rings never exchange state, so one ring can
/// advance through the entire requested interval before the next one runs.
pub struct Traffic {
    mode: Mode,
    roads: Vec<Road>,
    vehicle_count: u32,
    metrics: Metrics,
}

impl Traffic {
    pub fn new(mode: Mode) -> Self {
        Self { mode, roads: Vec::new(), vehicle_count: 0, metrics: Metrics::default() }
    }

    /// Insert a nonempty ring at the current tick and return its permanent index.
    /// Input cells must strictly increase. Speeds may exceed the initial gap,
    /// but not the limit. Total vehicle count is capped at u32::MAX.
    pub fn add_ring(&mut self, cells: u16, limit: u8, vehicles: &[Vehicle]) -> Result<usize, TrafficError> {
        if cells == 0 {
            return Err(TrafficError::ZeroLength);
        }
        if limit == 0 {
            return Err(TrafficError::ZeroLimit);
        }
        if vehicles.is_empty() {
            return Err(TrafficError::EmptyRing);
        }
        if vehicles.len() > usize::from(cells) {
            return Err(TrafficError::TooManyVehicles);
        }
        let count = self.vehicle_count.checked_add(vehicles.len() as u32).ok_or(TrafficError::TooManyVehicles)?;
        for (i, car) in vehicles.iter().enumerate() {
            if car.cell >= cells {
                return Err(TrafficError::CellOutOfBounds(i));
            }
            if i > 0 && car.cell <= vehicles[i - 1].cell {
                return Err(TrafficError::CellsNotIncreasing(i));
            }
            if car.speed > limit {
                return Err(TrafficError::SpeedAboveLimit(i));
            }
        }
        let storage = match self.mode {
            Mode::Full => Storage::Full { current: vehicles.into(), next: vehicles.into() },
            Mode::Compact | Mode::Tiered => Storage::Compact(Compact::new(vehicles)),
        };
        let id = self.roads.len();
        self.roads.push(Road { cells, limit, storage });
        self.vehicle_count = count;
        Ok(id)
    }

    pub fn roads(&self) -> &[Road] {
        &self.roads
    }

    pub fn vehicle_count(&self) -> u32 {
        self.vehicle_count
    }

    pub fn metrics(&self) -> Metrics {
        self.metrics
    }

    /// Persistent heap payload, including unused road capacity and scratch
    /// buffers. Excludes allocator bookkeeping, stack, inputs and process RSS.
    pub fn heap_bytes(&self) -> usize {
        self.roads.capacity() * size_of::<Road>() + self.roads.iter().map(Road::heap_bytes).sum::<usize>()
    }

    /// Advance exactly `ticks` fixed steps without allocating. Clock overflow
    /// is checked before mutating any road. No partially advanced states escape.
    pub fn advance(&mut self, ticks: u32) -> Result<(), TrafficError> {
        let end = self.metrics.ticks.checked_add(u64::from(ticks)).ok_or(TrafficError::TickOverflow)?;
        for road in &mut self.roads {
            match &mut road.storage {
                Storage::Full { current, next } => {
                    for _ in 0..ticks {
                        full_tick(current, next, road.cells, road.limit, &mut self.metrics);
                        swap(current, next);
                    }
                }
                Storage::Compact(state) => {
                    state.advance(road.cells, road.limit, ticks, self.mode == Mode::Tiered, &mut self.metrics);
                }
            }
        }
        // At most 2^32 - 1 vehicles, 2^64 - 1 ticks and 255 cells per move.
        self.metrics.ticks = end;
        self.metrics.vehicle_ticks += u128::from(self.vehicle_count) * u128::from(ticks);
        Ok(())
    }

    /// Reproducible state digest over fixed-width words in road and vehicle ID
    /// order. Ignores storage, work counters, scratch space and batch boundaries.
    pub fn checksum(&self) -> u64 {
        let mut hash = 0xcbf2_9ce4_8422_2325_u64;
        let mut mix = |word: u64| hash = (hash ^ word).wrapping_mul(0x0100_0000_01b3);
        mix(self.metrics.ticks);
        mix(self.roads.len() as u64);
        for road in &self.roads {
            mix(u64::from(road.cells));
            mix(u64::from(road.limit));
            mix(road.vehicle_count() as u64);
            for car in road.vehicles() {
                mix(u64::from(car.cell) | (u64::from(car.speed) << 16));
            }
        }
        hash
    }
}

// Independent reference kernel. Every read comes from the immutable snapshot.
// Use widened arithmetic even for a single vehicle (its own leader next lap).
fn full_tick(current: &[Vehicle], next: &mut [Vehicle], cells: u16, limit: u8, metrics: &mut Metrics) {
    let length = u32::from(cells);
    let mut distance = 0;
    let mut stopped = 0;
    for (i, car) in current.iter().enumerate() {
        let leader = current[(i + 1) % current.len()];
        let cell = u32::from(car.cell);
        let gap = (u32::from(leader.cell) + length - cell - 1) % length;
        let speed = (u32::from(car.speed) + 1).min(u32::from(limit)).min(gap);
        next[i] = Vehicle { cell: ((cell + speed) % length) as u16, speed: speed as u8 };
        distance += speed;
        stopped += u32::from(speed == 0);
    }
    metrics.record_tick(current.len(), distance, stopped);
}
