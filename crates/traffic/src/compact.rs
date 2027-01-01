use super::{Metrics, Vehicle};
use std::mem::size_of_val;

#[derive(Clone, Copy)]
enum Tier {
    Active,
    Cruise,
    Wave { stopped: u32 },
}

// Three bytes per vehicle. Once certified, a ring never needs to materialize
// another snapshot: no external events can change its speed limit or membership.
pub(super) struct Compact {
    positions: Box<[u16]>,
    speeds: Box<[u8]>,
    tier: Tier,
    rotation: usize,
    shift: u32,
}

impl Compact {
    pub(super) fn new(vehicles: &[Vehicle]) -> Self {
        Self {
            positions: vehicles.iter().map(|car| car.cell).collect(),
            speeds: vehicles.iter().map(|car| car.speed).collect(),
            tier: Tier::Active,
            rotation: 0,
            shift: 0,
        }
    }

    pub(super) fn len(&self) -> usize {
        self.positions.len()
    }

    pub(super) fn heap_bytes(&self) -> usize {
        size_of_val(self.positions.as_ref()) + size_of_val(self.speeds.as_ref())
    }

    pub(super) fn vehicle(&self, id: usize, cells: u16) -> Option<Vehicle> {
        if id >= self.len() {
            return None;
        }
        let slot = (id + self.rotation) % self.len();
        let cell = (u32::from(self.positions[slot]) + self.shift) % u32::from(cells);
        Some(Vehicle { cell: cell as u16, speed: self.speeds[slot] })
    }

    pub(super) fn advance(&mut self, cells: u16, limit: u8, mut ticks: u32, tiered: bool, metrics: &mut Metrics) {
        while ticks > 0 && matches!(self.tier, Tier::Active) {
            self.step(cells, limit, tiered, metrics);
            ticks -= 1;
        }
        if ticks == 0 {
            return;
        }

        let length = u32::from(cells);
        let elapsed = ticks % length;
        let count = self.len() as u128;
        let work = count * u128::from(ticks);
        match self.tier {
            Tier::Active => unreachable!("active rings advance one tick at a time"),
            Tier::Cruise => {
                self.shift = (self.shift + elapsed * u32::from(limit)) % length;
                metrics.cruise_jumps += 1;
                metrics.cruise_vehicle_ticks += work;
                metrics.distance_cells += work * u128::from(limit);
            }
            Tier::Wave { stopped } => {
                // After k ticks, ID i has the speed and position of ID i+k,
                // minus k cells from that position. Reduce before adding.
                self.rotation = (self.rotation + (ticks % self.len() as u32) as usize) % self.len();
                self.shift = (self.shift + length - elapsed) % length;
                metrics.wave_jumps += 1;
                metrics.wave_vehicle_ticks += work;
                metrics.distance_cells += (u128::from(cells) - count) * u128::from(ticks);
                metrics.stopped_vehicle_ticks += u128::from(stopped) * u128::from(ticks);
            }
        }
    }

    fn step(&mut self, cells: u16, limit: u8, tiered: bool, metrics: &mut Metrics) {
        // The leader is always the next unmodified slot, except for the last
        // vehicle, which needs the saved *old* first position. No second pass.
        let first = self.positions[0];
        let mut distance = 0;
        let mut stopped = 0;
        let mut previous = u16::from(u8::MAX);
        let mut smooth = true;
        for (i, speed) in self.speeds.iter_mut().enumerate() {
            let cell = self.positions[i];
            let leader = self.positions.get(i + 1).copied().unwrap_or(first);
            let remaining = cells - cell;
            let gap = if leader > cell { leader - cell - 1 } else { remaining - 1 + leader };
            let moved = u16::from(speed.saturating_add(1).min(limit)).min(gap);
            self.positions[i] = if moved < remaining { cell + moved } else { moved - remaining };
            *speed = moved as u8;
            distance += u32::from(moved);
            stopped += u32::from(moved == 0);
            smooth &= moved <= previous + 1;
            previous = moved;
        }
        metrics.record_tick(self.len(), distance, stopped);
        if !tiered {
            return;
        }

        // Every speed is bounded by both the limit and its old gap. Equality
        // of sums implies equality at *every* vehicle, not just on average.
        let count = self.len() as u32;
        if distance == count * u32::from(limit) {
            // Equal translation leaves all gaps unchanged and >= limit.
            self.tier = Tier::Cruise;
        } else if distance == u32::from(cells) - count && smooth && u16::from(self.speeds[0]) <= previous + 1 {
            // Each car moved by its entire old gap, so new gap[i] = speed[i+1].
            // With cyclic rises <= 1, the next acceleration can fill that gap
            // again. Induction rotates the speed pattern (including every stop)
            // and moves each car to one cell behind its leader's old position.
            self.tier = Tier::Wave { stopped };
        }
    }
}
