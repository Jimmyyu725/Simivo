//! Fixed-tick street traffic. Unit indices stay stable across selections and orders.

use crate::{MAP, XY};
use simivo::spatial::{Point, PointGrid};
use std::collections::VecDeque;

const BLOCK: f32 = 128.0;
const CENTER: f32 = MAP * 0.5;
const ROADS: usize = (MAP / BLOCK) as usize - 1;
const LANES: usize = 4 * ROADS;
const EXPRESS: f32 = 10.0;

#[derive(Clone, Copy)]
enum Motion {
    Driving,
    Queued,
    Returning,
    Ordered(XY),
}

pub struct Unit {
    pub pos: XY,
    pub selected: bool,
    road: XY,
    speed: f32,
    bay: XY,
    motion: Motion,
}

pub struct World {
    pub units: Vec<Unit>,
    pub jam: bool,
    pub ticks: u64,
    selection: Vec<u32>,
    queue: VecDeque<usize>,
}

impl World {
    pub fn new(count: usize) -> Self {
        // Four rotated banks of holding bays share the plaza without sharing a slot.
        let bank = count.div_ceil(4);
        let width = bank.div_ceil(4).isqrt().max(1);
        let depth = bank.div_ceil(width);
        let mut units = Vec::with_capacity(count);
        for id in 0..count {
            // Two directions on each horizontal and vertical street. Stagger the
            // phases, but keep the same speed and headway within each lane.
            let axis = id % 2;
            let sign = if id % 4 < 2 { 1.0 } else { -1.0 };
            let lane = id % LANES;
            let street = (lane * 7 + 3) % ROADS + 1;
            let population = (count - lane).div_ceil(LANES);
            let phase = ((lane * 37 + 13) % 101) as f32 / 101.0;
            let mut road = [0.0; 2];
            road[axis] = (id / LANES) as f32 * (MAP / population as f32) + phase * MAP;
            road[axis] %= MAP;
            road[1 - axis] = street as f32 * BLOCK + sign * 3.0;
            let speed = sign * (1.75 + (lane * 11 % 13) as f32 * 0.125);

            let slot = id / 4;
            let across = 24.0 * ((slot % width) as f32 + 0.5) / width as f32;
            let along = 96.0 * ((slot / width) as f32 + 0.5) / depth as f32;
            let mut bay = [CENTER; 2];
            bay[axis] += sign * across;
            bay[1 - axis] += if axis == 0 { sign * along } else { -sign * along };
            units.push(Unit { pos: road, selected: false, road, speed, bay, motion: Motion::Driving });
        }
        Self { units, jam: false, ticks: 0, selection: Vec::new(), queue: VecDeque::new() }
    }

    pub fn step(&mut self) {
        self.ticks += 1;
        // A single metered exit. A player order can take a vehicle out of line
        // without a linear removal from the middle of the FIFO.
        if self.jam && self.ticks.is_multiple_of(4) {
            while let Some(id) = self.queue.pop_front() {
                let unit = &mut self.units[id];
                if matches!(unit.motion, Motion::Queued) {
                    unit.motion = Motion::Returning;
                    break;
                }
            }
        }

        for (id, unit) in self.units.iter_mut().enumerate() {
            let axis = id % 2;
            let cross = 1 - axis;
            match unit.motion {
                Motion::Ordered(goal) => move_to(&mut unit.pos, goal),
                Motion::Queued => {}
                Motion::Returning => {
                    // Retrace the turn before resuming the original lane.
                    if approach(&mut unit.pos[cross], unit.road[cross], EXPRESS)
                        && approach(&mut unit.pos[axis], unit.road[axis], EXPRESS)
                    {
                        unit.motion = Motion::Driving;
                    }
                }
                Motion::Driving if self.jam => {
                    // Follow the current road to the central avenue, then slow
                    // on the final approach instead of stacking at a single point.
                    let remaining = (unit.bay[cross] - unit.pos[cross]).abs();
                    let speed = if remaining < 48.0 { 1.5 } else { EXPRESS };
                    if approach(&mut unit.pos[axis], unit.bay[axis], EXPRESS)
                        && approach(&mut unit.pos[cross], unit.bay[cross], speed)
                    {
                        unit.motion = Motion::Queued;
                        self.queue.push_back(id);
                    }
                }
                Motion::Driving => {
                    let next = (unit.pos[axis] + unit.speed).rem_euclid(MAP);
                    unit.pos[axis] = next.min(MAP.next_down());
                    unit.road = unit.pos;
                }
            }
        }
    }

    pub fn toggle_jam(&mut self) {
        self.jam = !self.jam;
        if !self.jam {
            self.queue.clear();
            for unit in &mut self.units {
                if !matches!(unit.motion, Motion::Ordered(_)) {
                    unit.motion = Motion::Returning;
                }
            }
        }
    }

    /// Submit a single precomputed formation slot. Keep previous orders
    /// when the player changes the selection.
    pub fn order_unit(&mut self, id: usize, goal: XY) -> bool {
        if let Some(unit) = self.units.get_mut(id)
            && goal.into_iter().all(|v| (0.0..MAP).contains(&v))
        {
            unit.motion = Motion::Ordered(goal);
            true
        } else {
            false
        }
    }

    /// Actual waiters (the FIFO can also contain cancelled entries).
    pub fn queued(&self) -> usize {
        self.units.iter().filter(|u| matches!(u.motion, Motion::Queued)).count()
    }

    /// Digest includes the in-flight orders and FIFO, not just the positions.
    pub fn state_hash(&self) -> u64 {
        let mix = |h: u64, v: u64| (h ^ v).wrapping_mul(0x100_0000_01b3);
        let xy = |p: XY| (u64::from(p[0].to_bits()) << 32) | u64::from(p[1].to_bits());
        let mut h = mix(self.ticks, u64::from(self.jam));
        for u in &self.units {
            h = mix(mix(h, xy(u.pos)), xy(u.road));
            h = match u.motion {
                Motion::Driving => mix(h, 0),
                Motion::Queued => mix(h, 1),
                Motion::Returning => mix(h, 2),
                Motion::Ordered(target) => mix(mix(h, 3), xy(target)),
            };
        }
        for &id in &self.queue {
            h = mix(h, id as u64);
        }
        h
    }

    pub fn selected(&self) -> usize {
        self.selection.len()
    }

    pub fn clear_selection(&mut self) {
        for id in self.selection.drain(..) {
            self.units[id as usize].selected = false;
        }
    }

    pub fn select(&mut self, a: XY, b: XY) {
        self.clear_selection();
        let lo = [a[0].min(b[0]), a[1].min(b[1])];
        let hi = [a[0].max(b[0]), a[1].max(b[1])];
        if lo.iter().any(|&x| x >= MAP) || hi.iter().any(|&x| x < 0.0) {
            return;
        }
        if lo.iter().all(|&x| x <= 0.0) && hi.iter().all(|&x| x >= MAP) {
            self.selection.extend(0..self.units.len() as u32);
        } else {
            // Build a fresh snapshot only on a box gesture. Enclose the clipped,
            // integer box in a disk, then check the original subpixel bounds.
            let points: Vec<_> = self.units.iter().map(|u| Point::new(u.pos[0] as i32, u.pos[1] as i32)).collect();
            let last = MAP as i32 - 1;
            let grid = PointGrid::new(Point::new(0, 0), Point::new(last, last), BLOCK as u32, &points)
                .expect("street positions must be inside the map");
            let min = lo.map(|x| (x as i32).max(0));
            let max = hi.map(|x| (x as i32).min(last));
            let center = Point::new((min[0] + max[0]) / 2, (min[1] + max[1]) / 2);
            let dx = max[0].abs_diff(center.x);
            let dy = max[1].abs_diff(center.y);
            grid.query_radius(center, (dx * dx + dy * dy).isqrt() + 1, &mut self.selection);
            self.selection.retain(|&id| {
                let [x, y] = self.units[id as usize].pos;
                lo[0] <= x && x <= hi[0] && lo[1] <= y && y <= hi[1]
            });
        }
        for &id in &self.selection {
            self.units[id as usize].selected = true;
        }
    }

    pub fn order(&mut self, to: XY) {
        let count = self.selected();
        if count == 0 || !to.iter().all(|x| x.is_finite()) {
            return;
        }
        // Shift the entire formation at an edge, never clamp individual slots.
        let cols = (count - 1).isqrt() + 1;
        let rows = count.div_ceil(cols);
        let gap = (192.0 / cols as f32).min(7.0);
        let half = [cols, rows].map(|n| (n - 1) as f32 * gap * 0.5);
        let x = to[0].clamp(half[0], MAP - 0.5 - half[0]);
        let y = to[1].clamp(half[1], MAP - 0.5 - half[1]);

        // Match nearby rows and columns to limit crossing paths. Sorting only
        // the selected IDs leaves both the draw order and queue indices intact.
        sort_axis(&mut self.selection, &self.units, 1);
        for (row, ids) in self.selection.chunks_mut(cols).enumerate() {
            sort_axis(ids, &self.units, 0);
            let left = x - (ids.len() - 1) as f32 * gap * 0.5;
            let top = y - half[1] + row as f32 * gap;
            for (col, &id) in ids.iter().enumerate() {
                self.units[id as usize].motion = Motion::Ordered([left + col as f32 * gap, top]);
            }
        }
    }
}

fn sort_axis(ids: &mut [u32], units: &[Unit], axis: usize) {
    ids.sort_unstable_by(|&a, &b| units[a as usize].pos[axis].total_cmp(&units[b as usize].pos[axis]).then(a.cmp(&b)));
}

fn approach(value: &mut f32, goal: f32, speed: f32) -> bool {
    let delta = goal - *value;
    if delta.abs() <= speed {
        *value = goal;
        true
    } else {
        *value += speed.copysign(delta);
        false
    }
}

fn move_to(pos: &mut XY, goal: XY) {
    let dx = goal[0] - pos[0];
    let dy = goal[1] - pos[1];
    let distance = (dx * dx + dy * dy).sqrt();
    if distance <= EXPRESS {
        *pos = goal;
    } else {
        pos[0] += dx * (EXPRESS / distance);
        pos[1] += dy * (EXPRESS / distance);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn traffic_queues_and_returns_to_the_roads() {
        let mut world = World::new(512);
        let start = world.units[0].pos;
        world.step();
        assert_ne!(world.units[0].pos[0], start[0]);
        assert_eq!(world.units[0].pos[1], start[1]);
        world.toggle_jam();
        for _ in 0..300 {
            world.step();
        }
        assert!(world.queue.len() > 384);
        assert!(world.queue.iter().all(|&id| world.units[id].pos.iter().all(|&x| (x - CENTER).abs() < 96.0)));
        world.toggle_jam();
        for _ in 0..240 {
            world.step();
        }
        assert!(world.queue.is_empty());
        assert!(world.units.iter().all(|u| u.pos == u.road && matches!(u.motion, Motion::Driving)));
    }

    #[test]
    fn reversed_box_filters_fractional_positions_after_motion() {
        let mut world = World::new(128);
        world.step();
        let [x, y] = world.units[0].pos;
        world.select([x + 0.25, y + 0.25], [x, y]);
        assert!(world.units[0].selected);
        world.select([x + 0.25, y + 0.25], [x + 0.01, y]);
        assert!(!world.units[0].selected);
    }

    #[test]
    fn corner_order_survives_deselection_and_jam_changes() {
        let mut world = World::new(97);
        world.toggle_jam();
        world.select([MAP; 2], [0.0; 2]);
        assert_eq!(world.selected(), 97);
        world.order([MAP, -10.0]);
        world.select([-2.0; 2], [-1.0; 2]);
        assert_eq!(world.selected(), 0);
        world.toggle_jam();
        for _ in 0..300 {
            world.step();
        }
        for (i, unit) in world.units.iter().enumerate() {
            assert!((MAP - 70.0..MAP).contains(&unit.pos[0]));
            assert!((0.0..70.0).contains(&unit.pos[1]));
            assert!(world.units[..i].iter().all(|other| other.pos != unit.pos));
        }
    }
}
