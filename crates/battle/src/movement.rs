use crate::{Order, Pos, RANGE, SIZE, Scene, Unit, center, mix, path::Paths};

const CELL: i32 = 16;
const RADIUS: i32 = CELL / 2;
const STRIDE: usize = (SIZE / CELL) as usize + 2;
const CAP: usize = 3;
const CHASE_STOP: i32 = RANGE - 24;

#[derive(Clone, Copy, Default)]
struct Bucket {
    seen: usize,
    samples: [(usize, Pos); CAP],
}

pub struct Movement {
    grid: Vec<Bucket>,
}

// One empty border cell lets a query straddle either arena edge.
fn index(p: Pos, bias: i32) -> usize {
    ((p.y + bias) / CELL) as usize * STRIDE + ((p.x + bias) / CELL) as usize
}

impl Movement {
    pub fn new() -> Self {
        Self { grid: vec![Bucket::default(); STRIDE * STRIDE] }
    }

    pub fn step(&mut self, units: &mut [Unit], paths: &Paths, scene: Scene, tick: u64) -> (usize, usize, usize) {
        self.step_with_orders(units, paths, scene, tick, &[])
    }

    pub(crate) fn step_with_orders(
        &mut self,
        units: &mut [Unit],
        paths: &Paths,
        scene: Scene,
        tick: u64,
        orders: &[Option<Order>],
    ) -> (usize, usize, usize) {
        // Snapshot positions, not references into the array we are about to update.
        // Deterministic reservoir sampling rotates representatives in crowded cells.
        self.grid.fill(Bucket::default());
        let salt = mix(tick as u32);
        for (id, unit) in units.iter().enumerate() {
            if !unit.alive() {
                continue;
            }
            let bucket = &mut self.grid[index(unit.pos, CELL)];
            bucket.seen += 1;
            let slot = if bucket.seen <= CAP { bucket.seen - 1 } else { mix(salt ^ id as u32) as usize % bucket.seen };
            if slot < CAP {
                bucket.samples[slot] = (id, unit.pos);
            }
        }

        let side = units.len().div_ceil(2);
        let (mut formed, mut evaluated, mut moved) = (0, 0, 0);
        for id in 0..units.len() {
            if !units[id].alive() {
                continue;
            }
            let p = units[id].pos;
            let (push, count) = self.separation(id, p);
            let next = match orders.get(id).copied().flatten() {
                Some(Order::Move { goal, .. }) => step_ordered(paths, p, goal, push),
                Some(Order::Attack { target, .. }) => {
                    let goal = units.get(target).filter(|v| v.alive()).map_or(p, |v| chase_goal(p, v.pos));
                    step_ordered(paths, p, goal, push)
                }
                None => {
                    let goal = formation(scene, &units[id], id % side);
                    let guide = paths.guide(&units[id]);
                    let desired = Pos::new(steer(p.x, goal.x, guide.x, push.x), steer(p.y, goal.y, guide.y, push.y));
                    let mut q = slide(paths, p, desired);
                    if q != desired || (q == p && goal != p) {
                        // Follow the wall in the flow direction, not back toward the blocked slot.
                        let detour = slide(paths, p, guide);
                        if detour != p {
                            q = detour;
                        }
                    }
                    q
                }
            };
            units[id].pos = next;
            formed += 1;
            evaluated += count;
            moved += usize::from(next != p);
        }
        (formed, evaluated, moved)
    }

    fn separation(&self, id: usize, p: Pos) -> (Pos, usize) {
        // A radius of half a cell overlaps at most two rows and two columns.
        let i = index(p, RADIUS);
        let mut nearest = RADIUS * RADIUS;
        let mut push = Pos::default();
        let mut count = 0;
        for cell in [i, i + 1, i + STRIDE, i + STRIDE + 1] {
            let bucket = &self.grid[cell];
            for &(other, q) in &bucket.samples[..bucket.seen.min(CAP)] {
                if id == other {
                    continue;
                }
                count += 1;
                let d = p.d2(q);
                if d < nearest {
                    nearest = d;
                    push = if d == 0 {
                        // Opposite impulses even when the pair has no geometric normal.
                        let sign = if id < other { -1 } else { 1 };
                        let bits = mix((id ^ other) as u32);
                        Pos::new(if bits & 1 == 0 { sign } else { -sign }, if bits & 2 == 0 { sign } else { -sign })
                    } else {
                        Pos::new((p.x - q.x).signum(), (p.y - q.y).signum())
                    };
                }
            }
        }
        (push, count)
    }
}

fn formation(scene: Scene, unit: &Unit, local: usize) -> Pos {
    let hub = center(scene, unit.sector);
    // Interleave files across the front, mirroring the same ranks for both teams.
    let (slot, rows) = match scene {
        Scene::Dispersed => (local / 16, 61),
        Scene::Dense => (local, 257),
    };
    let file = (slot * 73 + rows / 2) % rows;
    let depth = 22 + 2 * (slot % 16) as i32;
    Pos::new(hub.x + if unit.team == 0 { -depth } else { depth }, hub.y + 4 * (file as i32 - (rows / 2) as i32))
}

fn steer(p: i32, goal: i32, guide: i32, push: i32) -> i32 {
    let delta = goal - p;
    let advance = if delta.abs() > 2 { 2 * delta.signum() + (guide - p).signum() } else { delta };
    p + (advance + push).clamp(-3, 3)
}

fn chase_goal(p: Pos, target: Pos) -> Pos {
    if p.d2(target) <= CHASE_STOP * CHASE_STOP { p } else { target }
}

fn step_ordered(paths: &Paths, p: Pos, goal: Pos, push: Pos) -> Pos {
    let desired = Pos::new(steer(p.x, goal.x, goal.x, push.x), steer(p.y, goal.y, goal.y, push.y));
    if let Some(waypoint) = paths.ordered_detour(p, goal, desired) {
        let detour = slide(paths, p, waypoint);
        if detour != p {
            return detour;
        }
    }
    slide(paths, p, desired)
}

fn slide(paths: &Paths, p: Pos, target: Pos) -> Pos {
    // Resolve each axis separately. A step is shorter than one terrain cell.
    let bound = |v: i32, from: i32| v.clamp(from - 3, from + 3).clamp(0, SIZE - 1);
    let mut q = Pos::new(bound(target.x, p.x), p.y);
    if paths.blocked(q) {
        q.x = p.x;
    }
    q.y = bound(target.y, p.y);
    if paths.blocked(q) {
        q.y = p.y;
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spawn;

    #[test]
    fn live_neighbor_changes_motion_and_dead_slot_is_ignored() {
        let scene = Scene::Dense;
        let mut paths = Paths::new(scene);
        paths.refresh(1);
        let mut units = [spawn(scene, 0, 1, 1), spawn(scene, 1, 1, 1)];
        let hub = center(scene, 0);
        units[0].pos = Pos::new(hub.x + 8, hub.y + 1);
        units[1].pos = Pos::new(hub.x + 8, hub.y);
        let mut alone = units;
        alone[1].hp = 0;
        let mut movement = Movement::new();
        assert_eq!(movement.step(&mut units, &paths, scene, 1), (2, 2, 2));
        assert_eq!(movement.step(&mut alone, &paths, scene, 1), (1, 0, 1));
        assert_eq!(units[0].pos.y, hub.y + 1);
        assert_eq!(alone[0].pos.y, hub.y);
        assert_eq!(alone[1].pos, Pos::new(hub.x + 8, hub.y));
    }

    #[test]
    fn dense_stack_has_bounded_work_and_keeps_moving() {
        let scene = Scene::Dense;
        let mut paths = Paths::new(scene);
        let mut movement = Movement::new();
        let mut units: [Unit; 128] = std::array::from_fn(|id| spawn(scene, id, 64, 1));
        for unit in &mut units {
            unit.pos = center(scene, 0);
        }
        for tick in 1..=32 {
            paths.refresh(tick);
            let before = units;
            let (formed, evaluated, moved) = movement.step(&mut units, &paths, scene, tick);
            assert_eq!(formed, units.len());
            assert!(evaluated <= 4 * CAP * formed);
            assert!(moved > 0);
            for (a, b) in before.iter().zip(&units) {
                assert!(!paths.blocked(b.pos));
                assert!((b.pos.x - a.pos.x).abs() <= 3);
                assert!((b.pos.y - a.pos.y).abs() <= 3);
            }
        }
    }
}
