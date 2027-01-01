use crate::{Order, Pos, RANGE, SIZE, Scene, Unit, center, mix, path::Paths, word};

const CELL: i32 = 16;
const RADIUS: i32 = CELL / 2;
const STRIDE: usize = (SIZE / CELL) as usize + 2;
const CAP: usize = 3;
const CHASE_STOP: i32 = RANGE - 24;
const REGROUP_HASH_TAG: u64 = 0x7265_6772_6f75_7031;

#[derive(Clone, Copy, Default)]
struct Bucket {
    seen: usize,
    samples: [(usize, Pos); CAP],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Regroup {
    actor_gen: u32,
}

pub struct Movement {
    grid: Vec<Bucket>,
    regroups: Vec<Option<Regroup>>,
    active_regroups: usize,
}

// One empty border cell lets a query straddle either arena edge.
fn index(p: Pos, bias: i32) -> usize {
    ((p.y + bias) / CELL) as usize * STRIDE + ((p.x + bias) / CELL) as usize
}

impl Movement {
    pub fn new() -> Self {
        Self { grid: vec![Bucket::default(); STRIDE * STRIDE], regroups: Vec::new(), active_regroups: 0 }
    }

    pub(crate) fn begin_regroup(&mut self, scene: Scene, paths: &Paths, id: usize, units: &[Unit]) {
        let Some(unit) = units.get(id) else {
            return;
        };
        if !unit.alive() {
            return;
        }
        let side = units.len().div_ceil(2);
        let goal = formation(scene, unit, id % side);
        if !needs_regroup(paths, unit, goal) {
            return;
        }
        if self.regroups.len() < units.len() {
            self.regroups.resize(units.len(), None);
        }
        if self.regroups[id].replace(Regroup { actor_gen: unit.gen_id }).is_none() {
            self.active_regroups += 1;
        }
    }

    pub(crate) fn cancel_regroup(&mut self, id: usize) {
        if self.active_regroups == 0 {
            return;
        }
        if self.regroups.get_mut(id).and_then(Option::take).is_some() {
            self.active_regroups -= 1;
        }
    }

    pub(crate) fn prune_regroups(&mut self, units: &[Unit]) {
        if self.active_regroups == 0 {
            return;
        }
        for (id, slot) in self.regroups.iter_mut().enumerate() {
            let Some(regroup) = *slot else {
                continue;
            };
            let keep = units.get(id).is_some_and(|u| u.alive() && u.gen_id == regroup.actor_gen);
            if !keep {
                *slot = None;
                self.active_regroups -= 1;
            }
        }
    }

    pub(crate) fn active_regroups(&self) -> usize {
        self.active_regroups
    }

    pub(crate) fn hash_regroups(&self, mut hash: u64, units: &[Unit]) -> u64 {
        if self.active_regroups == 0 {
            return hash;
        }
        let mut mixed = false;
        for (id, slot) in self.regroups.iter().enumerate() {
            let Some(regroup) = *slot else {
                continue;
            };
            let Some(unit) = units.get(id) else {
                continue;
            };
            if !unit.alive() || unit.gen_id != regroup.actor_gen {
                continue;
            }
            if !mixed {
                hash = word(hash, REGROUP_HASH_TAG);
                mixed = true;
            }
            hash = word(hash, id as u64);
            hash = word(hash, u64::from(regroup.actor_gen));
        }
        hash
    }

    fn sync_regroup(&mut self, id: usize, unit: &Unit, has_order: bool) -> bool {
        if self.active_regroups == 0 {
            return false;
        }
        if has_order {
            self.cancel_regroup(id);
            return false;
        }
        let Some(regroup) = self.regroups.get(id).copied().flatten() else {
            return false;
        };
        if regroup.actor_gen == unit.gen_id {
            return true;
        }
        self.cancel_regroup(id);
        false
    }

    #[cfg(test)]
    pub(crate) fn is_regrouping(&self, id: usize, unit: &Unit) -> bool {
        self.active_regroups > 0
            && unit.alive()
            && self.regroups.get(id).copied().flatten().is_some_and(|r| r.actor_gen == unit.gen_id)
    }

    #[cfg(test)]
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
        for (id, unit) in units.iter_mut().enumerate() {
            if !unit.alive() {
                self.cancel_regroup(id);
                continue;
            }
            let p = unit.pos;
            let order = orders.get(id).copied().flatten();
            let regrouping = self.sync_regroup(id, unit, order.is_some());
            let (push, count) = self.separation(id, p);
            let mut finished_regroup = false;
            let next = match order {
                Some(Order::Move { goal, .. }) => step_ordered(paths, p, goal, push),
                Some(Order::Attack { last_seen, .. }) => {
                    let goal = chase_goal(p, last_seen);
                    step_ordered(paths, p, goal, push)
                }
                None if regrouping => {
                    let goal = formation(scene, unit, id % side);
                    let q = step_ordered(paths, p, goal, push);
                    finished_regroup = regroup_complete(paths, unit, q, goal, push);
                    q
                }
                None => {
                    let goal = formation(scene, unit, id % side);
                    let guide = paths.guide(unit);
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
            unit.pos = next;
            if finished_regroup {
                self.cancel_regroup(id);
            }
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

fn needs_regroup(paths: &Paths, unit: &Unit, goal: Pos) -> bool {
    !paths.on_home_side(unit.team, unit.sector, unit.pos)
        || if unit.team == 0 { unit.pos.x > goal.x } else { unit.pos.x < goal.x }
}

fn regroup_complete(paths: &Paths, unit: &Unit, next: Pos, goal: Pos, push: Pos) -> bool {
    // The idle path falls back to the opposing rally field when a
    // separation impulse cancels the final step. Do not hand it a
    // still-occupied slot, even when the unit has crossed the wall.
    next == goal && push == Pos::default() && paths.on_home_side(unit.team, unit.sector, next)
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

    #[test]
    fn regroup_handles_crowded_gap_exit_crowded_formation_and_generation_change() {
        let scene = Scene::Dense;
        let paths = Paths::new(scene);

        // Stand next to an occupied slot, then yield to normal flow when it clears.
        let mut units = std::array::from_fn::<_, 4, _>(|id| spawn(scene, id, 2, 0));
        units[0].pos = Pos::new(1060, 1024);
        units[1].pos = Pos::new(1002, 1024);
        units[2].pos = Pos::new(1900, 1900);
        units[3].pos = Pos::new(1920, 1900);
        let orders = [
            None,
            Some(Order::Move { actor_gen: 0, goal: Pos::new(1002, 1024) }),
            Some(Order::Move { actor_gen: 0, goal: Pos::new(1900, 1900) }),
            Some(Order::Move { actor_gen: 0, goal: Pos::new(1920, 1900) }),
        ];
        let mut movement = Movement::new();
        movement.begin_regroup(scene, &paths, 0, &units);
        assert!(movement.is_regrouping(0, &units[0]));
        for tick in 1..=80 {
            movement.step_with_orders(&mut units, &paths, scene, tick, &orders);
            if tick >= 40 {
                let pos = units[0].pos;
                assert!(paths.on_home_side(0, 0, pos));
                assert!((pos.x - 1002).abs() <= 1 && (pos.y - 1024).abs() <= 1);
            }
        }
        let mut clear = orders;
        clear[1] = Some(Order::Move { actor_gen: 0, goal: Pos::new(820, 1024) });
        for tick in 81..=120 {
            movement.step_with_orders(&mut units, &paths, scene, tick, &clear);
        }
        assert_eq!(units[0].pos, Pos::new(1002, 1024));
        assert_eq!(movement.active_regroups(), 0);

        // Crowded gap exit: unit 1 returns around solid wall y=1316 via gap row 81 (y=1296..1311)
        // while an ally stands directly at the home-side exit (1006, 1308) without overlapping (1000, 1316).
        let mut exit_units = std::array::from_fn::<_, 4, _>(|id| spawn(scene, id, 2, 0));
        exit_units[0].pos = Pos::new(1006, 1308);
        exit_units[1].pos = Pos::new(1060, 1316);
        exit_units[2].pos = Pos::new(1900, 1900);
        exit_units[3].pos = Pos::new(1920, 1900);
        let exit_orders = [
            Some(Order::Move { actor_gen: 0, goal: Pos::new(1006, 1308) }),
            None,
            Some(Order::Move { actor_gen: 0, goal: Pos::new(1900, 1900) }),
            Some(Order::Move { actor_gen: 0, goal: Pos::new(1920, 1900) }),
        ];
        let mut exit_move = Movement::new();
        exit_move.begin_regroup(scene, &paths, 1, &exit_units);
        assert!(exit_move.is_regrouping(1, &exit_units[1]));
        for tick in 1..=120 {
            exit_move.step_with_orders(&mut exit_units, &paths, scene, tick, &exit_orders);
        }
        assert_eq!(exit_units[1].pos, Pos::new(1000, 1316));
        assert!(!exit_move.is_regrouping(1, &exit_units[1]));
        assert_eq!(exit_move.active_regroups(), 0);

        // Generation mismatch clears regroup instead of carrying over to a respawned identity.
        exit_units[1].pos = Pos::new(1060, 1316);
        exit_move.begin_regroup(scene, &paths, 1, &exit_units);
        assert_eq!(exit_move.active_regroups(), 1);
        exit_units[1].gen_id = 1;
        exit_move.prune_regroups(&exit_units);
        assert!(!exit_move.is_regrouping(1, &exit_units[1]));
        assert_eq!(exit_move.active_regroups(), 0);
    }
}
