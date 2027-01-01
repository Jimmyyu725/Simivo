use crate::{Pos, SIZE, Scene, Unit, center};
use std::collections::VecDeque;

const CELL: i32 = 16;
const WIDTH: i32 = SIZE / CELL;
const CELLS: usize = (WIDTH * WIDTH) as usize;
const PERIOD: u64 = 30;
const UNSEEN: Pos = Pos { x: -1, y: -1 };

fn index(x: i32, y: i32) -> usize {
    (y * WIDTH + x) as usize
}

fn midpoint(x: i32, y: i32) -> Pos {
    Pos::new(x * CELL + CELL / 2, y * CELL + CELL / 2)
}

struct Sector {
    cx: i32,
    cy: i32,
    half: i32,
    reach: i32,
}

pub struct Paths {
    sectors: Vec<Sector>,
    walls: Vec<bool>,
    next: [Vec<Pos>; 2],
}

impl Paths {
    pub fn new(scene: Scene) -> Self {
        let (count, half, reach, band) = match scene {
            Scene::Dispersed => (16, WIDTH / 8, 4, 1),
            Scene::Dense => (1, WIDTH / 2, 36, 2),
        };
        let mut walls = vec![false; CELLS];
        let mut sectors = Vec::new();
        for id in 0..count {
            let hub = center(scene, id);
            let (cx, cy) = (hub.x / CELL, hub.y / CELL);
            sectors.push(Sector { cx, cy, half, reach });
            // Alternate solid and open stretches, with a gap straddling the hub.
            // Only the two central columns are solid, inside the spawn setback.
            for start in (band..half).step_by((4 * band) as usize) {
                for dy in start..start + 2 * band {
                    for y in [cy - 1 - dy, cy + dy] {
                        walls[index(cx - 1, y)] = true;
                        walls[index(cx, y)] = true;
                    }
                }
            }
        }
        let mut paths = Self { sectors, walls, next: std::array::from_fn(|_| vec![UNSEEN; CELLS]) };
        paths.refresh(0);
        paths
    }

    pub fn refresh(&mut self, tick: u64) -> usize {
        if !tick.is_multiple_of(PERIOD) {
            return 0;
        }
        // Shift the opposing rally lines between 24 and 40 px beyond the front.
        let depth = 1 + ((tick / PERIOD) % 2) as i32;
        let mut queue = VecDeque::new();
        for (team, field) in self.next.iter_mut().enumerate() {
            field.fill(UNSEEN);
            for &Sector { cx, cy, half, reach } in &self.sectors {
                let goal = if team == 0 { cx + depth } else { cx - 1 - depth };
                for y in cy - reach..cy + reach {
                    field[index(goal, y)] = midpoint(goal, y);
                    queue.push_back((goal, y));
                }
                // Reverse multi-source BFS. Cardinal parent links never cut a wall corner.
                while let Some((x, y)) = queue.pop_front() {
                    for (nx, ny) in [(x, y - 1), (x, y + 1), (x - 1, y), (x + 1, y)] {
                        if !(cx - half..cx + half).contains(&nx) || !(cy - half..cy + half).contains(&ny) {
                            continue;
                        }
                        let i = index(nx, ny);
                        if !self.walls[i] && field[i] == UNSEEN {
                            field[i] = midpoint(x, y);
                            queue.push_back((nx, ny));
                        }
                    }
                }
            }
        }
        self.sectors.len() * self.next.len()
    }

    pub fn blocked(&self, p: Pos) -> bool {
        !(0..SIZE).contains(&p.x) || !(0..SIZE).contains(&p.y) || self.walls[index(p.x / CELL, p.y / CELL)]
    }

    pub fn guide(&self, unit: &Unit) -> Pos {
        let p = unit.pos;
        self.next[usize::from(unit.team)][index(p.x / CELL, p.y / CELL)]
    }

    pub fn on_home_side(&self, team: u8, sector: u8, pos: Pos) -> bool {
        let Some(sector) = self.sectors.get(usize::from(sector)) else {
            return false;
        };
        let min_x = (sector.cx - sector.half) * CELL;
        let max_x = (sector.cx + sector.half) * CELL;
        let min_y = (sector.cy - sector.half) * CELL;
        let max_y = (sector.cy + sector.half) * CELL;
        let front_left = (sector.cx - 1) * CELL;
        let front_right = (sector.cx + 1) * CELL;
        (min_y..max_y).contains(&pos.y)
            && match team {
                0 => (min_x..front_left).contains(&pos.x),
                1 => (front_right..max_x).contains(&pos.x),
                _ => false,
            }
    }

    pub fn nearest_open(&self, goal: Pos) -> Pos {
        let clamped = Pos::new(goal.x.clamp(0, SIZE - 1), goal.y.clamp(0, SIZE - 1));
        if !self.blocked(clamped) {
            return clamped;
        }
        let gx = clamped.x / CELL;
        let gy = clamped.y / CELL;
        let mut best: Option<(i32, Pos)> = None;
        for r in 1..WIDTH {
            for dy in -r..=r {
                for dx in -r..=r {
                    if dx.abs() != r && dy.abs() != r {
                        continue;
                    }
                    let (nx, ny) = (gx + dx, gy + dy);
                    if !(0..WIDTH).contains(&nx) || !(0..WIDTH).contains(&ny) || self.walls[index(nx, ny)] {
                        continue;
                    }
                    let cand = Pos::new(
                        clamped.x.clamp(nx * CELL, nx * CELL + CELL - 1),
                        clamped.y.clamp(ny * CELL, ny * CELL + CELL - 1),
                    );
                    let d2 = clamped.d2(cand);
                    if best.is_none_or(|(b, _)| d2 < b) {
                        best = Some((d2, cand));
                    }
                }
            }
            if let Some((_, pos)) = best {
                return pos;
            }
        }
        clamped
    }

    pub fn ordered_detour(&self, p: Pos, goal: Pos, desired: Pos) -> Option<Pos> {
        let bx = desired.x.clamp(p.x - 3, p.x + 3).clamp(0, SIZE - 1);
        let by = desired.y.clamp(p.y - 3, p.y + 3).clamp(0, SIZE - 1);
        let x_hit = bx != p.x && self.blocked(Pos::new(bx, p.y));
        let y_hit = by != p.y && self.blocked(Pos::new(p.x, by));
        let diag_hit = bx != p.x && by != p.y && !x_hit && !y_hit && self.blocked(Pos::new(bx, by));
        if !x_hit && !y_hit && !diag_hit {
            return None;
        }
        let (cx, cy) = (p.x / CELL, p.y / CELL);
        let gx = goal.x / CELL;

        if x_hit {
            let nx = bx / CELL;
            let dx = (nx - cx).signum();
            if dx != 0 && (goal.x - p.x) * dx > 0 {
                let mut far = nx;
                while (0..WIDTH).contains(&(far + dx)) && self.walls[index(far + dx, cy)] {
                    far += dx;
                }
                if (nx.min(far)..=nx.max(far)).contains(&gx) {
                    return Some(Pos::new(p.x, goal.y));
                }
                if let Some(detour) = self.vertical_gap(p, goal, nx, far, dx) {
                    return Some(detour);
                }
            }
        }

        if y_hit {
            let ny = by / CELL;
            let dy = (ny - cy).signum();
            if dy != 0 && (goal.y - p.y) * dy > 0 {
                let mut left = cx;
                while left > 0 && self.walls[index(left - 1, ny)] {
                    left -= 1;
                }
                let mut right = cx;
                while right + 1 < WIDTH && self.walls[index(right + 1, ny)] {
                    right += 1;
                }
                if !(left..=right).contains(&gx) {
                    return Some(Pos::new(goal.x, p.y));
                }
                if let Some(detour) = self.horizontal_gap(p, goal, ny, left, right) {
                    return Some(detour);
                }
            }
        }

        if diag_hit {
            let nx = bx / CELL;
            let ny = by / CELL;
            let dx = (nx - cx).signum();
            let dy = (ny - cy).signum();
            if dx != 0 && dy != 0 && (goal.x - p.x) * dx > 0 && (goal.y - p.y) * dy > 0 {
                let mut far = nx;
                while (0..WIDTH).contains(&(far + dx)) && self.walls[index(far + dx, ny)] {
                    far += dx;
                }
                if (nx.min(far)..=nx.max(far)).contains(&gx) {
                    return Some(Pos::new(p.x, by));
                }
                let mut beyond = ny;
                while (0..WIDTH).contains(&(beyond + dy)) && self.walls[index(nx, beyond + dy)] {
                    beyond += dy;
                }
                let other = beyond + dy;
                if (0..WIDTH).contains(&other) && self.row_open(nx, far, dx, other) {
                    let gap_here = midpoint(cx, cy).y;
                    let gap_other = midpoint(cx, other).y;
                    let here_cost = (p.y - gap_here).abs() + (goal.y - gap_here).abs();
                    let other_cost = (p.y - gap_other).abs() + (goal.y - gap_other).abs();
                    if other_cost < here_cost {
                        return Some(Pos::new(p.x, by));
                    }
                }
                return Some(Pos::new(bx, p.y));
            }
        }
        None
    }

    fn row_open(&self, from_x: i32, to_x: i32, dx: i32, y: i32) -> bool {
        let mut x = from_x;
        loop {
            if self.walls[index(x, y)] {
                return false;
            }
            if x == to_x {
                return true;
            }
            x += dx;
        }
    }

    fn vertical_gap(&self, p: Pos, goal: Pos, nx: i32, far: i32, dx: i32) -> Option<Pos> {
        let (cx, cy) = (p.x / CELL, p.y / CELL);
        let mut up = None;
        for y in (0..cy).rev() {
            if self.walls[index(cx, y)] {
                break;
            }
            if self.row_open(nx, far, dx, y) {
                up = Some(midpoint(cx, y).y);
                break;
            }
        }
        let mut down = None;
        for y in cy + 1..WIDTH {
            if self.walls[index(cx, y)] {
                break;
            }
            if self.row_open(nx, far, dx, y) {
                down = Some(midpoint(cx, y).y);
                break;
            }
        }
        let chosen = match (up, down) {
            (Some(u), Some(d)) => {
                let cu = (p.y - u).abs() + (goal.y - u).abs();
                let cd = (p.y - d).abs() + (goal.y - d).abs();
                if cu <= cd { u } else { d }
            }
            (Some(u), None) => u,
            (None, Some(d)) => d,
            (None, None) => return None,
        };
        Some(Pos::new(p.x, chosen))
    }

    fn horizontal_gap(&self, p: Pos, goal: Pos, ny: i32, left: i32, right: i32) -> Option<Pos> {
        let (cx, cy) = (p.x / CELL, p.y / CELL);
        let l = (left > 0
            && !self.walls[index(left - 1, cy)]
            && !self.walls[index(left - 1, ny)]
            && (left..cx).all(|x| !self.walls[index(x, cy)]))
        .then(|| midpoint(left - 1, cy).x);
        let r = (right + 1 < WIDTH
            && !self.walls[index(right + 1, cy)]
            && !self.walls[index(right + 1, ny)]
            && (cx + 1..=right).all(|x| !self.walls[index(x, cy)]))
        .then(|| midpoint(right + 1, cy).x);
        let chosen = match (l, r) {
            (Some(lx), Some(rx)) => {
                let cl = (p.x - lx).abs() + (goal.x - lx).abs();
                let cr = (p.x - rx).abs() + (goal.x - rx).abs();
                if cl <= cr { lx } else { rx }
            }
            (Some(lx), None) => lx,
            (None, Some(rx)) => rx,
            (None, None) => return None,
        };
        Some(Pos::new(chosen, p.y))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spawn;

    #[test]
    fn dense_teams_round_both_ends_of_the_same_wall() {
        let paths = Paths::new(Scene::Dense);
        let c = center(Scene::Dense, 0);
        for team in [0, 1] {
            let dir = if team == 0 { 1 } else { -1 };
            for (row, exit) in [(40, 24), (88, 104)] {
                let mut u = Unit { team, pos: Pos::new(c.x - dir * 88, c.y + row), ..Unit::default() };
                assert!(paths.blocked(Pos::new(c.x, u.pos.y)));
                for _ in 0..100 {
                    let goal = paths.guide(&u);
                    u.pos.x += (goal.x - u.pos.x).clamp(-3, 3);
                    u.pos.y += (goal.y - u.pos.y).clamp(-3, 3);
                    assert!(!paths.blocked(u.pos));
                }
                assert_eq!(u.pos, Pos::new(c.x + dir * 24, c.y + exit));
            }
        }
    }

    #[test]
    fn refreshed_routes_stay_inside_each_sector() {
        let mut paths = Paths::new(Scene::Dispersed);
        assert_eq!(paths.refresh(1), 0);
        assert_eq!(paths.refresh(PERIOD), 32);
        for id in 0..32 {
            let mut u = spawn(Scene::Dispersed, id, 16, 0);
            let c = center(Scene::Dispersed, u.sector);
            assert!(!paths.blocked(c));
            for _ in 0..32 {
                u.pos = paths.guide(&u);
                assert!(!paths.blocked(u.pos));
                assert_eq!((u.pos.x / 512, u.pos.y / 512), (c.x / 512, c.y / 512));
            }
            assert_eq!(u.pos.x - c.x, if u.team == 0 { 40 } else { -40 });
        }
    }

    #[test]
    fn ordered_detour_routes_around_walls_and_snaps_blocked_goals() {
        let paths = Paths::new(Scene::Dense);
        let wall = Pos::new(1020, 1080);
        assert!(paths.blocked(wall));
        let open = paths.nearest_open(wall);
        assert!(!paths.blocked(open));
        assert_eq!(paths.nearest_open(open), open);
        assert!(!paths.blocked(paths.nearest_open(Pos::new(-50, SIZE + 50))));

        let step = |p: Pos, goal: Pos| {
            let desired = Pos::new(p.x + (goal.x - p.x).clamp(-3, 3), p.y + (goal.y - p.y).clamp(-3, 3));
            let target = paths.ordered_detour(p, goal, desired).unwrap_or(desired);
            let mut q = Pos::new(target.x.clamp(p.x - 3, p.x + 3).clamp(0, SIZE - 1), p.y);
            if paths.blocked(q) {
                q.x = p.x;
            }
            q.y = target.y.clamp(p.y - 3, p.y + 3).clamp(0, SIZE - 1);
            if paths.blocked(q) {
                q.y = p.y;
            }
            q
        };

        for (start, goal) in [
            (Pos::new(980, 1080), Pos::new(1080, 1080)),
            (Pos::new(1016, 1048), Pos::new(1016, 1128)),
            (Pos::new(1005, 1058), Pos::new(1040, 1100)),
        ] {
            let mut p = start;
            for _ in 0..150 {
                p = step(p, goal);
                assert!(!paths.blocked(p));
                if p == goal {
                    break;
                }
            }
            assert_eq!(p, goal);
        }
    }

    #[test]
    fn home_side_splits_both_teams_across_wall_and_sectors() {
        let dense = Paths::new(Scene::Dense);
        assert!(dense.on_home_side(0, 0, Pos::new(0, 0)));
        assert!(dense.on_home_side(0, 0, Pos::new(1007, 1024)));
        assert!(!dense.on_home_side(0, 0, Pos::new(1008, 1024)));
        assert!(!dense.on_home_side(0, 0, Pos::new(1039, 1024)));
        assert!(!dense.on_home_side(0, 0, Pos::new(1040, 1024)));
        assert!(dense.on_home_side(1, 0, Pos::new(1040, 1024)));
        assert!(dense.on_home_side(1, 0, Pos::new(SIZE - 1, SIZE - 1)));
        assert!(!dense.on_home_side(1, 0, Pos::new(1039, 1024)));
        assert!(!dense.on_home_side(1, 0, Pos::new(1008, 1024)));
        assert!(!dense.on_home_side(1, 0, Pos::new(1007, 1024)));

        let dispersed = Paths::new(Scene::Dispersed);
        assert!(dispersed.on_home_side(0, 0, Pos::new(239, 256)));
        assert!(!dispersed.on_home_side(0, 0, Pos::new(240, 256)));
        assert!(!dispersed.on_home_side(0, 0, Pos::new(700, 256)));
        assert!(!dispersed.on_home_side(0, 0, Pos::new(200, 600)));
        assert!(dispersed.on_home_side(1, 0, Pos::new(272, 256)));
        assert!(!dispersed.on_home_side(1, 0, Pos::new(271, 256)));
        assert!(!dispersed.on_home_side(1, 0, Pos::new(800, 256)));

        assert!(dispersed.on_home_side(0, 5, Pos::new(512, 512)));
        assert!(dispersed.on_home_side(0, 5, Pos::new(751, 768)));
        assert!(!dispersed.on_home_side(0, 5, Pos::new(511, 768)));
        assert!(!dispersed.on_home_side(0, 5, Pos::new(752, 768)));
        assert!(dispersed.on_home_side(1, 5, Pos::new(784, 768)));
        assert!(dispersed.on_home_side(1, 5, Pos::new(1023, 1023)));
        assert!(!dispersed.on_home_side(1, 5, Pos::new(783, 768)));
        assert!(!dispersed.on_home_side(1, 5, Pos::new(1024, 768)));
    }
}
