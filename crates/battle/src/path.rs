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
}
