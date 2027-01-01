use crate::{Order, Pos, RANGE, SIZE, Unit, fog::Fog, mix};

const CELL: usize = 16;
const WIDTH: usize = SIZE as usize / CELL;
const REACH: usize = (RANGE as usize).div_ceil(CELL);
const RANGE2: i32 = RANGE * RANGE;
const AIM_STEP: i32 = 8;
const _: () = assert!(WIDTH == u128::BITS as usize);

#[derive(Default)]
struct Bucket {
    ids: Vec<usize>,
    pixels: [u16; CELL],
    distinct: usize,
}

impl Bucket {
    fn insert(&mut self, id: usize, p: Pos) {
        let row = &mut self.pixels[p.y as usize % CELL];
        let bit = 1_u16 << (p.x as usize % CELL);
        let end = self.ids.len();
        self.ids.push(id);
        // Keep one representative of every position in the prefix, even in a pile-up.
        if *row & bit == 0 {
            *row |= bit;
            self.ids.swap(self.distinct, end);
            self.distinct += 1;
        }
    }

    fn pick(&self, units: &[Unit], p: Pos, salt: usize) -> Option<usize> {
        // Spread fire across slots. On a range boundary search every distinct pixel.
        let id = self.ids[salt % self.ids.len()];
        if p.d2(units[id].pos) <= RANGE2 {
            return Some(id);
        }
        self.ids[..self.distinct].iter().copied().find(|&i| p.d2(units[i].pos) <= RANGE2)
    }
}

pub struct Targeting {
    // Indexed by observing team. A set bit means at least one visible live enemy.
    rows: [[u128; WIDTH]; 2],
    buckets: Vec<Bucket>,
}

impl Targeting {
    pub fn new() -> Self {
        Self { rows: [[0; WIDTH]; 2], buckets: (0..2 * WIDTH * WIDTH).map(|_| Bucket::default()).collect() }
    }

    fn index(&mut self, units: &[Unit], fog: &Fog) {
        self.rows.fill([0; WIDTH]);
        for (id, u) in units.iter().enumerate() {
            let observer = 1 - u.team;
            if !u.alive() || !fog.visible(observer, u.pos) {
                continue;
            }
            let team = observer as usize;
            let x = u.pos.x as usize / CELL;
            let y = u.pos.y as usize / CELL;
            let row = &mut self.rows[team][y];
            let bucket = &mut self.buckets[(team * WIDTH + y) * WIDTH + x];
            // Lazily reset only occupied cells and reuse their allocation.
            if *row & (1_u128 << x) == 0 {
                *row |= 1_u128 << x;
                bucket.ids.clear();
                bucket.pixels.fill(0);
                bucket.distinct = 0;
            }
            bucket.insert(id, u.pos);
        }
    }

    fn acquire(&self, units: &[Unit], team: usize, p: Pos, salt: usize) -> Option<usize> {
        let cx = p.x as usize / CELL;
        let cy = p.y as usize / CELL;
        let columns = (u128::MAX << cx.saturating_sub(REACH)) & (u128::MAX >> (WIDTH - 1 - cx).saturating_sub(REACH));
        let rows = std::iter::once(cy).chain((1..=REACH).flat_map(|dy| [cy.wrapping_sub(dy), cy + dy]));
        for y in rows.filter(|&y| y < WIDTH) {
            let mut bits = self.rows[team][y] & columns;
            while bits != 0 {
                // Prefer the forward direction, then check behind the shooter.
                let right = bits & (u128::MAX << cx);
                let left = bits & (u128::MAX >> (WIDTH - 1 - cx));
                let x = if left == 0 || (team == 0 && right != 0) {
                    right.trailing_zeros() as usize
                } else {
                    WIDTH - 1 - left.leading_zeros() as usize
                };
                bits &= !(1_u128 << x);
                let left = (x * CELL) as i32;
                let top = (y * CELL) as i32;
                let nearest = Pos::new(p.x.clamp(left, left + CELL as i32 - 1), p.y.clamp(top, top + CELL as i32 - 1));
                if p.d2(nearest) <= RANGE2 {
                    let bucket = &self.buckets[(team * WIDTH + y) * WIDTH + x];
                    if let Some(id) = bucket.pick(units, p, salt) {
                        return Some(id);
                    }
                }
            }
        }
        None
    }

    #[cfg(test)]
    pub fn step(&mut self, units: &mut [Unit], fog: &Fog, tick: u64) -> (usize, usize, [usize; 2]) {
        self.step_with_orders(units, fog, tick, &[])
    }

    pub(crate) fn step_with_orders(
        &mut self,
        units: &mut [Unit],
        fog: &Fog,
        tick: u64,
        orders: &[Option<Order>],
    ) -> (usize, usize, [usize; 2]) {
        self.index(units, fog);
        let mut evaluated = 0;
        let mut aims = 0;
        let mut engaged = [0; 2];
        for id in 0..units.len() {
            let u = &units[id];
            if !u.alive() {
                units[id].target = None;
                continue;
            }
            evaluated += 1;
            let team = u.team as usize;
            let target = match orders.get(id).copied().flatten() {
                Some(Order::Attack { target: i, .. }) => units
                    .get(i)
                    .is_some_and(|v| {
                        v.alive() && v.team != u.team && u.pos.d2(v.pos) <= RANGE2 && fog.visible(u.team, v.pos)
                    })
                    .then_some(i),
                _ => u
                    .target
                    .filter(|&i| {
                        units.get(i).is_some_and(|v| {
                            v.alive() && v.team != u.team && u.pos.d2(v.pos) <= RANGE2 && fog.visible(u.team, v.pos)
                        })
                    })
                    .or_else(|| self.acquire(units, team, u.pos, mix(id as u32 ^ tick as u32) as usize)),
            };
            let goal = if let Some(i) = target {
                engaged[team] += 1;
                units[i].pos
            } else {
                u.pos
            };
            let u = &mut units[id];
            u.target = target;
            u.aim.x += (goal.x - u.aim.x).clamp(-AIM_STEP, AIM_STEP);
            u.aim.y += (goal.y - u.aim.y).clamp(-AIM_STEP, AIM_STEP);
            aims += 1;
        }
        (evaluated, aims, engaged)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit(team: u8, x: i32, y: i32) -> Unit {
        let pos = Pos::new(x, y);
        Unit { team, pos, aim: pos, hp: 100, ..Unit::default() }
    }

    #[test]
    fn keeps_visible_lock_and_counts_each_attacker_once() {
        let mut units = [unit(0, 0, 0), unit(1, 1, 0), unit(1, RANGE, 0)];
        units[0].target = Some(2);
        let mut fog = Fog::new();
        fog.update(&units, 1);
        let mut targeting = Targeting::new();
        assert_eq!(targeting.step(&mut units, &fog, 1), (3, 3, [1, 2]));
        assert_eq!(units[0].target, Some(2));
        assert_eq!(units[0].aim, Pos::new(AIM_STEP, 0));

        units[2].hp = 0;
        fog.update(&units, 2);
        assert_eq!(targeting.step(&mut units, &fog, 2), (2, 2, [1, 1]));
        assert_eq!(units[0].target, Some(1));
        assert_eq!(units[2].target, None);
        fog.update(&[], 3);
        assert_eq!(targeting.step(&mut units, &fog, 3), (2, 2, [0, 0]));
        assert!(units.iter().all(|u| u.target.is_none()));
    }

    #[test]
    fn finds_the_only_in_range_pixel_in_a_crowded_boundary_cell() {
        let edge = SIZE - 1;
        let mut units = vec![unit(0, edge, edge)];
        units.extend([unit(1, edge - RANGE, edge - 1); 512]);
        units.push(unit(1, edge - RANGE, edge));
        let mut fog = Fog::new();
        fog.update(&units, 1);
        let mut targeting = Targeting::new();
        assert_eq!(targeting.step(&mut units, &fog, 1), (514, 514, [1, 1]));
        assert_eq!(units[0].target, Some(513));
        units[513].pos.y -= 1;
        fog.update(&units, 2);
        assert_eq!(targeting.step(&mut units, &fog, 2), (514, 514, [0, 0]));
    }

    #[test]
    fn attack_order_overrides_prior_lock_and_clears_out_of_range_target() {
        let mut units = [unit(0, 0, 0), unit(1, 20, 0), unit(1, 100, 0), unit(1, RANGE + 50, 0)];
        units[0].target = Some(1);
        let mut fog = Fog::new();
        fog.update(&units, 1);
        let mut targeting = Targeting::new();
        let orders =
            [Some(Order::Attack { actor_gen: 0, target: 2, target_gen: 0, last_seen: units[2].pos }), None, None, None];
        assert_eq!(targeting.step_with_orders(&mut units, &fog, 1, &orders), (4, 4, [1, 2]));
        assert_eq!(units[0].target, Some(2));

        let far =
            [Some(Order::Attack { actor_gen: 0, target: 3, target_gen: 0, last_seen: units[3].pos }), None, None, None];
        assert_eq!(targeting.step_with_orders(&mut units, &fog, 2, &far), (4, 4, [0, 2]));
        assert_eq!(units[0].target, None);
    }
}
