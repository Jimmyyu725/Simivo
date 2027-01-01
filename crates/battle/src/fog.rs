use crate::{Pos, SIGHT, SIZE, Unit};

const CELL: i32 = 16;
const SIDE: usize = (SIZE / CELL) as usize;
const RADIUS: usize = (SIGHT / CELL) as usize;
const _: () = assert!(SIDE == u128::BITS as usize);

type Rows = [u128; SIDE];

pub struct Fog {
    rows: [Rows; 2],
}

fn cell(team: u8, p: Pos) -> Option<(usize, usize, u128)> {
    if team >= 2 || !(0..SIZE).contains(&p.x) || !(0..SIZE).contains(&p.y) {
        return None;
    }
    Some((usize::from(team), (p.y / CELL) as usize, 1_u128 << (p.x / CELL)))
}

impl Fog {
    pub fn new() -> Self {
        Self { rows: [[0; SIDE]; 2] }
    }

    pub fn update(&mut self, units: &[Unit], _tick: u64) -> usize {
        let mut sources = [[0_u128; SIDE]; 2];
        let mut alive = 0;
        for unit in units.iter().filter(|u| u.alive()) {
            let (team, y, bit) = cell(unit.team, unit.pos).expect("invalid live fog source");
            sources[team][y] |= bit;
            alive += 1;
        }

        for (rows, occupied) in self.rows.iter_mut().zip(&sources) {
            rows.fill(0);
            for (y, &bits) in occupied.iter().enumerate() {
                if bits != 0 {
                    reveal_row(rows, y, bits);
                }
            }
        }
        alive
    }

    pub fn visible(&self, team: u8, p: Pos) -> bool {
        cell(team, p).is_some_and(|(side, y, bit)| self.rows[side][y] & bit != 0)
    }

    pub fn digest(&self) -> u64 {
        self.rows
            .iter()
            .flatten()
            .flat_map(|row| row.to_le_bytes())
            .fold(0xcbf2_9ce4_8422_2325, |hash, byte| (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3))
    }
}

// From the disk rim to its center, the half-width only grows. Each shift
// expands all occupied cells in the row at once and clips at the map edges.
fn reveal_row(rows: &mut Rows, y: usize, mut bits: u128) {
    let mut dx = 0;
    for dy in (0..=RADIUS).rev() {
        while (dx + 1) * (dx + 1) + dy * dy <= RADIUS * RADIUS {
            bits |= (bits << 1) | (bits >> 1);
            dx += 1;
        }
        if y >= dy {
            rows[y - dy] |= bits;
        }
        if dy != 0 && y + dy < SIDE {
            rows[y + dy] |= bits;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::RANGE;

    fn source(team: u8, x: i32, y: i32) -> Unit {
        Unit { team, pos: Pos::new(x, y), hp: 100, ..Unit::default() }
    }

    #[test]
    fn team_masks_match_clipped_cell_disks() {
        let mut fog = Fog::new();
        let units = [source(0, 0, 0), source(0, 320, 0), source(1, SIZE - 1, SIZE - 1)];
        assert_eq!(fog.update(&units, 1), 3);
        for team in 0..2 {
            for y in (0..SIZE).step_by(CELL as usize) {
                for x in (0..SIZE).step_by(CELL as usize) {
                    let p = Pos::new(x, y);
                    let expected = units.iter().any(|u| {
                        let origin = Pos::new(u.pos.x / CELL * CELL, u.pos.y / CELL * CELL);
                        u.team == team && origin.d2(p) <= SIGHT * SIGHT
                    });
                    assert_eq!(fog.visible(team, p), expected, "team {team} at {p:?}");
                }
            }
        }
        assert!(!fog.visible(0, Pos::new(-1, 0)));
        assert!(!fog.visible(1, Pos::new(SIZE, SIZE - 1)));
    }

    #[test]
    fn counts_units_but_deduplicates_cells_and_forgets_lost_sight() {
        let mut fog = Fog::new();
        let empty = fog.digest();
        let a = source(0, 512, 512);
        let b = source(0, 527, 527);
        let enemy = source(1, 512, 512);
        assert_eq!(fog.update(&[a], 1), 1);
        let single = fog.digest();
        assert_ne!(single, empty);
        assert_eq!(fog.update(&[b, a], 2), 2);
        assert_eq!(fog.digest(), single);
        fog.update(&[a, enemy], 3);
        let both = fog.digest();
        fog.update(&[enemy, a], 4);
        assert_eq!(fog.digest(), both);
        assert_eq!(fog.update(&[Unit { hp: 0, ..a }, enemy], 5), 1);
        assert!(!fog.visible(0, a.pos));
        assert!(fog.visible(1, a.pos));
        assert_ne!(fog.digest(), single);
        assert_eq!(fog.update(&[], 6), 0);
        assert_eq!(fog.digest(), empty);
    }

    #[test]
    fn cell_rounding_never_hides_a_target_in_weapon_range() {
        let mut fog = Fog::new();
        let shooter = source(0, 1023, 1023);
        fog.update(&[shooter], 1);
        for dy in -RANGE..=RANGE {
            for dx in -RANGE..=RANGE {
                let p = Pos::new(shooter.pos.x + dx, shooter.pos.y + dy);
                if shooter.pos.d2(p) <= RANGE * RANGE {
                    assert!(fog.visible(shooter.team, p), "hidden target at {p:?}");
                }
            }
        }
    }
}
