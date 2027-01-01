use crate::{Pos, RANGE, Unit, mix, pair, word};

const AIM_RADIUS: i32 = 12;
const SPEED: i32 = 18;
const MAX_FLIGHT: u64 = 16;
const DAMAGE: i32 = 25;

struct Projectile {
    pos: Pos,
    target: usize,
    gen_id: u32,
    team: u8,
    fired_at: u64,
}

#[derive(Default)]
pub struct Weapons {
    projectiles: Vec<Projectile>,
    hits: Vec<(Pos, u8)>,
}

impl Weapons {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn projectiles(&self) -> impl Iterator<Item = (Pos, u8)> {
        self.projectiles.iter().map(|shot| (shot.pos, shot.team))
    }

    pub fn hits(&self) -> impl Iterator<Item = (Pos, u8)> {
        self.hits.iter().copied()
    }

    pub fn step(&mut self, units: &mut [Unit], tick: u64, damage: &mut [i32]) -> (usize, usize, usize, usize) {
        debug_assert_eq!(damage.len(), units.len());
        self.hits.clear();
        let flights = self.projectiles.len();
        let mut hits = 0;
        // Advance only previous volleys. The roster resolves all hits together.
        let hit_events = &mut self.hits;
        self.projectiles.retain_mut(|shot| {
            let Some(target) = units.get(shot.target) else {
                return false;
            };
            if !target.alive()
                || target.gen_id != shot.gen_id
                || target.team == shot.team
                || tick.saturating_sub(shot.fired_at) > MAX_FLIGHT
            {
                return false;
            }
            if tick <= shot.fired_at {
                return true;
            }

            let d2 = shot.pos.d2(target.pos);
            if d2 <= SPEED * SPEED {
                damage[shot.target] += DAMAGE;
                hit_events.push((target.pos, shot.team));
                hits += 1;
                return false;
            }
            // Round distance up so the integer homing step never exceeds SPEED.
            let distance = (d2 - 1).isqrt() + 1;
            shot.pos.x += (target.pos.x - shot.pos.x) * SPEED / distance;
            shot.pos.y += (target.pos.y - shot.pos.y) * SPEED / distance;
            true
        });

        let mut cooling = 0;
        let mut shots = 0;
        for id in 0..units.len() {
            if !units[id].alive() {
                continue;
            }
            cooling += 1;
            units[id].cooldown = units[id].cooldown.saturating_sub(1);
            let shooter = &units[id];
            if shooter.cooldown != 0 {
                continue;
            }
            let Some(slot) = shooter.target else {
                continue;
            };
            let Some(target) = units.get(slot) else {
                continue;
            };
            if !target.alive()
                || target.team == shooter.team
                || shooter.pos.d2(target.pos) > RANGE * RANGE
                || shooter.aim.d2(target.pos) > AIM_RADIUS * AIM_RADIUS
            {
                continue;
            }
            self.projectiles.push(Projectile {
                pos: shooter.pos,
                target: slot,
                gen_id: target.gen_id,
                team: shooter.team,
                fired_at: tick,
            });
            units[id].cooldown = 14 + (mix(id as u32 ^ shooter.gen_id) % 3) as u16;
            shots += 1;
        }
        (cooling, shots, flights, hits)
    }

    pub fn digest(&self) -> u64 {
        let mut hash = self.projectiles.len() as u64;
        for shot in &self.projectiles {
            hash = word(hash, pair(shot.pos));
            hash = word(hash, shot.target as u64);
            hash = word(hash, u64::from(shot.gen_id) << 8 | u64::from(shot.team));
            hash = word(hash, shot.fired_at);
        }
        hash
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn duel(distance: i32) -> [Unit; 2] {
        let target = Unit { pos: Pos::new(distance, 0), team: 1, hp: 100, ..Unit::default() };
        let shooter = Unit { aim: target.pos, target: Some(1), hp: 100, ..Unit::default() };
        [shooter, target]
    }

    #[test]
    fn range_aim_and_reload_gate_each_launch() {
        let mut weapons = Weapons::new();
        let mut units = duel(RANGE + 1);
        assert_eq!(weapons.step(&mut units, 1, &mut [0; 2]).1, 0);
        units[1].pos.x = RANGE;
        units[0].aim.y = 12;
        assert_eq!(weapons.step(&mut units, 2, &mut [0; 2]).1, 0);
        units[0].aim.x = RANGE;
        assert_eq!(weapons.step(&mut units, 3, &mut [0; 2]).1, 1);
        let reload = u64::from(units[0].cooldown);
        assert!((14..=16).contains(&reload));
        for tick in 4..3 + reload {
            assert_eq!(weapons.step(&mut units, tick, &mut [0; 2]).1, 0);
        }
        assert_eq!(weapons.step(&mut units, 3 + reload, &mut [0; 2]).1, 1);
    }

    #[test]
    fn flight_tracks_a_retreating_target() {
        let mut weapons = Weapons::new();
        let mut units = duel(2 * SPEED);
        let mut damage = [0; 2];
        assert_eq!(weapons.step(&mut units, 1, &mut damage), (2, 1, 0, 0));
        let launch = weapons.digest();
        units[1].pos.x += 1;
        assert_eq!(weapons.step(&mut units, 2, &mut damage), (2, 0, 1, 0));
        assert_ne!(weapons.digest(), launch);
        assert_eq!(weapons.step(&mut units, 3, &mut damage), (2, 0, 1, 0));
        assert_eq!(damage, [0, 0]);
        assert_eq!(weapons.step(&mut units, 4, &mut damage), (2, 0, 1, 1));
        assert_eq!(damage, [0, 25]);
        assert_eq!(weapons.digest(), Weapons::new().digest());
    }

    #[test]
    fn close_volley_buffers_four_hits_without_mutating_hp() {
        let mut weapons = Weapons::new();
        let [a, b] = duel(1);
        let mut units = [a, b, a, a, a];
        let mut damage = [0; 5];
        assert_eq!(weapons.step(&mut units, 1, &mut damage), (5, 4, 0, 0));
        assert_eq!(damage, [0; 5]);
        assert_eq!(weapons.step(&mut units, 2, &mut damage), (5, 0, 4, 4));
        assert_eq!(damage, [0, 100, 0, 0, 0]);
        assert_eq!(units[1].hp, 100);
        assert_eq!(weapons.step(&mut units, 3, &mut [0; 5]), (5, 0, 0, 0));
    }

    #[test]
    fn dead_replaced_friendly_and_expired_targets_take_no_damage() {
        for (hp, gen_id, team, tick) in [(0, 0, 1, 2), (100, 1, 1, 2), (100, 0, 0, 2), (100, 0, 1, MAX_FLIGHT + 2)] {
            let mut weapons = Weapons::new();
            let mut units = duel(1);
            let mut damage = [0; 2];
            assert_eq!(weapons.step(&mut units, 1, &mut damage).1, 1);
            units[1].hp = hp;
            units[1].gen_id = gen_id;
            units[1].team = team;
            assert_eq!(weapons.step(&mut units, tick, &mut damage).3, 0);
            assert_eq!(damage, [0; 2]);
            assert!(weapons.projectiles.is_empty());
        }
    }
}
