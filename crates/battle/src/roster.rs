use crate::{Pos, Scene, Unit, path::Paths, spawn};
use std::collections::VecDeque;

const RESPAWN_DELAY: u64 = 8;

pub struct Roster {
    pub units: Vec<Unit>,
    scene: Scene,
    side: usize,
    // A fixed delay keeps deadlines in death order, with at most one entry per slot.
    pending: VecDeque<usize>,
    casualties: Vec<(Pos, u8)>,
}

fn spawn_clear(scene: Scene, id: usize, side: usize, gen_id: u32, paths: &Paths) -> Unit {
    let unit = spawn(scene, id, side, gen_id);
    assert!(!paths.blocked(unit.pos), "spawn intersects terrain in slot {id}");
    unit
}

impl Roster {
    pub fn new(scene: Scene, side: usize, paths: &Paths) -> Self {
        let slots = 2 * side;
        let units = (0..slots).map(|id| spawn_clear(scene, id, side, 0, paths)).collect();
        Self { units, scene, side, pending: VecDeque::with_capacity(slots), casualties: Vec::new() }
    }

    pub fn casualties(&self) -> impl Iterator<Item = (Pos, u8)> {
        self.casualties.iter().copied()
    }

    pub fn respawn(&mut self, tick: u64, paths: &Paths) -> [usize; 2] {
        let mut counts = [0; 2];
        while let Some(&id) = self.pending.front() {
            let unit = &mut self.units[id];
            if unit.ready_at > tick {
                break;
            }
            let next = unit.gen_id.checked_add(1).expect("unit generation exhausted");
            *unit = spawn_clear(self.scene, id, self.side, next, paths);
            counts[usize::from(unit.team)] += 1;
            self.pending.pop_front();
        }
        counts
    }

    pub fn apply(&mut self, tick: u64, damage: &[i32]) -> (usize, [usize; 2]) {
        assert_eq!(damage.len(), self.units.len());
        self.casualties.clear();
        let mut hurt = 0;
        let mut deaths = [0; 2];
        for (id, &amount) in damage.iter().enumerate() {
            if amount <= 0 || !self.units[id].alive() {
                continue;
            }
            hurt += 1;
            let unit = &mut self.units[id];
            unit.hp = (unit.hp - amount).max(0);
            if !unit.alive() {
                unit.ready_at = tick.checked_add(RESPAWN_DELAY).expect("respawn tick overflow");
                unit.target = None;
                deaths[usize::from(unit.team)] += 1;
                self.casualties.push((unit.pos, unit.team));
                self.pending.push_back(id);
            }
        }

        // Targets store slots, not generations. Invalidate incoming links after all hits land.
        if deaths != [0; 2] {
            for id in 0..self.units.len() {
                if self.units[id].target.is_some_and(|target| !self.units[target].alive()) {
                    self.units[id].target = None;
                }
            }
        }
        (hurt, deaths)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simultaneous_damage_clears_only_broken_links_and_never_requeues_the_dead() {
        let paths = Paths::new(Scene::Dense);
        let mut roster = Roster::new(Scene::Dense, 3, &paths);
        for (unit, target) in roster.units.iter_mut().zip([3, 3, 4, 0, 0, 1]) {
            unit.target = Some(target);
        }
        assert_eq!(roster.apply(4, &[100, 25, 0, i32::MAX, 0, 0]), (3, [1, 1]));
        for id in [0, 3] {
            assert_eq!(roster.units[id].hp, 0);
            assert_eq!(roster.units[id].ready_at, 12);
        }
        assert_eq!(roster.units[1].hp, 75);
        for id in [0, 1, 3, 4] {
            assert_eq!(roster.units[id].target, None);
        }
        assert_eq!(roster.units[2].target, Some(4));
        assert_eq!(roster.units[5].target, Some(1));
        assert_eq!(roster.apply(5, &[25, 75, 0, 25, 0, 0]), (1, [1, 0]));
        assert_eq!(roster.units[5].target, None);
        assert_eq!(roster.respawn(11, &paths), [0, 0]);
        assert_eq!(roster.respawn(12, &paths), [1, 1]);
        assert_eq!(roster.respawn(12, &paths), [0, 0]);
        assert_eq!(roster.respawn(13, &paths), [1, 0]);
        assert_eq!(roster.respawn(14, &paths), [0, 0]);
    }

    #[test]
    fn staggered_waves_conserve_each_team_and_replace_the_entire_identity() {
        const SIDE: usize = 16;
        for scene in [Scene::Dispersed, Scene::Dense] {
            let paths = Paths::new(scene);
            let mut roster = Roster::new(scene, SIDE, &paths);
            let waves = (3 * SIDE) as u64;
            let mut alive = SIDE;
            for tick in 0..waves + 8 {
                let returns = usize::from(tick >= 8);
                assert_eq!(roster.respawn(tick, &paths), [returns; 2]);
                if tick >= 8 {
                    let wave = (tick - 8) as usize;
                    for id in [wave % SIDE, SIDE + wave % SIDE] {
                        let unit = roster.units[id];
                        let gen_id = (wave / SIDE + 1) as u32;
                        let expected = spawn(scene, id, SIDE, gen_id);
                        assert_eq!(unit.gen_id, gen_id);
                        assert_eq!((unit.team, unit.sector), (expected.team, expected.sector));
                        assert_eq!((unit.pos, unit.aim), (expected.pos, expected.aim));
                        assert_eq!(unit.cooldown, expected.cooldown);
                        assert_eq!((unit.hp, unit.target, unit.ready_at), (100, None, 0));
                        assert!(!paths.blocked(unit.pos));
                    }
                }
                let mut damage = [0; 2 * SIDE];
                let losses = usize::from(tick < waves);
                if tick < waves {
                    let slot = tick as usize % SIDE;
                    damage[slot] = 100;
                    damage[SIDE + slot] = 100;
                }
                assert_eq!(roster.apply(tick, &damage), (2 * losses, [losses; 2]));
                alive = alive + returns - losses;
                for team in roster.units.as_chunks::<SIDE>().0 {
                    assert_eq!(team.iter().filter(|u| u.alive()).count(), alive);
                }
            }
        }
    }
}
