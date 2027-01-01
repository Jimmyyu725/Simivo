//! Original synthetic unit combat library. See docs/BATTLE.md for the measurement contract.
mod fog;
#[cfg(test)]
mod handoff_tests;
mod movement;
mod path;
#[cfg(test)]
mod regroup_tests;
mod roster;
mod target;
#[cfg(feature = "benchmark")]
pub mod view;
mod weapons;

use simivo::core::Tick;
use std::time::Instant;

pub const SIZE: i32 = 2048;
pub const RANGE: i32 = 144;
pub const SIGHT: i32 = 192;
pub const SEED: u32 = 0x5254_5331;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scene {
    Dispersed,
    Dense,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pos {
    pub x: i32,
    pub y: i32,
}

impl Pos {
    pub fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }
    pub fn d2(self, b: Self) -> i32 {
        (self.x - b.x).pow(2) + (self.y - b.y).pow(2)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Unit {
    pub pos: Pos,
    pub team: u8,
    pub sector: u8,
    pub gen_id: u32,
    pub hp: i32,
    pub cooldown: u16,
    pub aim: Pos,
    pub target: Option<usize>,
    pub ready_at: u64,
}
impl Unit {
    pub fn alive(&self) -> bool {
        self.hp > 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Order {
    Move { actor_gen: u32, goal: Pos },
    Attack { actor_gen: u32, target: usize, target_gen: u32, last_seen: Pos },
}

pub fn center(scene: Scene, sector: u8) -> Pos {
    match scene {
        Scene::Dispersed => Pos::new(256 + 512 * i32::from(sector % 4), 256 + 512 * i32::from(sector / 4)),
        Scene::Dense => Pos::new(1024, 1024),
    }
}

pub fn mix(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846ca68b);
    x ^ (x >> 16)
}

pub fn spawn(scene: Scene, id: usize, side: usize, gen_id: u32) -> Unit {
    let team = u8::from(id >= side);
    let sector = if scene == Scene::Dense { 0 } else { (id % side % 16) as u8 };
    let hub = center(scene, sector);
    let random = mix(SEED ^ id as u32 ^ gen_id.wrapping_mul(0x9e37_79b9));
    let half = if scene == Scene::Dense { 590 } else { 165 };
    let offset = 22 + (random % 79) as i32;
    let pos = Pos::new(
        hub.x + if team == 0 { -offset } else { offset },
        hub.y + (mix(random) % (2 * half + 1)) as i32 - half as i32,
    );
    Unit { pos, team, sector, gen_id, hp: 100, cooldown: (random % 15) as u16, aim: pos, ..Default::default() }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Frame {
    pub alive: [usize; 2],
    pub engaged: [usize; 2],
    pub respawns: [usize; 2],
    pub deaths: [usize; 2],
    pub shots: usize,
    pub hits: usize,
    pub paths: usize,
    pub formed: usize,
    pub avoided: usize,
    pub moved: usize,
    pub scanned: usize,
    pub aims: usize,
    pub cooling: usize,
    pub flights: usize,
    pub hurt: usize,
    pub revealed: usize,
    pub hash: u64,
    pub costs: [u128; 7],
}

pub struct Battle {
    scene: Scene,
    side: usize,
    legacy: bool,
    paths: path::Paths,
    roster: roster::Roster,
    movement: movement::Movement,
    fog: fog::Fog,
    targeting: target::Targeting,
    weapons: weapons::Weapons,
    damage: Vec<i32>,
    orders: Vec<Option<Order>>,
    active_orders: usize,
    frame: Frame,
}

fn word(h: u64, v: u64) -> u64 {
    (h ^ v).wrapping_mul(0x0100_0000_01b3)
}

fn pair(p: Pos) -> u64 {
    (p.x as u32 as u64) << 32 | p.y as u32 as u64
}

fn hash_unit(mut hash: u64, u: &Unit) -> u64 {
    for v in [
        pair(u.pos),
        pair(u.aim),
        u64::from(u.gen_id) << 32 | (u.hp as u32 as u64),
        u64::from(u.cooldown) << 32 | u.target.map_or(u32::MAX as u64, |id| id as u64),
        u.ready_at,
    ] {
        hash = word(hash, v);
    }
    hash
}

impl Battle {
    pub fn new(scene: Scene, side: usize) -> Self {
        Self::with_mode(scene, side, false)
    }

    pub fn new_legacy(scene: Scene, side: usize) -> Self {
        Self::with_mode(scene, side, true)
    }

    fn with_mode(scene: Scene, side: usize, legacy: bool) -> Self {
        let paths = path::Paths::new(scene);
        let roster = roster::Roster::new(scene, side, &paths);
        let mut fog = fog::Fog::new();
        let revealed = fog.update(&roster.units, 0);
        let mut battle = Self {
            scene,
            side,
            legacy,
            paths,
            roster,
            movement: movement::Movement::new(),
            fog,
            targeting: target::Targeting::new(),
            weapons: weapons::Weapons::new(),
            damage: vec![0; 2 * side],
            orders: Vec::new(),
            active_orders: 0,
            frame: Frame { alive: [side; 2], revealed, ..Frame::default() },
        };
        battle.frame.hash = battle.state_hash();
        battle
    }

    pub fn units(&self) -> &[Unit] {
        &self.roster.units
    }

    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    pub fn visible(&self, team: u8, pos: Pos) -> bool {
        self.fog.visible(team, pos)
    }

    pub fn projectiles(&self) -> impl Iterator<Item = (Pos, u8)> {
        self.weapons.projectiles()
    }

    pub fn impacts(&self) -> impl Iterator<Item = (Pos, u8)> {
        self.weapons.hits().chain(self.roster.casualties())
    }

    pub fn order_move(&mut self, id: usize, goal: Pos) {
        let Some(unit) = self.roster.units.get(id) else {
            return;
        };
        if !unit.alive() {
            return;
        }
        let actor_gen = unit.gen_id;
        let goal = self.paths.nearest_open(goal);
        self.set_order(id, Order::Move { actor_gen, goal });
    }

    pub fn order_attack(&mut self, id: usize, target: usize) {
        let (Some(unit), Some(enemy)) = (self.roster.units.get(id), self.roster.units.get(target)) else {
            return;
        };
        if id == target
            || !unit.alive()
            || !enemy.alive()
            || unit.team == enemy.team
            || !self.visible(unit.team, enemy.pos)
        {
            return;
        }
        let actor_gen = unit.gen_id;
        let target_gen = enemy.gen_id;
        self.set_order(id, Order::Attack { actor_gen, target, target_gen, last_seen: enemy.pos });
    }

    fn set_order(&mut self, id: usize, order: Order) {
        if self.orders.is_empty() {
            self.orders.resize(self.roster.units.len(), None);
        }
        self.movement.cancel_regroup(id);
        if self.orders[id].replace(order).is_none() {
            self.active_orders += 1;
        }
    }

    fn prune_orders(&mut self) {
        let units = &self.roster.units;
        if self.active_orders > 0 {
            for (id, slot) in self.orders.iter_mut().enumerate() {
                let keep = match *slot {
                    None => continue,
                    Some(Order::Move { actor_gen, .. }) => units[id].alive() && units[id].gen_id == actor_gen,
                    Some(Order::Attack { actor_gen, target, target_gen, last_seen }) => {
                        units[id].alive()
                            && units[id].gen_id == actor_gen
                            && units.get(target).is_some_and(|v| {
                                if !v.alive() || v.gen_id != target_gen || v.team == units[id].team {
                                    if !self.legacy {
                                        // Regroup is transient motion state, not a reused attack or move order.
                                        self.movement.begin_regroup(self.scene, &self.paths, id, units);
                                    }
                                    return false;
                                }
                                // Do not steer using live coordinates after losing sight.
                                *slot = Some(if self.fog.visible(units[id].team, v.pos) {
                                    Order::Attack { actor_gen, target, target_gen, last_seen: v.pos }
                                } else {
                                    Order::Move { actor_gen, goal: last_seen }
                                });
                                true
                            })
                    }
                };
                if !keep {
                    *slot = None;
                    self.active_orders -= 1;
                }
            }
        }
        self.movement.prune_regroups(units);
    }

    fn hash_orders(&self, mut hash: u64) -> u64 {
        for (id, order) in self.orders.iter().enumerate() {
            match *order {
                None => {}
                Some(Order::Move { actor_gen, goal }) => {
                    hash = word(hash, (id as u64) << 1 | 1);
                    hash = word(hash, u64::from(actor_gen));
                    hash = word(hash, pair(goal));
                }
                Some(Order::Attack { actor_gen, target, target_gen, last_seen }) => {
                    hash = word(hash, (id as u64) << 1);
                    hash = word(hash, u64::from(actor_gen) << 32 | u64::from(target_gen));
                    hash = word(hash, target as u64);
                    hash = word(hash, pair(last_seen));
                }
            }
        }
        hash
    }

    fn state_hash(&self) -> u64 {
        let mut hash = word(self.fog.digest(), self.weapons.digest());
        for u in &self.roster.units {
            hash = hash_unit(hash, u);
        }
        if self.active_orders > 0 {
            hash = self.hash_orders(hash);
        }
        if self.movement.active_regroups() > 0 {
            hash = self.movement.hash_regroups(hash, &self.roster.units);
        }
        hash
    }

    pub fn step(&mut self, tick: Tick) {
        let start = Instant::now();
        let t = tick.index;
        let mut f =
            Frame { respawns: self.roster.respawn(t, &self.paths), paths: self.paths.refresh(t), ..Frame::default() };
        self.prune_orders();
        let path_end = Instant::now();
        let orders = if self.active_orders == 0 { &[] } else { self.orders.as_slice() };
        let units = &mut self.roster.units;
        (f.formed, f.avoided, f.moved) = self.movement.step_with_orders(units, &self.paths, self.scene, t, orders);
        let move_end = Instant::now();
        f.revealed = self.fog.update(units, t);
        let fog_end = Instant::now();
        (f.scanned, f.aims, f.engaged) = self.targeting.step_with_orders(units, &self.fog, t, orders);
        // Count slots at a single instant, never counting a target or shot as an attacker.
        let mut actual = [0_usize; 2];
        for u in units.iter().filter(|u| u.alive()) {
            if let Some(id) = u.target {
                let v = &units[id];
                assert!(v.alive() && v.team != u.team && u.pos.d2(v.pos) <= RANGE * RANGE);
                assert!(self.fog.visible(u.team, v.pos));
                actual[u.team as usize] += 1;
            }
        }
        assert_eq!(f.engaged, actual);
        let target_end = Instant::now();
        self.damage.fill(0);
        (f.cooling, f.shots, f.flights, f.hits) = self.weapons.step(units, t, &mut self.damage);
        let weapons_end = Instant::now();
        (f.hurt, f.deaths) = self.roster.apply(t, &self.damage);
        self.prune_orders();
        let damage_end = Instant::now();
        let mut hash = word(self.fog.digest(), self.weapons.digest());
        for (id, u) in self.roster.units.iter().enumerate() {
            assert_eq!(u.team as usize, id / self.side);
            if u.alive() {
                assert!(!self.paths.blocked(u.pos));
                f.alive[u.team as usize] += 1;
            }
            hash = hash_unit(hash, u);
        }
        if self.active_orders > 0 {
            hash = self.hash_orders(hash);
        }
        debug_assert!(!self.legacy || self.movement.active_regroups() == 0);
        if self.movement.active_regroups() > 0 {
            hash = self.movement.hash_regroups(hash, &self.roster.units);
        }
        for team in 0..2 {
            assert_eq!(f.alive[team] + f.deaths[team], self.frame.alive[team] + f.respawns[team]);
            assert!(f.engaged[team] <= f.alive[team] + f.deaths[team]);
        }
        f.hash = hash;
        let times = [start, path_end, move_end, fog_end, target_end, weapons_end, damage_end, Instant::now()];
        f.costs = std::array::from_fn(|i| (times[i + 1] - times[i]).as_nanos());
        self.frame = f;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    fn tick(index: u64) -> Tick {
        Tick { index, step: Duration::from_millis(20) }
    }

    #[test]
    fn initial_frame_reveals_both_teams_and_starts_without_effects() {
        for scene in [Scene::Dense, Scene::Dispersed] {
            let b = Battle::new(scene, 32);
            assert_eq!(b.units().len(), 64);
            assert_eq!(b.frame().alive, [32, 32]);
            assert_eq!(b.frame().revealed, 64);
            assert!(b.projectiles().next().is_none());
            assert!(b.impacts().next().is_none());
            for u in b.units() {
                assert!(b.visible(u.team, u.pos));
            }
            let sees_enemy = [0_u8, 1].map(|team| b.units().iter().any(|u| u.team != team && b.visible(team, u.pos)));
            assert_eq!(sees_enemy, [true, true]);
        }
        let dense = Battle::new(Scene::Dense, 32);
        assert!(!dense.visible(0, Pos::new(0, 0)));
        assert!(!dense.visible(1, Pos::new(0, 0)));
    }

    #[test]
    fn unordered_steps_are_deterministic_and_report_real_events() {
        let mut a = Battle::new(Scene::Dense, 64);
        let mut b = Battle::new(Scene::Dense, 64);
        let mut total_projectiles = 0;
        let mut total_impacts = 0;
        let mut total_deaths = 0;
        let mut prev_projectiles = 0;
        for t in 1..=120 {
            a.step(tick(t));
            b.step(tick(t));
            let fa = a.frame();
            let fb = b.frame();
            assert_eq!(fa.hash, fb.hash);
            assert_eq!(fa.alive, fb.alive);
            assert_eq!(fa.engaged, fb.engaged);
            assert_eq!(fa.shots, fb.shots);
            assert_eq!(fa.hits, fb.hits);
            assert_eq!(fa.deaths, fb.deaths);
            assert_eq!(fa.respawns, fb.respawns);
            assert_eq!(fa.flights, prev_projectiles);

            let proj: Vec<_> = a.projectiles().collect();
            let imp: Vec<_> = a.impacts().collect();
            assert_eq!(proj, b.projectiles().collect::<Vec<_>>());
            assert_eq!(imp, b.impacts().collect::<Vec<_>>());
            assert!(proj.len() >= fa.shots);
            assert_eq!(imp.len(), fa.hits + fa.deaths[0] + fa.deaths[1]);
            for &(pos, team) in proj.iter().chain(&imp) {
                assert!((0..SIZE).contains(&pos.x) && (0..SIZE).contains(&pos.y));
                assert!(team < 2);
            }
            prev_projectiles = proj.len();
            total_projectiles += proj.len();
            total_impacts += imp.len();
            total_deaths += fa.deaths[0] + fa.deaths[1];
        }
        assert!(total_projectiles > 0);
        assert!(total_impacts > 0);
        assert!(total_deaths > 0);
    }

    #[test]
    fn order_move_changes_simulation_and_navigates_around_walls() {
        let mut baseline = Battle::new(Scene::Dense, 16);
        let mut ordered = Battle::new(Scene::Dense, 16);
        ordered.order_move(0, Pos::new(100, 100));
        for t in 1..=20 {
            baseline.step(tick(t));
            ordered.step(tick(t));
        }
        assert_ne!(ordered.units()[0].pos, baseline.units()[0].pos);
        assert!(ordered.units()[0].pos.x < baseline.units()[0].pos.x);
        assert_ne!(ordered.frame().hash, baseline.frame().hash);

        let mut solo = Battle::new(Scene::Dense, 1);
        let west_stage = Pos::new(100, 1080);
        let east_goal = Pos::new(1500, 1080);
        let corner_goal = Pos::new(1900, 1900);
        solo.order_move(0, west_stage);
        solo.order_move(1, corner_goal);
        for t in 1..=550 {
            solo.step(tick(t));
        }
        assert!(solo.units()[0].alive());
        assert!(solo.units()[1].alive());
        assert_eq!(solo.units()[0].pos, west_stage);
        assert_eq!(solo.units()[1].pos, corner_goal);

        solo.order_move(0, east_goal);
        for t in 551..=1150 {
            solo.step(tick(t));
        }
        assert!(solo.units()[0].alive());
        assert_eq!(solo.units()[0].pos, east_goal);

        // A goal inside a wall snaps to the nearest open cell and remains reachable.
        let wall_goal = Pos::new(1020, 1080);
        solo.order_move(0, wall_goal);
        for t in 1151..=1450 {
            solo.step(tick(t));
        }
        assert!(!solo.paths.blocked(solo.units()[0].pos));
        assert!(solo.units()[0].pos.d2(wall_goal) <= 20 * 20);
    }

    #[test]
    fn order_attack_chases_across_arena_locks_and_damages_target() {
        let mut b = Battle::new(Scene::Dense, 1);
        b.order_move(0, Pos::new(200, 1024));
        b.order_move(1, Pos::new(1800, 1024));
        for t in 1..=320 {
            b.step(tick(t));
        }
        assert_eq!(b.units()[0].pos, Pos::new(200, 1024));
        assert_eq!(b.units()[1].pos, Pos::new(1800, 1024));
        assert!(b.units()[0].pos.d2(b.units()[1].pos) > RANGE * RANGE);

        // Replacing an order with a hidden target must do nothing.
        let previous = b.orders[0];
        b.order_attack(0, 1);
        assert_eq!(b.orders[0], previous);
        b.order_move(0, Pos::new(1640, 1024));
        for t in 321..=805 {
            b.step(tick(t));
        }
        assert!(b.visible(0, b.units()[1].pos));
        assert!(b.units()[0].pos.d2(b.units()[1].pos) > RANGE * RANGE);
        let hp_before = b.units()[1].hp;
        let gen_before = b.units()[1].gen_id;
        b.order_attack(0, 1);
        let mut locked = false;
        let mut damaged = false;
        for t in 806..=950 {
            b.step(tick(t));
            if b.units()[0].target == Some(1) {
                locked = true;
            }
            if b.units()[1].hp < hp_before || b.units()[1].gen_id > gen_before {
                damaged = true;
                break;
            }
        }
        assert!(locked);
        assert!(damaged);
    }

    #[test]
    fn lost_sight_continues_to_the_last_observed_position() {
        let mut b = Battle::new(Scene::Dense, 1);
        let last = Pos::new(1060, 1024);
        b.roster.units[0].pos = Pos::new(970, 1024);
        b.roster.units[1].pos = last;
        b.fog.update(&b.roster.units, 0);
        b.order_attack(0, 1);
        assert!(matches!(b.orders[0], Some(Order::Attack { .. })));
        b.roster.units[1].pos = Pos::new(1900, 1800);
        b.fog.update(&b.roster.units, 1);
        b.prune_orders();
        assert_eq!(b.orders[0], Some(Order::Move { actor_gen: 0, goal: last }));
    }

    #[test]
    fn expired_orders_clear_on_actor_and_target_death_and_respawn() {
        // Invalid targets and out-of-bounds slots are ignored.
        let mut b = Battle::new(Scene::Dense, 64);
        b.order_move(999_999, Pos::new(100, 100));
        b.order_attack(0, 0);
        b.order_attack(0, 1);
        b.order_attack(0, 999_999);
        b.order_attack(999_999, 64);
        assert_eq!(b.active_orders, 0);

        // Target death invalidates every incoming attack order and never carries to the respawn.
        let target = (64..128).min_by_key(|&id| b.units()[id].pos.d2(Pos::new(1024, 1024))).unwrap();
        for id in 0..64 {
            b.order_attack(id, target);
        }
        assert_eq!(b.active_orders, 64);

        let mut death_tick = None;
        for t in 1..=200 {
            b.step(tick(t));
            if !b.units()[target].alive() {
                death_tick = Some(t);
                break;
            }
        }
        let death_tick = death_tick.expect("focused target should die");
        assert_eq!(b.active_orders, 0);
        let live_ally = (0..64).find(|&id| b.units()[id].alive()).expect("an attacker should survive");
        b.order_attack(live_ally, target);
        assert_eq!(b.active_orders, 0);
        for t in death_tick + 1..=death_tick + 8 {
            b.step(tick(t));
        }
        assert!(b.units()[target].alive());
        assert_eq!(b.units()[target].gen_id, 1);
        assert_eq!(b.active_orders, 0);

        // Actor death invalidates its own move order and never carries to the respawn.
        let mut b2 = Battle::new(Scene::Dense, 64);
        for id in 0..64 {
            b2.order_move(id, Pos::new(1056, b2.units()[id].pos.y));
        }
        let mut dead_actor = None;
        let mut actor_death_tick = 0;
        for t in 1..=200 {
            b2.step(tick(t));
            if let Some(id) = (0..64).find(|&id| !b2.units()[id].alive()) {
                dead_actor = Some(id);
                actor_death_tick = t;
                break;
            }
        }
        let actor = dead_actor.expect("an ordered unit should die in combat");
        assert!(b2.orders[actor].is_none());
        b2.order_move(actor, Pos::new(50, 50));
        b2.order_attack(actor, 64);
        assert!(b2.orders[actor].is_none());
        for t in actor_death_tick + 1..=actor_death_tick + 8 {
            b2.step(tick(t));
        }
        assert!(b2.units()[actor].alive());
        assert_eq!(b2.units()[actor].gen_id, 1);
        assert!(b2.orders[actor].is_none());
    }

    fn park_dense_arena(b: &mut Battle) {
        let side = b.side;
        for i in 0..2 * side {
            let p = Pos::new(50 + i as i32 * 15, if i < side { 100 } else { 1900 });
            b.roster.units[i].pos = p;
            b.roster.units[i].aim = p;
            b.roster.units[i].cooldown = 1000;
            b.order_move(i, p);
        }
    }

    fn setup_dense_duel(b: &mut Battle, attacker: usize, start: Pos, enemy: usize, enemy_pos: Pos) {
        park_dense_arena(b);
        b.roster.units[attacker].pos = start;
        b.roster.units[attacker].aim = start;
        b.roster.units[attacker].cooldown = 0;
        b.roster.units[enemy].pos = enemy_pos;
        b.roster.units[enemy].aim = enemy_pos;
        b.roster.units[enemy].hp = 25;
        b.roster.units[enemy].cooldown = 1000;
        b.order_move(enemy, enemy_pos);
        b.fog.update(&b.roster.units, 0);
        b.order_attack(attacker, enemy);
        assert!(matches!(b.orders[attacker], Some(Order::Attack { target, .. }) if target == enemy));
    }

    #[test]
    fn unordered_new_and_legacy_match_identically() {
        for scene in [Scene::Dense, Scene::Dispersed] {
            let mut modern = Battle::new(scene, 32);
            let mut legacy = Battle::new_legacy(scene, 32);
            assert_eq!(modern.frame().hash, legacy.frame().hash);
            for t in 1..=120 {
                modern.step(tick(t));
                legacy.step(tick(t));
                assert_eq!(modern.frame().hash, legacy.frame().hash);
                assert_eq!(modern.movement.active_regroups(), 0);
                assert_eq!(legacy.movement.active_regroups(), 0);
                for (a, b) in modern.units().iter().zip(legacy.units()) {
                    assert_eq!(a.pos, b.pos);
                }
            }
        }
    }

    #[test]
    fn wall_crossing_kill_regroups_bidirectionally_while_legacy_stalls() {
        // Cover both teams and both wall geometries: y=1024 faces a gap; y=1316 faces solid wall row 82.
        let cases = [
            (0_usize, Pos::new(1060, 1024), 16_usize, Pos::new(1180, 1024), Pos::new(1002, 1024), false),
            (1_usize, Pos::new(1060, 1316), 16_usize, Pos::new(1180, 1316), Pos::new(1000, 1316), true),
            (16_usize, Pos::new(964, 1024), 0_usize, Pos::new(844, 1024), Pos::new(1046, 1024), false),
            (17_usize, Pos::new(964, 1316), 0_usize, Pos::new(844, 1316), Pos::new(1048, 1316), true),
        ];
        for (attacker, start, enemy, enemy_pos, goal, solid_wall) in cases {
            let mut modern = Battle::new(Scene::Dense, 16);
            let mut legacy = Battle::new_legacy(Scene::Dense, 16);
            setup_dense_duel(&mut modern, attacker, start, enemy, enemy_pos);
            setup_dense_duel(&mut legacy, attacker, start, enemy, enemy_pos);

            let mut kill_tick = None;
            for t in 1..=300 {
                modern.step(tick(t));
                legacy.step(tick(t));
                if kill_tick.is_none() {
                    if !modern.units()[enemy].alive() {
                        kill_tick = Some(t);
                        assert!(!legacy.units()[enemy].alive());
                        assert_eq!(modern.units()[attacker].pos, legacy.units()[attacker].pos);
                        assert!(modern.orders[attacker].is_none());
                        assert!(legacy.orders[attacker].is_none());
                        assert!(modern.movement.is_regrouping(attacker, &modern.units()[attacker]));
                        assert!(!legacy.movement.is_regrouping(attacker, &legacy.units()[attacker]));
                        assert_ne!(modern.frame().hash, legacy.frame().hash);
                    } else {
                        assert_eq!(modern.frame().hash, legacy.frame().hash);
                        assert_eq!(modern.units()[attacker].pos, legacy.units()[attacker].pos);
                    }
                }
                for b in [&mut modern, &mut legacy] {
                    if b.units()[enemy].gen_id > 0 && b.orders[enemy].is_none() {
                        let away = Pos::new(1990, 1990);
                        b.roster.units[enemy].pos = away;
                        b.roster.units[enemy].aim = away;
                        b.roster.units[enemy].cooldown = 1000;
                        b.order_move(enemy, away);
                    }
                }
            }
            assert!(kill_tick.is_some(), "attacker {attacker} should kill enemy {enemy}");
            assert_eq!(modern.units()[attacker].pos, goal);
            assert!(modern.orders[attacker].is_none());
            assert!(!modern.movement.is_regrouping(attacker, &modern.units()[attacker]));
            assert_eq!(modern.movement.active_regroups(), 0);
            if solid_wall {
                let team = legacy.units()[attacker].team;
                assert!(!legacy.paths.on_home_side(team, 0, legacy.units()[attacker].pos));
            }
        }
    }

    #[test]
    fn regroup_handles_crowded_wall_pack_and_dispersed_cross_sector() {
        // Crowded pack of 8 Team 0 units behind solid wall row 82 kills one enemy and all regroup cleanly.
        let mut dense = Battle::new(Scene::Dense, 16);
        park_dense_arena(&mut dense);
        for (i, unit) in dense.roster.units[..8].iter_mut().enumerate() {
            let p = Pos::new(1060 + (i as i32 % 4) * 3, 1314 + (i as i32 / 4) * 4);
            unit.pos = p;
            unit.aim = p;
            unit.cooldown = 0;
        }
        let enemy = 16;
        let enemy_pos = Pos::new(1170, 1316);
        dense.roster.units[enemy].pos = enemy_pos;
        dense.roster.units[enemy].aim = enemy_pos;
        dense.roster.units[enemy].hp = 25;
        dense.roster.units[enemy].cooldown = 1000;
        dense.order_move(enemy, enemy_pos);
        dense.fog.update(&dense.roster.units, 0);
        for i in 0..8 {
            dense.order_attack(i, enemy);
            assert!(matches!(dense.orders[i], Some(Order::Attack { target, .. }) if target == enemy));
        }
        let mut killed = false;
        for t in 1..=500 {
            dense.step(tick(t));
            if !killed && !dense.units()[enemy].alive() {
                killed = true;
                for i in 0..8 {
                    assert!(dense.orders[i].is_none());
                    assert!(dense.movement.is_regrouping(i, &dense.units()[i]));
                }
            }
            if dense.units()[enemy].gen_id > 0 && dense.orders[enemy].is_none() {
                let away = Pos::new(1990, 1990);
                dense.roster.units[enemy].pos = away;
                dense.roster.units[enemy].aim = away;
                dense.roster.units[enemy].cooldown = 1000;
                dense.order_move(enemy, away);
            }
        }
        assert!(killed);
        assert_eq!(dense.movement.active_regroups(), 0);
        for (i, &u) in dense.units()[..8].iter().enumerate() {
            assert!(u.alive() && u.gen_id == 0);
            assert!(dense.paths.on_home_side(u.team, u.sector, u.pos));
            assert!(!dense.movement.is_regrouping(i, &u));
        }

        // Dispersed: Team 0 unit from sector 1 stranded in sector 0 (x < home sector wall) and
        // Team 1 unit from sector 0 stranded left of its wall both regroup back to their home formations.
        for (attacker, start, enemy_id, epos, goal) in [
            (1_usize, Pos::new(236, 288), 17_usize, Pos::new(136, 288), Pos::new(746, 256)),
            (16_usize, Pos::new(236, 288), 0_usize, Pos::new(136, 288), Pos::new(278, 256)),
        ] {
            let mut b = Battle::new(Scene::Dispersed, 16);
            for i in 0..32 {
                let p = Pos::new(1320 + (i as i32 % 16) * 10, if i < 16 { 1950 } else { 1550 });
                b.roster.units[i].pos = p;
                b.roster.units[i].aim = p;
                b.roster.units[i].cooldown = 1000;
                b.order_move(i, p);
            }
            b.roster.units[attacker].pos = start;
            b.roster.units[attacker].aim = start;
            b.roster.units[attacker].cooldown = 0;
            b.roster.units[enemy_id].pos = epos;
            b.roster.units[enemy_id].aim = epos;
            b.roster.units[enemy_id].hp = 25;
            b.roster.units[enemy_id].cooldown = 1000;
            b.order_move(enemy_id, epos);
            b.fog.update(&b.roster.units, 0);
            b.order_attack(attacker, enemy_id);
            assert!(matches!(b.orders[attacker], Some(Order::Attack { target, .. }) if target == enemy_id));
            let mut died = false;
            for t in 1..=350 {
                b.step(tick(t));
                if !died && !b.units()[enemy_id].alive() {
                    died = true;
                    assert!(b.orders[attacker].is_none());
                    assert!(b.movement.is_regrouping(attacker, &b.units()[attacker]));
                }
                if b.units()[enemy_id].gen_id > 0 && b.orders[enemy_id].is_none() {
                    let away = Pos::new(1950, 1950);
                    b.roster.units[enemy_id].pos = away;
                    b.roster.units[enemy_id].aim = away;
                    b.roster.units[enemy_id].cooldown = 1000;
                    b.order_move(enemy_id, away);
                }
            }
            assert!(died);
            let u = b.units()[attacker];
            assert_eq!(u.pos, goal);
            assert!(b.paths.on_home_side(u.team, u.sector, u.pos));
            assert_eq!(b.movement.active_regroups(), 0);
        }
    }

    #[test]
    fn regroup_clears_on_order_change_death_and_respawn_and_preserves_lost_sight() {
        // 1) Order change cancels regroup and updates hash; rejected orders leave regroup intact.
        let mut b = Battle::new(Scene::Dense, 16);
        setup_dense_duel(&mut b, 1, Pos::new(1060, 1316), 16, Pos::new(1180, 1316));
        let mut kill_tick = 0;
        for t in 1..=80 {
            b.step(tick(t));
            if !b.units()[16].alive() {
                kill_tick = t;
                break;
            }
        }
        assert!(kill_tick > 0);
        assert!(b.movement.is_regrouping(1, &b.units()[1]));
        let hash_regrouping = b.state_hash();
        // Hidden enemy, friendly unit, and self-target are rejected and must preserve regroup.
        b.order_attack(1, 17);
        b.order_attack(1, 0);
        b.order_attack(1, 1);
        assert!(b.movement.is_regrouping(1, &b.units()[1]));
        assert_eq!(b.state_hash(), hash_regrouping);

        b.order_move(1, Pos::new(1400, 1316));
        assert!(!b.movement.is_regrouping(1, &b.units()[1]));
        assert_eq!(b.movement.active_regroups(), 0);
        assert_ne!(b.state_hash(), hash_regrouping);
        for t in kill_tick + 1..=kill_tick + 150 {
            b.step(tick(t));
            if b.units()[16].gen_id > 0 && b.orders[16].is_none() {
                let away = Pos::new(1990, 1990);
                b.roster.units[16].pos = away;
                b.roster.units[16].aim = away;
                b.roster.units[16].cooldown = 1000;
                b.order_move(16, away);
            }
        }
        assert_eq!(b.units()[1].pos, Pos::new(1400, 1316));

        // 2) Valid attack order also clears regroup.
        let mut b_retarget = Battle::new(Scene::Dense, 16);
        setup_dense_duel(&mut b_retarget, 1, Pos::new(1060, 1316), 16, Pos::new(1180, 1316));
        b_retarget.roster.units[17].pos = Pos::new(1180, 1340);
        b_retarget.roster.units[17].aim = Pos::new(1180, 1340);
        b_retarget.order_move(17, Pos::new(1180, 1340));
        b_retarget.fog.update(&b_retarget.roster.units, 0);
        for t in 1..=80 {
            b_retarget.step(tick(t));
            if !b_retarget.units()[16].alive() {
                break;
            }
        }
        assert!(b_retarget.movement.is_regrouping(1, &b_retarget.units()[1]));
        b_retarget.order_attack(1, 17);
        assert!(!b_retarget.movement.is_regrouping(1, &b_retarget.units()[1]));
        assert_eq!(b_retarget.movement.active_regroups(), 0);
        assert!(matches!(b_retarget.orders[1], Some(Order::Attack { target: 17, .. })));

        // 3) Death immediately clears regroup and respawn does not inherit it.
        let mut b_death = Battle::new(Scene::Dense, 16);
        setup_dense_duel(&mut b_death, 1, Pos::new(1060, 1316), 16, Pos::new(1180, 1316));
        let mut t = 0;
        for step_idx in 1..=80 {
            t = step_idx;
            b_death.step(tick(t));
            if !b_death.units()[16].alive() {
                break;
            }
        }
        assert!(b_death.movement.is_regrouping(1, &b_death.units()[1]));
        let u1 = b_death.units()[1].pos;
        let killer_pos = Pos::new(u1.x + 20, u1.y);
        b_death.roster.units[17].pos = killer_pos;
        b_death.roster.units[17].aim = u1;
        b_death.roster.units[17].cooldown = 0;
        b_death.roster.units[1].hp = 25;
        b_death.roster.units[1].cooldown = 1000;
        b_death.fog.update(&b_death.roster.units, t);
        b_death.order_attack(17, 1);
        assert!(matches!(b_death.orders[17], Some(Order::Attack { target: 1, .. })));
        let mut death_tick = None;
        for step_idx in t + 1..=t + 30 {
            b_death.step(tick(step_idx));
            if !b_death.units()[1].alive() {
                death_tick = Some(step_idx);
                break;
            }
        }
        let death_tick = death_tick.expect("regrouping actor should die");
        assert!(!b_death.movement.is_regrouping(1, &b_death.units()[1]));
        assert_eq!(b_death.movement.active_regroups(), 0);
        for step_idx in death_tick + 1..=death_tick + 8 {
            b_death.step(tick(step_idx));
        }
        assert!(b_death.units()[1].alive());
        assert_eq!(b_death.units()[1].gen_id, 1);
        assert!(!b_death.movement.is_regrouping(1, &b_death.units()[1]));
        assert_eq!(b_death.movement.active_regroups(), 0);
        assert!(b_death.orders[1].is_none());

        // 4) Losing sight across the wall still converts to Move(last_seen) without triggering regroup.
        for mut world in [Battle::new(Scene::Dense, 1), Battle::new_legacy(Scene::Dense, 1)] {
            let last = Pos::new(1180, 1316);
            world.roster.units[0].pos = Pos::new(1060, 1316);
            world.roster.units[0].aim = Pos::new(1060, 1316);
            world.roster.units[1].pos = last;
            world.roster.units[1].aim = last;
            world.fog.update(&world.roster.units, 0);
            world.order_attack(0, 1);
            world.roster.units[1].pos = Pos::new(1900, 1900);
            world.order_move(1, Pos::new(1900, 1900));
            world.fog.update(&world.roster.units, 1);
            world.prune_orders();
            assert_eq!(world.orders[0], Some(Order::Move { actor_gen: 0, goal: last }));
            assert_eq!(world.movement.active_regroups(), 0);
            for step_idx in 1..=60 {
                world.step(tick(step_idx));
            }
            assert_eq!(world.units()[0].pos, last);
            assert_eq!(world.movement.active_regroups(), 0);
        }
    }
}
