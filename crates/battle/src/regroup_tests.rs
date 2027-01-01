use super::*;
use std::time::Duration;

const CELL: i32 = 16;

fn tick(index: u64) -> Tick {
    Tick { index, step: Duration::from_millis(20) }
}

// Neither column of the central wall counts as having cleared the front.
fn on_side(pos: Pos, hub: Pos, team: usize) -> bool {
    if team == 0 { pos.x < hub.x - CELL } else { pos.x >= hub.x + CELL }
}

fn place(b: &mut Battle, id: usize, pos: Pos) {
    assert!(!b.paths.blocked(pos));
    let unit = &mut b.roster.units[id];
    unit.pos = pos;
    unit.aim = pos;
    unit.cooldown = u16::MAX;
}

fn hold(b: &mut Battle, id: usize, pos: Pos) {
    place(b, id, pos);
    b.order_move(id, pos);
}

fn quiet_respawn(b: &mut Battle, id: usize) {
    if b.frame().respawns[b.units()[id].team as usize] != 0 {
        assert_eq!(b.units()[id].gen_id, 1);
        let pos = b.units()[id].pos;
        b.roster.units[id].cooldown = u16::MAX;
        b.order_move(id, pos);
    }
}

fn crowded_crossing(scene: Scene, team: usize, legacy: bool) {
    const SIDE: usize = 64;
    let mut b = if legacy { Battle::new_legacy(scene, SIDE) } else { Battle::new(scene, SIDE) };
    let forward = if team == 0 { 1 } else { -1 };
    let base = team * SIDE;
    // Exercise both outer sectors, including the last file, without mixing sectors in a squad.
    let sector = if team == 0 { 15 } else { 0 };
    let squad = [0, 1, 2, 3].map(|i| match scene {
        Scene::Dense => base + i,
        Scene::Dispersed => base + sector + 16 * i,
    });
    let hub = center(scene, b.units()[squad[0]].sector);
    for id in 0..2 * SIDE {
        if squad.contains(&id) {
            place(&mut b, id, Pos::new(hub.x - forward * 64, hub.y));
        } else {
            let y = if id < SIDE { 8 } else { SIZE - 8 };
            hold(&mut b, id, Pos::new(8 + CELL * (id % SIDE) as i32, y));
        }
    }

    // Measure unordered home positions rather than copying the formation formula.
    for t in 1..=512 {
        b.step(tick(t));
    }
    let homes = squad.map(|id| b.units()[id].pos);
    let row = homes[2].y;
    assert!(b.paths.blocked(Pos::new(hub.x, row)));
    assert!(homes.iter().all(|&p| on_side(p, hub, team)));

    let rally = Pos::new(hub.x - forward * 64, row);
    let victim = Pos::new(hub.x + forward * 224, row);
    let enemies = (1 - team) * SIDE;
    let target = (enemies..enemies + SIDE)
        .find(|&id| (spawn(scene, id, SIDE, 1).pos.y - row).abs() > SIGHT)
        .expect("a reinforcement outside the firing lane");
    hold(&mut b, target, victim);
    // Only the scout sees the target from the start; it is out of weapons range.
    hold(&mut b, base + 4, Pos::new(victim.x, row - 160));
    for id in squad {
        b.order_move(id, rally);
    }
    for t in 513..=800 {
        b.step(tick(t));
    }
    assert!(b.visible(team as u8, victim));
    for id in squad {
        assert!(b.units()[id].pos.d2(rally) < (CELL / 4).pow(2));
        assert!(b.units()[id].pos.d2(victim) > SIGHT * SIGHT);
        b.roster.units[id].cooldown = 0;
        b.order_attack(id, target);
        assert!(matches!(b.orders[id], Some(Order::Attack { .. })));
    }

    let mut crossed = [false; 4];
    let mut locked = false;
    let death = (801..=1000)
        .find(|&t| {
            b.step(tick(t));
            for (i, id) in squad.into_iter().enumerate() {
                let p = b.units()[id].pos;
                if (p.x - hub.x).abs() < CELL {
                    assert!(!b.paths.blocked(Pos::new(hub.x, p.y)));
                    crossed[i] = true;
                }
            }
            locked |= squad.iter().all(|&id| b.units()[id].target == Some(target));
            !b.units()[target].alive()
        })
        .expect("the squad must actually kill its full-health target");
    assert_eq!(crossed, [true; 4]);
    assert!(locked && b.frame().hits > 0);
    assert_eq!(b.frame().deaths[1 - team], 1);
    assert_eq!(b.frame().hash, b.state_hash());
    for id in squad {
        assert!(on_side(b.units()[id].pos, hub, 1 - team));
        assert_eq!(b.orders[id], None);
        b.roster.units[id].cooldown = u16::MAX;
        // Rejected commands must not cancel the return.
        b.order_attack(id, target);
        b.order_attack(id, base + 4);
        b.order_attack(id, usize::MAX);
    }

    for elapsed in 1..=1024 {
        let before = squad.map(|id| b.units()[id].pos);
        b.step(tick(death + elapsed));
        assert_eq!(b.frame().shots, 0);
        quiet_respawn(&mut b, target);
        for (i, id) in squad.into_iter().enumerate() {
            let u = b.units()[id];
            assert!(u.alive() && u.gen_id == 0 && b.orders[id].is_none());
            assert!((u.pos.x - before[i].x).abs() <= 3 && (u.pos.y - before[i].y).abs() <= 3);
            // Require a stable tail covering four flow refreshes, not a single crossing.
            if elapsed <= 1024 - 120 {
                continue;
            }
            if legacy {
                if i == 2 {
                    assert!(on_side(u.pos, hub, 1 - team), "{scene:?} team {team}: trap not reproduced at {elapsed}");
                }
            } else {
                assert!(
                    on_side(u.pos, hub, team) && u.pos.d2(homes[i]) <= (2 * CELL).pow(2),
                    "{scene:?} team {team} slot {id} at +{elapsed}: {:?}, home {:?}",
                    u.pos,
                    homes[i]
                );
            }
        }
    }
    assert_eq!(b.units()[target].gen_id, 1);
}

#[test]
fn crowded_squads_regroup_after_a_directed_kill_beyond_a_solid_wall() {
    for scene in [Scene::Dense, Scene::Dispersed] {
        for team in 0..2 {
            crowded_crossing(scene, team, true);
            crowded_crossing(scene, team, false);
        }
    }
}

#[test]
fn last_order_expires_at_either_lip_of_the_opening() {
    let hub = center(Scene::Dense, 0);
    for actor in 0..2 {
        let enemy = 1 - actor;
        let forward = if actor == 0 { 1 } else { -1 };
        // Last clear column, first gap column, last gap column, first clear column.
        for offset in [-CELL - 1, -CELL, CELL - 1, CELL] {
            let mut b = Battle::new(Scene::Dense, 1);
            let p = Pos::new(hub.x + offset, hub.y);
            place(&mut b, actor, p);
            hold(&mut b, enemy, Pos::new(p.x + forward * 80, p.y));
            b.roster.units[enemy].hp = 25;
            b.roster.units[actor].cooldown = 0;
            b.fog.update(&b.roster.units, 0);
            b.order_attack(actor, enemy);
            assert_eq!(b.active_orders, 2);
            let mut killed = false;
            for t in 1..=96 {
                b.step(tick(t));
                if b.frame().deaths[enemy] == 1 {
                    killed = true;
                    b.roster.units[actor].cooldown = u16::MAX;
                }
                if killed {
                    assert_eq!(b.active_orders, 0);
                }
                if b.frame().respawns[enemy] == 1 {
                    b.roster.units[enemy].cooldown = u16::MAX;
                }
            }
            assert!(killed && b.units()[enemy].gen_id == 1);
            assert!(b.units()[actor].gen_id == 0 && on_side(b.units()[actor].pos, hub, actor));
        }
    }
}

const ACTOR: usize = 0;
const VICTIM: usize = 2;
const RESERVE: usize = 3;

// Identical kills, except that the control fires automatically while holding position.
// After a replacement order or respawn there must be no observable trace of the old pursuit.
fn paired_kill() -> (Battle, Battle, u64) {
    let mut directed = Battle::new(Scene::Dense, 2);
    let mut control = Battle::new(Scene::Dense, 2);
    let hub = center(Scene::Dense, 0);
    let p = Pos::new(hub.x + 112, hub.y + 64);
    for b in [&mut directed, &mut control] {
        hold(b, ACTOR, p);
        hold(b, 1, Pos::new(0, 0));
        hold(b, VICTIM, Pos::new(p.x + 80, p.y));
        hold(b, RESERVE, Pos::new(p.x + 176, p.y));
        b.roster.units[ACTOR].cooldown = 0;
        b.roster.units[VICTIM].hp = 25;
        b.fog.update(&b.roster.units, 0);
    }
    directed.order_attack(ACTOR, VICTIM);
    assert!(matches!(directed.orders[ACTOR], Some(Order::Attack { .. })));
    for t in 1..=64 {
        directed.step(tick(t));
        control.step(tick(t));
        assert_eq!(directed.frame().deaths, control.frame().deaths);
        if !directed.units()[VICTIM].alive() {
            assert_eq!(directed.orders[ACTOR], None);
            assert_eq!(directed.units()[ACTOR].pos, control.units()[ACTOR].pos);
            for b in [&mut directed, &mut control] {
                b.roster.units[ACTOR].cooldown = u16::MAX;
            }
            return (directed, control, t);
        }
    }
    panic!("neither duel should require a second volley");
}

#[test]
fn accepted_move_or_attack_cancels_regroup_even_while_the_new_order_masks_it() {
    for attack in [false, true] {
        let (mut directed, mut control, death) = paired_kill();
        let start = directed.units()[ACTOR].pos;
        for b in [&mut directed, &mut control] {
            if attack {
                b.order_attack(ACTOR, RESERVE);
                assert!(matches!(b.orders[ACTOR], Some(Order::Attack { target: RESERVE, .. })));
            } else {
                b.order_move(ACTOR, Pos::new(SIZE + CELL, -CELL));
            }
        }
        assert_eq!(directed.state_hash(), control.state_hash());
        for t in death + 1..=death + 400 {
            for b in [&mut directed, &mut control] {
                b.step(tick(t));
                quiet_respawn(b, VICTIM);
            }
            assert_eq!(directed.frame().hash, control.frame().hash, "tick {t}, attack={attack}");
        }
        let actor = directed.units()[ACTOR];
        assert!(actor.alive() && actor.gen_id == 0);
        if attack {
            assert!(actor.pos.x > start.x && actor.target == Some(RESERVE));
        } else {
            assert!(actor.pos.d2(Pos::new(SIZE - 1, 0)) < CELL * CELL);
        }
    }
}

#[test]
fn counterfire_during_regroup_does_not_pass_motion_to_the_replacement() {
    let (mut directed, mut control, death) = paired_kill();
    for b in [&mut directed, &mut control] {
        let p = b.units()[ACTOR].pos;
        b.roster.units[ACTOR].hp = 25;
        hold(b, RESERVE, Pos::new(p.x + 20, p.y));
        b.roster.units[RESERVE].aim = p;
        b.roster.units[RESERVE].cooldown = 0;
    }
    let mut diverged = false;
    let mut killed = false;
    for t in death + 1..=death + 64 {
        for b in [&mut directed, &mut control] {
            b.step(tick(t));
            quiet_respawn(b, VICTIM);
            if b.frame().shots > 0 {
                b.roster.units[RESERVE].cooldown = u16::MAX;
            }
            if b.frame().respawns[0] == 1 {
                b.roster.units[ACTOR].cooldown = u16::MAX;
            }
        }
        assert_eq!(directed.frame().deaths, control.frame().deaths);
        assert_eq!(directed.frame().respawns, control.frame().respawns);
        let actor = directed.units()[ACTOR];
        if actor.gen_id == 0 {
            diverged |= actor.alive() && actor.pos != control.units()[ACTOR].pos;
            killed |= directed.frame().deaths[0] == 1;
        } else {
            assert!(actor.alive() && actor.gen_id == 1);
            assert_eq!(directed.orders[ACTOR], None);
            assert_eq!(directed.frame().hash, control.frame().hash, "tick {t}");
        }
    }
    assert!(diverged && killed);
    assert_eq!(directed.units()[ACTOR].gen_id, 1);
}
