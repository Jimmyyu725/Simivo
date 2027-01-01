//! An ally near the west lip can cancel the last step home. Crossing the lip
//! once is not success if the normal flow pushes the unit right back inside.
use super::*;
use std::time::Duration;

fn run(mut world: Battle) -> (usize, Pos) {
    let tick = |index| Tick { index, step: Duration::from_millis(20) };
    for (id, x) in [1009, 1000, 1027, 1850].into_iter().enumerate() {
        let p = Pos::new(x, 1024);
        world.roster.units[id].pos = p;
        world.roster.units[id].cooldown = 1000;
        world.order_move(id, p);
    }
    world.roster.units[0].aim = world.units()[2].pos;
    world.roster.units[0].cooldown = 1;
    world.roster.units[2].hp = 25;
    world.fog.update(&world.roster.units, 0);
    world.order_attack(0, 2);
    world.step(tick(1));
    world.step(tick(2));
    assert_eq!(world.units()[2].hp, 0);
    assert_eq!(world.units()[0].pos, Pos::new(1009, 1024));
    let mut late_reentry = 0;
    for t in 3..=122 {
        if t == 63 {
            world.order_move(1, Pos::new(820, 1024));
        }
        world.step(tick(t));
        if t == 10 {
            // Keep the replacement and its automatic targeting out of the fixture.
            world.roster.units[2].cooldown = 1000;
            world.order_move(2, Pos::new(1800, 1024));
        }
        let u = &world.units()[0];
        assert!(u.alive() && u.gen_id == 0);
        if (33..=62).contains(&t) && u.pos.x >= 1008 {
            late_reentry += 1;
        }
    }
    (late_reentry, world.units()[0].pos)
}

#[test]
fn adjacent_ally_does_not_push_a_returning_unit_back_into_the_wall_band() {
    let old = run(Battle::new_legacy(Scene::Dense, 2));
    let new = run(Battle::new(Scene::Dense, 2));
    assert!(old.0 > 0, "negative control did not reproduce oscillation: {old:?}");
    assert_eq!(new, (0, Pos::new(1002, 1024)));
}
