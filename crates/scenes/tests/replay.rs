use simivo_scenes::{
    Command, Formation, Scenario, Simulation,
    replay::{Recorder, replay},
};

const STREET: Scenario = Scenario::Sandbox { units: 2048 };
const CITY: Scenario = Scenario::City { entities: 4096, vehicles: 410 };
const FIGHT: Scenario = Scenario::Battle { side: 128, dense: false };

#[test]
fn picks_and_orders_do_not_survive_same_world_replacement() {
    let mut a = Simulation::new(STREET).unwrap();
    let original = a.metrics().generation;
    assert_eq!(a.apply(Command::Select { a: [2048.; 2], b: [0.; 2] }), Ok(2048));
    a.apply(Command::Move { to: [51., 81.] }).unwrap();
    a.apply(Command::Jam(true)).unwrap();
    a.step();
    let old = a.metrics();
    assert!(a.reset(Scenario::City { entities: 1, vehicles: 2 }).is_err());
    assert_eq!(old, a.metrics());
    a.reset(STREET).unwrap();
    assert_eq!(a.metrics().tick, 0);
    assert_eq!(a.metrics().state_hash, 0);
    assert!(!a.metrics().jam);
    assert_eq!(a.metrics().selected, 0);
    assert!(a.apply_at(original, Command::Jam(true)).is_err());
    let mut b = Simulation::new(STREET).unwrap();
    for _ in 0..24 {
        a.step();
        b.step();
        assert_eq!(a.actors(), b.actors());
        assert_eq!(a.metrics().state_hash, b.metrics().state_hash);
    }
}

#[test]
fn invalid_inputs_leave_no_partial_record() {
    let mut recorder = Recorder::new(STREET).unwrap();
    assert!(recorder.apply(Command::Select { a: [f32::INFINITY, 1.], b: [2., 2.] }).is_err());
    assert!(recorder.apply(Command::Move { to: [f32::NAN, 0.] }).is_err());
    recorder.step().unwrap();
    let (archive, expected) = recorder.finish().unwrap();
    assert_eq!(replay(&archive).unwrap(), expected);
    for n in [0, 1, 8, archive.len() - 1] {
        assert!(replay(&archive[..n]).is_err());
    }
    let mut bad = archive;
    bad.push(b'!');
    assert!(replay(&bad).is_err());
}

#[test]
fn no_finishing_with_uncommitted_input() {
    let mut r = Recorder::new(STREET).unwrap();
    r.step().unwrap();
    r.apply(Command::Jam(true)).unwrap();
    assert!(r.finish().is_err());
}

#[test]
fn transactions_can_switch_and_issue_orders_at_one_boundary() {
    let mut r = Recorder::new(STREET).unwrap();
    for scene in [FIGHT, CITY, STREET] {
        r.reset(scene).unwrap();
        assert_eq!(r.simulation().metrics().selected, 0);
        let selected = r.apply(Command::Select { a: [0.; 2], b: [3200.; 2] }).unwrap();
        r.apply(Command::Formation(Formation::Wedge)).unwrap();
        let moved = r.apply(Command::Move { to: [0., 0.] }).unwrap();
        assert_eq!(moved, selected - if scene == CITY { 410 } else { 0 });
        r.step().unwrap();
        r.step().unwrap();
    }
    let (tape, trace) = r.finish().unwrap();
    assert_eq!(replay(&tape).unwrap(), trace);
}
