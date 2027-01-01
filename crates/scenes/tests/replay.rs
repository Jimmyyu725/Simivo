use serde_json::{Value, json};
use simivo_scenes::{
    Command, Formation, Scenario, Simulation,
    replay::{Recorder, replay},
};

const STREET: Scenario = Scenario::Sandbox { units: 2048 };
const CITY: Scenario = Scenario::City { entities: 4096, vehicles: 410 };
const FIGHT: Scenario = Scenario::Battle { side: 128, dense: false };

const V1: &str = "SIMIVO-REPLAY/1";
const V2: &str = "SIMIVO-REPLAY/2";
// One driving unit, one tick, no input. Independent of the current recorder.
const LEGACY: &str = concat!(
    r#"{"start":{"Sandbox":{"units":1}},"step_ms":20,"steps":1,"events":0,"#,
    r#""frames":[{"step":1,"inputs":[],"expected":5332872083708774581}]}"#,
);

// Recompute END so malformed payloads exercise the decoder, not just the checksum.
fn envelope(version: &str, data: &str) -> Vec<u8> {
    let checksum = data.bytes().fold(0xcbf29ce484222325_u64, |h, b| (h ^ u64::from(b)).wrapping_mul(0x100000001b3));
    format!("{version}\n{data}\nEND {checksum:016x}\n").into_bytes()
}

#[test]
fn versions_share_csv_but_not_frame_digests() {
    let mut recorder = Recorder::new(Scenario::Sandbox { units: 1 }).unwrap();
    recorder.step().unwrap();
    let (tape, trace) = recorder.finish().unwrap();
    let text = std::str::from_utf8(&tape).unwrap();
    let mut lines = text.lines();
    assert_eq!(lines.next(), Some(V2));
    let mut current: Value = serde_json::from_str(lines.next().unwrap()).unwrap();
    assert_eq!(current["rules"], "simivo-r5-regroup");
    assert!(trace.lines().all(|line| line.split(',').count() == 16));
    assert_eq!(replay(&tape).unwrap(), trace);
    assert_eq!(replay(&envelope(V1, LEGACY)).unwrap(), trace);

    // Even a complete envelope rewrite cannot reuse the other version's row digest.
    let mut legacy: Value = serde_json::from_str(LEGACY).unwrap();
    std::mem::swap(&mut legacy["frames"][0]["expected"], &mut current["frames"][0]["expected"]);
    for (version, data) in [(V1, legacy), (V2, current)] {
        assert_eq!(replay(&envelope(version, &data.to_string())), Err("diverged at step 1".into()));
    }
}

#[test]
fn reject_version_aliases_and_invalid_rules_before_playback() {
    for suffix in ["", "0", "3", "01", "02", "+2", "2.0", "2 ", "1\r", "2\0"] {
        let tape = envelope(&format!("SIMIVO-REPLAY/{suffix}"), LEGACY);
        assert_eq!(replay(&tape), Err("unknown replay version".into()));
    }
    let unsupported = Err("unsupported rules for replay version".to_owned());
    assert_eq!(replay(&envelope(V2, LEGACY)), unsupported);
    let mut data: Value = serde_json::from_str(LEGACY).unwrap();
    data["rules"] = json!("simivo-r5-regroup");
    assert_eq!(replay(&envelope(V1, &data.to_string())), unsupported);
    for rules in ["", "legacy", "simivo-r5-regroup ", "simivo-r6"] {
        data["rules"] = json!(rules);
        assert_eq!(replay(&envelope(V2, &data.to_string())), unsupported);
    }
    for rules in [Value::Null, json!(2), json!({"simivo-r5-regroup": null})] {
        data["rules"] = rules;
        for version in [V1, V2] {
            assert!(replay(&envelope(version, &data.to_string())).is_err());
        }
    }
    let duplicate = LEGACY.replacen('{', r#"{"rules":"simivo-r5-regroup","rules":"simivo-r5-regroup","#, 1);
    assert!(replay(&envelope(V2, &duplicate)).unwrap_err().contains("duplicate field"));
}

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
