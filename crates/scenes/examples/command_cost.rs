//! Measure command dispatch separately from the authoritative tick and read-only export.
//! No window, animation clock, IPC, GPU, artificial sleeps or timing in the state hash.
use simivo_scenes::{Command, Formation, Scenario, Simulation};
use std::time::Instant;

fn main() -> Result<(), String> {
    let mut sim = Simulation::new(Scenario::Sandbox { units: 100_000 })?;
    println!("scene,generation,tick,command,selected,affected,apply_ns,update_ns,export_ns,selection_hash,state_hash");
    for (name, scenario) in [
        ("sandbox", sim.scenario()),
        ("city", Scenario::City { entities: 1_000_000, vehicles: 100_000 }),
        ("dense", Scenario::Battle { side: 25_000, dense: true }),
        ("dispersed", Scenario::Battle { side: 25_000, dense: false }),
    ] {
        if sim.scenario() != scenario {
            sim.reset(scenario)?;
        }
        for i in 0..36 {
            let (op, command) = match i % 3 {
                0 => ("select", Command::Select { a: [0.; 2], b: [sim.extent(); 2] }),
                1 if matches!(scenario, Scenario::Battle { .. }) => {
                    let enemy = sim.actors().iter().find(|a| a.team == 1 && a.hp > 0 && a.visible).ok_or("no enemy")?;
                    ("attack", Command::Attack { target: enemy.id })
                }
                1 => ("form", Command::Formation([Formation::Line, Formation::Box, Formation::Wedge][i / 3 % 3])),
                _ => ("move", Command::Move { to: [600. + i as f32 * 12., 803.] }),
            };
            let gen_id = sim.metrics().generation;
            let start = Instant::now();
            let affected = sim.apply_at(gen_id, command)?;
            let apply = start.elapsed().as_nanos();
            let selected = sim.metrics().selected;
            let selection = sim.selection_hash();
            let vehicles = if name == "city" && op == "move" { 100_000 } else { 0 };
            assert!(selected > 0);
            assert_eq!(affected, selected - vehicles);
            let (update, export) = sim.step_timed();
            let state = sim.metrics();
            println!(
                "{name},{gen_id},{},{op},{selected},{affected},{apply},{},{},{selection:016x},{:016x}",
                state.tick,
                update.as_nanos(),
                export.as_nanos(),
                state.state_hash
            );
        }
    }
    Ok(())
}
