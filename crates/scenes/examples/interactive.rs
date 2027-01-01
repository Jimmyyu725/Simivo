//! Exercise the same snapshot and command surface used by a host. No window or GPU.
use simivo_scenes::{Command, Formation, Scenario, Simulation};
use std::time::Instant;

fn main() -> Result<(), String> {
    let large = std::env::args().nth(1).as_deref() == Some("large");
    let actors = if large { 1_000_000 } else { 10_000 };
    let side = if large { 25_000 } else { 1000 };
    let mut sim = Simulation::new(Scenario::Sandbox { units: actors.min(100_000) })?;
    for (index, scene) in [
        sim.scenario(),
        Scenario::City { entities: actors, vehicles: actors / 10 },
        Scenario::Battle { side, dense: false },
        Scenario::Battle { side, dense: true },
    ]
    .into_iter()
    .enumerate()
    {
        if index != 0 {
            let old = sim.metrics().generation;
            sim.reset(scene)?;
            assert!(sim.apply_at(old, Command::Clear).is_err());
        }
        assert_eq!(sim.metrics().selected, 0);
        assert_eq!(sim.metrics().tick, 0);
        assert!(!sim.metrics().jam);
        let battle = matches!(scene, Scenario::Battle { .. });
        let mut samples = Vec::new();
        let mut shots = 0;
        let mut impacts = 0;
        let mut waiting = 0;
        let mut recipients = 0;
        for tick in 1..=120 {
            if tick == 2 || tick == 55 {
                let n = sim.apply(Command::Select { a: [0.; 2], b: [sim.extent(); 2] })?;
                assert!(n > 0);
                if battle && tick == 2 {
                    let enemy =
                        sim.actors().iter().find(|u| u.team == 1 && u.visible && u.hp > 0).ok_or("no opponent")?.id;
                    recipients = sim.apply(Command::Attack { target: enemy })?;
                    assert_eq!(recipients, n);
                } else {
                    sim.apply(Command::Formation(Formation::Box))?;
                    let touched = sim.apply(Command::Move { to: [960., 1000.] })?;
                    assert!(touched > 0);
                    if let Scenario::City { vehicles, .. } = scene {
                        assert_eq!(touched, n - vehicles);
                    }
                }
            }
            if !battle && (tick == 20 || tick == 95) {
                sim.apply(Command::Jam(tick == 20))?;
            }
            let start = Instant::now();
            sim.step();
            samples.push(start.elapsed().as_nanos());
            let m = sim.metrics();
            assert_eq!(m.tick, tick);
            assert_eq!(m.generation, index as u64 + 1);
            if let Scenario::City { vehicles, .. } = scene {
                assert_eq!(sim.queues().iter().sum::<u32>() as usize, vehicles);
                assert_eq!(m.queued + m.moving + m.arrived, vehicles);
            }
            shots += sim.projectiles().len();
            impacts += sim.impacts().len();
            waiting = waiting.max(m.queued);
        }
        if battle {
            assert_eq!(sim.fog().len(), 128 * 128);
            assert!(shots > 0 && impacts > 0);
        }
        samples.sort_unstable();
        println!(
            "scenario={scene:?} slots={} steps={} move_snapshot_p50_ns={} move_snapshot_p95_ns={} projectile_samples={shots} impacts={impacts} attack_recipients={recipients} peak_waiting={waiting} hash={:016x}",
            sim.actors().len(),
            sim.metrics().tick,
            samples[59],
            samples[113],
            sim.metrics().state_hash
        );
        sim.apply(Command::Clear)?;
    }
    Ok(())
}
