//! Cross-check batch publication against a second world stepping one tick at a time.
use simivo_scenes::{ImpactEvent, Scenario, Simulation};
use std::time::Instant;

fn main() -> Result<(), String> {
    println!("scene,round,slots,steps,events,continuous,moving,serial_ns,batch_ns,hash");
    for (scene, scenario) in [
        ("city", Scenario::City { entities: 1_000_000, vehicles: 100_000 }),
        ("sandbox", Scenario::Sandbox { units: 100_000 }),
        ("battle", Scenario::Battle { side: 25_000, dense: true }),
    ] {
        let mut single = Simulation::new(scenario)?;
        let mut batch = Simulation::new(scenario)?;
        for round in 1..=15 {
            let mut expected = Vec::new();
            let mut serial_ns = 0;
            for _ in 0..8 {
                let now = Instant::now();
                single.step();
                serial_ns += now.elapsed().as_nanos();
                for (ordinal, e) in single.impacts().iter().enumerate() {
                    let [x, y] = e.pos.map(|v| v as usize / 16);
                    expected.push(ImpactEvent {
                        world_generation: 1,
                        tick: single.metrics().tick,
                        ordinal: ordinal as u32,
                        pos: e.pos,
                        team: e.team,
                        visible: single.fog()[y * 128 + x] != 0,
                    });
                }
            }
            let now = Instant::now();
            let events = batch.advance(8)?;
            let batch_ns = now.elapsed().as_nanos();
            assert_eq!(single.metrics(), batch.metrics());
            assert_eq!(single.frame_stamp(), batch.frame_stamp());
            assert_eq!(single.frame_stamp().previous_tick, round * 8 - 1);
            assert_eq!(single.frame_stamp().time_ns, round * 160_000_000);
            assert!(single.actors() == batch.actors() && single.motion() == batch.motion());
            assert!(single.queues() == batch.queues() && single.fog() == batch.fog());
            assert!(single.projectiles() == batch.projectiles() && expected == events);
            assert!(batch.advance(0)?.is_empty());
            let mut continuous = 0;
            let mut moving = 0;
            for (u, m) in batch.actors().iter().zip(batch.motion()) {
                assert!(m.continuous || u.pos == m.previous);
                continuous += usize::from(m.continuous);
                moving += usize::from(u.pos != m.previous);
            }
            assert!(moving != 0);
            println!(
                "{scene},{round},{},8,{},{continuous},{moving},{serial_ns},{batch_ns},{:016x}",
                batch.actors().len(),
                events.len(),
                batch.metrics().state_hash
            );
        }
    }
    Ok(())
}
