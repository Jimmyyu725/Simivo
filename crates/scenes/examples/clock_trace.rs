//! Headless conservation check. Synthetic host time, real simulation steps.
//! A request executes synchronously but is published on a later callback.
use simivo_scenes::{MAX_BATCH_STEPS, STEP, Scenario, Simulation};

const NS: u64 = STEP.as_nanos() as u64;

fn main() -> Result<(), String> {
    println!(
        "generation,frame,rate,elapsed_ns,scheduled_ns,published,in_flight,pending_ns,dropped,dropped_total,retired_ns"
    );
    let scenes = [
        Scenario::Sandbox { units: 10_000 },
        Scenario::City { entities: 10_000, vehicles: 1000 },
        Scenario::Battle { side: 1000, dense: true },
    ];
    let mut sim = Simulation::new(scenes[0])?;
    let (mut global_due, mut shown, mut retired, mut lost) = (0, 0, 0, 0);
    for (index, scene) in scenes.into_iter().enumerate() {
        if index > 0 {
            sim.reset(scene)?;
        }
        let generation = sim.metrics().generation;
        let rate = 1 << index;
        let (mut due, mut published, mut flying, mut pending, mut dropped) = (0, 0, 0, 0, 0);
        // Jitter, long stall, then a reset with an unpublished request and remainder.
        for frame in 1..=125 {
            let elapsed = match frame {
                70 => 503_000_000,
                125 => 23_500_000,
                _ => 8_000_000,
            };
            let delta = elapsed * rate;
            due += delta;
            global_due += delta;
            pending += delta;
            let excess = (pending / NS).saturating_sub(u64::from(MAX_BATCH_STEPS));
            pending -= excess * NS;
            lost += excess;
            dropped += excess;
            if frame % 3 == 0 {
                published += flying;
                shown += flying;
                flying = 0;
            }
            if flying == 0 {
                flying = pending / NS;
                pending -= flying * NS;
                sim.advance(flying as u8)?;
            }
            let stamp = sim.frame_stamp();
            assert_eq!(stamp.world_generation, generation);
            assert_eq!(stamp.tick, published + flying);
            assert_eq!(due, (published + flying + dropped) * NS + pending);
            let closing = if frame == 125 { flying * NS + pending } else { 0 };
            println!(
                "{generation},{frame},{rate},{elapsed},{due},{published},{flying},{pending},{dropped},{lost},{closing}"
            );
            retired += closing;
        }
        assert!(flying > 0 && dropped > 0);
        assert_eq!(global_due, (shown + lost) * NS + retired);
    }
    Ok(())
}
