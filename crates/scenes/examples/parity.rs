//! Command-free, post-step CSV for comparison with the City hot/32 and Battle traces.
use simivo_scenes::{Scenario, Simulation};
use std::error::Error;

const USAGE: &str = "usage: parity city ENTITIES VEHICLES TICKS | parity dense|dispersed SIDE 0 TICKS";

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let [mode, size, cars, steps] = args.as_slice() else {
        return Err(USAGE.into());
    };
    let (n, vehicles, ticks) = (size.parse::<usize>()?, cars.parse::<usize>()?, steps.parse::<u64>()?);
    let scenario = match mode.as_str() {
        "city" => Scenario::City { entities: n, vehicles },
        "dense" | "dispersed" if vehicles == 0 => Scenario::Battle { side: n, dense: mode == "dense" },
        _ => return Err(USAGE.into()),
    };
    if ticks == 0 {
        return Err("expected a positive tick count".into());
    }
    let mut sim = Simulation::new(scenario)?;
    let city = mode == "city";
    let (slots, extent, cells) = if city { (n, 3200.0, 10_000) } else { (2 * n, 2048.0, 0) };
    assert_eq!(sim.extent(), extent);
    let mut occupancy = vec![0_u32; cells];

    println!("tick,state_hash,selected,queued,moving,arrived,engaged_a,engaged_b,alive_a,alive_b,queue_max");
    for tick in 1..=ticks {
        sim.step();
        let m = sim.metrics();
        assert_eq!((m.tick, m.generation, m.selected, m.jam), (tick, 1, 0, false), "{mode} tick {tick}");
        assert_eq!(sim.actors().len(), slots, "{mode} tick {tick}");
        assert_eq!(sim.queues().len(), cells, "{mode} tick {tick}");
        let fog = sim.fog();
        assert_eq!(fog.len(), if city { 0 } else { 128 * 128 }, "{mode} tick {tick}");
        assert!(fog.iter().all(|&v| v <= 1), "{mode} tick {tick}: non-binary fog");

        occupancy.fill(0);
        let mut alive = [0_usize; 2];
        for (id, a) in sim.actors().iter().enumerate() {
            let team = usize::from(id >= n);
            let identity = (a.id as usize, a.team as usize, a.vehicle, a.selected);
            assert_eq!(identity, (id, team, id < vehicles, false), "{mode} tick {tick} slot {id}");
            assert!(a.pos.iter().all(|v| (0.0..extent).contains(v)), "{mode} tick {tick}: {a:?}");
            let [x, y] = a.pos.map(|v| v as usize);
            alive[team] += usize::from(a.hp > 0);
            if city {
                assert!(a.hp == 100 && a.visible, "city tick {tick}: {a:?}");
                if a.vehicle {
                    occupancy[y / 32 * 100 + x / 32] += 1;
                }
            } else {
                assert!(a.hp <= 100 && a.hp.is_multiple_of(25), "{mode} tick {tick}: {a:?}");
                let lit = fog[y / 16 * 128 + x / 16] == 1;
                assert_eq!(a.visible, a.hp > 0 && (team == 0 || lit), "{mode} tick {tick}: {a:?}");
                assert!(team == 1 || a.hp == 0 || lit, "{mode} tick {tick}: hidden friendly {id}");
            }
        }
        if city {
            // Queued counts denied departures; FIFO cells include all arrivals and transfers.
            assert_eq!(m.queued + m.moving + m.arrived, vehicles, "city tick {tick}");
            assert_eq!(m.engaged, [0; 2], "city tick {tick}");
            for (node, (&actual, &expected)) in sim.queues().iter().zip(&occupancy).enumerate() {
                assert_eq!(actual, expected, "city tick {tick} node {node}");
            }
        } else {
            assert_eq!((m.queued, m.arrived), (0, 0), "{mode} tick {tick}");
            // Engagement is measured before damage, while actor HP is post-damage.
            assert!(m.moving <= slots && m.engaged.iter().all(|&v| v <= n), "{mode} tick {tick}: {m:?}");
        }
        let [ea, eb] = m.engaged;
        let [a, b] = alive;
        let max = occupancy.iter().max().copied().unwrap_or(0);
        println!(
            "{tick},{:016x},{},{},{},{},{ea},{eb},{a},{b},{max}",
            m.state_hash, m.selected, m.queued, m.moving, m.arrived
        );
    }
    Ok(())
}
