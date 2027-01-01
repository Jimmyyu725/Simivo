//! CLI driver for original synthetic unit combat. See docs/BATTLE.md for the measurement contract.

use simivo::core::Schedule;
use simivo::gpu::Headless;
use simivo_battle::{Battle, SEED, Scene, view::View};
use std::error::Error;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::time::{Duration, Instant};

const HEADER: &str = "tick,side,alive_a,alive_b,engaged_a,engaged_b,shots,hits,deaths,respawns,sim_ns,frame_ns,state_hash,wall_ns,seed,scenario,path,formation,avoidance,targeting,aim,cooldown,projectile,damage,fog,moved,deaths_a,deaths_b,respawns_a,respawns_b,path_ns,move_ns,fog_ns,target_ns,weapons_ns,damage_ns,hash_ns,gpu_ns,visible,mode";

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() != 4 {
        return Err("usage: simivo-battle dispersed|dense SIDE sim|gpu NEW.csv".into());
    }
    let scenario = &args[0];
    let scene = match scenario.as_str() {
        "dispersed" => Scene::Dispersed,
        "dense" => Scene::Dense,
        _ => return Err("invalid scene".into()),
    };
    let side = args[1].parse::<usize>()?;
    if !(16..=25_000).contains(&side) {
        return Err("16 to 25000 units per side".into());
    }
    let mode = &args[2];
    let gpu = match mode.as_str() {
        "sim" => None,
        "gpu" => Some(Headless::new()?),
        _ => return Err("invalid mode".into()),
    };
    if let Some(gpu) = &gpu {
        let info = gpu.device.adapter_info();
        if !matches!(info.device_type, wgpu::DeviceType::IntegratedGpu | wgpu::DeviceType::DiscreteGpu) {
            return Err("hardware graphics adapter required".into());
        }
        eprintln!("adapter={} {:?} {:?}", info.name, info.backend, info.device_type);
    }
    let mut renderer = gpu.as_ref().map(|g| View::new(g, side * 2)).transpose()?;
    let mut b = Battle::new(scene, side);
    let mut sim = Schedule::new(Duration::from_millis(20), 1)?;
    sim.add_module(Battle::step);
    let mut out = BufWriter::new(File::create_new(&args[3])?);
    writeln!(out, "{HEADER}")?;
    let start = Instant::now();
    for tick in 1_u64..=700 {
        let frame = Instant::now();
        sim.run_ticks(&mut b, 1)?;
        let draw = Instant::now();
        if let Some(r) = &mut renderer {
            r.draw(&b)?;
        }
        let end = Instant::now();
        let visible = if tick == 1 || tick.is_multiple_of(100) {
            if let Some(r) = &mut renderer { r.verify()? as i64 } else { -1 }
        } else {
            -1
        };
        let f = b.frame();
        let sim_ns = (draw - frame).as_nanos();
        let gpu_ns = if renderer.is_some() { (end - draw).as_nanos() } else { 0 };
        let frame_ns = sim_ns + gpu_ns;
        let wall_ns = start.elapsed().as_nanos();
        let [a, b_alive] = f.alive;
        let [ea, eb] = f.engaged;
        let [da, db] = f.deaths;
        let [ra, rb] = f.respawns;
        let [paths, movement, fog, target, weapons, damage, hash] = f.costs;
        writeln!(
            out,
            "{tick},{side},{a},{b_alive},{ea},{eb},{},{},{},{},{sim_ns},{frame_ns},{:016x},{wall_ns},{SEED},{scenario},{},{},{},{},{},{},{},{},{},{},{da},{db},{ra},{rb},{paths},{movement},{fog},{target},{weapons},{damage},{hash},{gpu_ns},{visible},{mode}",
            f.shots,
            f.hits,
            da + db,
            ra + rb,
            f.hash,
            f.paths,
            f.formed,
            f.avoided,
            f.scanned,
            f.aims,
            f.cooling,
            f.flights,
            f.hurt,
            f.revealed,
            f.moved
        )?;
        if tick.is_multiple_of(100) {
            out.flush()?;
        }
    }
    eprintln!("scene={scenario} side={side} mode={mode} ticks={} wall={:?}", sim.completed_ticks(), start.elapsed());
    Ok(())
}
