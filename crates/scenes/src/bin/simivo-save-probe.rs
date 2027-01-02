//! Standalone CLI probe for verifying independent fresh-process Evacuation
//! mid-run save/load parity and fail-closed corrupt-save rejection.

#![forbid(unsafe_code)]

use simivo_scenes::{Actor, Command, Motion, Scenario, Simulation};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

const CSV_HEADER: &str = "tick,generation,state_hash,arrived,sheltering,moving,active_debris,cleared_debris,aftershock";
const DEFAULT_CIVILIANS: usize = 48;
const DEFAULT_RESCUERS: usize = 12;
const DEFAULT_TICKS: u64 = 200;
const DEFAULT_AFTERSHOCK_AT: u64 = 90;
const CORRUPT_VERIFY_TICKS: u64 = 25;
const CORRUPT_FOLLOWUP_TICKS: u64 = 5;

const USAGE: &str = "\
simivo-save-probe run [--civilians <N>] [--rescuers <M>] [--ticks <T>] [--aftershock-at <A>] --out <CSV_PATH> [--save-at <SNAP_TICK> <SAVE_PATH>]
simivo-save-probe load-and-continue --save <SAVE_PATH> [--ticks <T>] [--aftershock-at <A>] --out <CSV_PATH>
simivo-save-probe verify-corrupt --save <BAD_SAVE_PATH>";

struct RunConfig {
    civilians: usize,
    rescuers: usize,
    ticks: u64,
    aftershock_at: u64,
    out_path: PathBuf,
    save_points: Vec<(u64, PathBuf)>,
}

struct ContinueConfig {
    save_path: PathBuf,
    ticks: u64,
    aftershock_at: u64,
    out_path: PathBuf,
}

fn next_value(args: &[String], idx: &mut usize, flag: &str) -> Result<String, String> {
    *idx += 1;
    args.get(*idx).cloned().ok_or_else(|| format!("missing value for {flag}"))
}

fn parse_usize(raw: &str, flag: &str) -> Result<usize, String> {
    raw.parse::<usize>().map_err(|_| format!("invalid integer for {flag}: {raw:?}"))
}

fn parse_u64(raw: &str, flag: &str) -> Result<u64, String> {
    raw.parse::<u64>().map_err(|_| format!("invalid integer for {flag}: {raw:?}"))
}

fn parse_run_args(args: &[String]) -> Result<RunConfig, String> {
    let mut civilians = DEFAULT_CIVILIANS;
    let mut rescuers = DEFAULT_RESCUERS;
    let mut ticks = DEFAULT_TICKS;
    let mut aftershock_at = DEFAULT_AFTERSHOCK_AT;
    let mut out_path: Option<PathBuf> = None;
    let mut save_points: Vec<(u64, PathBuf)> = Vec::new();

    let mut i = 0_usize;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--civilians=") {
            civilians = parse_usize(val, "--civilians")?;
        } else if let Some(val) = arg.strip_prefix("--rescuers=") {
            rescuers = parse_usize(val, "--rescuers")?;
        } else if let Some(val) = arg.strip_prefix("--ticks=") {
            ticks = parse_u64(val, "--ticks")?;
        } else if let Some(val) = arg.strip_prefix("--aftershock-at=") {
            aftershock_at = parse_u64(val, "--aftershock-at")?;
        } else if let Some(val) = arg.strip_prefix("--out=") {
            out_path = Some(PathBuf::from(val));
        } else {
            match arg {
                "--civilians" => civilians = parse_usize(&next_value(args, &mut i, arg)?, arg)?,
                "--rescuers" => rescuers = parse_usize(&next_value(args, &mut i, arg)?, arg)?,
                "--ticks" => ticks = parse_u64(&next_value(args, &mut i, arg)?, arg)?,
                "--aftershock-at" => aftershock_at = parse_u64(&next_value(args, &mut i, arg)?, arg)?,
                "--out" => out_path = Some(PathBuf::from(next_value(args, &mut i, arg)?)),
                "--save-at" => {
                    let snap_tick = parse_u64(&next_value(args, &mut i, "--save-at <SNAP_TICK>")?, "--save-at")?;
                    let path = PathBuf::from(next_value(args, &mut i, "--save-at <SAVE_PATH>")?);
                    save_points.push((snap_tick, path));
                }
                other => return Err(format!("unknown argument for run: {other:?}\n{USAGE}")),
            }
        }
        i += 1;
    }

    let out_path = out_path.ok_or_else(|| format!("run requires --out <CSV_PATH>\n{USAGE}"))?;
    for &(snap_tick, _) in &save_points {
        if snap_tick > ticks {
            return Err(format!("--save-at tick {snap_tick} exceeds --ticks {ticks}"));
        }
    }

    Ok(RunConfig { civilians, rescuers, ticks, aftershock_at, out_path, save_points })
}

fn parse_continue_args(args: &[String]) -> Result<ContinueConfig, String> {
    let mut save_path: Option<PathBuf> = None;
    let mut ticks = DEFAULT_TICKS;
    let mut aftershock_at = DEFAULT_AFTERSHOCK_AT;
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0_usize;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--save=") {
            save_path = Some(PathBuf::from(val));
        } else if let Some(val) = arg.strip_prefix("--ticks=") {
            ticks = parse_u64(val, "--ticks")?;
        } else if let Some(val) = arg.strip_prefix("--aftershock-at=") {
            aftershock_at = parse_u64(val, "--aftershock-at")?;
        } else if let Some(val) = arg.strip_prefix("--out=") {
            out_path = Some(PathBuf::from(val));
        } else {
            match arg {
                "--save" => save_path = Some(PathBuf::from(next_value(args, &mut i, arg)?)),
                "--ticks" => ticks = parse_u64(&next_value(args, &mut i, arg)?, arg)?,
                "--aftershock-at" => aftershock_at = parse_u64(&next_value(args, &mut i, arg)?, arg)?,
                "--out" => out_path = Some(PathBuf::from(next_value(args, &mut i, arg)?)),
                other => return Err(format!("unknown argument for load-and-continue: {other:?}\n{USAGE}")),
            }
        }
        i += 1;
    }

    let save_path = save_path.ok_or_else(|| format!("load-and-continue requires --save <SAVE_PATH>\n{USAGE}"))?;
    let out_path = out_path.ok_or_else(|| format!("load-and-continue requires --out <CSV_PATH>\n{USAGE}"))?;
    Ok(ContinueConfig { save_path, ticks, aftershock_at, out_path })
}

fn parse_verify_corrupt_args(args: &[String]) -> Result<PathBuf, String> {
    let mut save_path: Option<PathBuf> = None;
    let mut i = 0_usize;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--save=") {
            save_path = Some(PathBuf::from(val));
        } else if arg == "--save" {
            save_path = Some(PathBuf::from(next_value(args, &mut i, arg)?));
        } else {
            return Err(format!("unknown argument for verify-corrupt: {arg:?}\n{USAGE}"));
        }
        i += 1;
    }
    save_path.ok_or_else(|| format!("verify-corrupt requires --save <BAD_SAVE_PATH>\n{USAGE}"))
}

fn apply_script_for_tick(sim: &mut Simulation, tick: u64, aftershock_at: u64) -> Result<(), String> {
    let all = Command::Select { a: [0.0, 0.0], b: [sim.extent(), sim.extent()] };
    if tick == 30 {
        sim.apply(all)?;
        sim.apply(Command::Move { to: [1024.0, 1024.0] })?;
    }
    if aftershock_at > 0 && tick == aftershock_at {
        sim.apply(Command::Jam(true))?;
    }
    if tick == 140 {
        sim.apply(all)?;
        sim.apply(Command::Move { to: [1024.0, 512.0] })?;
    }
    Ok(())
}

fn append_csv_row(csv: &mut String, sim: &Simulation) {
    let m = sim.metrics();
    let _ = writeln!(
        csv,
        "{},{},{:016x},{},{},{},{},{},{}",
        m.tick,
        m.generation,
        m.state_hash,
        m.arrived,
        m.queued,
        m.moving,
        m.engaged[0],
        m.engaged[1],
        u8::from(m.jam),
    );
}

fn write_csv(path: &Path, csv: &str) -> Result<(), String> {
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent).map_err(|e| format!("failed to create directory {}: {e}", parent.display()))?;
    }
    fs::write(path, csv.as_bytes()).map_err(|e| format!("failed to write {}: {e}", path.display()))
}

fn actors_bit_exact(a: &[Actor], b: &[Actor]) -> bool {
    a.len() == b.len()
        && a.iter().zip(b).all(|(x, y)| {
            x.id == y.id
                && x.generation == y.generation
                && x.pos[0].to_bits() == y.pos[0].to_bits()
                && x.pos[1].to_bits() == y.pos[1].to_bits()
                && x.team == y.team
                && x.hp == y.hp
                && x.visible == y.visible
                && x.selected == y.selected
                && x.vehicle == y.vehicle
        })
}

fn motion_bit_exact(a: &[Motion], b: &[Motion]) -> bool {
    a.len() == b.len()
        && a.iter().zip(b).all(|(x, y)| {
            x.previous[0].to_bits() == y.previous[0].to_bits()
                && x.previous[1].to_bits() == y.previous[1].to_bits()
                && x.continuous == y.continuous
        })
}

fn cmd_run(cfg: RunConfig) -> Result<(), String> {
    let mut sim = Simulation::new(Scenario::Evacuation { civilians: cfg.civilians, rescuers: cfg.rescuers })?;
    let mut csv = String::with_capacity((cfg.ticks as usize + 1) * 72);
    csv.push_str(CSV_HEADER);
    csv.push('\n');

    for (snap_tick, save_path) in &cfg.save_points {
        if *snap_tick == 0 {
            let receipt = sim.save_evacuation_to_file(save_path).map_err(|e| e.to_string())?;
            eprintln!(
                "pid={} saved tick=0 bytes={} envelope_sha256={} payload_sha256={}",
                std::process::id(),
                receipt.bytes_written,
                receipt.envelope_sha256,
                receipt.payload_sha256
            );
        }
    }

    for tick in 1..=cfg.ticks {
        apply_script_for_tick(&mut sim, tick, cfg.aftershock_at)?;
        sim.step();
        append_csv_row(&mut csv, &sim);
        for (snap_tick, save_path) in &cfg.save_points {
            if *snap_tick == tick {
                let receipt = sim.save_evacuation_to_file(save_path).map_err(|e| e.to_string())?;
                eprintln!(
                    "pid={} saved tick={tick} bytes={} envelope_sha256={} payload_sha256={}",
                    std::process::id(),
                    receipt.bytes_written,
                    receipt.envelope_sha256,
                    receipt.payload_sha256
                );
            }
        }
    }

    write_csv(&cfg.out_path, &csv)?;
    println!("pid={} mode=run ticks={} final_hash={:016x}", std::process::id(), cfg.ticks, sim.metrics().state_hash);
    Ok(())
}

fn cmd_load_and_continue(cfg: ContinueConfig) -> Result<(), String> {
    let (mut sim, header) = Simulation::from_evacuation_save_file(&cfg.save_path).map_err(|e| e.to_string())?;
    let saved_tick = header.saved_tick;
    if cfg.ticks < saved_tick {
        return Err(format!("target --ticks {} precedes saved_tick {saved_tick}", cfg.ticks));
    }

    let remaining = (cfg.ticks - saved_tick) as usize;
    let mut csv = String::with_capacity((remaining + 1) * 72);
    csv.push_str(CSV_HEADER);
    csv.push('\n');

    if cfg.ticks > saved_tick {
        for tick in (saved_tick + 1)..=cfg.ticks {
            apply_script_for_tick(&mut sim, tick, cfg.aftershock_at)?;
            sim.step();
            append_csv_row(&mut csv, &sim);
        }
    }

    write_csv(&cfg.out_path, &csv)?;
    println!(
        "pid={} mode=load-and-continue saved_tick={saved_tick} target_ticks={} final_hash={:016x}",
        std::process::id(),
        cfg.ticks,
        sim.metrics().state_hash
    );
    Ok(())
}

fn cmd_verify_corrupt(bad_save_path: &Path) -> Result<(), String> {
    let scenario = Scenario::Evacuation { civilians: DEFAULT_CIVILIANS, rescuers: DEFAULT_RESCUERS };
    let mut sim = Simulation::new(scenario)?;
    let mut control = Simulation::new(scenario)?;
    for _ in 0..CORRUPT_VERIFY_TICKS {
        sim.step();
        control.step();
    }

    let before_metrics = sim.metrics();
    let before_hash = before_metrics.state_hash;
    let before_stamp = sim.frame_stamp();
    let before_selection_hash = sim.selection_hash();
    let before_actors = sim.actors().to_vec();
    let before_motion = sim.motion().to_vec();
    let before_field = sim.evacuation_field().to_vec();

    match sim.load_evacuation_from_file(bad_save_path) {
        Ok(header) => Err(format!(
            "corrupt save {} was unexpectedly accepted (saved_tick={})",
            bad_save_path.display(),
            header.saved_tick
        )),
        Err(err) => {
            if sim.metrics() != before_metrics {
                return Err("metrics mutated after rejected load".to_string());
            }
            if sim.metrics().state_hash != before_hash {
                return Err("state_hash mutated after rejected load".to_string());
            }
            if sim.frame_stamp() != before_stamp {
                return Err("frame_stamp mutated after rejected load".to_string());
            }
            if sim.selection_hash() != before_selection_hash {
                return Err("selection_hash mutated after rejected load".to_string());
            }
            if !actors_bit_exact(sim.actors(), &before_actors) {
                return Err("actors mutated after rejected load".to_string());
            }
            if !motion_bit_exact(sim.motion(), &before_motion) {
                return Err("motion mutated after rejected load".to_string());
            }
            if sim.evacuation_field() != before_field.as_slice() {
                return Err("evacuation_field mutated after rejected load".to_string());
            }

            // Confirm internal simulation state also evolved identically to an untouched control.
            for step in 1..=CORRUPT_FOLLOWUP_TICKS {
                sim.step();
                control.step();
                if sim.metrics() != control.metrics()
                    || !actors_bit_exact(sim.actors(), control.actors())
                    || !motion_bit_exact(sim.motion(), control.motion())
                    || sim.evacuation_field() != control.evacuation_field()
                {
                    return Err(format!("internal simulation state diverged {step} ticks after rejected load"));
                }
            }

            println!("pid={} mode=verify-corrupt rejected={err}", std::process::id());
            Ok(())
        }
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(subcommand) = args.first().map(String::as_str) else {
        return Err(USAGE.into());
    };
    let rest = &args[1..];
    match subcommand {
        "--help" | "-h" | "help" => {
            println!("{USAGE}");
            Ok(())
        }
        "run" => cmd_run(parse_run_args(rest)?).map_err(Into::into),
        "load-and-continue" => cmd_load_and_continue(parse_continue_args(rest)?).map_err(Into::into),
        "verify-corrupt" => cmd_verify_corrupt(&parse_verify_corrupt_args(rest)?).map_err(Into::into),
        other => Err(format!("unknown subcommand {other:?}\n{USAGE}").into()),
    }
}
