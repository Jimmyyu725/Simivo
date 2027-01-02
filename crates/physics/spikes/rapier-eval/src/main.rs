//! CLI runner for the standalone Rapier 2D determinism evaluation spike.
//!
//! Prints per-scenario replay verification summaries and milestone digest traces, and optionally
//! writes a complete per-tick CSV trace (`--dump-trace PATH`) for cross-architecture bit-exact
//! diffing (e.g. Mac arm64 vs NAS x86_64).

#![forbid(unsafe_code)]

use std::env;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use simivo_rapier_eval::{
    FIXED_HZ, ReplayReport, SCENARIO_A_STRIKE_TICK, SCENARIO_B_GATE_REMOVE_TICK, ScenarioKind, verify_scenario,
};

struct CliArgs {
    scenario: Option<ScenarioKind>,
    dump_trace: Option<PathBuf>,
    print_all_ticks: bool,
    show_help: bool,
}

fn parse_args() -> Result<CliArgs, String> {
    let mut parsed = CliArgs { scenario: None, dump_trace: None, print_all_ticks: false, show_help: false };
    let mut args = env::args().skip(1);

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                parsed.show_help = true;
            }
            "--print-all-ticks" => {
                parsed.print_all_ticks = true;
            }
            "--dump-trace" => {
                let value = args.next().ok_or_else(|| "missing PATH after --dump-trace".to_string())?;
                parsed.dump_trace = Some(PathBuf::from(value));
            }
            "--scenario" => {
                let value = args.next().ok_or_else(|| "missing scenario id after --scenario".to_string())?;
                let kind = ScenarioKind::from_id(&value).ok_or_else(|| {
                    format!("unknown scenario '{value}' (expected: stacked-boxes-impulse, ramp-corridor-debris)")
                })?;
                parsed.scenario = Some(kind);
            }
            other => {
                return Err(format!("unknown argument '{other}' (pass --help for usage)"));
            }
        }
    }

    Ok(parsed)
}

fn print_usage() {
    println!(
        "simivo-rapier-eval — Standalone Rapier 2D determinism & replay spike ({FIXED_HZ} Hz)\n\
         \n\
         USAGE:\n\
           simivo-rapier-eval [--scenario <ID>] [--dump-trace <PATH>] [--print-all-ticks]\n\
         \n\
         OPTIONS:\n\
           --scenario <ID>      Run only one scenario (stacked-boxes-impulse | ramp-corridor-debris)\n\
           --dump-trace <PATH>  Write deterministic CSV trace (scenario,tick,digest_hex) for cross-machine diff\n\
           --print-all-ticks    Print every tick digest to stdout instead of milestone checkpoints\n\
           -h, --help           Show this help text"
    );
}

fn is_milestone_tick(report: &ReplayReport, tick: u32) -> bool {
    let event_tick = match report.scenario {
        ScenarioKind::StackedBoxesImpulse => SCENARIO_A_STRIKE_TICK,
        ScenarioKind::RampCorridorDebris => SCENARIO_B_GATE_REMOVE_TICK,
    };
    tick == 0
        || tick == event_tick
        || tick == report.snapshot_tick
        || tick == report.total_ticks
        || tick.is_multiple_of(50)
}

fn print_report(report: &ReplayReport, print_all_ticks: bool) {
    let fresh_status = if report.fresh_replay_matches { "PASS" } else { "FAIL" };
    let snap_status = if report.snapshot_resume_matches { "PASS" } else { "FAIL" };

    println!(
        "=== scenario={} ticks={} snapshot_tick={} snapshot_bytes={} fresh_replay={} snapshot_resume={} ===",
        report.scenario.id(),
        report.total_ticks,
        report.snapshot_tick,
        report.snapshot_bytes,
        fresh_status,
        snap_status,
    );
    if let Some(tick) = report.first_fresh_mismatch {
        eprintln!("  ERROR: fresh replay diverged at tick {tick}");
    }
    if let Some(tick) = report.first_snapshot_mismatch {
        eprintln!("  ERROR: snapshot resume diverged at tick {tick}");
    }

    for (idx, &digest) in report.trace.iter().enumerate() {
        let tick = idx as u32;
        if print_all_ticks || is_milestone_tick(report, tick) {
            println!("  tick={tick:04} digest=0x{digest:016x}");
        }
    }
}

fn write_trace_csv(path: &Path, reports: &[ReplayReport]) -> io::Result<()> {
    let file = File::create(path)?;
    let mut writer = BufWriter::new(file);
    writeln!(writer, "scenario,tick,digest_hex")?;
    for report in reports {
        for (idx, &digest) in report.trace.iter().enumerate() {
            writeln!(writer, "{},{},0x{digest:016x}", report.scenario.id(), idx)?;
        }
    }
    writer.flush()
}

fn main() -> ExitCode {
    let args = match parse_args() {
        Ok(parsed) => parsed,
        Err(message) => {
            eprintln!("error: {message}");
            return ExitCode::FAILURE;
        }
    };

    if args.show_help {
        print_usage();
        return ExitCode::SUCCESS;
    }

    println!("simivo-rapier-eval target={}-{} fixed_hz={FIXED_HZ}", env::consts::ARCH, env::consts::OS);

    let scenarios: Vec<ScenarioKind> = match args.scenario {
        Some(kind) => vec![kind],
        None => ScenarioKind::ALL.to_vec(),
    };

    let mut reports = Vec::with_capacity(scenarios.len());
    let mut all_ok = true;

    for scenario in scenarios {
        match verify_scenario(scenario, scenario.default_ticks(), scenario.default_snapshot_tick()) {
            Ok(report) => {
                if !report.all_passed() {
                    all_ok = false;
                }
                print_report(&report, args.print_all_ticks);
                reports.push(report);
            }
            Err(err) => {
                eprintln!("error: scenario {} failed JSON snapshot round-trip: {err}", scenario.id());
                return ExitCode::FAILURE;
            }
        }
    }

    if let Some(path) = args.dump_trace.as_deref() {
        if let Err(err) = write_trace_csv(path, &reports) {
            eprintln!("error: failed to write trace CSV '{}': {err}", path.display());
            return ExitCode::FAILURE;
        }
        println!("wrote trace CSV: {}", path.display());
    }

    if all_ok { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}
