//! CLI runner for the standalone Rapier 2D determinism & snapshot-resume evaluation spike.
//!
//! Supports Simivo Round 8's unified seed, scenario, summary CSV (`--dump-trace`), 11-column
//! per-body CSV (`--dump-body-trace`), and machine-readable JSON audit summary (`--json-summary`)
//! for cross-architecture comparison (Mac arm64 vs NAS x86_64).

#![forbid(unsafe_code)]

use std::env;
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use serde::Serialize;
use simivo_rapier_eval::{
    BODY_TRACE_CSV_HEADER, FIXED_DT, FIXED_HZ, Real, ReplayReport, SCENARIO_A_STRIKE_TICK, SCENARIO_B_GATE_REMOVE_TICK,
    SEED_STANDARD, STANDARD_SNAPSHOT_CUTS, STANDARD_TICKS, ScenarioKind, SnapshotCutReport, verify_scenario,
};

const RAPIER2D_VERSION: &str = "0.23.1";

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum ScenarioSelection {
    All,
    Single(ScenarioKind),
}

#[derive(Debug, PartialEq, Eq)]
struct CliArgs {
    seed: u64,
    scenario: ScenarioSelection,
    dump_trace: Option<PathBuf>,
    dump_body_trace: Option<PathBuf>,
    json_summary: bool,
    print_all_ticks: bool,
    show_help: bool,
}

fn parse_seed(raw: &str) -> Result<u64, String> {
    if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        u64::from_str_radix(hex, 16)
            .map_err(|_| format!("invalid hex seed '{raw}' (expected u64 decimal or 0x... hex)"))
    } else {
        raw.parse::<u64>().map_err(|_| format!("invalid seed '{raw}' (expected u64 decimal or 0x... hex)"))
    }
}

fn parse_args() -> Result<CliArgs, String> {
    parse_args_from(env::args().skip(1))
}

fn parse_args_from(mut args: impl Iterator<Item = String>) -> Result<CliArgs, String> {
    let mut parsed = CliArgs {
        seed: SEED_STANDARD,
        scenario: ScenarioSelection::All,
        dump_trace: None,
        dump_body_trace: None,
        json_summary: false,
        print_all_ticks: false,
        show_help: false,
    };

    while let Some(arg) = args.next() {
        let (flag, inline_value) = match arg.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k, Some(v)),
            _ => (arg.as_str(), None),
        };
        match flag {
            "-h" | "--help" if inline_value.is_none() => {
                parsed.show_help = true;
            }
            "--seed" => {
                let value = match inline_value {
                    Some(v) => v.to_string(),
                    None => args.next().ok_or_else(|| "missing u64 value after --seed".to_string())?,
                };
                parsed.seed = parse_seed(&value)?;
            }
            "--scenario" => {
                let value = match inline_value {
                    Some(v) => v.to_string(),
                    None => args.next().ok_or_else(|| "missing scenario id after --scenario".to_string())?,
                };
                if value == "all" {
                    parsed.scenario = ScenarioSelection::All;
                } else {
                    let kind = ScenarioKind::from_id(&value).ok_or_else(|| {
                        format!(
                            "unknown scenario '{value}' (expected: all, stacked-boxes-impulse, ramp-corridor-debris)"
                        )
                    })?;
                    parsed.scenario = ScenarioSelection::Single(kind);
                }
            }
            "--dump-trace" => {
                let value = match inline_value {
                    Some(v) => v.to_string(),
                    None => args.next().ok_or_else(|| "missing PATH after --dump-trace".to_string())?,
                };
                parsed.dump_trace = Some(PathBuf::from(value));
            }
            "--dump-body-trace" => {
                let value = match inline_value {
                    Some(v) => v.to_string(),
                    None => args.next().ok_or_else(|| "missing PATH after --dump-body-trace".to_string())?,
                };
                parsed.dump_body_trace = Some(PathBuf::from(value));
            }
            "--json-summary" if inline_value.is_none() => {
                parsed.json_summary = true;
            }
            "--print-all-ticks" if inline_value.is_none() => {
                parsed.print_all_ticks = true;
            }
            _ => {
                return Err(format!("unknown argument '{arg}' (pass --help for usage)"));
            }
        }
    }

    Ok(parsed)
}

fn print_usage() {
    println!(
        "simivo-rapier-eval — Rapier 2D determinism & snapshot spike ({FIXED_HZ} Hz, {STANDARD_TICKS} ticks)\n\
         \n\
         USAGE:\n\
           simivo-rapier-eval [--seed <U64>] [--scenario <ID>] [--dump-trace <PATH>]\n\
                              [--dump-body-trace <PATH>] [--json-summary] [--print-all-ticks]\n\
         \n\
         OPTIONS:\n\
           --seed <U64>              Deterministic seed (default: {SEED_STANDARD} / 0x{SEED_STANDARD:08x}; dec/hex)\n\
           --scenario <ID>           all | stacked-boxes-impulse | ramp-corridor-debris (default: all)\n\
           --dump-trace <PATH>       Write summary CSV trace (scenario,tick,digest_hex)\n\
           --dump-body-trace <PATH>  Write 11-column per-body CSV ({BODY_TRACE_CSV_HEADER})\n\
           --json-summary            Emit machine-readable JSON audit summary to stdout\n\
           --print-all-ticks         Print every tick digest in human-readable output\n\
           -h, --help                Show this help text"
    );
}

fn scenario_event_tick(scenario: ScenarioKind) -> u32 {
    match scenario {
        ScenarioKind::StackedBoxesImpulse => SCENARIO_A_STRIKE_TICK,
        ScenarioKind::RampCorridorDebris => SCENARIO_B_GATE_REMOVE_TICK,
    }
}

fn is_milestone_tick(report: &ReplayReport, tick: u32) -> bool {
    tick == 0
        || tick == scenario_event_tick(report.scenario)
        || report.snapshot_cuts.iter().any(|cut| cut.cut_tick == tick)
        || tick == report.total_ticks
        || tick.is_multiple_of(50)
}

fn summary_milestone_ticks(report: &ReplayReport) -> Vec<u32> {
    let mut ticks = vec![0, scenario_event_tick(report.scenario), report.total_ticks];
    for cut in &report.snapshot_cuts {
        ticks.push(cut.cut_tick);
    }
    ticks.sort_unstable();
    ticks.dedup();
    ticks
}

fn pass_fail(ok: bool) -> &'static str {
    if ok { "PASS" } else { "FAIL" }
}

fn print_report(report: &ReplayReport, print_all_ticks: bool) {
    let cuts_summary = report
        .snapshot_cuts
        .iter()
        .map(|cut| format!("cut@{}={}({}B)", cut.cut_tick, pass_fail(cut.passed()), cut.snapshot_bytes))
        .collect::<Vec<_>>()
        .join(" ");

    println!(
        "=== scenario={} seed={} ticks={} finite={} fresh_digest={} fresh_body={} {cuts_summary} ===",
        report.scenario.id(),
        report.seed,
        report.total_ticks,
        pass_fail(report.all_finite),
        pass_fail(report.fresh_replay_matches),
        pass_fail(report.fresh_body_state_matches),
    );
    if !report.all_finite {
        eprintln!("  ERROR: non-finite rigid-body state detected");
    }
    if let Some(tick) = report.first_fresh_mismatch {
        eprintln!("  ERROR: fresh replay digest diverged at tick {tick}");
    }
    if let Some(tick) = report.first_fresh_body_mismatch {
        eprintln!("  ERROR: fresh replay per-body state diverged at tick {tick}");
    }
    for cut in &report.snapshot_cuts {
        if let Some(tick) = cut.first_digest_mismatch {
            eprintln!("  ERROR: snapshot cut@{} digest diverged at tick {tick}", cut.cut_tick);
        }
        if let Some(tick) = cut.first_body_mismatch {
            eprintln!(
                "  ERROR: snapshot cut@{} per-body state diverged at tick {tick} (body_id={:?})",
                cut.cut_tick, cut.first_body_mismatch_id
            );
        }
    }

    for (idx, &digest) in report.trace.iter().enumerate() {
        let tick = idx as u32;
        if print_all_ticks || is_milestone_tick(report, tick) {
            println!("  tick={tick:04} digest=0x{digest:016x}");
        }
    }
}

fn ensure_parent_dir(path: &Path) -> io::Result<()> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)?;
    }
    Ok(())
}

fn write_trace_csv(path: &Path, reports: &[ReplayReport]) -> io::Result<()> {
    ensure_parent_dir(path)?;
    let file = File::create(path)?;
    let mut writer = BufWriter::new(file);
    writeln!(writer, "scenario,tick,digest_hex")?;
    for report in reports {
        for (idx, &digest) in report.trace.iter().enumerate() {
            writeln!(writer, "{},{idx},0x{digest:016x}", report.scenario.id())?;
        }
    }
    writer.flush()
}

fn write_body_trace_csv(path: &Path, reports: &[ReplayReport]) -> io::Result<()> {
    ensure_parent_dir(path)?;
    let file = File::create(path)?;
    let mut writer = BufWriter::new(file);
    writeln!(writer, "{BODY_TRACE_CSV_HEADER}")?;
    for report in reports {
        for step_rows in &report.body_trace {
            for row in step_rows {
                writeln!(writer, "{}", row.to_csv_line())?;
            }
        }
    }
    writer.flush()
}

#[derive(Serialize)]
struct JsonTickDigest {
    tick: u32,
    digest: String,
}

#[derive(Serialize)]
struct JsonScenarioSummary {
    scenario: &'static str,
    seed: u64,
    total_ticks: u32,
    initial_digest: String,
    final_digest: String,
    milestone_digests: Vec<JsonTickDigest>,
    body_row_count: usize,
    all_finite: bool,
    fresh_replay_matches: bool,
    first_fresh_mismatch: Option<u32>,
    fresh_body_state_matches: bool,
    first_fresh_body_mismatch: Option<u32>,
    snapshot_cuts: Vec<SnapshotCutReport>,
    passed: bool,
}

#[derive(Serialize)]
struct JsonSummary {
    tool: &'static str,
    rapier2d_version: &'static str,
    target_arch: &'static str,
    target_os: &'static str,
    fixed_hz: u32,
    fixed_dt: Real,
    seed: u64,
    seed_hex: String,
    total_ticks: u32,
    snapshot_cuts: Vec<u32>,
    body_trace_schema: &'static str,
    all_passed: bool,
    summary_trace_path: Option<String>,
    body_trace_path: Option<String>,
    scenarios: Vec<JsonScenarioSummary>,
}

fn build_json_summary(args: &CliArgs, reports: &[ReplayReport], all_passed: bool) -> JsonSummary {
    let scenarios = reports
        .iter()
        .map(|report| {
            let milestone_digests = summary_milestone_ticks(report)
                .into_iter()
                .map(|tick| JsonTickDigest { tick, digest: format!("{:016x}", report.trace[tick as usize]) })
                .collect();

            JsonScenarioSummary {
                scenario: report.scenario.id(),
                seed: report.seed,
                total_ticks: report.total_ticks,
                initial_digest: format!("{:016x}", report.initial_digest),
                final_digest: format!("{:016x}", report.final_digest),
                milestone_digests,
                body_row_count: report.body_row_count(),
                all_finite: report.all_finite,
                fresh_replay_matches: report.fresh_replay_matches,
                first_fresh_mismatch: report.first_fresh_mismatch,
                fresh_body_state_matches: report.fresh_body_state_matches,
                first_fresh_body_mismatch: report.first_fresh_body_mismatch,
                snapshot_cuts: report.snapshot_cuts.clone(),
                passed: report.all_passed(),
            }
        })
        .collect();

    JsonSummary {
        tool: "simivo-rapier-eval",
        rapier2d_version: RAPIER2D_VERSION,
        target_arch: env::consts::ARCH,
        target_os: env::consts::OS,
        fixed_hz: FIXED_HZ,
        fixed_dt: FIXED_DT,
        seed: args.seed,
        seed_hex: format!("0x{:08x}", args.seed),
        total_ticks: STANDARD_TICKS,
        snapshot_cuts: STANDARD_SNAPSHOT_CUTS.to_vec(),
        body_trace_schema: BODY_TRACE_CSV_HEADER,
        all_passed,
        summary_trace_path: args.dump_trace.as_ref().map(|p| p.display().to_string()),
        body_trace_path: args.dump_body_trace.as_ref().map(|p| p.display().to_string()),
        scenarios,
    }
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

    if !args.json_summary {
        let seed = args.seed;
        println!(
            "simivo-rapier-eval target={}-{} rapier2d={RAPIER2D_VERSION} fixed_hz={FIXED_HZ} \
             seed={seed} (0x{seed:08x}) ticks={STANDARD_TICKS}",
            env::consts::ARCH,
            env::consts::OS,
        );
    }

    let scenarios: Vec<ScenarioKind> = match args.scenario {
        ScenarioSelection::All => ScenarioKind::ALL.to_vec(),
        ScenarioSelection::Single(kind) => vec![kind],
    };

    let mut reports = Vec::with_capacity(scenarios.len());
    let mut all_ok = true;

    for scenario in scenarios {
        match verify_scenario(scenario, args.seed) {
            Ok(report) => {
                if !report.all_passed() {
                    all_ok = false;
                }
                if !args.json_summary {
                    print_report(&report, args.print_all_ticks);
                }
                reports.push(report);
            }
            Err(err) => {
                eprintln!(
                    "error: scenario {} (seed={}) failed JSON snapshot round-trip: {err}",
                    scenario.id(),
                    args.seed
                );
                return ExitCode::FAILURE;
            }
        }
    }

    if let Some(path) = args.dump_trace.as_deref() {
        if let Err(err) = write_trace_csv(path, &reports) {
            eprintln!("error: failed to write trace CSV '{}': {err}", path.display());
            return ExitCode::FAILURE;
        }
        if !args.json_summary {
            println!("wrote trace CSV: {}", path.display());
        }
    }

    if let Some(path) = args.dump_body_trace.as_deref() {
        if let Err(err) = write_body_trace_csv(path, &reports) {
            eprintln!("error: failed to write body trace CSV '{}': {err}", path.display());
            return ExitCode::FAILURE;
        }
        if !args.json_summary {
            println!("wrote body trace CSV: {}", path.display());
        }
    }

    if args.json_summary {
        let summary = build_json_summary(&args, &reports, all_ok);
        match serde_json::to_string_pretty(&summary) {
            Ok(json) => println!("{json}"),
            Err(err) => {
                eprintln!("error: failed to serialize JSON summary: {err}");
                return ExitCode::FAILURE;
            }
        }
    }

    if all_ok { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(tokens: &[&str]) -> Result<CliArgs, String> {
        parse_args_from(tokens.iter().map(|s| (*s).to_string()))
    }

    #[test]
    fn cli_defaults_match_r8_contract() {
        let args = parse(&[]).expect("empty args must parse");
        assert_eq!(args.seed, SEED_STANDARD);
        assert_eq!(args.scenario, ScenarioSelection::All);
        assert_eq!(args.dump_trace, None);
        assert_eq!(args.dump_body_trace, None);
        assert!(!args.json_summary);
        assert!(!args.print_all_ticks);
        assert!(!args.show_help);
    }

    #[test]
    fn cli_parses_all_r8_flags_and_seed_formats() {
        let args = parse(&[
            "--seed",
            "0x524F554E",
            "--scenario",
            "all",
            "--dump-trace",
            "/tmp/summary.csv",
            "--dump-body-trace",
            "/tmp/bodies.csv",
            "--json-summary",
        ])
        .expect("full R8 flags must parse");
        assert_eq!(args.seed, 1_380_930_894);
        assert_eq!(args.scenario, ScenarioSelection::All);
        assert_eq!(args.dump_trace, Some(PathBuf::from("/tmp/summary.csv")));
        assert_eq!(args.dump_body_trace, Some(PathBuf::from("/tmp/bodies.csv")));
        assert!(args.json_summary);

        let alt = parse(&["--seed", "1", "--scenario", "ramp-corridor-debris"]).expect("alt seed must parse");
        assert_eq!(alt.seed, 1);
        assert_eq!(alt.scenario, ScenarioSelection::Single(ScenarioKind::RampCorridorDebris));
    }

    #[test]
    fn cli_rejects_invalid_seed_and_scenario() {
        assert!(parse(&["--seed", "not-a-number"]).is_err());
        assert!(parse(&["--seed", "0xZZ"]).is_err());
        assert!(parse(&["--scenario", "invalid"]).is_err());
        assert!(parse(&["--dump-body-trace"]).is_err());
        assert!(parse(&["--unknown-flag"]).is_err());
    }
}
