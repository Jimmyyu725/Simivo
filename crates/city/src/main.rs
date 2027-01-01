//! A single, closed-loop world: traffic, ECS, spatial feedback and one completed GPU frame per tick.

mod display;
mod memory;

use display::Display;
use simivo::core::Schedule;
use simivo::gpu::Headless;
use simivo_city::{City, SEED, STEP};
use std::error::Error;
use std::fs::{File, read_to_string};
use std::io::{BufWriter, Write};
use std::time::Instant;

// Track live allocations made via Rust's global allocator, not device or driver memory.
#[global_allocator]
static ALLOC: &stats_alloc::StatsAlloc<std::alloc::System> = &stats_alloc::INSTRUMENTED_SYSTEM;

const CYCLE: u64 = 300;
const PHASES: [&str; 5] = ["normal", "congestion", "hotspot_a", "hotspot_b", "recovery"];
const HEADER: &str = "tick,entities,vehicles,queued,moving,arrived,backlog,state_hash,phase,seed,mode,wall_ns,frame_ns,sim_ns,traffic_ns,ecs_ns,space_ns,hash_ns,gpu_ns,verify_ns,queue_max,trees,lookups,rerouted,queries,candidates,p95_candidates,hottest,hits,visible,rss_kib,hwm_kib,max_candidates,hub_a,hub_b,index_ns,filter_ns,digest_ns,road_ns,select_ns,commit_ns,anon_kib,dirty_kib,cgroup_bytes,live_bytes,live_allocs";

fn memory_kib() -> (u64, u64) {
    // Linux exposes resident size and process high-water mark in KiB.
    let status = read_to_string("/proc/self/status").unwrap_or_default();
    let field =
        |key| status.lines().find_map(|s| s.strip_prefix(key)?.split_whitespace().next()?.parse().ok()).unwrap_or(0);
    (field("VmRSS:"), field("VmHWM:"))
}

fn main() -> Result<(), Box<dyn Error>> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if !(4..=6).contains(&args.len()) {
        return Err(
            "usage: simivo-city small|medium|large baseline|parallel|indexed|packed|optimized|hot|hold CYCLES NEW.csv [MIN_WALL_SECONDS [QUERIES]]"
                .into(),
        );
    }
    let (entities, vehicles) = match args[0].as_str() {
        "small" => (4096, 410),
        "medium" => (100_000, 10_000),
        "large" => (1_000_000, 100_000),
        _ => return Err("invalid population".into()),
    };
    let mode = args[1].as_str();
    let cycles: u64 = args[2].parse()?;
    let seconds = args.get(4).map_or(Ok(0), |s| s.parse::<u64>())?;
    let queries = args.get(5).map_or(Ok(32), |s| s.parse::<usize>())?;
    if !matches!(queries, 32 | 320 | 3200 | 32000) || (queries != 32 && mode != "hot") {
        return Err("only hot supports 320, 3200 or 32000 queries instead of 32".into());
    }
    if cycles == 0
        || cycles > 10000
        || seconds > 86400
        || !matches!(mode, "baseline" | "parallel" | "indexed" | "packed" | "optimized" | "hot" | "hold")
    {
        return Err("invalid mode, cycle count or duration".into());
    }
    let mut csv = BufWriter::new(File::create_new(&args[3])?);
    writeln!(csv, "{HEADER}")?;
    let setup = Instant::now();
    let gpu = Headless::new()?;
    let info = gpu.device.adapter_info();
    eprintln!("device={} backend={:?} kind={:?} size={:?}", info.name, info.backend, info.device_type, display::SIZE);
    let mut display = Display::new(&gpu, entities, vehicles, matches!(mode, "packed" | "optimized" | "hot" | "hold"))?;
    let mut city = City::new(entities, vehicles, mode, queries)?;
    let mut schedule = Schedule::new(STEP, 1)?;
    schedule.add_module(City::step);
    eprintln!(
        "seed={SEED} mode={mode} entities={entities} vehicles={vehicles} setup_ms={}",
        setup.elapsed().as_millis()
    );
    let start = Instant::now();
    for tick in 1_u64.. {
        let frame = Instant::now();
        schedule.run_ticks(&mut city, 1)?;
        let before_draw = Instant::now();
        display.draw(city.points(), tick)?;
        let done = Instant::now();
        let sim_ns = (before_draw - frame).as_nanos();
        let gpu_ns = (done - before_draw).as_nanos();
        let frame_ns = (done - frame).as_nanos();
        let backlog = tick.checked_sub(schedule.completed_ticks()).expect("clock advanced too far");
        assert_eq!(backlog, 0);
        let mut visible = -1_i64;
        let mut verify_ns = 0;
        if tick == 1 || tick.is_multiple_of(30) {
            city.audit(tick);
            visible = display.verify(city.points())? as i64;
            verify_ns = done.elapsed().as_nanos();
        }
        let (rss, hwm) = memory_kib();
        let [index_ns, filter_ns, digest_ns] = city.space_timings();
        let [road_ns, select_ns, commit_ns] = city.traffic_timings();
        let (anon, dirty, cgroup, live, blocks) = if visible >= 0 {
            let [_, _, anon, dirty, cgroup] = memory::sample();
            let stats = ALLOC.stats();
            (
                anon,
                dirty,
                cgroup,
                stats.bytes_allocated.saturating_sub(stats.bytes_deallocated),
                stats.allocations.saturating_sub(stats.deallocations),
            )
        } else {
            (0, 0, 0, 0, 0)
        };
        let phase = PHASES[((tick - 1) % CYCLE / 60) as usize];
        let s = *city.sample();
        let t = s.traffic;
        let q = s.space;
        let density = city.density();
        let wall_ns = start.elapsed().as_nanos();
        writeln!(
            csv,
            "{tick},{entities},{vehicles},{},{},{},{backlog},{:016x},{phase},{SEED},{mode},{wall_ns},{frame_ns},{sim_ns},{},{},{},{},{gpu_ns},{verify_ns},{},{},{},{},{},{},{},{},{},{visible},{rss},{hwm},{},{},{},{index_ns},{filter_ns},{digest_ns},{road_ns},{select_ns},{commit_ns},{anon},{dirty},{cgroup},{live},{blocks}",
            t.queued,
            t.moving,
            t.arrived,
            s.hash,
            s.traffic_ns,
            s.ecs_ns,
            s.space_ns,
            s.hash_ns,
            t.max_queue,
            t.trees,
            t.lookups,
            t.rerouted,
            q.queries,
            q.candidates,
            q.p95,
            q.hottest,
            q.hits,
            q.max_candidates,
            density[2525],
            density[7575]
        )?;
        if tick.is_multiple_of(60) {
            csv.flush()?;
        }
        if tick.is_multiple_of(CYCLE) {
            eprintln!(
                "tick={tick} wall_s={:.3} rss_kib={rss} hwm_kib={hwm} state={:016x} row_frames={}",
                start.elapsed().as_secs_f64(),
                s.hash,
                city.row_frames()
            );
            if tick >= cycles * CYCLE && start.elapsed().as_secs() >= seconds {
                break;
            }
        }
    }
    Ok(())
}
