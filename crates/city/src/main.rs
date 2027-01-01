//! A single, closed-loop world: traffic, ECS, spatial feedback and one completed GPU frame per tick.

mod display;
mod memory;
mod population;
mod space;
mod traffic;

use display::Display;
use population::Population;
use simivo::core::{Schedule, Tick};
use simivo::gpu::Headless;
use space::Space;
use std::error::Error;
use std::fs::{File, read_to_string};
use std::io::{BufWriter, Write};
use std::time::{Duration, Instant};
use traffic::Traffic;

// Track live allocations made via Rust's global allocator, not device or driver memory.
#[global_allocator]
static ALLOC: &stats_alloc::StatsAlloc<std::alloc::System> = &stats_alloc::INSTRUMENTED_SYSTEM;

const SEED: u32 = 0x1357_9bdf;
const STEP: Duration = Duration::from_millis(20);
const CYCLE: u64 = 300;
const PHASES: [&str; 5] = ["normal", "congestion", "hotspot_a", "hotspot_b", "recovery"];
const HEADER: &str = "tick,entities,vehicles,queued,moving,arrived,backlog,state_hash,phase,seed,mode,wall_ns,frame_ns,sim_ns,traffic_ns,ecs_ns,space_ns,hash_ns,gpu_ns,verify_ns,queue_max,trees,lookups,rerouted,queries,candidates,p95_candidates,hottest,hits,visible,rss_kib,hwm_kib,max_candidates,hub_a,hub_b,index_ns,filter_ns,digest_ns,road_ns,select_ns,commit_ns,anon_kib,dirty_kib,cgroup_bytes,live_bytes,live_allocs";

#[derive(Clone, Copy, Debug, Default)]
struct Sample {
    traffic: traffic::Stats,
    space: space::Stats,
    hash: u64,
    traffic_ns: u128,
    ecs_ns: u128,
    space_ns: u128,
    hash_ns: u128,
}

struct City {
    population: Population,
    traffic: Traffic,
    space: Space,
    vehicles: usize,
    sample: Sample,
}

impl City {
    fn new(entities: usize, vehicles: usize, mode: &str, queries: usize) -> Result<Self, String> {
        let mut traffic = Traffic::new(vehicles, SEED);
        let pool = if matches!(mode, "parallel" | "indexed" | "optimized" | "hot" | "hold") {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(4).build().map_err(|e| e.to_string())?;
            Some(std::sync::Arc::new(pool))
        } else {
            None
        };
        traffic.hold_recovery(mode == "hold");
        let space = if matches!(mode, "hot" | "hold") {
            let workers = pool.as_ref().unwrap().clone();
            traffic.set_pool(workers.clone());
            Space::hot(entities, vehicles, queries, workers)
        } else if mode == "optimized" {
            traffic.set_pool(pool.as_ref().unwrap().clone());
            Space::adaptive(entities, vehicles)
        } else {
            Space::new(entities, vehicles, mode == "indexed")
        };
        Ok(Self {
            population: Population::new(entities, SEED, pool),
            traffic,
            space,
            vehicles,
            sample: Sample::default(),
        })
    }

    fn step(&mut self, tick: Tick) {
        assert_eq!(tick.step, STEP);
        let start = Instant::now();
        // Use the previous committed pedestrian snapshot; the first tick has no history.
        let traffic = self.traffic.tick(tick.index, self.space.density());
        let nodes = self.traffic.nodes();
        assert_eq!(nodes.len(), self.vehicles);
        assert_eq!(traffic.queued + traffic.moving + traffic.arrived, self.vehicles);
        let after_traffic = Instant::now();
        self.population.step(tick.index, nodes);
        let after_ecs = Instant::now();
        let points = &self.population.points;
        let space = self.space.update(points, tick.index);
        let after_space = Instant::now();
        // Ordered over permanent IDs, independent of worker scheduling and GPU atomics.
        let mut hash = self.traffic.digest() ^ space.digest.rotate_left(17);
        for point in points {
            let xy = (point.x as u64) << 32 | point.y as u64;
            hash = (hash ^ xy).wrapping_mul(0x0100_0000_01b3);
        }
        self.sample = Sample {
            traffic,
            space,
            hash,
            traffic_ns: (after_traffic - start).as_nanos(),
            ecs_ns: (after_ecs - after_traffic).as_nanos(),
            space_ns: (after_space - after_ecs).as_nanos(),
            hash_ns: after_space.elapsed().as_nanos(),
        };
    }

    fn audit(&mut self, tick: u64) {
        self.traffic.verify();
        self.population.verify(self.traffic.nodes());
        self.space.verify(&self.population.points, tick);
    }
}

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
        display.draw(&city.population.points, tick)?;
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
            visible = display.verify(&city.population.points)? as i64;
            verify_ns = done.elapsed().as_nanos();
        }
        let (rss, hwm) = memory_kib();
        let [index_ns, filter_ns, digest_ns] = city.space.timings();
        let [road_ns, select_ns, commit_ns] = city.traffic.timings();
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
        let s = city.sample;
        let t = s.traffic;
        let q = s.space;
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
            city.space.density()[2525],
            city.space.density()[7575]
        )?;
        if tick.is_multiple_of(60) {
            csv.flush()?;
        }
        if tick.is_multiple_of(CYCLE) {
            eprintln!(
                "tick={tick} wall_s={:.3} rss_kib={rss} hwm_kib={hwm} state={:016x} row_frames={}",
                start.elapsed().as_secs_f64(),
                s.hash,
                city.space.row_frames
            );
            if tick >= cycles * CYCLE && start.elapsed().as_secs() >= seconds {
                break;
            }
        }
    }
    Ok(())
}
