//! Compare immediate, in-phase updates with budgeted, staggered updates.
//! From the core crate: cargo run --release --example stagger

use simivo_core::stagger::{Report, Stagger, Work};

const PERIODS: [u64; 6] = [1, 2, 4, 8, 16, 32];
const BASE: usize = 2048 * PERIODS.len();
const BURST: usize = 1024 * PERIODS.len();
const BUDGET: usize = 4608;
// Both cohorts run for whole cycles, so moving a release within its cycle
// changes when it executes, never the input or number of updates.
const SHOCK_AFTER: u64 = 192;
const TICKS: u64 = 256;

#[derive(Clone, Copy)]
struct Stream {
    id: u64,
    period: u64,
    start: u64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Output {
    count: u64,
    value: u64,
}

impl Output {
    fn update(&mut self, stream: Stream, due: u64) {
        let cycle = (due - stream.start) / stream.period;
        assert_eq!(cycle, self.count, "missing or repeated cycle for ID {}", stream.id);
        let input = stream.id.wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ cycle;
        self.value = self.value.rotate_left(13).wrapping_add(input);
        self.count += 1;
    }
}

#[derive(Default)]
struct Metrics {
    released: u64,
    executed: u64,
    peak_released: usize,
    peak_executed: usize,
    peak_backlog: u128,
    oldest_age: u64,
}

impl Metrics {
    fn record(&mut self, report: Report) {
        assert!(report.executed <= BUDGET);
        self.released += report.released as u64;
        self.executed += report.executed as u64;
        assert_eq!(report.backlog, u128::from(self.released - self.executed));
        self.peak_released = self.peak_released.max(report.released);
        self.peak_executed = self.peak_executed.max(report.executed);
        self.peak_backlog = self.peak_backlog.max(report.backlog);
        self.oldest_age = self.oldest_age.max(report.oldest_age.unwrap_or(0));
    }
}

fn main() {
    let streams: Vec<_> = (0..BASE + BURST)
        .map(|i| Stream {
            id: (i as u64 + 1) * 8,
            period: PERIODS[i % PERIODS.len()],
            start: if i < BASE { 1 } else { SHOCK_AFTER + 1 },
        })
        .collect();
    let mut sync = vec![Output::default(); streams.len()];
    let mut staggered = sync.clone();
    let mut schedule = Stagger::new(streams.len(), BUDGET).unwrap();
    let mut execute = |work: Work| {
        let i = (work.id / 8 - 1) as usize;
        let stream = streams[i];
        assert_eq!((work.id, work.period), (stream.id, stream.period));
        staggered[i].update(stream, work.due);
    };

    let mut sync_peak = 0_u64;
    let mut sync_total = 0_u64;
    let mut phases = [0_usize; 8];
    let mut metrics = Metrics::default();
    println!("ticks={TICKS} id_stride=8 base={BASE} shock_after={SHOCK_AFTER} added={BURST} budget={BUDGET}");
    for tick in 1..=TICKS {
        let mut due = 0_u64;
        for (&stream, output) in streams.iter().zip(&mut sync) {
            if tick == stream.start {
                let first = schedule.register(stream.id, stream.period).unwrap();
                if stream.period == 8 {
                    phases[(first - stream.start) as usize] += 1;
                }
            }
            // Independent reference: all streams fire at the start of each cycle.
            if tick >= stream.start && (tick - stream.start).is_multiple_of(stream.period) {
                output.update(stream, tick);
                due += 1;
            }
        }
        sync_total += due;
        sync_peak = sync_peak.max(due);
        metrics.record(schedule.advance(&mut execute).unwrap());
        if tick == SHOCK_AFTER {
            println!(
                "stage=before_shock sync_peak={sync_peak} staggered_peak={} peak_backlog={}",
                metrics.peak_released, metrics.peak_backlog
            );
        }
    }

    let min_phase = phases.iter().min().unwrap();
    let max_phase = phases.iter().max().unwrap();
    assert!(*min_phase > 0);
    println!("period=8 phase_min={min_phase} phase_max={max_phase}");
    let debt = metrics.released - metrics.executed;
    assert!(debt > 0 && metrics.oldest_age > 0);
    let drain_calls = debt.div_ceil(BUDGET as u64);
    for _ in 0..drain_calls {
        let report = schedule.drain(&mut execute);
        assert_eq!((report.tick, report.released), (TICKS, 0));
        metrics.record(report);
    }
    assert_eq!((metrics.released, metrics.executed), (sync_total, sync_total));
    assert!(metrics.peak_released < sync_peak as usize);
    let mut checksum = 0_u64;
    for (i, (a, b)) in sync.iter().zip(&staggered).enumerate() {
        assert_eq!(a, b, "result mismatch for ID {}", streams[i].id);
        checksum = checksum.rotate_left(7) ^ b.value;
    }

    println!("mode=sync peak_released={sync_peak} peak_executed={sync_peak} total={sync_total}");
    println!(
        "mode=staggered peak_released={} peak_executed={} peak_backlog={} oldest_age_ticks={}",
        metrics.peak_released, metrics.peak_executed, metrics.peak_backlog, metrics.oldest_age
    );
    println!(
        "drain_calls={drain_calls} drained={debt} final_backlog={} released={} executed={}",
        metrics.released - metrics.executed,
        metrics.released,
        metrics.executed
    );
    println!("counts_equal=true results_equal=true checksum={checksum:016x}");
}
