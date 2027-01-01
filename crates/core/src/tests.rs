use super::*;

const STEP: Duration = Duration::from_millis(10);

#[derive(Default, Debug, PartialEq, Eq)]
struct Body {
    velocity: u64,
    position: u64,
    samples: Vec<(u64, u64)>,
}

struct Accelerate(u64);

impl Module<Body> for Accelerate {
    fn update(&mut self, body: &mut Body, tick: Tick) {
        assert_eq!(tick.step, STEP);
        body.velocity += self.0;
    }
}

fn simulation(limit: u32) -> Schedule<Body> {
    let mut schedule = Schedule::new(STEP, limit).unwrap();
    schedule.add_module(Accelerate(2)).add_module(|body: &mut Body, tick: Tick| {
        body.position += body.velocity;
        body.samples.push((tick.index, body.position));
    });
    schedule
}

#[test]
fn whole_frames_slices_and_explicit_ticks_share_the_same_order() {
    let mut single = Body::default();
    let mut split = Body::default();
    let mut manual = Body::default();
    let mut a = simulation(4);
    let mut b = simulation(4);
    let report = a.advance(&mut single, Duration::from_millis(43)).unwrap();
    assert_eq!(report, AdvanceReport { ticks: 4, dropped_ticks: 0, remainder: Duration::from_millis(3) });
    for millis in [0, 3, 7, 19, 1, 13] {
        b.advance(&mut split, Duration::from_millis(millis)).unwrap();
    }
    simulation(1).run_ticks(&mut manual, 4).unwrap();

    assert_eq!(single.samples, [(1, 2), (2, 6), (3, 12), (4, 20)]);
    assert_eq!(single, split);
    assert_eq!(single, manual);
    let finish = Duration::from_millis(7);
    assert_eq!(a.advance(&mut single, finish).unwrap().ticks, 1);
    assert_eq!(b.advance(&mut split, finish).unwrap().ticks, 1);
    assert_eq!(single, split);
}

#[test]
fn pause_preserves_the_fraction_and_allows_explicit_steps() {
    let mut schedule = simulation(1);
    let mut body = Body::default();
    let partial = schedule.advance(&mut body, Duration::from_millis(9)).unwrap();
    schedule.pause();
    assert!(schedule.is_paused());
    assert_eq!(schedule.advance(&mut body, Duration::MAX).unwrap(), partial);
    assert_eq!(schedule.completed_ticks(), 0);
    schedule.run_ticks(&mut body, 2).unwrap();
    assert!(schedule.is_paused());
    schedule.resume();
    assert!(!schedule.is_paused());
    let report = schedule.advance(&mut body, Duration::from_millis(1)).unwrap();
    assert_eq!(report, AdvanceReport { ticks: 1, dropped_ticks: 0, remainder: Duration::ZERO });
    assert_eq!(body.samples, [(1, 2), (2, 6), (3, 12)]);
}

#[test]
fn overload_drops_whole_steps_without_debt_or_index_gaps() {
    let mut schedule = simulation(2);
    let mut body = Body::default();
    let report = schedule.advance(&mut body, Duration::from_millis(57)).unwrap();
    assert_eq!(report, AdvanceReport { ticks: 2, dropped_ticks: 3, remainder: Duration::from_millis(7) });
    assert_eq!(schedule.advance(&mut body, Duration::ZERO).unwrap().ticks, 0);
    schedule.advance(&mut body, Duration::from_millis(3)).unwrap();
    assert_eq!(body.samples, [(1, 2), (2, 6), (3, 12)]);
}

#[test]
fn full_duration_range_uses_exact_integer_arithmetic() {
    let nanos = Duration::from_nanos(1);
    let mut small = Schedule::new(nanos, 1).unwrap();
    let report = small.advance(&mut (), Duration::MAX).unwrap();
    assert_eq!(report.dropped_ticks, Duration::MAX.as_nanos() - 1);
    assert_eq!(small.completed_ticks(), 1);

    let mut large = Schedule::new(Duration::MAX, 1).unwrap();
    let partial = Duration::MAX - nanos;
    large.advance(&mut (), partial).unwrap();
    let report = large.advance(&mut (), Duration::MAX).unwrap();
    assert_eq!(report, AdvanceReport { ticks: 1, dropped_ticks: 0, remainder: partial });
}

#[test]
fn zero_settings_are_rejected() {
    assert_eq!(Schedule::<()>::new(Duration::ZERO, 1).err(), Some(ScheduleError::ZeroStep));
    assert_eq!(Schedule::<()>::new(STEP, 0).err(), Some(ScheduleError::ZeroCatchUpLimit));
}

#[test]
fn tick_overflow_rejects_the_entire_batch_before_mutation() {
    let mut schedule = simulation(2);
    let mut body = Body::default();
    schedule.completed = u64::MAX - 1;
    schedule.advance(&mut body, Duration::from_millis(1)).unwrap();
    assert_eq!(schedule.advance(&mut body, 2 * STEP), Err(ScheduleError::TickOverflow));
    assert_eq!(schedule.completed_ticks(), u64::MAX - 1);
    assert_eq!(body, Body::default());
    schedule.advance(&mut body, Duration::from_millis(9)).unwrap();
    assert_eq!(body.samples, [(u64::MAX, 2)]);
    schedule.run_ticks(&mut body, 0).unwrap();
    assert_eq!(schedule.run_ticks(&mut body, 1), Err(ScheduleError::TickOverflow));
}
