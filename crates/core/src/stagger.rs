//! Budgeted periodic work on a one-based simulation clock.
//!
//! Register streams between ticks. Call [`Stagger::advance`] once per executed
//! simulation tick, not once per frame. Each stream owns just its next unserved
//! deadline: later releases are implicit, even under sustained overload.
//! A sparse phase histogram counts arrivals without visiting every stream.

use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, binary_heap::PeekMut};
use std::fmt;

/// A single release. Ordering is by original deadline, then stable ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Work {
    pub due: u64,
    pub id: u64,
    pub period: u64,
}

/// Per-call counts and the remaining debt after serving the budget.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    pub tick: u64,
    pub released: usize,
    pub executed: usize,
    /// Counts releases, not just distinct streams.
    pub backlog: u128,
    /// Simulation ticks since the oldest outstanding deadline, if any.
    pub oldest_age: Option<u64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StaggerError {
    ZeroBudget,
    ZeroPeriod,
    DuplicateId,
    Full,
    TickOverflow,
}

impl fmt::Display for StaggerError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::ZeroBudget => "the work budget must be positive",
            Self::ZeroPeriod => "the release period must be positive",
            Self::DuplicateId => "the stream ID is already registered",
            Self::Full => "the stream limit has been reached",
            Self::TickOverflow => "the tick would exceed u64::MAX",
        })
    }
}

impl std::error::Error for StaggerError {}

// SplitMix64: mix the full ID before reducing it, including for powers of two.
fn phase(id: u64, period: u64) -> u64 {
    let mut x = id.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    (x ^ (x >> 31)) % period
}

/// Fixed stream limit and callback budget. Only registration allocates.
/// For N streams and P distinct periods, advancing costs O((P + budget)
/// log(N + 1)) time and the entire scheduler occupies O(N) space.
pub struct Stagger {
    limit: usize,
    budget: usize,
    tick: u64,
    backlog: u128,
    ids: BTreeSet<u64>,
    releases: BTreeMap<u64, BTreeMap<u64, usize>>,
    next: BinaryHeap<Reverse<Work>>,
}

impl Stagger {
    /// Start at tick zero. Each callback consumes one unit of budget.
    pub fn new(limit: usize, budget: usize) -> Result<Self, StaggerError> {
        if budget == 0 {
            return Err(StaggerError::ZeroBudget);
        }
        Ok(Self {
            limit,
            budget,
            tick: 0,
            backlog: 0,
            ids: BTreeSet::new(),
            releases: BTreeMap::new(),
            next: BinaryHeap::new(),
        })
    }

    /// Return the first deadline, in the next `period` ticks. The phase is
    /// relative to registration; no work is charged for ticks already elapsed.
    pub fn register(&mut self, id: u64, period: u64) -> Result<u64, StaggerError> {
        if period == 0 {
            return Err(StaggerError::ZeroPeriod);
        }
        if self.ids.len() == self.limit {
            return Err(StaggerError::Full);
        }
        let due = self
            .tick
            .checked_add(phase(id, period) + 1)
            .ok_or(StaggerError::TickOverflow)?;
        if !self.ids.insert(id) {
            return Err(StaggerError::DuplicateId);
        }
        let slots = self.releases.entry(period).or_default();
        *slots.entry(due % period).or_default() += 1;
        self.next.push(Reverse(Work { due, id, period }));
        Ok(due)
    }

    /// Release one tick of work and serve at most one budget, oldest first.
    pub fn advance(&mut self, run: impl FnMut(Work)) -> Result<Report, StaggerError> {
        self.tick = self.tick.checked_add(1).ok_or(StaggerError::TickOverflow)?;
        let released = self
            .releases
            .iter()
            .map(|(&period, slots)| slots.get(&(self.tick % period)).copied().unwrap_or(0))
            .sum();
        Ok(self.serve(released, run))
    }

    /// Serve one more budget without advancing time or releasing new work.
    /// Repeat until the report's backlog is zero. Advancing may then resume.
    pub fn drain(&mut self, run: impl FnMut(Work)) -> Report {
        self.serve(0, run)
    }

    fn serve(&mut self, released: usize, mut run: impl FnMut(Work)) -> Report {
        self.backlog += released as u128;
        let mut executed = 0;
        while executed < self.budget && self.backlog != 0 {
            let mut head = self.next.peek_mut().expect("debt has a deadline");
            let work = head.0;
            debug_assert!(work.due <= self.tick);
            run(work);
            self.backlog -= 1;
            executed += 1;
            // Advance from the deadline, not the service tick. A late stream
            // can be due again immediately. Never wrap a deadline to tick zero.
            if let Some(due) = work.due.checked_add(work.period) {
                head.0.due = due;
            } else {
                PeekMut::pop(head);
            }
        }
        let oldest_age = self.next.peek().and_then(|w| self.tick.checked_sub(w.0.due));
        Report { tick: self.tick, released, executed, backlog: self.backlog, oldest_age }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strided_ids_cover_all_eight_phases() {
        let mut schedule = Stagger::new(4096, 1).unwrap();
        let mut counts = [0; 8];
        for i in 0..4096 {
            let due = schedule.register(i * 8, 8).unwrap();
            counts[(due - 1) as usize] += 1;
        }
        assert!(counts.iter().all(|&n| (384..=640).contains(&n)), "{counts:?}");
    }

    #[test]
    fn sparse_periods_start_relative_to_registration_even_after_idle_ticks() {
        let mut schedule = Stagger::new(2, 3).unwrap();
        for _ in 0..3 {
            let idle = schedule.advance(|_| panic!("no streams yet")).unwrap();
            assert_eq!((idle.released, idle.executed, idle.oldest_age), (0, 0, None));
        }
        let first = schedule.register(80, 7).unwrap();
        assert!((4..=10).contains(&first));
        let distant = schedule.register(40, u64::MAX / 2).unwrap();
        assert!(distant > 24);
        let mut deadlines = Vec::new();
        for _ in 0..21 {
            let report = schedule.advance(|w| deadlines.push(w.due)).unwrap();
            assert_eq!((report.backlog, report.oldest_age), (0, None));
        }
        assert_eq!(deadlines, [first, first + 7, first + 14]);
    }

    #[test]
    fn overload_matches_explicit_releases_in_both_registration_orders() {
        let mut streams = [(40, 1), (8, 2), (24, 3), (16, 1), (32, 8)];
        let mut expected = Vec::new();
        for &(id, period) in &streams {
            for due in 1..=96 {
                if (due - 1) % period == phase(id, period) {
                    expected.push(Work { due, id, period });
                }
            }
        }
        expected.sort_unstable();
        for _ in 0..2 {
            let mut schedule = Stagger::new(streams.len(), 2).unwrap();
            for (id, period) in streams {
                schedule.register(id, period).unwrap();
            }
            let mut actual = Vec::new();
            for tick in 1..=96 {
                let report = schedule.advance(|w| actual.push(w)).unwrap();
                let released = expected.iter().filter(|w| w.due == tick).count();
                let total = expected.partition_point(|w| w.due <= tick);
                assert_eq!((report.tick, report.released, report.executed), (tick, released, 2));
                assert_eq!(report.backlog, (total - actual.len()) as u128);
                let age = expected.get(actual.len()).and_then(|w| tick.checked_sub(w.due));
                assert_eq!(report.oldest_age, age);
            }
            assert_eq!(schedule.next.len(), streams.len());
            for _ in actual.len()..expected.len() {
                let report = schedule.drain(|w| actual.push(w));
                assert_eq!((report.tick, report.released), (96, 0));
                assert!((1..=2).contains(&report.executed));
                if report.backlog == 0 {
                    break;
                }
            }
            assert_eq!(actual, expected);
            let empty = schedule.drain(|_| panic!("unexpected work"));
            assert_eq!((empty.backlog, empty.oldest_age), (0, None));
            streams.reverse();
        }
    }

    #[test]
    fn late_registration_does_not_backfill_or_displace_older_work() {
        let mut schedule = Stagger::new(3, 1).unwrap();
        schedule.register(2, 1).unwrap();
        schedule.register(3, 1).unwrap();
        let first = schedule.advance(|w| assert_eq!(w.id, 2)).unwrap();
        assert_eq!((first.backlog, first.oldest_age), (1, Some(0)));
        assert_eq!(schedule.register(1, 1), Ok(2));
        let second = schedule.advance(|w| assert_eq!((w.due, w.id), (1, 3))).unwrap();
        assert_eq!((second.released, second.backlog), (3, 3));
        for id in 1..=3 {
            schedule.drain(|w| assert_eq!((w.due, w.id), (2, id)));
        }
        let resumed = schedule.advance(|w| assert_eq!((w.due, w.id), (3, 1))).unwrap();
        assert_eq!((resumed.tick, resumed.backlog), (3, 2));
    }

    #[test]
    fn invalid_input_and_clock_exhaustion_do_not_corrupt_debt() {
        use StaggerError::*;

        assert!(matches!(Stagger::new(1, 0), Err(ZeroBudget)));
        let mut schedule = Stagger::new(2, 1).unwrap();
        schedule.tick = u64::MAX - 1;
        assert_eq!(schedule.register(1, 0), Err(ZeroPeriod));
        assert_eq!(schedule.register(1, 1), Ok(u64::MAX));
        assert_eq!(schedule.register(1, 1), Err(DuplicateId));
        assert_eq!(schedule.register(2, 1), Ok(u64::MAX));
        assert_eq!(schedule.register(3, 1), Err(Full));
        let last = schedule.advance(|w| assert_eq!(w.id, 1)).unwrap();
        assert_eq!((last.released, last.backlog), (2, 1));
        assert_eq!(schedule.advance(|_| panic!("overflow")), Err(TickOverflow));
        let end = schedule.drain(|w| assert_eq!(w.id, 2));
        assert_eq!((end.backlog, end.oldest_age), (0, None));
    }
}
