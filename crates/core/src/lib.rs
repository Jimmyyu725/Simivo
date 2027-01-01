//! Serial, fixed-step simulation. The host owns the state and supplies all time.
//!
//! ```
//! use simivo_core::{Schedule, Tick};
//! use std::time::Duration;
//!
//! let mut position = 0;
//! let mut schedule = Schedule::new(Duration::from_millis(10), 4)?;
//! schedule.add_module(|x: &mut i32, _: Tick| *x += 3);
//! let frame = schedule.advance(&mut position, Duration::from_millis(25))?;
//! assert_eq!((position, frame.ticks, frame.remainder), (6, 2, Duration::from_millis(5)));
//! # Ok::<(), simivo_core::ScheduleError>(())
//! ```

#![forbid(unsafe_code)]

pub mod stagger;

use std::fmt;
use std::time::Duration;

/// One simulation update, identical for every module in the tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tick {
    /// Starts at one. Dropped time never consumes an index.
    pub index: u64,
    /// Fixed simulation interval, not the host frame duration.
    pub step: Duration,
}

/// One stage of a tick. Later modules see earlier writes to the host's state.
///
/// Functions and closures with this signature are modules too. A schedule may
/// be shared by a threaded host, but always calls its modules sequentially.
pub trait Module<S>: Send + Sync {
    /// Update the borrowed host state for exactly one fixed step.
    fn update(&mut self, state: &mut S, tick: Tick);
}

impl<S, F: FnMut(&mut S, Tick) + Send + Sync> Module<S> for F {
    fn update(&mut self, state: &mut S, tick: Tick) {
        self(state, tick);
    }
}

/// Outcome of one call to [`Schedule::advance`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdvanceReport {
    /// Number of ticks actually executed.
    pub ticks: u32,
    /// Whole intervals discarded by the catch-up limit, not queued for later.
    pub dropped_ticks: u128,
    /// Time carried into the next frame, always less than the fixed step.
    pub remainder: Duration,
}

/// Configuration and clock errors are reported before any module runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScheduleError {
    /// The configured interval is zero.
    ZeroStep,
    /// No simulation work would be permitted per frame.
    ZeroCatchUpLimit,
    /// The requested batch would run past the last representable tick.
    TickOverflow,
}

impl fmt::Display for ScheduleError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::ZeroStep => "the fixed step must be positive",
            Self::ZeroCatchUpLimit => "the catch-up limit must be positive",
            Self::TickOverflow => "the simulation tick index would exceed u64::MAX",
        })
    }
}

impl std::error::Error for ScheduleError {}

/// A fixed-step clock and an ordered list of modules over host state `S`.
pub struct Schedule<S> {
    modules: Vec<Box<dyn Module<S>>>,
    step: Duration,
    max_catch_up: u32,
    completed: u64,
    remainder: Duration,
    paused: bool,
}

impl<S> Schedule<S> {
    /// Start unpaused at tick zero. Both arguments must be positive.
    pub fn new(step: Duration, max_catch_up: u32) -> Result<Self, ScheduleError> {
        if step.is_zero() {
            return Err(ScheduleError::ZeroStep);
        }
        if max_catch_up == 0 {
            return Err(ScheduleError::ZeroCatchUpLimit);
        }
        Ok(Self { modules: Vec::new(), step, max_catch_up, completed: 0, remainder: Duration::ZERO, paused: false })
    }

    /// Append a module. Each tick runs all modules in registration order.
    pub fn add_module(&mut self, module: impl Module<S> + 'static) -> &mut Self {
        self.modules.push(Box::new(module));
        self
    }

    /// Ignore subsequent frame durations without losing the current fraction.
    pub fn pause(&mut self) {
        self.paused = true;
    }

    /// Accept new frame durations again. Paused time is not replayed.
    pub fn resume(&mut self) {
        self.paused = false;
    }

    /// Whether [`Self::advance`] ignores incoming time.
    pub fn is_paused(&self) -> bool {
        self.paused
    }

    /// The invariant interval delivered to every module.
    pub fn step_duration(&self) -> Duration {
        self.step
    }

    /// Number of fully executed ticks from both manual and frame updates.
    pub fn completed_ticks(&self) -> u64 {
        self.completed
    }

    /// Execute exactly `count` ticks, even while paused. This explicit operation
    /// bypasses the catch-up limit and leaves the partial frame untouched.
    pub fn run_ticks(&mut self, state: &mut S, count: u32) -> Result<(), ScheduleError> {
        let end = self.completed.checked_add(u64::from(count)).ok_or(ScheduleError::TickOverflow)?;
        while self.completed < end {
            let tick = Tick { index: self.completed + 1, step: self.step };
            for module in &mut self.modules {
                module.update(state, tick);
            }
            self.completed = tick.index;
        }
        Ok(())
    }

    /// Consume one host frame, discarding excess whole steps beyond the limit.
    /// When paused, ignore the frame entirely and report the existing remainder.
    pub fn advance(&mut self, state: &mut S, elapsed: Duration) -> Result<AdvanceReport, ScheduleError> {
        if self.paused {
            return Ok(AdvanceReport { ticks: 0, dropped_ticks: 0, remainder: self.remainder });
        }

        // Even two maximal Durations fit in u128 nanoseconds. Divide before
        // narrowing so a long stall costs at most max_catch_up updates.
        let total = self.remainder.as_nanos() + elapsed.as_nanos();
        let step = self.step.as_nanos();
        let due = total / step;
        let ticks = due.min(u128::from(self.max_catch_up)) as u32;
        self.run_ticks(state, ticks)?;
        self.remainder = Duration::from_nanos_u128(total % step);
        Ok(AdvanceReport { ticks, dropped_ticks: due - u128::from(ticks), remainder: self.remainder })
    }
}

#[cfg(test)]
mod tests;
