//! Deterministic, host-driven AI building blocks for Simivo.
//!
//! `simivo-ai` uses only the Rust standard library, forbids `unsafe`, reads no
//! wall clock, and keeps all iteration and tie-breaking independent of input
//! order or platform hash seeds. Game rules, unit rosters, economies and maps
//! stay in the game layer.
//!
//! Modules:
//! - [`perception`]: visibility-scoped, order-invariant stimulus collection.
//! - [`memory`]: fog-safe, disprovable, TTL-expiring beliefs without hidden IDs,
//!   plus an epoch-scoped [`memory::Blackboard`].
//! - [`events`]: bounded priority/chronological event bus with per-reader cursors.
//! - [`fsm`]: deterministic state machine with interrupt guards, dwell timing,
//!   bounded transitions and [`fsm::StuckMonitor`].
//! - [`bt`]: validated arena behavior tree with reactive preemption and
//!   guaranteed innermost-first abort callbacks.
//! - [`decision`]: cadence throttling, deterministic SplitMix64 RNG, integer
//!   utility ranking, hysteresis selection and order-invariant weighted choice.
//!
//! ```
//! use simivo_ai::decision::{ClockAction, DecisionClock, ScoredOption, select_best};
//!
//! let mut clock = DecisionClock::new(10)?;
//! assert_eq!(clock.poll(1, 0), ClockAction::ResetAndRun);
//! assert_eq!(clock.poll(1, 5), ClockAction::Skip);
//! assert_eq!(clock.poll(1, 10), ClockAction::Run);
//!
//! let pick = select_best(&[
//!     ScoredOption::with_band("patrol", 0, 100),
//!     ScoredOption::with_band("defend", 1, 20),
//! ]);
//! assert_eq!(pick, Some("defend"));
//! # Ok::<(), simivo_ai::AiError>(())
//! ```

#![forbid(unsafe_code)]

pub mod bt;
pub mod decision;
pub mod events;
pub mod fsm;
pub mod memory;
pub mod perception;

use std::fmt;

/// Public API contract version for `simivo-ai`.
pub const API_VERSION: u32 = 1;

/// Monotonic host-supplied simulation tick.
pub type SimTick = u64;

/// Monotonic simulation session/match generation. Changing epoch resets transient AI state.
pub type Epoch = u64;

/// Stable identifier for an AI-controlled agent or controller.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AgentId(pub u64);

/// Stable identifier for an observed subject during active perception.
/// Never exposed by [`memory::MemoryStore`] queries once converted to a belief.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SubjectId(pub u64);

/// Integer 2D grid or tile coordinate.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Coord2 {
    pub x: i32,
    pub y: i32,
}

impl Coord2 {
    pub const fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }

    /// Overflow-safe Manhattan distance.
    pub const fn manhattan(self, other: Self) -> u64 {
        (self.x.abs_diff(other.x) as u64) + (self.y.abs_diff(other.y) as u64)
    }

    /// Overflow-safe squared Euclidean distance (saturates at `u64::MAX`).
    pub const fn dist_sq(self, other: Self) -> u64 {
        let dx = self.x.abs_diff(other.x) as u64;
        let dy = self.y.abs_diff(other.y) as u64;
        (dx * dx).saturating_add(dy * dy)
    }

    /// Overflow-safe Chebyshev distance.
    pub const fn chebyshev(self, other: Self) -> u64 {
        let dx = self.x.abs_diff(other.x) as u64;
        let dy = self.y.abs_diff(other.y) as u64;
        if dx >= dy { dx } else { dy }
    }

    /// Nearest cell inside `footprint`, or `self` if `footprint` is invalid.
    pub fn nearest_in(self, footprint: Footprint2) -> Self {
        if !footprint.is_valid() {
            return self;
        }
        let max_x = (i64::from(footprint.origin.x) + i64::from(footprint.width) - 1).min(i64::from(i32::MAX));
        let max_y = (i64::from(footprint.origin.y) + i64::from(footprint.height) - 1).min(i64::from(i32::MAX));
        let x = i64::from(self.x).clamp(i64::from(footprint.origin.x), max_x) as i32;
        let y = i64::from(self.y).clamp(i64::from(footprint.origin.y), max_y) as i32;
        Self { x, y }
    }
}

/// Axis-aligned integer 2D footprint with top-left `origin` and positive `width`/`height`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Footprint2 {
    pub origin: Coord2,
    pub width: i32,
    pub height: i32,
}

impl Footprint2 {
    pub const fn square(origin: Coord2, size: i32) -> Self {
        Self { origin, width: size, height: size }
    }

    pub const fn rect(origin: Coord2, width: i32, height: i32) -> Self {
        Self { origin, width, height }
    }

    pub const fn is_valid(self) -> bool {
        self.width > 0 && self.height > 0
    }

    pub const fn contains(self, cell: Coord2) -> bool {
        if !self.is_valid() {
            return false;
        }
        let cx = cell.x as i64;
        let cy = cell.y as i64;
        let ox = self.origin.x as i64;
        let oy = self.origin.y as i64;
        cx >= ox && cy >= oy && cx < ox + (self.width as i64) && cy < oy + (self.height as i64)
    }
}

/// Epoch-bound handle preventing accidental reuse of an identifier after a session reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ScopedHandle<T> {
    pub epoch: Epoch,
    pub id: T,
}

impl<T: Copy> ScopedHandle<T> {
    pub const fn new(epoch: Epoch, id: T) -> Self {
        Self { epoch, id }
    }

    /// Return the inner ID only if it belongs to `current_epoch`.
    pub const fn resolve(self, current_epoch: Epoch) -> Result<T, AiError> {
        if self.epoch == current_epoch {
            Ok(self.id)
        } else {
            Err(AiError::StaleEpoch { expected: current_epoch, got: self.epoch })
        }
    }
}

/// Configuration, validation, or runtime invariant error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AiError {
    InvalidInterval,
    InvalidCapacity,
    InvalidThreshold,
    InvalidDuration,
    StaleEpoch { expected: Epoch, got: Epoch },
    IllegalTransition,
    ReentrantTransition,
    EmptyComposite { node: bt::NodeId },
    InvalidNode { node: bt::NodeId },
    CycleDetected { node: bt::NodeId },
    SharedNode { node: bt::NodeId },
    StateTreeMismatch { expected_nodes: usize, state_nodes: usize },
    TransitionLimitExceeded { limit: u32 },
}

impl fmt::Display for AiError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidInterval => f.write_str("decision interval must be positive"),
            Self::InvalidCapacity => f.write_str("capacity must be positive"),
            Self::InvalidThreshold => f.write_str("parallel threshold must be within 1..=children.len()"),
            Self::InvalidDuration => f.write_str("duration or repeat count must be positive"),
            Self::StaleEpoch { expected, got } => {
                write!(f, "stale epoch {got} is older than active epoch {expected}")
            }
            Self::IllegalTransition => f.write_str("requested state transition is not permitted"),
            Self::ReentrantTransition => f.write_str("self or same-tick re-entrant state transition is not permitted"),
            Self::EmptyComposite { node } => write!(f, "composite node {} has no children", node.0),
            Self::InvalidNode { node } => write!(f, "behavior tree node {} does not exist", node.0),
            Self::CycleDetected { node } => write!(f, "behavior tree cycle detected at node {}", node.0),
            Self::SharedNode { node } => write!(f, "behavior tree node {} is referenced by multiple parents", node.0),
            Self::StateTreeMismatch { expected_nodes, state_nodes } => {
                write!(f, "BtState has {state_nodes} node slots but tree has {expected_nodes}")
            }
            Self::TransitionLimitExceeded { limit } => {
                write!(f, "state machine exceeded {limit} transitions in a single tick")
            }
        }
    }
}

impl std::error::Error for AiError {}

/// Reproducible 64-bit FNV-1a mixer for deterministic state digests.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hasher64 {
    state: u64,
}

impl Hasher64 {
    pub const OFFSET_BASIS: u64 = 0xcbf2_9ce4_8422_2325;
    pub const PRIME: u64 = 0x0100_0000_01b3;

    pub const fn new() -> Self {
        Self { state: Self::OFFSET_BASIS }
    }

    pub fn mix_u64(&mut self, word: u64) {
        self.state = (self.state ^ word).wrapping_mul(Self::PRIME);
    }

    pub fn mix_i64(&mut self, word: i64) {
        self.mix_u64(word as u64);
    }

    pub fn mix_u32(&mut self, word: u32) {
        self.mix_u64(u64::from(word));
    }

    pub fn mix_i32(&mut self, word: i32) {
        self.mix_u64(word as i64 as u64);
    }

    pub fn mix_u8(&mut self, byte: u8) {
        self.mix_u64(u64::from(byte));
    }

    pub fn mix_bool(&mut self, flag: bool) {
        self.mix_u64(u64::from(flag));
    }

    pub fn mix_bytes(&mut self, bytes: &[u8]) {
        self.mix_u64(bytes.len() as u64);
        for &b in bytes {
            self.mix_u8(b);
        }
    }

    pub const fn finish(self) -> u64 {
        self.state
    }
}

impl Default for Hasher64 {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coord2_metrics_and_nearest_in_handle_extremes_without_overflow() {
        let min = Coord2::new(i32::MIN, i32::MIN);
        let max = Coord2::new(i32::MAX, i32::MAX);
        assert_eq!(min.dist_sq(max), u64::MAX);
        assert_eq!(min.manhattan(max), u64::from(u32::MAX) * 2);
        assert_eq!(min.chebyshev(max), u64::from(u32::MAX));

        let edge_fp = Footprint2::rect(Coord2::new(i32::MAX - 2, i32::MAX - 2), 10, 10);
        assert_eq!(max.nearest_in(edge_fp), max);
        assert_eq!(Coord2::new(0, 0).nearest_in(Footprint2::square(Coord2::new(5, 5), 0)), Coord2::new(0, 0));

        let handle = ScopedHandle::new(2, SubjectId(77));
        assert_eq!(handle.resolve(2), Ok(SubjectId(77)));
        assert_eq!(handle.resolve(3), Err(AiError::StaleEpoch { expected: 3, got: 2 }));
    }
}
