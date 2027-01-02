//! Deterministic finite state machine with interrupt guards and progress watchdog.

use crate::{AiError, Epoch, Hasher64, SimTick};

/// Audit record of one state transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TransitionRecord<S> {
    pub tick: SimTick,
    pub from: S,
    pub to: S,
    pub reason: u16,
}

/// Requested state transition with a caller-defined numeric reason code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transition<S> {
    pub to: S,
    pub reason: u16,
}

impl<S> Transition<S> {
    pub const fn new(to: S, reason: u16) -> Self {
        Self { to, reason }
    }
}

/// Host-implemented state behavior invoked deterministically by [`StateMachine`].
pub trait StateHandler<S: Copy + Eq, Ctx, Out> {
    /// Validate whether transitioning from `from` to `to` is legal.
    /// Self-transitions (`from == to`) and same-tick revisits are always rejected
    /// by [`StateMachine`] before calling `on_exit` or `on_enter`.
    fn can_transition(&self, _from: S, _to: S) -> bool {
        true
    }

    /// Checked before `on_step`; return `Some` to preempt the current state.
    fn interrupt(&mut self, _state: S, _ctx: &Ctx, _tick: SimTick, _dwell: u64) -> Option<Transition<S>> {
        None
    }

    fn on_enter(&mut self, _state: S, _prev: Option<S>, _ctx: &mut Ctx, _tick: SimTick, _out: &mut Out) {}

    fn on_step(&mut self, state: S, ctx: &mut Ctx, tick: SimTick, dwell: u64, out: &mut Out) -> Option<Transition<S>>;

    fn on_exit(&mut self, _state: S, _next: S, _ctx: &mut Ctx, _tick: SimTick, _out: &mut Out) {}
}

/// Outcome of one [`StateMachine::step`] call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FsmStepReport<S> {
    pub state: S,
    pub transitioned: bool,
    pub transitions: u32,
    pub dwell: u64,
    pub reset: bool,
}

/// Deterministic finite state machine with interrupt guards, bounded multi-hop
/// transitions, epoch/rewind reset, and a bounded transition history.
#[derive(Clone, Debug)]
pub struct StateMachine<S> {
    initial: S,
    state: S,
    previous: Option<S>,
    epoch: Option<Epoch>,
    entered_at: SimTick,
    last_tick: Option<SimTick>,
    total_transitions: u64,
    max_transitions_per_tick: u32,
    history_limit: usize,
    history: Vec<TransitionRecord<S>>,
    entered_initial: bool,
}

impl<S: Copy + Eq> StateMachine<S> {
    /// Create a machine starting at `initial`.
    /// `max_transitions_per_tick` must be at least 1 (`InvalidThreshold` if 0).
    pub fn new(initial: S, max_transitions_per_tick: u32, history_limit: usize) -> Result<Self, AiError> {
        let _ = (initial, max_transitions_per_tick, history_limit);
        todo!("implemented in I02")
    }

    pub const fn state(&self) -> S {
        self.state
    }

    pub const fn previous(&self) -> Option<S> {
        self.previous
    }

    pub const fn epoch(&self) -> Option<Epoch> {
        self.epoch
    }

    pub const fn entered_at(&self) -> SimTick {
        self.entered_at
    }

    pub const fn dwell(&self, now: SimTick) -> u64 {
        now.saturating_sub(self.entered_at)
    }

    pub const fn total_transitions(&self) -> u64 {
        self.total_transitions
    }

    pub fn history(&self) -> &[TransitionRecord<S>] {
        &self.history
    }

    /// Reset to `initial` for a new `epoch` and `tick` without invoking exit hooks
    /// (use for cross-epoch session restarts).
    pub fn reset(&mut self, epoch: Epoch, tick: SimTick) {
        let _ = (epoch, tick);
        todo!("implemented in I02")
    }

    /// Reset to `initial` while cleanly invoking `on_exit` if the current state was entered.
    pub fn reset_with<Ctx, Out, H: StateHandler<S, Ctx, Out>>(
        &mut self,
        epoch: Epoch,
        tick: SimTick,
        ctx: &mut Ctx,
        handler: &mut H,
        out: &mut Out,
    ) {
        let _ = (epoch, tick, ctx, handler, out);
        todo!("implemented in I02")
    }

    /// Force an immediate transition outside `step`, validating legality and invoking
    /// `on_exit` and `on_enter` in strict pairs.
    /// Rejects self-transitions (`to == self.state`) with `Err(AiError::ReentrantTransition)`
    /// and disallowed edges (`!handler.can_transition(from, to)`) with `Err(AiError::IllegalTransition)`.
    pub fn force_transition<Ctx, Out, H: StateHandler<S, Ctx, Out>>(
        &mut self,
        to: S,
        reason: u16,
        ctx: &mut Ctx,
        handler: &mut H,
        tick: SimTick,
        out: &mut Out,
    ) -> Result<(), AiError> {
        let _ = (to, reason, ctx, handler, tick, out);
        todo!("implemented in I02")
    }

    /// Advance one tick:
    /// - Rejects stale epochs (`epoch < active`) with `AiError::StaleEpoch`.
    /// - Resets automatically on epoch advance or tick rewind (`tick < last_tick`).
    /// - Fires `on_enter` for the initial state on the first tick after creation/reset.
    /// - Evaluates `interrupt`, transitions if requested, then runs `on_step`, following
    ///   chained transitions up to `max_transitions_per_tick`.
    /// - Rejects self-transitions and same-tick revisits with `AiError::ReentrantTransition`
    ///   and forbidden edges with `AiError::IllegalTransition` without breaking enter/exit pairing.
    pub fn step<Ctx, Out, H: StateHandler<S, Ctx, Out>>(
        &mut self,
        epoch: Epoch,
        tick: SimTick,
        ctx: &mut Ctx,
        handler: &mut H,
        out: &mut Out,
    ) -> Result<FsmStepReport<S>, AiError> {
        let _ = (epoch, tick, ctx, handler, out);
        todo!("implemented in I02")
    }

    pub fn digest_with(&self, mut mix_state: impl FnMut(&mut Hasher64, S)) -> u64 {
        let _ = &mut mix_state;
        todo!("implemented in I02")
    }
}

/// Deterministic progress watchdog for detecting stalled goals or routes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StuckMonitor {
    best_metric: i64,
    last_progress_tick: SimTick,
    initialized: bool,
}

impl Default for StuckMonitor {
    fn default() -> Self {
        Self::new()
    }
}

impl StuckMonitor {
    pub const fn new() -> Self {
        Self { best_metric: i64::MAX, last_progress_tick: 0, initialized: false }
    }

    pub fn reset(&mut self, tick: SimTick) {
        self.best_metric = i64::MAX;
        self.last_progress_tick = tick;
        self.initialized = true;
    }

    /// Record a distance/progress metric (smaller is better).
    /// Progress improves when `metric < best_metric` or `engaged` is true.
    /// Returns `true` when stalled for at least `limit` ticks (`limit > 0`).
    pub fn observe(&mut self, tick: SimTick, metric: i64, engaged: bool, limit: u64) -> bool {
        let _ = (tick, metric, engaged, limit);
        todo!("implemented in I02")
    }

    pub const fn best_metric(&self) -> i64 {
        self.best_metric
    }

    pub const fn stalled_ticks(&self, now: SimTick) -> u64 {
        if self.initialized { now.saturating_sub(self.last_progress_tick) } else { 0 }
    }
}
