//! Deterministic finite state machine with interrupt guards and progress watchdog.

use crate::{AiError, Epoch, Hasher64, SimTick};

/// Audit record of one state transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
        if max_transitions_per_tick == 0 {
            return Err(AiError::InvalidThreshold);
        }
        Ok(Self {
            initial,
            state: initial,
            previous: None,
            epoch: None,
            entered_at: 0,
            last_tick: None,
            total_transitions: 0,
            max_transitions_per_tick,
            history_limit,
            history: Vec::new(),
            entered_initial: false,
        })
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
        self.state = self.initial;
        self.previous = None;
        self.epoch = Some(epoch);
        self.entered_at = tick;
        self.last_tick = None;
        self.total_transitions = 0;
        self.history.clear();
        self.entered_initial = false;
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
        if self.entered_initial {
            handler.on_exit(self.state, self.initial, ctx, tick, out);
        }
        self.reset(epoch, tick);
    }

    fn record_transition(&mut self, record: TransitionRecord<S>) {
        if self.history_limit == 0 {
            return;
        }
        if self.history.len() >= self.history_limit {
            self.history.remove(0);
        }
        self.history.push(record);
    }

    fn apply_transition<Ctx, Out, H: StateHandler<S, Ctx, Out>>(
        &mut self,
        tr: Transition<S>,
        ctx: &mut Ctx,
        handler: &mut H,
        tick: SimTick,
        out: &mut Out,
    ) -> Result<(), AiError> {
        let from = self.state;
        if tr.to == from {
            return Err(AiError::ReentrantTransition);
        }
        if !handler.can_transition(from, tr.to) {
            return Err(AiError::IllegalTransition);
        }
        if !self.entered_initial {
            self.entered_at = tick;
            self.entered_initial = true;
            handler.on_enter(from, None, ctx, tick, out);
        }
        handler.on_exit(from, tr.to, ctx, tick, out);
        self.previous = Some(from);
        self.state = tr.to;
        self.entered_at = tick;
        self.total_transitions = self.total_transitions.saturating_add(1);
        self.record_transition(TransitionRecord { tick, from, to: tr.to, reason: tr.reason });
        handler.on_enter(tr.to, Some(from), ctx, tick, out);
        Ok(())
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
        self.apply_transition(Transition::new(to, reason), ctx, handler, tick, out)?;
        self.last_tick = Some(self.last_tick.map_or(tick, |prev| prev.max(tick)));
        Ok(())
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
        if let Some(expected) = self.epoch
            && epoch < expected
        {
            return Err(AiError::StaleEpoch { expected, got: epoch });
        }

        let reset = self.epoch.is_some_and(|active| epoch > active) || self.last_tick.is_some_and(|last| tick < last);
        if reset {
            self.reset(epoch, tick);
        }

        self.epoch = Some(epoch);
        self.last_tick = Some(tick);

        if !self.entered_initial {
            self.entered_at = tick;
            self.entered_initial = true;
            handler.on_enter(self.state, None, ctx, tick, out);
        }

        let mut visited_this_tick = vec![self.state];
        let mut transitions = 0u32;

        loop {
            let dwell = self.dwell(tick);
            let interrupt = handler.interrupt(self.state, ctx, tick, dwell);
            let next = interrupt.or_else(|| handler.on_step(self.state, ctx, tick, dwell, out));

            let Some(tr) = next else {
                break;
            };

            if visited_this_tick.contains(&tr.to) {
                return Err(AiError::ReentrantTransition);
            }
            if transitions >= self.max_transitions_per_tick {
                return Err(AiError::TransitionLimitExceeded { limit: self.max_transitions_per_tick });
            }

            self.apply_transition(tr, ctx, handler, tick, out)?;
            visited_this_tick.push(tr.to);
            transitions += 1;
        }

        Ok(FsmStepReport {
            state: self.state,
            transitioned: transitions > 0,
            transitions,
            dwell: self.dwell(tick),
            reset,
        })
    }

    pub fn digest_with(&self, mut mix_state: impl FnMut(&mut Hasher64, S)) -> u64 {
        let mut h = Hasher64::new();
        h.mix_bool(self.epoch.is_some());
        h.mix_u64(self.epoch.unwrap_or(0));
        h.mix_u64(self.entered_at);
        h.mix_bool(self.last_tick.is_some());
        h.mix_u64(self.last_tick.unwrap_or(0));
        h.mix_u64(self.total_transitions);
        h.mix_u32(self.max_transitions_per_tick);
        h.mix_u64(self.history_limit as u64);
        h.mix_bool(self.entered_initial);
        mix_state(&mut h, self.initial);
        mix_state(&mut h, self.state);
        h.mix_bool(self.previous.is_some());
        if let Some(prev) = self.previous {
            mix_state(&mut h, prev);
        }
        h.mix_u64(self.history.len() as u64);
        for rec in &self.history {
            h.mix_u64(rec.tick);
            mix_state(&mut h, rec.from);
            mix_state(&mut h, rec.to);
            h.mix_u32(u32::from(rec.reason));
        }
        h.finish()
    }
}

/// Deterministic progress watchdog for detecting stalled goals or routes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
        if !self.initialized || tick < self.last_progress_tick {
            self.best_metric = metric;
            self.last_progress_tick = tick;
            self.initialized = true;
            return false;
        }
        if engaged || metric < self.best_metric {
            self.best_metric = self.best_metric.min(metric);
            self.last_progress_tick = tick;
            return false;
        }
        limit > 0 && tick.saturating_sub(self.last_progress_tick) >= limit
    }

    pub const fn best_metric(&self) -> i64 {
        self.best_metric
    }

    pub const fn stalled_ticks(&self, now: SimTick) -> u64 {
        if self.initialized { now.saturating_sub(self.last_progress_tick) } else { 0 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Mode {
        Idle,
        Active,
        Alert,
        Done,
    }

    impl Mode {
        const fn tag(self) -> u8 {
            match self {
                Self::Idle => 0,
                Self::Active => 1,
                Self::Alert => 2,
                Self::Done => 3,
            }
        }
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum HookEvent {
        Enter(Mode, Option<Mode>, SimTick),
        Step(Mode, SimTick, u64),
        Exit(Mode, Mode, SimTick),
    }

    #[derive(Default)]
    struct TestCtx {
        interrupt_plan: Vec<(Mode, Transition<Mode>)>,
        step_plan: Vec<(Mode, Transition<Mode>)>,
    }

    #[derive(Default)]
    struct TestHandler {
        enters: u32,
        exits: u32,
    }

    impl StateHandler<Mode, TestCtx, Vec<HookEvent>> for TestHandler {
        fn interrupt(&mut self, state: Mode, ctx: &TestCtx, _tick: SimTick, _dwell: u64) -> Option<Transition<Mode>> {
            ctx.interrupt_plan.iter().find(|(src, _)| *src == state).map(|(_, tr)| *tr)
        }

        fn on_enter(
            &mut self,
            state: Mode,
            prev: Option<Mode>,
            _ctx: &mut TestCtx,
            tick: SimTick,
            out: &mut Vec<HookEvent>,
        ) {
            self.enters += 1;
            out.push(HookEvent::Enter(state, prev, tick));
        }

        fn on_step(
            &mut self,
            state: Mode,
            ctx: &mut TestCtx,
            tick: SimTick,
            dwell: u64,
            out: &mut Vec<HookEvent>,
        ) -> Option<Transition<Mode>> {
            out.push(HookEvent::Step(state, tick, dwell));
            ctx.step_plan.iter().find(|(src, _)| *src == state).map(|(_, tr)| *tr)
        }

        fn on_exit(&mut self, state: Mode, next: Mode, _ctx: &mut TestCtx, tick: SimTick, out: &mut Vec<HookEvent>) {
            self.exits += 1;
            out.push(HookEvent::Exit(state, next, tick));
        }
    }

    struct GuardedHandler {
        forbidden: Vec<(Mode, Mode)>,
        interrupt_plan: Vec<(Mode, Transition<Mode>)>,
        step_plan: Vec<(Mode, Transition<Mode>)>,
        enters: u32,
        exits: u32,
    }

    impl GuardedHandler {
        fn new() -> Self {
            Self { forbidden: Vec::new(), interrupt_plan: Vec::new(), step_plan: Vec::new(), enters: 0, exits: 0 }
        }
    }

    impl StateHandler<Mode, (), Vec<HookEvent>> for GuardedHandler {
        fn can_transition(&self, from: Mode, to: Mode) -> bool {
            !self.forbidden.contains(&(from, to))
        }

        fn interrupt(&mut self, state: Mode, _ctx: &(), _tick: SimTick, _dwell: u64) -> Option<Transition<Mode>> {
            self.interrupt_plan.iter().find(|(src, _)| *src == state).map(|(_, tr)| *tr)
        }

        fn on_enter(
            &mut self,
            state: Mode,
            prev: Option<Mode>,
            _ctx: &mut (),
            tick: SimTick,
            out: &mut Vec<HookEvent>,
        ) {
            self.enters += 1;
            out.push(HookEvent::Enter(state, prev, tick));
        }

        fn on_step(
            &mut self,
            state: Mode,
            _ctx: &mut (),
            tick: SimTick,
            dwell: u64,
            out: &mut Vec<HookEvent>,
        ) -> Option<Transition<Mode>> {
            out.push(HookEvent::Step(state, tick, dwell));
            self.step_plan.iter().find(|(src, _)| *src == state).map(|(_, tr)| *tr)
        }

        fn on_exit(&mut self, state: Mode, next: Mode, _ctx: &mut (), tick: SimTick, out: &mut Vec<HookEvent>) {
            self.exits += 1;
            out.push(HookEvent::Exit(state, next, tick));
        }
    }

    fn mix_mode(h: &mut Hasher64, mode: Mode) {
        h.mix_u8(mode.tag());
    }

    #[test]
    fn new_rejects_zero_transition_limit() {
        assert_eq!(StateMachine::new(Mode::Idle, 0, 8).unwrap_err(), AiError::InvalidThreshold);

        let fsm = StateMachine::new(Mode::Idle, 1, 0).unwrap();
        assert_eq!(fsm.state(), Mode::Idle);
        assert_eq!(fsm.previous(), None);
        assert_eq!(fsm.epoch(), None);
        assert_eq!(fsm.entered_at(), 0);
        assert_eq!(fsm.total_transitions(), 0);
        assert!(fsm.history().is_empty());
    }

    #[test]
    fn initial_enter_dwell_and_legal_transitions() {
        let mut fsm = StateMachine::new(Mode::Idle, 4, 8).unwrap();
        let mut ctx = TestCtx::default();
        let mut handler = TestHandler::default();
        let mut log = Vec::new();

        let r0 = fsm.step(1, 10, &mut ctx, &mut handler, &mut log).unwrap();
        assert_eq!(
            r0,
            FsmStepReport { state: Mode::Idle, transitioned: false, transitions: 0, dwell: 0, reset: false }
        );
        assert_eq!(fsm.entered_at(), 10);
        assert_eq!(handler.enters, 1);
        assert_eq!(handler.exits, 0);

        let r1 = fsm.step(1, 15, &mut ctx, &mut handler, &mut log).unwrap();
        assert_eq!(
            r1,
            FsmStepReport { state: Mode::Idle, transitioned: false, transitions: 0, dwell: 5, reset: false }
        );
        assert_eq!(handler.enters, 1);
        assert_eq!(handler.exits, 0);

        ctx.step_plan.push((Mode::Idle, Transition::new(Mode::Active, 7)));
        let r2 = fsm.step(1, 16, &mut ctx, &mut handler, &mut log).unwrap();
        assert_eq!(
            r2,
            FsmStepReport { state: Mode::Active, transitioned: true, transitions: 1, dwell: 0, reset: false }
        );
        assert_eq!(fsm.previous(), Some(Mode::Idle));
        assert_eq!(fsm.entered_at(), 16);
        assert_eq!(fsm.total_transitions(), 1);
        assert_eq!(fsm.history(), &[TransitionRecord { tick: 16, from: Mode::Idle, to: Mode::Active, reason: 7 }]);
        assert_eq!(handler.enters, 2);
        assert_eq!(handler.exits, 1);

        assert_eq!(
            log,
            [
                HookEvent::Enter(Mode::Idle, None, 10),
                HookEvent::Step(Mode::Idle, 10, 0),
                HookEvent::Step(Mode::Idle, 15, 5),
                HookEvent::Step(Mode::Idle, 16, 6),
                HookEvent::Exit(Mode::Idle, Mode::Active, 16),
                HookEvent::Enter(Mode::Active, Some(Mode::Idle), 16),
                HookEvent::Step(Mode::Active, 16, 0),
            ]
        );
    }

    #[test]
    fn interrupt_preempts_on_step_and_enters_new_state() {
        let mut fsm = StateMachine::new(Mode::Idle, 4, 8).unwrap();
        let mut ctx = TestCtx {
            interrupt_plan: vec![(Mode::Idle, Transition::new(Mode::Alert, 99))],
            step_plan: vec![(Mode::Idle, Transition::new(Mode::Active, 1))],
        };
        let mut handler = TestHandler::default();
        let mut log = Vec::new();

        let report = fsm.step(1, 0, &mut ctx, &mut handler, &mut log).unwrap();
        assert_eq!(
            report,
            FsmStepReport { state: Mode::Alert, transitioned: true, transitions: 1, dwell: 0, reset: false }
        );
        assert_eq!(handler.enters, 2);
        assert_eq!(handler.exits, 1);
        assert_eq!(
            log,
            [
                HookEvent::Enter(Mode::Idle, None, 0),
                HookEvent::Exit(Mode::Idle, Mode::Alert, 0),
                HookEvent::Enter(Mode::Alert, Some(Mode::Idle), 0),
                HookEvent::Step(Mode::Alert, 0, 0),
            ]
        );
    }

    #[test]
    fn chained_transitions_respect_limit_and_preserve_pairing() {
        let mut fsm = StateMachine::new(Mode::Idle, 2, 8).unwrap();
        let mut ctx = TestCtx {
            interrupt_plan: Vec::new(),
            step_plan: vec![
                (Mode::Idle, Transition::new(Mode::Active, 1)),
                (Mode::Active, Transition::new(Mode::Alert, 2)),
            ],
        };
        let mut handler = TestHandler::default();
        let mut log = Vec::new();

        let report = fsm.step(1, 20, &mut ctx, &mut handler, &mut log).unwrap();
        assert_eq!(
            report,
            FsmStepReport { state: Mode::Alert, transitioned: true, transitions: 2, dwell: 0, reset: false }
        );
        assert_eq!(fsm.total_transitions(), 2);
        assert_eq!(handler.enters, 3);
        assert_eq!(handler.exits, 2);

        let mut capped = StateMachine::new(Mode::Idle, 2, 8).unwrap();
        ctx.step_plan.push((Mode::Alert, Transition::new(Mode::Done, 3)));
        let mut capped_handler = TestHandler::default();
        let mut capped_log = Vec::new();

        let err = capped.step(1, 20, &mut ctx, &mut capped_handler, &mut capped_log).unwrap_err();
        assert_eq!(err, AiError::TransitionLimitExceeded { limit: 2 });
        assert_eq!(capped.state(), Mode::Alert);
        assert_eq!(capped.total_transitions(), 2);
        assert_eq!(capped_handler.enters, capped_handler.exits + 1);
    }

    #[test]
    fn rejects_self_transition_and_same_tick_ping_pong() {
        let mut fsm = StateMachine::new(Mode::Idle, 4, 8).unwrap();
        let mut handler = GuardedHandler::new();
        handler.step_plan.push((Mode::Idle, Transition::new(Mode::Idle, 1)));
        let mut log = Vec::new();

        assert_eq!(fsm.step(1, 1, &mut (), &mut handler, &mut log), Err(AiError::ReentrantTransition));
        assert_eq!(fsm.state(), Mode::Idle);
        assert_eq!(fsm.total_transitions(), 0);
        assert_eq!(handler.enters, 1);
        assert_eq!(handler.exits, 0);

        // Self-transition from interrupt is also rejected before on_step.
        handler.step_plan.clear();
        handler.interrupt_plan.push((Mode::Idle, Transition::new(Mode::Idle, 2)));
        let prev_log_len = log.len();
        assert_eq!(fsm.step(1, 2, &mut (), &mut handler, &mut log), Err(AiError::ReentrantTransition));
        assert_eq!(log.len(), prev_log_len);
        assert_eq!(handler.enters, 1);
        assert_eq!(handler.exits, 0);

        // Same-tick ping-pong Idle -> Active -> Idle is rejected even when limit == 1.
        let mut ping_pong = StateMachine::new(Mode::Idle, 1, 8).unwrap();
        let mut pp_handler = GuardedHandler::new();
        pp_handler.step_plan.push((Mode::Idle, Transition::new(Mode::Active, 10)));
        pp_handler.step_plan.push((Mode::Active, Transition::new(Mode::Idle, 11)));
        let mut pp_log = Vec::new();

        assert_eq!(ping_pong.step(1, 5, &mut (), &mut pp_handler, &mut pp_log), Err(AiError::ReentrantTransition));
        assert_eq!(ping_pong.state(), Mode::Active);
        assert_eq!(ping_pong.total_transitions(), 1);
        assert_eq!(pp_handler.enters, 2);
        assert_eq!(pp_handler.exits, 1);

        // On the next tick, returning Active -> Idle is allowed if Idle stops chaining.
        pp_handler.step_plan.retain(|(src, _)| *src != Mode::Idle);
        let report = ping_pong.step(1, 6, &mut (), &mut pp_handler, &mut pp_log).unwrap();
        assert_eq!(report.state, Mode::Idle);
        assert_eq!(report.transitions, 1);
        assert_eq!(pp_handler.enters, 3);
        assert_eq!(pp_handler.exits, 2);
    }

    #[test]
    fn rejects_illegal_transition_without_breaking_pairing() {
        let mut fsm = StateMachine::new(Mode::Idle, 4, 8).unwrap();
        let mut handler = GuardedHandler::new();
        handler.forbidden.push((Mode::Idle, Mode::Done));
        let mut log = Vec::new();

        // Rejected force_transition on unentered machine must not fire on_enter or on_exit.
        assert_eq!(
            fsm.force_transition(Mode::Done, 3, &mut (), &mut handler, 1, &mut log),
            Err(AiError::IllegalTransition)
        );
        assert_eq!(
            fsm.force_transition(Mode::Idle, 4, &mut (), &mut handler, 1, &mut log),
            Err(AiError::ReentrantTransition)
        );
        assert_eq!(handler.enters, 0);
        assert_eq!(handler.exits, 0);
        assert!(log.is_empty());

        handler.step_plan.push((Mode::Idle, Transition::new(Mode::Done, 5)));
        assert_eq!(fsm.step(1, 2, &mut (), &mut handler, &mut log), Err(AiError::IllegalTransition));
        assert_eq!(fsm.state(), Mode::Idle);
        assert_eq!(handler.enters, 1);
        assert_eq!(handler.exits, 0);
    }

    #[test]
    fn force_transition_pairs_initial_enter_and_trims_history() {
        let mut fsm = StateMachine::new(Mode::Idle, 4, 2).unwrap();
        let mut handler = GuardedHandler::new();
        let mut log = Vec::new();

        fsm.force_transition(Mode::Active, 1, &mut (), &mut handler, 5, &mut log).unwrap();
        assert_eq!(
            log,
            [
                HookEvent::Enter(Mode::Idle, None, 5),
                HookEvent::Exit(Mode::Idle, Mode::Active, 5),
                HookEvent::Enter(Mode::Active, Some(Mode::Idle), 5),
            ]
        );
        assert_eq!(handler.enters, 2);
        assert_eq!(handler.exits, 1);

        // First step after force_transition must not double-enter Active.
        let r = fsm.step(1, 5, &mut (), &mut handler, &mut log).unwrap();
        assert_eq!(r.state, Mode::Active);
        assert_eq!(handler.enters, 2);
        assert_eq!(handler.exits, 1);

        fsm.force_transition(Mode::Alert, 2, &mut (), &mut handler, 6, &mut log).unwrap();
        fsm.force_transition(Mode::Done, 3, &mut (), &mut handler, 7, &mut log).unwrap();
        fsm.force_transition(Mode::Idle, 4, &mut (), &mut handler, 8, &mut log).unwrap();

        assert_eq!(fsm.total_transitions(), 4);
        assert_eq!(
            fsm.history(),
            &[
                TransitionRecord { tick: 7, from: Mode::Alert, to: Mode::Done, reason: 3 },
                TransitionRecord { tick: 8, from: Mode::Done, to: Mode::Idle, reason: 4 },
            ]
        );
        assert_eq!(handler.enters, handler.exits + 1);

        // history_limit == 0 records no history entries while counting total transitions.
        let mut no_hist = StateMachine::new(Mode::Idle, 4, 0).unwrap();
        no_hist.force_transition(Mode::Active, 9, &mut (), &mut handler, 10, &mut log).unwrap();
        assert_eq!(no_hist.total_transitions(), 1);
        assert!(no_hist.history().is_empty());
    }

    #[test]
    fn epoch_advance_rewind_stale_epoch_and_reset_with() {
        let mut fsm = StateMachine::new(Mode::Idle, 4, 8).unwrap();
        let mut handler = GuardedHandler::new();
        let mut log = Vec::new();

        handler.step_plan.push((Mode::Idle, Transition::new(Mode::Active, 1)));
        let r1 = fsm.step(1, 10, &mut (), &mut handler, &mut log).unwrap();
        assert_eq!(r1.state, Mode::Active);
        assert!(!r1.reset);

        // Stale epoch rejected without mutating state.
        assert_eq!(fsm.step(0, 20, &mut (), &mut handler, &mut log), Err(AiError::StaleEpoch { expected: 1, got: 0 }));
        assert_eq!(fsm.state(), Mode::Active);
        assert_eq!(fsm.epoch(), Some(1));

        // Tick rewind resets automatically and enters initial state.
        handler.step_plan.clear();
        let r_rewind = fsm.step(1, 5, &mut (), &mut handler, &mut log).unwrap();
        assert_eq!(
            r_rewind,
            FsmStepReport { state: Mode::Idle, transitioned: false, transitions: 0, dwell: 0, reset: true }
        );
        assert_eq!(fsm.previous(), None);
        assert_eq!(fsm.total_transitions(), 0);
        assert!(fsm.history().is_empty());

        // Advance to Active, then advance epoch -> resets cleanly.
        fsm.force_transition(Mode::Active, 2, &mut (), &mut handler, 6, &mut log).unwrap();
        let r_epoch = fsm.step(2, 100, &mut (), &mut handler, &mut log).unwrap();
        assert!(r_epoch.reset);
        assert_eq!(r_epoch.state, Mode::Idle);
        assert_eq!(fsm.epoch(), Some(2));
        assert_eq!(fsm.entered_at(), 100);

        // reset_with fires on_exit once, and a second reset_with does not double-exit.
        let exits_before = handler.exits;
        fsm.reset_with(3, 200, &mut (), &mut handler, &mut log);
        assert_eq!(handler.exits, exits_before + 1);
        fsm.reset_with(3, 205, &mut (), &mut handler, &mut log);
        assert_eq!(handler.exits, exits_before + 1);

        let r_after = fsm.step(3, 205, &mut (), &mut handler, &mut log).unwrap();
        assert!(!r_after.reset);
        assert_eq!(r_after.state, Mode::Idle);
        assert_eq!(fsm.entered_at(), 205);

        // Plain reset clears state without invoking on_exit.
        let exits_before_plain = handler.exits;
        fsm.reset(4, 300);
        assert_eq!(handler.exits, exits_before_plain);
        assert_eq!(fsm.epoch(), Some(4));
        assert_eq!(fsm.entered_at(), 300);
    }

    #[test]
    fn digest_with_is_deterministic_and_sensitive_to_state() {
        let mut a = StateMachine::new(Mode::Idle, 4, 8).unwrap();
        let mut b = StateMachine::new(Mode::Idle, 4, 8).unwrap();
        assert_eq!(a.digest_with(mix_mode), b.digest_with(mix_mode));

        let mut ha = GuardedHandler::new();
        let mut hb = GuardedHandler::new();
        let mut la = Vec::new();
        let mut lb = Vec::new();

        // Distinguish epoch None vs Some(0).
        let d_none = a.digest_with(mix_mode);
        a.step(0, 0, &mut (), &mut ha, &mut la).unwrap();
        assert_ne!(d_none, a.digest_with(mix_mode));

        b.step(0, 0, &mut (), &mut hb, &mut lb).unwrap();
        assert_eq!(a.digest_with(mix_mode), b.digest_with(mix_mode));

        a.force_transition(Mode::Active, 5, &mut (), &mut ha, 1, &mut la).unwrap();
        assert_ne!(a.digest_with(mix_mode), b.digest_with(mix_mode));

        // After resetting both to the same (epoch, tick), digests match again.
        a.reset(2, 50);
        b.reset(2, 50);
        assert_eq!(a.digest_with(mix_mode), b.digest_with(mix_mode));
    }

    #[test]
    fn stuck_monitor_handles_progress_engaged_stall_reset_and_rewind() {
        let mut monitor = StuckMonitor::default();
        assert_eq!(monitor.best_metric(), i64::MAX);
        assert_eq!(monitor.stalled_ticks(100), 0);

        // Initial observation establishes baseline.
        assert!(!monitor.observe(10, 100, false, 5));
        assert_eq!(monitor.best_metric(), 100);
        assert_eq!(monitor.stalled_ticks(10), 0);

        // Flat metric stalls once limit is reached.
        assert!(!monitor.observe(14, 100, false, 5));
        assert_eq!(monitor.stalled_ticks(14), 4);
        assert!(monitor.observe(15, 100, false, 5));
        assert_eq!(monitor.stalled_ticks(15), 5);

        // limit == 0 never reports stalled.
        assert!(!monitor.observe(15, 100, false, 0));

        // Strict metric improvement refreshes progress tick.
        assert!(!monitor.observe(16, 90, false, 5));
        assert_eq!(monitor.best_metric(), 90);
        assert_eq!(monitor.stalled_ticks(16), 0);

        // Engaged keeps best_metric when metric worsens, refreshes progress tick.
        assert!(!monitor.observe(25, 120, true, 5));
        assert_eq!(monitor.best_metric(), 90);
        assert_eq!(monitor.stalled_ticks(25), 0);

        // Engaged with better metric updates best_metric too.
        assert!(!monitor.observe(26, 80, true, 5));
        assert_eq!(monitor.best_metric(), 80);

        // Disengaged stalls again after limit ticks.
        assert!(!monitor.observe(30, 85, false, 5));
        assert!(monitor.observe(31, 85, false, 5));

        // Negative metrics including i64::MIN work without overflow.
        assert!(!monitor.observe(32, -50, false, 3));
        assert_eq!(monitor.best_metric(), -50);
        assert!(!monitor.observe(33, i64::MIN, false, 3));
        assert_eq!(monitor.best_metric(), i64::MIN);
        assert!(monitor.observe(36, i64::MIN, false, 3));

        // Explicit reset clears best_metric.
        monitor.reset(40);
        assert_eq!(monitor.best_metric(), i64::MAX);
        assert_eq!(monitor.stalled_ticks(40), 0);
        assert!(!monitor.observe(42, 50, false, 3));
        assert_eq!(monitor.best_metric(), 50);

        // Tick rewind resets baseline cleanly.
        assert!(!monitor.observe(5, 500, false, 3));
        assert_eq!(monitor.best_metric(), 500);
        assert_eq!(monitor.stalled_ticks(5), 0);
        assert!(!monitor.observe(7, 500, false, 3));
        assert!(monitor.observe(8, 500, false, 3));
    }
}
