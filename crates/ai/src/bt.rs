//! Validated arena behavior tree with reactive preemption and guaranteed abort callbacks.

use crate::{AiError, Epoch, Hasher64, SimTick};

/// Handle identifying a node inside a [`BehaviorTree`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct NodeId(pub u32);

/// Execution status returned by ticking a behavior tree node.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum BtStatus {
    Success,
    Failure,
    Running,
}

/// Why a running behavior tree action or subtree was interrupted.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum AbortReason {
    Preempted,
    ConditionFailed,
    Timeout,
    Cancelled,
    Reset,
}

/// When a [`BtNode::Cooldown`] starts its lockout interval.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CooldownPolicy {
    OnSuccess,
    OnFinish,
}

/// Structural node in a [`BehaviorTree`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BtNode<C, A> {
    Condition(C),
    Action(A),
    Sequence(Vec<NodeId>),
    ReactiveSequence(Vec<NodeId>),
    Selector(Vec<NodeId>),
    ReactiveSelector(Vec<NodeId>),
    Parallel { children: Vec<NodeId>, success_threshold: usize, failure_threshold: usize },
    Invert(NodeId),
    AlwaysSucceed(NodeId),
    Guard { condition: C, child: NodeId },
    Timeout { max_ticks: u64, child: NodeId },
    Cooldown { cooldown_ticks: u64, policy: CooldownPolicy, child: NodeId },
    Repeat { times: u32, child: NodeId },
}

/// Trace event category for deterministic replay auditing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum BtTraceKind {
    Evaluated(BtStatus),
    Aborted(AbortReason),
}

/// One node evaluation or abort event recorded in [`BtState::trace`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BtTraceEvent {
    pub tick: SimTick,
    pub node: NodeId,
    pub kind: BtTraceKind,
}

/// Host callbacks executing leaf conditions, leaf actions, and abort cleanup.
pub trait BtHandler<C, A, Ctx> {
    fn eval_condition(&mut self, cond: &C, ctx: &Ctx, tick: SimTick) -> bool;
    fn tick_action(&mut self, action: &A, ctx: &mut Ctx, tick: SimTick) -> BtStatus;
    fn abort_action(&mut self, _action: &A, _ctx: &mut Ctx, _reason: AbortReason, _tick: SimTick) {}
}

/// Immutable, validated behavior tree definition shareable across many agents.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BehaviorTree<C, A> {
    root: NodeId,
    nodes: Vec<BtNode<C, A>>,
}

impl<C, A> BehaviorTree<C, A> {
    pub const fn root(&self) -> NodeId {
        self.root
    }

    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    pub fn node(&self, id: NodeId) -> Option<&BtNode<C, A>> {
        self.nodes.get(id.0 as usize)
    }
}

/// Incremental builder that validates references, thresholds, durations, acyclicity,
/// and unique parentage before constructing a [`BehaviorTree`].
#[derive(Clone, Debug)]
pub struct BtBuilder<C, A> {
    nodes: Vec<BtNode<C, A>>,
}

impl<C, A> Default for BtBuilder<C, A> {
    fn default() -> Self {
        Self::new()
    }
}

impl<C, A> BtBuilder<C, A> {
    pub const fn new() -> Self {
        Self { nodes: Vec::new() }
    }

    pub fn push(&mut self, node: BtNode<C, A>) -> NodeId {
        let id = NodeId(self.nodes.len() as u32);
        self.nodes.push(node);
        id
    }

    pub fn condition(&mut self, cond: C) -> NodeId {
        self.push(BtNode::Condition(cond))
    }

    pub fn action(&mut self, action: A) -> NodeId {
        self.push(BtNode::Action(action))
    }

    pub fn sequence(&mut self, children: impl Into<Vec<NodeId>>) -> NodeId {
        self.push(BtNode::Sequence(children.into()))
    }

    pub fn reactive_sequence(&mut self, children: impl Into<Vec<NodeId>>) -> NodeId {
        self.push(BtNode::ReactiveSequence(children.into()))
    }

    pub fn selector(&mut self, children: impl Into<Vec<NodeId>>) -> NodeId {
        self.push(BtNode::Selector(children.into()))
    }

    pub fn reactive_selector(&mut self, children: impl Into<Vec<NodeId>>) -> NodeId {
        self.push(BtNode::ReactiveSelector(children.into()))
    }

    pub fn parallel(
        &mut self,
        children: impl Into<Vec<NodeId>>,
        success_threshold: usize,
        failure_threshold: usize,
    ) -> NodeId {
        self.push(BtNode::Parallel { children: children.into(), success_threshold, failure_threshold })
    }

    pub fn invert(&mut self, child: NodeId) -> NodeId {
        self.push(BtNode::Invert(child))
    }

    pub fn always_succeed(&mut self, child: NodeId) -> NodeId {
        self.push(BtNode::AlwaysSucceed(child))
    }

    pub fn guard(&mut self, condition: C, child: NodeId) -> NodeId {
        self.push(BtNode::Guard { condition, child })
    }

    pub fn timeout(&mut self, max_ticks: u64, child: NodeId) -> NodeId {
        self.push(BtNode::Timeout { max_ticks, child })
    }

    pub fn cooldown(&mut self, cooldown_ticks: u64, policy: CooldownPolicy, child: NodeId) -> NodeId {
        self.push(BtNode::Cooldown { cooldown_ticks, policy, child })
    }

    pub fn repeat(&mut self, times: u32, child: NodeId) -> NodeId {
        self.push(BtNode::Repeat { times, child })
    }

    pub fn build(self, root: NodeId) -> Result<BehaviorTree<C, A>, AiError> {
        let node_count = self.nodes.len();
        if (root.0 as usize) >= node_count {
            return Err(AiError::InvalidNode { node: root });
        }

        for (idx, node) in self.nodes.iter().enumerate() {
            let node_id = NodeId(idx as u32);
            match node {
                BtNode::Sequence(children)
                | BtNode::ReactiveSequence(children)
                | BtNode::Selector(children)
                | BtNode::ReactiveSelector(children)
                    if children.is_empty() =>
                {
                    return Err(AiError::EmptyComposite { node: node_id });
                }
                BtNode::Parallel { children, .. } if children.is_empty() => {
                    return Err(AiError::EmptyComposite { node: node_id });
                }
                BtNode::Parallel { children, success_threshold, failure_threshold }
                    if !(1..=children.len()).contains(success_threshold)
                        || !(1..=children.len()).contains(failure_threshold) =>
                {
                    return Err(AiError::InvalidThreshold);
                }
                BtNode::Timeout { max_ticks: 0, .. }
                | BtNode::Cooldown { cooldown_ticks: 0, .. }
                | BtNode::Repeat { times: 0, .. } => {
                    return Err(AiError::InvalidDuration);
                }
                _ => {}
            }

            for &child in node_children(node) {
                if (child.0 as usize) >= node_count {
                    return Err(AiError::InvalidNode { node: child });
                }
            }
        }

        let mut visit = vec![VisitState::Unvisited; node_count];
        validate_tree_dfs(&self.nodes, root, &mut visit, true)?;

        // Ensure disconnected arena nodes are also acyclic so `interrupt_subtree` always terminates.
        for idx in 0..node_count {
            if visit[idx] == VisitState::Unvisited {
                validate_tree_dfs(&self.nodes, NodeId(idx as u32), &mut visit, false)?;
            }
        }

        Ok(BehaviorTree { root, nodes: self.nodes })
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum VisitState {
    Unvisited,
    Visiting,
    Visited,
}

fn node_children<C, A>(node: &BtNode<C, A>) -> &[NodeId] {
    match node {
        BtNode::Condition(_) | BtNode::Action(_) => &[],
        BtNode::Sequence(children)
        | BtNode::ReactiveSequence(children)
        | BtNode::Selector(children)
        | BtNode::ReactiveSelector(children)
        | BtNode::Parallel { children, .. } => children,
        BtNode::Invert(child)
        | BtNode::AlwaysSucceed(child)
        | BtNode::Guard { child, .. }
        | BtNode::Timeout { child, .. }
        | BtNode::Cooldown { child, .. }
        | BtNode::Repeat { child, .. } => std::slice::from_ref(child),
    }
}

fn validate_tree_dfs<C, A>(
    nodes: &[BtNode<C, A>],
    start: NodeId,
    visit: &mut [VisitState],
    forbid_shared: bool,
) -> Result<(), AiError> {
    let mut stack = vec![(start, 0usize)];
    visit[start.0 as usize] = VisitState::Visiting;

    while let Some((node_id, child_idx)) = stack.last_mut() {
        let current = *node_id;
        let children = node_children(&nodes[current.0 as usize]);
        if let Some(&child) = children.get(*child_idx) {
            *child_idx += 1;
            match visit[child.0 as usize] {
                VisitState::Unvisited => {
                    visit[child.0 as usize] = VisitState::Visiting;
                    stack.push((child, 0));
                }
                VisitState::Visiting => {
                    return Err(AiError::CycleDetected { node: child });
                }
                VisitState::Visited if forbid_shared => {
                    return Err(AiError::SharedNode { node: child });
                }
                VisitState::Visited => {}
            }
        } else {
            visit[current.0 as usize] = VisitState::Visited;
            stack.pop();
        }
    }

    Ok(())
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
struct NodeRuntime {
    running: bool,
    child_cursor: usize,
    started_at: Option<SimTick>,
    cooldown_started_at: Option<SimTick>,
    completed_runs: u32,
    parallel_outcome: Option<BtStatus>,
}

struct EvalContext<'a, C, A, Ctx, H> {
    tree: &'a BehaviorTree<C, A>,
    ctx: &'a mut Ctx,
    handler: &'a mut H,
    tick: SimTick,
}

fn mix_option_u64(h: &mut Hasher64, value: Option<u64>) {
    match value {
        Some(v) => {
            h.mix_bool(true);
            h.mix_u64(v);
        }
        None => {
            h.mix_bool(false);
        }
    }
}

fn mix_option_status(h: &mut Hasher64, status: Option<BtStatus>) {
    match status {
        None => h.mix_u8(0),
        Some(BtStatus::Success) => h.mix_u8(1),
        Some(BtStatus::Failure) => h.mix_u8(2),
        Some(BtStatus::Running) => h.mix_u8(3),
    }
}

/// Per-agent mutable execution state for a [`BehaviorTree`].
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BtState {
    epoch: Option<Epoch>,
    last_tick: Option<SimTick>,
    nodes: Vec<NodeRuntime>,
    trace_limit: usize,
    trace: Vec<BtTraceEvent>,
}

impl BtState {
    pub fn new<C, A>(tree: &BehaviorTree<C, A>, trace_limit: usize) -> Self {
        Self {
            epoch: None,
            last_tick: None,
            nodes: vec![NodeRuntime::default(); tree.len()],
            trace_limit,
            trace: Vec::new(),
        }
    }

    pub const fn epoch(&self) -> Option<Epoch> {
        self.epoch
    }

    pub const fn last_tick(&self) -> Option<SimTick> {
        self.last_tick
    }

    pub fn is_running(&self, node: NodeId) -> bool {
        self.nodes.get(node.0 as usize).is_some_and(|n| n.running)
    }

    pub fn active_nodes(&self) -> Vec<NodeId> {
        self.nodes.iter().enumerate().filter(|(_, n)| n.running).map(|(i, _)| NodeId(i as u32)).collect()
    }

    pub fn trace(&self) -> &[BtTraceEvent] {
        &self.trace
    }

    pub fn clear_trace(&mut self) {
        self.trace.clear();
    }

    /// Tick the behavior tree for `(epoch, tick)`.
    /// - Rejects stale epochs (`epoch < active`) with `AiError::StaleEpoch`.
    /// - Rejects mismatched `BtState`/`BehaviorTree` lengths with `AiError::StateTreeMismatch`.
    /// - On epoch advance or tick rewind (`tick < last_tick`), aborts any active nodes with
    ///   `AbortReason::Reset` and clears all node runtime state including cooldowns.
    pub fn tick<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        tree: &BehaviorTree<C, A>,
        ctx: &mut Ctx,
        handler: &mut H,
        epoch: Epoch,
        tick: SimTick,
    ) -> Result<BtStatus, AiError> {
        if self.nodes.len() != tree.len() {
            return Err(AiError::StateTreeMismatch { expected_nodes: tree.len(), state_nodes: self.nodes.len() });
        }
        if let Some(expected) = self.epoch
            && epoch < expected
        {
            return Err(AiError::StaleEpoch { expected, got: epoch });
        }

        let epoch_advanced = self.epoch.is_some_and(|e| epoch > e);
        let tick_rewound = self.last_tick.is_some_and(|t| tick < t);
        if epoch_advanced || tick_rewound {
            self.trace.clear();
            self.interrupt(tree, ctx, handler, AbortReason::Reset, tick);
        }

        self.epoch = Some(epoch);
        self.last_tick = Some(tick);

        let mut eval = EvalContext { tree, ctx, handler, tick };
        Ok(self.eval_node(tree.root(), &mut eval))
    }

    /// Abort all currently running nodes (innermost-first post-order).
    /// Cooldowns are cleared only when `reason == AbortReason::Reset`.
    pub fn interrupt<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        tree: &BehaviorTree<C, A>,
        ctx: &mut Ctx,
        handler: &mut H,
        reason: AbortReason,
        tick: SimTick,
    ) {
        if self.nodes.len() != tree.len() {
            return;
        }
        self.interrupt_subtree(tree, tree.root(), ctx, handler, reason, tick);
        if reason == AbortReason::Reset {
            self.nodes.fill(NodeRuntime::default());
        }
    }

    /// Abort a single subtree if active (innermost-first post-order).
    pub fn interrupt_subtree<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        tree: &BehaviorTree<C, A>,
        root: NodeId,
        ctx: &mut Ctx,
        handler: &mut H,
        reason: AbortReason,
        tick: SimTick,
    ) {
        if self.nodes.len() != tree.len() || (root.0 as usize) >= tree.len() {
            return;
        }
        let mut eval = EvalContext { tree, ctx, handler, tick };
        self.abort_node(root, reason, &mut eval);
    }

    pub fn digest(&self) -> u64 {
        let mut h = Hasher64::new();
        mix_option_u64(&mut h, self.epoch);
        mix_option_u64(&mut h, self.last_tick);
        h.mix_u64(self.nodes.len() as u64);
        for node in &self.nodes {
            h.mix_bool(node.running);
            h.mix_u64(node.child_cursor as u64);
            mix_option_u64(&mut h, node.started_at);
            mix_option_u64(&mut h, node.cooldown_started_at);
            h.mix_u32(node.completed_runs);
            mix_option_status(&mut h, node.parallel_outcome);
        }
        h.finish()
    }

    fn record_trace(&mut self, tick: SimTick, node: NodeId, kind: BtTraceKind) {
        if self.trace_limit == 0 {
            return;
        }
        if self.trace.len() >= self.trace_limit {
            let drop_count = self.trace.len() - self.trace_limit + 1;
            self.trace.drain(..drop_count);
        }
        self.trace.push(BtTraceEvent { tick, node, kind });
    }

    fn abort_node<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        node_id: NodeId,
        reason: AbortReason,
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) {
        let idx = node_id.0 as usize;
        let is_reset = reason == AbortReason::Reset;
        let was_running = self.nodes[idx].running;

        if !was_running && !is_reset {
            self.nodes[idx].parallel_outcome = None;
            return;
        }

        let tree = eval.tree;
        for &child in node_children(&tree.nodes[idx]) {
            self.abort_node(child, reason, eval);
        }

        if was_running {
            if let BtNode::Action(action) = &tree.nodes[idx] {
                eval.handler.abort_action(action, eval.ctx, reason, eval.tick);
            }
            self.record_trace(eval.tick, node_id, BtTraceKind::Aborted(reason));
        }

        let slot = &mut self.nodes[idx];
        slot.running = false;
        slot.child_cursor = 0;
        slot.started_at = None;
        slot.completed_runs = 0;
        slot.parallel_outcome = None;
        if is_reset {
            slot.cooldown_started_at = None;
        }
    }

    fn eval_node<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        node_id: NodeId,
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) -> BtStatus {
        let idx = node_id.0 as usize;
        let tree = eval.tree;
        let status = match &tree.nodes[idx] {
            BtNode::Condition(cond) => {
                self.nodes[idx].running = false;
                if eval.handler.eval_condition(cond, eval.ctx, eval.tick) {
                    BtStatus::Success
                } else {
                    BtStatus::Failure
                }
            }
            BtNode::Action(action) => {
                let outcome = eval.handler.tick_action(action, eval.ctx, eval.tick);
                self.nodes[idx].running = outcome == BtStatus::Running;
                outcome
            }
            BtNode::Sequence(children) => self.eval_sequence(idx, children, eval),
            BtNode::ReactiveSequence(children) => self.eval_reactive_sequence(idx, children, eval),
            BtNode::Selector(children) => self.eval_selector(idx, children, eval),
            BtNode::ReactiveSelector(children) => self.eval_reactive_selector(idx, children, eval),
            BtNode::Parallel { children, success_threshold, failure_threshold } => {
                self.eval_parallel(idx, children, *success_threshold, *failure_threshold, eval)
            }
            BtNode::Invert(child) => {
                let outcome = match self.eval_node(*child, eval) {
                    BtStatus::Success => BtStatus::Failure,
                    BtStatus::Failure => BtStatus::Success,
                    BtStatus::Running => BtStatus::Running,
                };
                self.nodes[idx].running = outcome == BtStatus::Running;
                outcome
            }
            BtNode::AlwaysSucceed(child) => {
                let outcome = match self.eval_node(*child, eval) {
                    BtStatus::Success | BtStatus::Failure => BtStatus::Success,
                    BtStatus::Running => BtStatus::Running,
                };
                self.nodes[idx].running = outcome == BtStatus::Running;
                outcome
            }
            BtNode::Guard { condition, child } => self.eval_guard(idx, condition, *child, eval),
            BtNode::Timeout { max_ticks, child } => self.eval_timeout(idx, *max_ticks, *child, eval),
            BtNode::Cooldown { cooldown_ticks, policy, child } => {
                self.eval_cooldown(idx, *cooldown_ticks, *policy, *child, eval)
            }
            BtNode::Repeat { times, child } => self.eval_repeat(idx, *times, *child, eval),
        };
        self.record_trace(eval.tick, node_id, BtTraceKind::Evaluated(status));
        status
    }

    fn eval_sequence<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        idx: usize,
        children: &[NodeId],
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) -> BtStatus {
        let mut cursor = if self.nodes[idx].running { self.nodes[idx].child_cursor } else { 0 };
        while cursor < children.len() {
            match self.eval_node(children[cursor], eval) {
                BtStatus::Success => {
                    cursor += 1;
                }
                BtStatus::Running => {
                    self.nodes[idx].running = true;
                    self.nodes[idx].child_cursor = cursor;
                    return BtStatus::Running;
                }
                BtStatus::Failure => {
                    self.nodes[idx].running = false;
                    self.nodes[idx].child_cursor = 0;
                    return BtStatus::Failure;
                }
            }
        }
        self.nodes[idx].running = false;
        self.nodes[idx].child_cursor = 0;
        BtStatus::Success
    }

    fn eval_reactive_sequence<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        idx: usize,
        children: &[NodeId],
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) -> BtStatus {
        for (i, &child) in children.iter().enumerate() {
            match self.eval_node(child, eval) {
                BtStatus::Success => {}
                BtStatus::Running => {
                    for &sibling in &children[i + 1..] {
                        self.abort_node(sibling, AbortReason::Preempted, eval);
                    }
                    self.nodes[idx].running = true;
                    self.nodes[idx].child_cursor = i;
                    return BtStatus::Running;
                }
                BtStatus::Failure => {
                    for &sibling in &children[i + 1..] {
                        self.abort_node(sibling, AbortReason::Preempted, eval);
                    }
                    self.nodes[idx].running = false;
                    self.nodes[idx].child_cursor = 0;
                    return BtStatus::Failure;
                }
            }
        }
        self.nodes[idx].running = false;
        self.nodes[idx].child_cursor = 0;
        BtStatus::Success
    }

    fn eval_selector<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        idx: usize,
        children: &[NodeId],
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) -> BtStatus {
        let mut cursor = if self.nodes[idx].running { self.nodes[idx].child_cursor } else { 0 };
        while cursor < children.len() {
            match self.eval_node(children[cursor], eval) {
                BtStatus::Failure => {
                    cursor += 1;
                }
                BtStatus::Running => {
                    self.nodes[idx].running = true;
                    self.nodes[idx].child_cursor = cursor;
                    return BtStatus::Running;
                }
                BtStatus::Success => {
                    self.nodes[idx].running = false;
                    self.nodes[idx].child_cursor = 0;
                    return BtStatus::Success;
                }
            }
        }
        self.nodes[idx].running = false;
        self.nodes[idx].child_cursor = 0;
        BtStatus::Failure
    }

    fn eval_reactive_selector<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        idx: usize,
        children: &[NodeId],
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) -> BtStatus {
        for (i, &child) in children.iter().enumerate() {
            match self.eval_node(child, eval) {
                BtStatus::Failure => {}
                BtStatus::Running => {
                    for &sibling in &children[i + 1..] {
                        self.abort_node(sibling, AbortReason::Preempted, eval);
                    }
                    self.nodes[idx].running = true;
                    self.nodes[idx].child_cursor = i;
                    return BtStatus::Running;
                }
                BtStatus::Success => {
                    for &sibling in &children[i + 1..] {
                        self.abort_node(sibling, AbortReason::Preempted, eval);
                    }
                    self.nodes[idx].running = false;
                    self.nodes[idx].child_cursor = 0;
                    return BtStatus::Success;
                }
            }
        }
        self.nodes[idx].running = false;
        self.nodes[idx].child_cursor = 0;
        BtStatus::Failure
    }

    fn eval_parallel<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        idx: usize,
        children: &[NodeId],
        success_threshold: usize,
        failure_threshold: usize,
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) -> BtStatus {
        if !self.nodes[idx].running {
            for &child in children {
                self.nodes[child.0 as usize].parallel_outcome = None;
            }
        }

        let mut successes = 0usize;
        let mut failures = 0usize;
        let mut still_running = 0usize;

        for &child in children {
            let child_idx = child.0 as usize;
            let status = if let Some(done) = self.nodes[child_idx].parallel_outcome {
                done
            } else {
                let outcome = self.eval_node(child, eval);
                if outcome != BtStatus::Running {
                    self.nodes[child_idx].parallel_outcome = Some(outcome);
                }
                outcome
            };

            match status {
                BtStatus::Success => successes += 1,
                BtStatus::Failure => failures += 1,
                BtStatus::Running => still_running += 1,
            }

            if successes >= success_threshold {
                self.finish_parallel(idx, children, eval);
                return BtStatus::Success;
            }
            if failures >= failure_threshold {
                self.finish_parallel(idx, children, eval);
                return BtStatus::Failure;
            }
        }

        if still_running == 0 {
            self.finish_parallel(idx, children, eval);
            return BtStatus::Failure;
        }

        self.nodes[idx].running = true;
        BtStatus::Running
    }

    fn finish_parallel<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        idx: usize,
        children: &[NodeId],
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) {
        for &child in children {
            self.abort_node(child, AbortReason::Preempted, eval);
            self.nodes[child.0 as usize].parallel_outcome = None;
        }
        self.nodes[idx].running = false;
        self.nodes[idx].child_cursor = 0;
    }

    fn eval_guard<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        idx: usize,
        condition: &C,
        child: NodeId,
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) -> BtStatus {
        if !eval.handler.eval_condition(condition, eval.ctx, eval.tick) {
            if self.nodes[idx].running || self.nodes[child.0 as usize].running {
                self.abort_node(child, AbortReason::ConditionFailed, eval);
            }
            self.nodes[idx].running = false;
            return BtStatus::Failure;
        }
        let status = self.eval_node(child, eval);
        self.nodes[idx].running = status == BtStatus::Running;
        status
    }

    fn eval_timeout<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        idx: usize,
        max_ticks: u64,
        child: NodeId,
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) -> BtStatus {
        let was_running = self.nodes[idx].running;
        let started_at = if was_running {
            self.nodes[idx].started_at.unwrap_or(eval.tick)
        } else {
            self.nodes[idx].started_at = Some(eval.tick);
            eval.tick
        };

        if was_running && eval.tick.saturating_sub(started_at) >= max_ticks {
            self.abort_node(child, AbortReason::Timeout, eval);
            self.nodes[idx].running = false;
            self.nodes[idx].started_at = None;
            return BtStatus::Failure;
        }

        let status = self.eval_node(child, eval);
        if status == BtStatus::Running {
            self.nodes[idx].running = true;
        } else {
            self.nodes[idx].running = false;
            self.nodes[idx].started_at = None;
        }
        status
    }

    fn eval_cooldown<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        idx: usize,
        cooldown_ticks: u64,
        policy: CooldownPolicy,
        child: NodeId,
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) -> BtStatus {
        if !self.nodes[idx].running
            && let Some(started_at) = self.nodes[idx].cooldown_started_at
        {
            if eval.tick.saturating_sub(started_at) < cooldown_ticks {
                return BtStatus::Failure;
            }
            self.nodes[idx].cooldown_started_at = None;
        }

        let status = self.eval_node(child, eval);
        match status {
            BtStatus::Running => {
                self.nodes[idx].running = true;
            }
            BtStatus::Success => {
                self.nodes[idx].running = false;
                self.nodes[idx].cooldown_started_at = Some(eval.tick);
            }
            BtStatus::Failure => {
                self.nodes[idx].running = false;
                if policy == CooldownPolicy::OnFinish {
                    self.nodes[idx].cooldown_started_at = Some(eval.tick);
                }
            }
        }
        status
    }

    fn eval_repeat<C, A, Ctx, H: BtHandler<C, A, Ctx>>(
        &mut self,
        idx: usize,
        times: u32,
        child: NodeId,
        eval: &mut EvalContext<'_, C, A, Ctx, H>,
    ) -> BtStatus {
        while self.nodes[idx].completed_runs < times {
            match self.eval_node(child, eval) {
                BtStatus::Running => {
                    self.nodes[idx].running = true;
                    return BtStatus::Running;
                }
                BtStatus::Failure => {
                    self.nodes[idx].running = false;
                    self.nodes[idx].completed_runs = 0;
                    return BtStatus::Failure;
                }
                BtStatus::Success => {
                    self.nodes[idx].completed_runs += 1;
                }
            }
        }
        self.nodes[idx].running = false;
        self.nodes[idx].completed_runs = 0;
        BtStatus::Success
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Cond {
        A,
        B,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum Act {
        A,
        B,
        C,
        D,
    }

    struct ScriptCtx {
        conds: [bool; 2],
        outcomes: [BtStatus; 4],
        /// Optional queued responses per action (consumed from front before falling back to `outcomes`).
        queues: [Vec<BtStatus>; 4],
        tick_calls: Vec<(Act, SimTick)>,
        abort_calls: Vec<(Act, AbortReason, SimTick)>,
    }

    impl ScriptCtx {
        fn new() -> Self {
            Self {
                conds: [false; 2],
                outcomes: [BtStatus::Success; 4],
                queues: [Vec::new(), Vec::new(), Vec::new(), Vec::new()],
                tick_calls: Vec::new(),
                abort_calls: Vec::new(),
            }
        }

        fn cond_idx(c: Cond) -> usize {
            match c {
                Cond::A => 0,
                Cond::B => 1,
            }
        }

        fn act_idx(a: Act) -> usize {
            match a {
                Act::A => 0,
                Act::B => 1,
                Act::C => 2,
                Act::D => 3,
            }
        }

        fn set_cond(&mut self, c: Cond, value: bool) {
            self.conds[Self::cond_idx(c)] = value;
        }

        fn set_outcome(&mut self, a: Act, status: BtStatus) {
            self.outcomes[Self::act_idx(a)] = status;
        }

        fn push_outcomes(&mut self, a: Act, list: &[BtStatus]) {
            self.queues[Self::act_idx(a)].extend_from_slice(list);
        }
    }

    struct ScriptHandler;

    impl BtHandler<Cond, Act, ScriptCtx> for ScriptHandler {
        fn eval_condition(&mut self, cond: &Cond, ctx: &ScriptCtx, _tick: SimTick) -> bool {
            ctx.conds[ScriptCtx::cond_idx(*cond)]
        }

        fn tick_action(&mut self, action: &Act, ctx: &mut ScriptCtx, tick: SimTick) -> BtStatus {
            ctx.tick_calls.push((*action, tick));
            let queue = &mut ctx.queues[ScriptCtx::act_idx(*action)];
            if !queue.is_empty() { queue.remove(0) } else { ctx.outcomes[ScriptCtx::act_idx(*action)] }
        }

        fn abort_action(&mut self, action: &Act, ctx: &mut ScriptCtx, reason: AbortReason, tick: SimTick) {
            ctx.abort_calls.push((*action, reason, tick));
        }
    }

    struct RecordingHandler {
        cond_calls: Vec<(Cond, SimTick)>,
    }

    impl RecordingHandler {
        fn new() -> Self {
            Self { cond_calls: Vec::new() }
        }
    }

    impl BtHandler<Cond, Act, ScriptCtx> for RecordingHandler {
        fn eval_condition(&mut self, cond: &Cond, ctx: &ScriptCtx, tick: SimTick) -> bool {
            self.cond_calls.push((*cond, tick));
            ctx.conds[ScriptCtx::cond_idx(*cond)]
        }

        fn tick_action(&mut self, action: &Act, ctx: &mut ScriptCtx, tick: SimTick) -> BtStatus {
            ScriptHandler.tick_action(action, ctx, tick)
        }

        fn abort_action(&mut self, action: &Act, ctx: &mut ScriptCtx, reason: AbortReason, tick: SimTick) {
            ScriptHandler.abort_action(action, ctx, reason, tick);
        }
    }

    #[test]
    fn builder_rejects_invalid_nodes() {
        let empty = BtBuilder::<Cond, Act>::new();
        assert_eq!(empty.build(NodeId(0)), Err(AiError::InvalidNode { node: NodeId(0) }));

        let mut b = BtBuilder::<Cond, Act>::new();
        let _unused = b.action(Act::A);
        assert_eq!(b.build(NodeId(5)), Err(AiError::InvalidNode { node: NodeId(5) }));

        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let root = b.sequence([a, NodeId(99)]);
        assert_eq!(b.build(root), Err(AiError::InvalidNode { node: NodeId(99) }));

        let mut b = BtBuilder::<Cond, Act>::new();
        let root = b.guard(Cond::A, NodeId(42));
        assert_eq!(b.build(root), Err(AiError::InvalidNode { node: NodeId(42) }));
    }

    #[test]
    fn builder_rejects_empty_composites() {
        let mut b = BtBuilder::<Cond, Act>::new();
        let r = b.sequence(Vec::new());
        assert_eq!(b.build(r), Err(AiError::EmptyComposite { node: r }));

        let mut b = BtBuilder::<Cond, Act>::new();
        let r = b.reactive_sequence(Vec::new());
        assert_eq!(b.build(r), Err(AiError::EmptyComposite { node: r }));

        let mut b = BtBuilder::<Cond, Act>::new();
        let r = b.selector(Vec::new());
        assert_eq!(b.build(r), Err(AiError::EmptyComposite { node: r }));

        let mut b = BtBuilder::<Cond, Act>::new();
        let r = b.reactive_selector(Vec::new());
        assert_eq!(b.build(r), Err(AiError::EmptyComposite { node: r }));

        let mut b = BtBuilder::<Cond, Act>::new();
        let r = b.parallel(Vec::new(), 1, 1);
        assert_eq!(b.build(r), Err(AiError::EmptyComposite { node: r }));
    }

    #[test]
    fn builder_rejects_invalid_thresholds_and_durations() {
        for (st, ft) in [(0, 1), (3, 1), (1, 0), (1, 3)] {
            let mut b = BtBuilder::<Cond, Act>::new();
            let a = b.action(Act::A);
            let c = b.action(Act::B);
            let r = b.parallel([a, c], st, ft);
            assert_eq!(b.build(r), Err(AiError::InvalidThreshold));
        }

        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let r = b.timeout(0, a);
        assert_eq!(b.build(r), Err(AiError::InvalidDuration));

        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let r = b.cooldown(0, CooldownPolicy::OnSuccess, a);
        assert_eq!(b.build(r), Err(AiError::InvalidDuration));

        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let r = b.repeat(0, a);
        assert_eq!(b.build(r), Err(AiError::InvalidDuration));
    }

    #[test]
    fn builder_rejects_cycles_and_shared_nodes() {
        // Self-cycle.
        let mut b = BtBuilder::<Cond, Act>::new();
        let r = b.invert(NodeId(0));
        assert_eq!(b.build(r), Err(AiError::CycleDetected { node: r }));

        // Multi-node cycle under root: root -> n1 -> n2 -> n1.
        let mut b = BtBuilder::<Cond, Act>::new();
        let n1 = b.invert(NodeId(1));
        let _n2 = b.always_succeed(n1);
        let root = b.timeout(5, n1);
        assert_eq!(b.build(root), Err(AiError::CycleDetected { node: n1 }));

        // Direct duplicate child in one composite.
        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let root = b.sequence([a, a]);
        assert_eq!(b.build(root), Err(AiError::SharedNode { node: a }));

        // Diamond DAG sharing one leaf across two branches.
        let mut b = BtBuilder::<Cond, Act>::new();
        let leaf = b.action(Act::A);
        let left = b.invert(leaf);
        let right = b.always_succeed(leaf);
        let root = b.selector([left, right]);
        assert_eq!(b.build(root), Err(AiError::SharedNode { node: leaf }));

        // Disconnected cycle is also rejected so `interrupt_subtree` can never loop.
        let mut b = BtBuilder::<Cond, Act>::new();
        let c0 = b.invert(NodeId(1));
        let _c1 = b.invert(c0);
        let root = b.action(Act::A);
        assert_eq!(b.build(root), Err(AiError::CycleDetected { node: c0 }));

        // Unused alternate root referencing a node in the active tree is allowed.
        let mut b = BtBuilder::<Cond, Act>::new();
        let leaf = b.action(Act::A);
        let _alt = b.invert(leaf);
        let root = b.always_succeed(leaf);
        assert!(b.build(root).is_ok());
    }

    #[test]
    fn state_tree_mismatch_rejected_without_mutation() {
        let mut b1 = BtBuilder::<Cond, Act>::new();
        let a1 = b1.action(Act::A);
        let t1 = b1.build(a1).unwrap();

        let mut b2 = BtBuilder::<Cond, Act>::new();
        let a2 = b2.action(Act::A);
        let r2 = b2.invert(a2);
        let t2 = b2.build(r2).unwrap();

        let mut state = BtState::new(&t1, 16);
        let mut ctx = ScriptCtx::new();
        let mut handler = ScriptHandler;
        let before = state.digest();

        assert_eq!(
            state.tick(&t2, &mut ctx, &mut handler, 1, 0),
            Err(AiError::StateTreeMismatch { expected_nodes: 2, state_nodes: 1 })
        );
        assert_eq!(state.epoch(), None);
        assert_eq!(state.last_tick(), None);
        assert_eq!(state.digest(), before);
        assert!(ctx.tick_calls.is_empty());
    }

    #[test]
    fn memoryful_sequence_and_selector_resume_from_running_child() {
        // Memoryful Sequence: [A, B, C]
        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let act_b = b.action(Act::B);
        let c = b.action(Act::C);
        let seq = b.sequence([a, act_b, c]);
        let tree = b.build(seq).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Success);
        ctx.push_outcomes(Act::B, &[BtStatus::Running, BtStatus::Success]);
        ctx.set_outcome(Act::C, BtStatus::Success);

        let mut h = ScriptHandler;
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 1), Ok(BtStatus::Running));
        assert!(state.is_running(seq));
        assert!(state.is_running(act_b));
        assert!(!state.is_running(a));

        // On tick 2, A must NOT be re-ticked; B resumes and advances to C.
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 2), Ok(BtStatus::Success));
        assert_eq!(ctx.tick_calls, vec![(Act::A, 1), (Act::B, 1), (Act::B, 2), (Act::C, 2)]);
        assert!(state.active_nodes().is_empty());

        // Failure in middle resets cursor so next tick restarts at A.
        ctx.tick_calls.clear();
        ctx.push_outcomes(Act::B, &[BtStatus::Running, BtStatus::Failure]);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 3), Ok(BtStatus::Running));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 4), Ok(BtStatus::Failure));
        ctx.set_outcome(Act::B, BtStatus::Success);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 5), Ok(BtStatus::Success));
        assert_eq!(ctx.tick_calls, vec![(Act::A, 3), (Act::B, 3), (Act::B, 4), (Act::A, 5), (Act::B, 5), (Act::C, 5)]);

        // Memoryful Selector: [A, B, C]
        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let act_b = b.action(Act::B);
        let c = b.action(Act::C);
        let sel = b.selector([a, act_b, c]);
        let tree = b.build(sel).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Failure);
        ctx.push_outcomes(Act::B, &[BtStatus::Running, BtStatus::Failure]);
        ctx.set_outcome(Act::C, BtStatus::Success);

        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 10), Ok(BtStatus::Running));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 11), Ok(BtStatus::Success));
        // A was only tried on tick 10; tick 11 resumed at B then fell through to C.
        assert_eq!(ctx.tick_calls, vec![(Act::A, 10), (Act::B, 10), (Act::B, 11), (Act::C, 11)]);
    }

    #[test]
    fn reactive_sequence_and_reactive_selector_preempt_siblings() {
        // ReactiveSequence: [Cond::A, Act::A, Act::B]
        let mut b = BtBuilder::<Cond, Act>::new();
        let cond_a = b.condition(Cond::A);
        let act_a = b.action(Act::A);
        let act_b = b.action(Act::B);
        let rseq = b.reactive_sequence([cond_a, act_a, act_b]);
        let tree = b.build(rseq).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        let mut h = RecordingHandler::new();
        ctx.set_cond(Cond::A, true);
        ctx.set_outcome(Act::A, BtStatus::Success);
        ctx.set_outcome(Act::B, BtStatus::Running);

        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 1), Ok(BtStatus::Running));
        assert!(state.is_running(act_b));

        // Flip Cond::A to false -> Act::B is preempted.
        ctx.set_cond(Cond::A, false);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 2), Ok(BtStatus::Failure));
        assert_eq!(ctx.abort_calls, vec![(Act::B, AbortReason::Preempted, 2)]);
        assert!(state.active_nodes().is_empty());
        assert_eq!(h.cond_calls, vec![(Cond::A, 1), (Cond::A, 2)]);

        // Restart so Act::B is running, then Act::A returns Running -> Act::B preempted.
        ctx.abort_calls.clear();
        ctx.set_cond(Cond::A, true);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 3), Ok(BtStatus::Running));
        ctx.set_outcome(Act::A, BtStatus::Running);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 4), Ok(BtStatus::Running));
        assert_eq!(ctx.abort_calls, vec![(Act::B, AbortReason::Preempted, 4)]);
        assert!(state.is_running(act_a));
        assert!(!state.is_running(act_b));

        // ReactiveSelector: [Act::A (high), Act::B (low)]
        let mut b = BtBuilder::<Cond, Act>::new();
        let high = b.action(Act::A);
        let low = b.action(Act::B);
        let rsel = b.reactive_selector([high, low]);
        let tree = b.build(rsel).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        let mut sh = ScriptHandler;
        ctx.set_outcome(Act::A, BtStatus::Failure);
        ctx.set_outcome(Act::B, BtStatus::Running);

        assert_eq!(state.tick(&tree, &mut ctx, &mut sh, 1, 10), Ok(BtStatus::Running));
        assert!(state.is_running(low));

        // Higher-priority branch becomes Running -> low preempted.
        ctx.set_outcome(Act::A, BtStatus::Running);
        assert_eq!(state.tick(&tree, &mut ctx, &mut sh, 1, 11), Ok(BtStatus::Running));
        assert_eq!(ctx.abort_calls, vec![(Act::B, AbortReason::Preempted, 11)]);
        assert!(state.is_running(high));
        assert!(!state.is_running(low));

        // Low resumes when high fails, then high succeeds immediately -> low preempted again.
        ctx.abort_calls.clear();
        ctx.set_outcome(Act::A, BtStatus::Failure);
        assert_eq!(state.tick(&tree, &mut ctx, &mut sh, 1, 12), Ok(BtStatus::Running));
        ctx.set_outcome(Act::A, BtStatus::Success);
        assert_eq!(state.tick(&tree, &mut ctx, &mut sh, 1, 13), Ok(BtStatus::Success));
        assert_eq!(ctx.abort_calls, vec![(Act::B, AbortReason::Preempted, 13)]);
        assert!(state.active_nodes().is_empty());
    }

    #[test]
    fn deep_nested_preemption_aborts_innermost_first_and_clears_all_progress() {
        // ReactiveSelector([
        //   Cond::A (high priority emergency),
        //   Sequence([
        //     Act::A (step 0),
        //     Repeat(3, Timeout(5, Parallel(success=3, fail=2, [Act::B, Act::C, Act::D])))
        //   ])
        // ])
        let mut b = BtBuilder::<Cond, Act>::new();
        let emergency = b.condition(Cond::A);
        let step0 = b.action(Act::A);
        let leaf_done = b.action(Act::B);
        let leaf_r1 = b.action(Act::C);
        let leaf_r2 = b.action(Act::D);
        let par = b.parallel([leaf_done, leaf_r1, leaf_r2], 3, 2);
        let timeout = b.timeout(5, par);
        let repeat = b.repeat(3, timeout);
        let seq = b.sequence([step0, repeat]);
        let root = b.reactive_selector([emergency, seq]);
        let tree = b.build(root).unwrap();

        let mut state = BtState::new(&tree, 128);
        let mut ctx = ScriptCtx::new();
        let mut h = ScriptHandler;

        ctx.set_cond(Cond::A, false);
        ctx.set_outcome(Act::A, BtStatus::Success);
        // First cycle of Repeat completes immediately on tick 1: B=Success, C=Success, D=Success.
        // Second cycle starts immediately on tick 1: B=Success, C=Running, D=Running.
        ctx.push_outcomes(Act::B, &[BtStatus::Success, BtStatus::Success]);
        ctx.push_outcomes(Act::C, &[BtStatus::Success, BtStatus::Running]);
        ctx.push_outcomes(Act::D, &[BtStatus::Success, BtStatus::Running]);

        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 10), Ok(BtStatus::Running));
        assert!(state.is_running(seq));
        assert!(state.is_running(repeat));
        assert!(state.is_running(timeout));
        assert!(state.is_running(par));
        assert!(!state.is_running(leaf_done));
        assert!(state.is_running(leaf_r1));
        assert!(state.is_running(leaf_r2));

        // Preempt on tick 11 via high-priority emergency condition.
        state.clear_trace();
        ctx.set_cond(Cond::A, true);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 11), Ok(BtStatus::Success));

        // Only the two actively running leaves received abort_action, in left-to-right order.
        assert_eq!(ctx.abort_calls, vec![(Act::C, AbortReason::Preempted, 11), (Act::D, AbortReason::Preempted, 11)]);
        assert!(state.active_nodes().is_empty());

        // Verify strict innermost-first post-order Aborted trace events.
        let aborted_nodes: Vec<NodeId> = state
            .trace()
            .iter()
            .filter_map(|e| match e.kind {
                BtTraceKind::Aborted(AbortReason::Preempted) => Some(e.node),
                _ => None,
            })
            .collect();
        assert_eq!(aborted_nodes, vec![leaf_r1, leaf_r2, par, timeout, repeat, seq]);

        // Resume much later (tick 100, well past old Timeout started_at=10 + 5).
        // Must have ZERO residual progress:
        // - Sequence restarts at step0 (Act::A)
        // - Timeout does not immediately expire from old tick 10
        // - Parallel re-ticks leaf_done (Act::B)
        // - Repeat must execute all 3 full cycles again.
        ctx.tick_calls.clear();
        ctx.abort_calls.clear();
        ctx.set_cond(Cond::A, false);
        ctx.set_outcome(Act::A, BtStatus::Success);
        ctx.set_outcome(Act::B, BtStatus::Success);
        ctx.set_outcome(Act::C, BtStatus::Success);
        ctx.set_outcome(Act::D, BtStatus::Success);

        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 100), Ok(BtStatus::Success));
        assert!(ctx.abort_calls.is_empty());
        assert_eq!(
            ctx.tick_calls,
            vec![
                (Act::A, 100),
                (Act::B, 100),
                (Act::C, 100),
                (Act::D, 100),
                (Act::B, 100),
                (Act::C, 100),
                (Act::D, 100),
                (Act::B, 100),
                (Act::C, 100),
                (Act::D, 100),
            ]
        );
    }

    #[test]
    fn guard_aborts_running_child_on_condition_failure() {
        let mut b = BtBuilder::<Cond, Act>::new();
        let act_a = b.action(Act::A);
        let act_b = b.action(Act::B);
        let seq = b.sequence([act_a, act_b]);
        let guard = b.guard(Cond::A, seq);
        let tree = b.build(guard).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        let mut h = ScriptHandler;

        ctx.set_cond(Cond::A, true);
        ctx.set_outcome(Act::A, BtStatus::Success);
        ctx.set_outcome(Act::B, BtStatus::Running);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 1), Ok(BtStatus::Running));

        // Guard condition becomes false mid-run -> child subtree aborted with ConditionFailed.
        ctx.set_cond(Cond::A, false);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 2), Ok(BtStatus::Failure));
        assert_eq!(ctx.abort_calls, vec![(Act::B, AbortReason::ConditionFailed, 2)]);
        assert!(state.active_nodes().is_empty());

        // Still false on tick 3 -> no duplicate abort.
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 3), Ok(BtStatus::Failure));
        assert_eq!(ctx.abort_calls.len(), 1);

        // True again on tick 4 -> Sequence restarts from Act::A (not Act::B).
        ctx.tick_calls.clear();
        ctx.set_cond(Cond::A, true);
        ctx.set_outcome(Act::B, BtStatus::Success);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 4), Ok(BtStatus::Success));
        assert_eq!(ctx.tick_calls, vec![(Act::A, 4), (Act::B, 4)]);
    }

    #[test]
    fn timeout_fires_at_exact_boundary_and_is_overflow_safe() {
        let mut b = BtBuilder::<Cond, Act>::new();
        let act = b.action(Act::A);
        let to = b.timeout(3, act);
        let tree = b.build(to).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        let mut h = ScriptHandler;
        ctx.set_outcome(Act::A, BtStatus::Running);

        // Starts at tick 10 -> runs at 10 (dt=0), 11 (dt=1), 12 (dt=2), times out at 13 (dt=3).
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 10), Ok(BtStatus::Running));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 11), Ok(BtStatus::Running));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 12), Ok(BtStatus::Running));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 13), Ok(BtStatus::Failure));
        assert_eq!(ctx.tick_calls, vec![(Act::A, 10), (Act::A, 11), (Act::A, 12)]);
        assert_eq!(ctx.abort_calls, vec![(Act::A, AbortReason::Timeout, 13)]);
        assert!(state.active_nodes().is_empty());

        // Overflow-safe near u64::MAX with max_ticks = 2.
        let mut b = BtBuilder::<Cond, Act>::new();
        let act = b.action(Act::A);
        let to = b.timeout(2, act);
        let tree = b.build(to).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Running);

        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, u64::MAX - 2), Ok(BtStatus::Running));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, u64::MAX - 1), Ok(BtStatus::Running));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, u64::MAX), Ok(BtStatus::Failure));
        assert_eq!(ctx.abort_calls, vec![(Act::A, AbortReason::Timeout, u64::MAX)]);

        // max_ticks = 1 boundary: runs on tick 5, times out on tick 6.
        let mut b = BtBuilder::<Cond, Act>::new();
        let act = b.action(Act::A);
        let to = b.timeout(1, act);
        let tree = b.build(to).unwrap();
        let mut state = BtState::new(&tree, 16);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Running);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 5), Ok(BtStatus::Running));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 6), Ok(BtStatus::Failure));
        assert_eq!(ctx.abort_calls, vec![(Act::A, AbortReason::Timeout, 6)]);
    }

    #[test]
    fn cooldown_policies_overflow_safety_and_reset_preservation() {
        let mut h = ScriptHandler;

        // OnSuccess policy: Failure does NOT start cooldown; Success DOES.
        let mut b = BtBuilder::<Cond, Act>::new();
        let act = b.action(Act::A);
        let cd = b.cooldown(4, CooldownPolicy::OnSuccess, act);
        let tree = b.build(cd).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Failure);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 10), Ok(BtStatus::Failure));
        ctx.set_outcome(Act::A, BtStatus::Success);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 11), Ok(BtStatus::Success));
        // Locked out during ticks 11..15 (dt = 0, 1, 2, 3).
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 12), Ok(BtStatus::Failure));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 14), Ok(BtStatus::Failure));
        // Preserved across non-Reset interrupt.
        state.interrupt(&tree, &mut ctx, &mut h, AbortReason::Preempted, 14);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 14), Ok(BtStatus::Failure));
        // Unblocked at exact tick 15 (15 - 11 == 4).
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 15), Ok(BtStatus::Success));
        assert_eq!(ctx.tick_calls, vec![(Act::A, 10), (Act::A, 11), (Act::A, 15)]);

        // Direct AbortReason::Reset clears cooldown immediately.
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 16), Ok(BtStatus::Failure));
        state.interrupt(&tree, &mut ctx, &mut h, AbortReason::Reset, 16);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 16), Ok(BtStatus::Success));

        // OnFinish policy: Failure DOES start cooldown.
        let mut b = BtBuilder::<Cond, Act>::new();
        let act = b.action(Act::A);
        let cd = b.cooldown(3, CooldownPolicy::OnFinish, act);
        let tree = b.build(cd).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Failure);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 20), Ok(BtStatus::Failure));
        ctx.set_outcome(Act::A, BtStatus::Success);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 22), Ok(BtStatus::Failure));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 23), Ok(BtStatus::Success));
        assert_eq!(ctx.tick_calls, vec![(Act::A, 20), (Act::A, 23)]);

        // Overflow-safe near u64::MAX: cooldown_ticks=5 starting at u64::MAX - 1 stays locked at u64::MAX,
        // while cooldown_ticks=2 starting at u64::MAX - 2 unblocks at exact u64::MAX.
        let mut b = BtBuilder::<Cond, Act>::new();
        let act = b.action(Act::A);
        let cd = b.cooldown(5, CooldownPolicy::OnSuccess, act);
        let tree = b.build(cd).unwrap();

        let mut state = BtState::new(&tree, 16);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Success);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, u64::MAX - 1), Ok(BtStatus::Success));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, u64::MAX), Ok(BtStatus::Failure));
        assert_eq!(ctx.tick_calls, vec![(Act::A, u64::MAX - 1)]);

        let mut b = BtBuilder::<Cond, Act>::new();
        let act = b.action(Act::A);
        let cd = b.cooldown(2, CooldownPolicy::OnSuccess, act);
        let tree = b.build(cd).unwrap();

        let mut state = BtState::new(&tree, 16);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Success);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, u64::MAX - 2), Ok(BtStatus::Success));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, u64::MAX - 1), Ok(BtStatus::Failure));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, u64::MAX), Ok(BtStatus::Success));
        assert_eq!(ctx.tick_calls, vec![(Act::A, u64::MAX - 2), (Act::A, u64::MAX)]);
    }

    #[test]
    fn parallel_thresholds_cache_completed_children_and_abort_remaining_siblings() {
        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let act_b = b.action(Act::B);
        let c = b.action(Act::C);
        let par = b.parallel([a, act_b, c], 2, 2);
        let tree = b.build(par).unwrap();

        let mut state = BtState::new(&tree, 64);
        let mut ctx = ScriptCtx::new();
        let mut h = ScriptHandler;

        // Tick 1: A succeeds, B and C keep running.
        ctx.set_outcome(Act::A, BtStatus::Success);
        ctx.set_outcome(Act::B, BtStatus::Running);
        ctx.set_outcome(Act::C, BtStatus::Running);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 1), Ok(BtStatus::Running));
        assert!(!state.is_running(a));
        assert!(state.is_running(act_b));
        assert!(state.is_running(c));

        // Tick 2: A is NOT re-ticked; B succeeds -> hits success_threshold=2 -> C aborted!
        ctx.set_outcome(Act::B, BtStatus::Success);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 2), Ok(BtStatus::Success));
        assert_eq!(ctx.tick_calls, vec![(Act::A, 1), (Act::B, 1), (Act::C, 1), (Act::B, 2)]);
        assert_eq!(ctx.abort_calls, vec![(Act::C, AbortReason::Preempted, 2)]);
        assert!(state.active_nodes().is_empty());

        // Failure threshold: A fails on tick 3 (B, C running); B fails on tick 4 -> C aborted.
        ctx.tick_calls.clear();
        ctx.abort_calls.clear();
        ctx.set_outcome(Act::A, BtStatus::Failure);
        ctx.set_outcome(Act::B, BtStatus::Running);
        ctx.set_outcome(Act::C, BtStatus::Running);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 3), Ok(BtStatus::Running));
        ctx.set_outcome(Act::B, BtStatus::Failure);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 4), Ok(BtStatus::Failure));
        assert_eq!(ctx.tick_calls, vec![(Act::A, 3), (Act::B, 3), (Act::C, 3), (Act::B, 4)]);
        assert_eq!(ctx.abort_calls, vec![(Act::C, AbortReason::Preempted, 4)]);

        // Same-tick threshold: A runs, B immediately hits success_threshold=1 -> A aborted on same tick.
        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let act_b = b.action(Act::B);
        let c = b.action(Act::C);
        let par = b.parallel([a, act_b, c], 1, 2);
        let tree = b.build(par).unwrap();
        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Running);
        ctx.set_outcome(Act::B, BtStatus::Success);
        ctx.set_outcome(Act::C, BtStatus::Running);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 5), Ok(BtStatus::Success));
        assert_eq!(ctx.tick_calls, vec![(Act::A, 5), (Act::B, 5)]);
        assert_eq!(ctx.abort_calls, vec![(Act::A, AbortReason::Preempted, 5)]);

        // All children finish without reaching either threshold (3 children, st=3, ft=2: 2 S + 1 F -> Failure).
        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let act_b = b.action(Act::B);
        let c = b.action(Act::C);
        let par = b.parallel([a, act_b, c], 3, 2);
        let tree = b.build(par).unwrap();
        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Failure);
        ctx.set_outcome(Act::B, BtStatus::Success);
        ctx.set_outcome(Act::C, BtStatus::Success);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 6), Ok(BtStatus::Failure));
        assert!(state.active_nodes().is_empty());
    }

    #[test]
    fn invert_always_succeed_and_repeat_semantics() {
        let mut h = ScriptHandler;

        // Invert + AlwaysSucceed.
        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let inv = b.invert(a);
        let tree_inv = b.build(inv).unwrap();
        let mut state = BtState::new(&tree_inv, 16);
        let mut ctx = ScriptCtx::new();

        ctx.set_outcome(Act::A, BtStatus::Success);
        assert_eq!(state.tick(&tree_inv, &mut ctx, &mut h, 1, 1), Ok(BtStatus::Failure));
        ctx.set_outcome(Act::A, BtStatus::Failure);
        assert_eq!(state.tick(&tree_inv, &mut ctx, &mut h, 1, 2), Ok(BtStatus::Success));
        ctx.set_outcome(Act::A, BtStatus::Running);
        assert_eq!(state.tick(&tree_inv, &mut ctx, &mut h, 1, 3), Ok(BtStatus::Running));
        assert!(state.is_running(inv));
        assert!(state.is_running(a));
        state.interrupt(&tree_inv, &mut ctx, &mut h, AbortReason::Cancelled, 3);
        assert_eq!(ctx.abort_calls, vec![(Act::A, AbortReason::Cancelled, 3)]);

        let mut b = BtBuilder::<Cond, Act>::new();
        let a = b.action(Act::A);
        let ok = b.always_succeed(a);
        let tree_ok = b.build(ok).unwrap();
        let mut state = BtState::new(&tree_ok, 16);
        let mut ctx = ScriptCtx::new();
        ctx.set_outcome(Act::A, BtStatus::Failure);
        assert_eq!(state.tick(&tree_ok, &mut ctx, &mut h, 1, 1), Ok(BtStatus::Success));
        ctx.set_outcome(Act::A, BtStatus::Running);
        assert_eq!(state.tick(&tree_ok, &mut ctx, &mut h, 1, 2), Ok(BtStatus::Running));

        // Repeat mid-cycle preemption resets completed_runs to 0.
        let mut b = BtBuilder::<Cond, Act>::new();
        let preempt = b.condition(Cond::A);
        let work = b.action(Act::A);
        let rep = b.repeat(3, work);
        let root = b.reactive_selector([preempt, rep]);
        let tree = b.build(root).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        ctx.set_cond(Cond::A, false);
        // Tick 1: run 1 succeeds, run 2 returns Running (completed_runs = 1).
        ctx.push_outcomes(Act::A, &[BtStatus::Success, BtStatus::Running]);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 1), Ok(BtStatus::Running));

        // Tick 2: preempted -> completed_runs reset to 0.
        ctx.set_cond(Cond::A, true);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 2), Ok(BtStatus::Success));
        assert_eq!(ctx.abort_calls, vec![(Act::A, AbortReason::Preempted, 2)]);

        // Tick 3: resume; must require all 3 runs, not 2!
        ctx.tick_calls.clear();
        ctx.set_cond(Cond::A, false);
        ctx.push_outcomes(Act::A, &[BtStatus::Success, BtStatus::Success, BtStatus::Running, BtStatus::Success]);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 3), Ok(BtStatus::Running));
        assert_eq!(ctx.tick_calls.len(), 3);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 4), Ok(BtStatus::Success));
        assert_eq!(ctx.tick_calls.len(), 4);
    }

    #[test]
    fn epoch_stale_advance_rewind_trace_limit_and_digest_reproducibility() {
        let mut b = BtBuilder::<Cond, Act>::new();
        let act_a = b.action(Act::A);
        let cd = b.cooldown(10, CooldownPolicy::OnSuccess, act_a);
        let act_b = b.action(Act::B);
        let root = b.selector([cd, act_b]);
        let tree = b.build(root).unwrap();

        let mut state = BtState::new(&tree, 3);
        let mut ctx = ScriptCtx::new();
        let mut h = ScriptHandler;

        // Epoch 2, tick 5: Act::A succeeds -> starts cooldown for 10 ticks.
        ctx.set_outcome(Act::A, BtStatus::Success);
        ctx.set_outcome(Act::B, BtStatus::Running);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 2, 5), Ok(BtStatus::Success));
        // Trace limit 3 strictly respected.
        assert!(state.trace().len() <= 3);

        // Epoch 2, tick 6: cd blocked -> Act::B runs.
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 2, 6), Ok(BtStatus::Running));
        assert!(state.is_running(act_b));

        // Stale epoch 1 rejected with ZERO mutation.
        let digest_before = state.digest();
        let trace_before = state.trace().to_vec();
        let calls_before = ctx.tick_calls.len();
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 7), Err(AiError::StaleEpoch { expected: 2, got: 1 }));
        assert_eq!(state.epoch(), Some(2));
        assert_eq!(state.last_tick(), Some(6));
        assert_eq!(state.digest(), digest_before);
        assert_eq!(state.trace(), trace_before.as_slice());
        assert_eq!(ctx.tick_calls.len(), calls_before);

        // Epoch advance (2 -> 3): aborts Act::B with Reset, clears cooldown so Act::A runs immediately!
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 3, 0), Ok(BtStatus::Success));
        assert_eq!(ctx.abort_calls, vec![(Act::B, AbortReason::Reset, 0)]);
        assert_eq!(state.epoch(), Some(3));
        assert_eq!(state.last_tick(), Some(0));

        // Tick rewind within epoch 3 (tick 5 -> tick 2): aborts running Act::B with Reset and clears cooldown!
        ctx.abort_calls.clear();
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 3, 5), Ok(BtStatus::Running));
        assert!(state.is_running(act_b));
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 3, 2), Ok(BtStatus::Success));
        assert_eq!(ctx.abort_calls, vec![(Act::B, AbortReason::Reset, 2)]);
        assert_eq!(state.last_tick(), Some(2));

        // Trace limit 0 keeps trace empty yet produces identical digest().
        let mut s_full = BtState::new(&tree, 64);
        let mut s_none = BtState::new(&tree, 0);
        let mut ctx1 = ScriptCtx::new();
        let mut ctx2 = ScriptCtx::new();
        for (c, s) in [(&mut ctx1, &mut s_full), (&mut ctx2, &mut s_none)] {
            c.set_outcome(Act::A, BtStatus::Success);
            c.set_outcome(Act::B, BtStatus::Running);
            assert_eq!(s.tick(&tree, c, &mut h, 1, 10), Ok(BtStatus::Success));
            assert_eq!(s.tick(&tree, c, &mut h, 1, 12), Ok(BtStatus::Running));
            assert_eq!(s.tick(&tree, c, &mut h, 2, 0), Ok(BtStatus::Success));
        }
        assert!(s_none.trace().is_empty());
        assert!(!s_full.trace().is_empty());
        assert_eq!(s_full.digest(), s_none.digest());
        assert_eq!(ctx1.abort_calls, ctx2.abort_calls);
    }

    #[test]
    fn two_distinct_domain_scenarios_are_deterministic_and_replay_identical() {
        // Scenario 1: Autonomous courier (obstacle avoidance preempting guarded delivery with cooldown).
        let mut b1 = BtBuilder::<Cond, Act>::new();
        let obstacle = b1.condition(Cond::A);
        let evade = b1.action(Act::A);
        let evade_branch = b1.reactive_sequence([obstacle, evade]);
        let pickup = b1.action(Act::B);
        let transit = b1.timeout(4, pickup);
        let dropoff = b1.action(Act::C);
        let delivery = b1.sequence([transit, dropoff]);
        let cooled_delivery = b1.cooldown(3, CooldownPolicy::OnSuccess, delivery);
        let courier_root = b1.reactive_selector([evade_branch, cooled_delivery]);
        let courier_tree = b1.build(courier_root).unwrap();

        let run_courier = || {
            let mut st = BtState::new(&courier_tree, 64);
            let mut ctx = ScriptCtx::new();
            let mut h = ScriptHandler;
            let mut statuses = Vec::new();
            let mut digests = Vec::new();
            ctx.set_cond(Cond::A, false);
            ctx.set_outcome(Act::A, BtStatus::Running);
            ctx.set_outcome(Act::B, BtStatus::Running);
            ctx.set_outcome(Act::C, BtStatus::Success);
            for tick in 0..8 {
                if tick == 2 {
                    ctx.set_cond(Cond::A, true);
                } else if tick == 4 {
                    ctx.set_cond(Cond::A, false);
                    ctx.set_outcome(Act::B, BtStatus::Success);
                }
                statuses.push(st.tick(&courier_tree, &mut ctx, &mut h, 1, tick).unwrap());
                digests.push(st.digest());
            }
            (statuses, digests, st.trace().to_vec(), ctx.abort_calls)
        };
        let (st1, d1, tr1, ab1) = run_courier();
        let (st2, d2, tr2, ab2) = run_courier();
        assert_eq!(st1, st2);
        assert_eq!(d1, d2);
        assert_eq!(tr1, tr2);
        assert_eq!(ab1, ab2);
        assert_eq!(
            st1,
            vec![
                BtStatus::Running,
                BtStatus::Running,
                BtStatus::Running,
                BtStatus::Running,
                BtStatus::Success,
                BtStatus::Failure,
                BtStatus::Failure,
                BtStatus::Success,
            ]
        );
        assert_eq!(ab1, vec![(Act::B, AbortReason::Preempted, 2), (Act::A, AbortReason::Preempted, 4)]);

        // Scenario 2: Sensor station calibration (guarded parallel diagnostics + repeated calibration).
        let mut b2 = BtBuilder::<Cond, Act>::new();
        let s1 = b2.action(Act::A);
        let s2 = b2.action(Act::B);
        let diag = b2.parallel([s1, s2], 2, 1);
        let cal = b2.action(Act::C);
        let cal_rep = b2.repeat(2, cal);
        let pipeline = b2.sequence([diag, cal_rep]);
        let station_root = b2.guard(Cond::B, pipeline);
        let station_tree = b2.build(station_root).unwrap();

        let run_station = || {
            let mut st = BtState::new(&station_tree, 64);
            let mut ctx = ScriptCtx::new();
            let mut h = ScriptHandler;
            let mut statuses = Vec::new();
            ctx.set_cond(Cond::B, true);
            ctx.push_outcomes(Act::A, &[BtStatus::Success, BtStatus::Success]);
            ctx.push_outcomes(Act::B, &[BtStatus::Running, BtStatus::Success]);
            ctx.push_outcomes(Act::C, &[BtStatus::Running, BtStatus::Success, BtStatus::Success]);
            for tick in 10..15 {
                if tick == 12 {
                    ctx.set_cond(Cond::B, false);
                } else if tick == 13 {
                    ctx.set_cond(Cond::B, true);
                }
                statuses.push(st.tick(&station_tree, &mut ctx, &mut h, 1, tick).unwrap());
            }
            (statuses, st.digest(), st.trace().to_vec(), ctx.abort_calls)
        };
        let r1 = run_station();
        let r2 = run_station();
        assert_eq!(r1, r2);
        assert_eq!(
            r1.0,
            vec![BtStatus::Running, BtStatus::Running, BtStatus::Failure, BtStatus::Success, BtStatus::Success]
        );
        assert_eq!(r1.3, vec![(Act::C, AbortReason::ConditionFailed, 12)]);
    }

    #[test]
    fn interrupt_subtree_targets_only_selected_branch_and_guards_bounds() {
        let mut b = BtBuilder::<Cond, Act>::new();
        let left = b.action(Act::A);
        let right = b.action(Act::B);
        let par = b.parallel([left, right], 2, 2);
        let tree = b.build(par).unwrap();

        let mut state = BtState::new(&tree, 32);
        let mut ctx = ScriptCtx::new();
        let mut h = ScriptHandler;
        ctx.set_outcome(Act::A, BtStatus::Running);
        ctx.set_outcome(Act::B, BtStatus::Running);
        assert_eq!(state.tick(&tree, &mut ctx, &mut h, 1, 1), Ok(BtStatus::Running));

        // Interrupt only the left branch; right remains running.
        state.interrupt_subtree(&tree, left, &mut ctx, &mut h, AbortReason::Cancelled, 2);
        assert_eq!(ctx.abort_calls, vec![(Act::A, AbortReason::Cancelled, 2)]);
        assert!(!state.is_running(left));
        assert!(state.is_running(right));

        // Out-of-bounds subtree ID is a safe no-op.
        state.interrupt_subtree(&tree, NodeId(99), &mut ctx, &mut h, AbortReason::Cancelled, 3);
        assert_eq!(ctx.abort_calls.len(), 1);
    }
}
