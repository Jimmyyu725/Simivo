//! Validated arena behavior tree with reactive preemption and guaranteed abort callbacks.

use crate::{AiError, Epoch, Hasher64, SimTick};

/// Handle identifying a node inside a [`BehaviorTree`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct NodeId(pub u32);

/// Execution status returned by ticking a behavior tree node.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BtStatus {
    Success,
    Failure,
    Running,
}

/// Why a running behavior tree action or subtree was interrupted.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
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
pub enum BtTraceKind {
    Evaluated(BtStatus),
    Aborted(AbortReason),
}

/// One node evaluation or abort event recorded in [`BtState::trace`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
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
        let _ = root;
        todo!("implemented in I03")
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct NodeRuntime {
    running: bool,
    child_cursor: usize,
    started_at: Option<SimTick>,
    cooldown_until: Option<SimTick>,
    completed_runs: u32,
}

/// Per-agent mutable execution state for a [`BehaviorTree`].
#[derive(Clone, Debug)]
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
        let _ = (tree, ctx, handler, epoch, tick);
        todo!("implemented in I03")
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
        let _ = (tree, ctx, handler, reason, tick);
        todo!("implemented in I03")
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
        let _ = (tree, root, ctx, handler, reason, tick);
        todo!("implemented in I03")
    }

    pub fn digest(&self) -> u64 {
        let _ = Hasher64::new();
        todo!("implemented in I03")
    }
}
