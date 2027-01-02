use crate::{
    AgentFootprint, Cell, CellCost, DeltaReceipt, Footprint, GoalRegion, GridSize, NavEpoch, NavError, NavRevision,
    ObstacleDelta, PathFailure, StartPolicy, TieBreak, Topology,
};

/// Mutable navigation grid storing static terrain costs, reference-counted
/// dynamic blockers, cost overrides, and dynamic traversal penalties.
#[derive(Clone, Debug)]
pub struct NavGrid {
    size: GridSize,
    world_generation: u64,
    revision: NavRevision,
    base_costs: Vec<CellCost>,
    block_counts: Vec<u32>,
    cost_overrides: Vec<Option<CellCost>>,
    penalties: Vec<u32>,
    effective_costs: Vec<CellCost>,
}

impl NavGrid {
    /// Construct an open grid with `CellCost::UNIT` everywhere and `world_generation = 1`.
    pub fn open(size: GridSize) -> Self {
        Self::from_base_costs(size, vec![CellCost::UNIT; size.cell_count()], 1)
            .expect("open grid matches its own cell count")
    }

    /// Construct a grid from row-major static base costs and an explicit world generation.
    pub fn from_base_costs(
        size: GridSize,
        base_costs: Vec<CellCost>,
        world_generation: u64,
    ) -> Result<Self, NavError> {
        let count = size.cell_count();
        if base_costs.len() != count {
            return Err(NavError::CostSliceLengthMismatch { expected: count, actual: base_costs.len() });
        }
        let effective_costs = base_costs.clone();
        Ok(Self {
            size,
            world_generation,
            revision: NavRevision(1),
            base_costs,
            block_counts: vec![0; count],
            cost_overrides: vec![None; count],
            penalties: vec![0; count],
            effective_costs,
        })
    }

    /// Construct a grid from a boolean blocked mask (`true` = blocked, `false` = `CellCost::UNIT`).
    pub fn from_blocked_mask(size: GridSize, blocked: &[bool], world_generation: u64) -> Result<Self, NavError> {
        let count = size.cell_count();
        if blocked.len() != count {
            return Err(NavError::CostSliceLengthMismatch { expected: count, actual: blocked.len() });
        }
        let base_costs = blocked.iter().map(|&b| if b { CellCost::BLOCKED } else { CellCost::UNIT }).collect();
        Self::from_base_costs(size, base_costs, world_generation)
    }

    pub const fn size(&self) -> GridSize {
        self.size
    }

    pub const fn world_generation(&self) -> u64 {
        self.world_generation
    }

    pub const fn revision(&self) -> NavRevision {
        self.revision
    }

    pub const fn epoch(&self) -> NavEpoch {
        NavEpoch { world_generation: self.world_generation, grid_revision: self.revision }
    }

    /// Row-major slice of effective cell costs (`len == size.cell_count()`).
    pub fn effective_costs(&self) -> &[CellCost] {
        &self.effective_costs
    }

    /// Advance the grid to a new world generation, clearing all dynamic layers
    /// and resetting `revision` to `1`.
    pub fn reset_for_generation(&mut self, world_generation: u64) {
        self.world_generation = world_generation;
        self.revision = NavRevision(1);
        self.block_counts.fill(0);
        self.cost_overrides.fill(None);
        self.penalties.fill(0);
        self.effective_costs.copy_from_slice(&self.base_costs);
    }

    /// Effective traversal cost of a single cell, or error if out of bounds.
    pub fn cell_cost(&self, cell: Cell) -> Result<CellCost, NavError> {
        let idx = self.size.index_of(cell).ok_or(NavError::CellOutOfBounds { cell, size: self.size })?;
        Ok(self.effective_costs[idx])
    }

    /// Current dynamic blocker reference count for a single cell.
    pub fn blocker_count(&self, cell: Cell) -> Result<u32, NavError> {
        let idx = self.size.index_of(cell).ok_or(NavError::CellOutOfBounds { cell, size: self.size })?;
        Ok(self.block_counts[idx])
    }

    /// Whether an agent with `agent_footprint` can legally stand at `anchor`.
    pub fn can_stand(&self, anchor: Cell, agent_footprint: AgentFootprint) -> bool {
        self.footprint_enter_cost(anchor, agent_footprint).is_some()
    }

    /// Effective entry cost for placing `agent_footprint` at `anchor`:
    /// `None` if out of bounds or any covered cell is blocked; otherwise the
    /// maximum effective cell cost across the footprint.
    pub fn footprint_enter_cost(&self, anchor: Cell, agent_footprint: AgentFootprint) -> Option<u32> {
        let _ = (anchor, agent_footprint);
        todo!("implemented by E01")
    }

    /// Validate all deltas first, then atomically apply dynamic blockers,
    /// overrides, and cost penalties. Increments `revision` only when effective
    /// cell costs actually change.
    pub fn apply_deltas(&mut self, deltas: &[ObstacleDelta]) -> Result<DeltaReceipt, NavError> {
        let _ = deltas;
        todo!("implemented by E01")
    }

    /// Replace the static base cost of a single cell, updating effective cost
    /// and revision if changed.
    pub fn set_base_cost(&mut self, cell: Cell, cost: CellCost) -> Result<bool, NavError> {
        let _ = (cell, cost);
        todo!("implemented by E01")
    }

    /// Enumerate valid neighboring anchors from `from` in deterministic `tie_break`
    /// order, returning `(neighbor_anchor, step_cost)` pairs.
    pub fn neighbors(
        &self,
        from: Cell,
        topology: Topology,
        agent_footprint: AgentFootprint,
        tie_break: TieBreak,
        out: &mut Vec<(Cell, u64)>,
    ) {
        let _ = (from, topology, agent_footprint, tie_break, out);
        todo!("implemented by E01")
    }

    /// Enumerate valid incoming predecessor anchors `pred` that can step into `to`
    /// under `topology`, returning `(pred_anchor, step_cost_from_pred_to_to)`.
    pub fn predecessors(
        &self,
        to: Cell,
        topology: Topology,
        agent_footprint: AgentFootprint,
        tie_break: TieBreak,
        out: &mut Vec<(Cell, u64)>,
    ) {
        let _ = (to, topology, agent_footprint, tie_break, out);
        todo!("implemented by E01")
    }

    /// Fast reachability test returning `Ok(Ok(()))` if any goal region is
    /// reachable from `start`, `Ok(Err(PathFailure))` if unreachable, or
    /// `Err(NavError)` on invalid inputs.
    pub fn is_reachable(
        &self,
        start: Cell,
        goals: &[GoalRegion],
        topology: Topology,
        agent_footprint: AgentFootprint,
        start_policy: StartPolicy,
    ) -> Result<Result<(), PathFailure>, NavError> {
        let _ = (start, goals, topology, agent_footprint, start_policy);
        todo!("implemented by E01")
    }

    /// Validate that `footprint` is non-empty and inside grid bounds.
    pub fn validate_footprint(&self, footprint: Footprint) -> Result<(), NavError> {
        if footprint.width == 0 || footprint.height == 0 {
            return Err(NavError::InvalidFootprint { width: footprint.width, height: footprint.height });
        }
        if !self.size.contains_footprint(footprint) {
            return Err(NavError::FootprintOutOfBounds { footprint, size: self.size });
        }
        Ok(())
    }
}
