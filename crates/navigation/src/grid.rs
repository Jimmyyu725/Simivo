use std::collections::{BTreeMap, VecDeque};

use crate::{
    AgentFootprint, Cell, CellCost, DeltaReceipt, Footprint, GoalRegion, GridSize, MAX_CELL_COST, NavEpoch, NavError,
    NavRevision, ObstacleDelta, ObstacleOp, PathFailure, ReachMetric, StartPolicy, TieBreak, Topology,
};

struct CellBounds {
    min_x: i32,
    min_y: i32,
    max_x: i32,
    max_y: i32,
}

impl CellBounds {
    const fn single(x: i32, y: i32) -> Self {
        Self { min_x: x, min_y: y, max_x: x, max_y: y }
    }

    fn include(&mut self, x: i32, y: i32) {
        self.min_x = self.min_x.min(x);
        self.min_y = self.min_y.min(y);
        self.max_x = self.max_x.max(x);
        self.max_y = self.max_y.max(y);
    }
}

/// Mutable navigation grid storing static terrain costs, reference-counted
/// dynamic blockers, cost overrides, and dynamic traversal penalties.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
    pub fn from_base_costs(size: GridSize, base_costs: Vec<CellCost>, world_generation: u64) -> Result<Self, NavError> {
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
        if agent_footprint.width == 0 || agent_footprint.height == 0 {
            return None;
        }
        if agent_footprint == AgentFootprint::UNIT {
            let idx = self.size.index_of(anchor)?;
            return self.effective_costs[idx].weight();
        }
        let footprint = agent_footprint.at(anchor);
        if !self.size.contains_footprint(footprint) {
            return None;
        }
        let grid_width = self.size.width as usize;
        let base_x = anchor.x as usize;
        let base_y = anchor.y as usize;
        let fp_w = usize::from(agent_footprint.width);
        let fp_h = usize::from(agent_footprint.height);
        let mut max_cost = 0_u32;
        for dy in 0..fp_h {
            let row_start = (base_y + dy) * grid_width + base_x;
            for &cell_cost in &self.effective_costs[row_start..row_start + fp_w] {
                let raw = cell_cost.raw();
                if raw == 0 {
                    return None;
                }
                max_cost = max_cost.max(raw);
            }
        }
        Some(max_cost)
    }

    /// Validate all deltas first, then atomically apply dynamic blockers,
    /// overrides, and cost penalties. Increments `revision` only when effective
    /// cell costs actually change.
    pub fn apply_deltas(&mut self, deltas: &[ObstacleDelta]) -> Result<DeltaReceipt, NavError> {
        for delta in deltas {
            self.validate_footprint(delta.footprint)?;
            if let ObstacleOp::SetCostOverride(Some(cost)) = delta.op {
                let raw = cost.raw();
                if raw > MAX_CELL_COST {
                    return Err(NavError::CostOutOfRange { cost: raw });
                }
            }
        }

        let epoch_before = self.epoch();
        if deltas.is_empty() {
            return Ok(DeltaReceipt { epoch_before, epoch_after: epoch_before, changed_cells: 0, dirty_bounds: None });
        }

        let grid_width = self.size.width as usize;
        let mut before_costs = BTreeMap::new();
        for delta in deltas {
            let fp = delta.footprint;
            let base_x = fp.origin.x as usize;
            let base_y = fp.origin.y as usize;
            let fp_w = usize::from(fp.width);
            let fp_h = usize::from(fp.height);
            for dy in 0..fp_h {
                let row_start = (base_y + dy) * grid_width + base_x;
                for idx in row_start..row_start + fp_w {
                    before_costs.entry(idx).or_insert(self.effective_costs[idx]);
                    self.apply_op(idx, delta.op);
                }
            }
        }

        let mut changed_cells = 0_usize;
        let mut dirty: Option<CellBounds> = None;
        for (idx, before) in before_costs {
            let after = self.compute_effective_cost(idx);
            self.effective_costs[idx] = after;
            if after != before {
                changed_cells += 1;
                let x = (idx % grid_width) as i32;
                let y = (idx / grid_width) as i32;
                if let Some(bounds) = &mut dirty {
                    bounds.include(x, y);
                } else {
                    dirty = Some(CellBounds::single(x, y));
                }
            }
        }

        let dirty_bounds = dirty.map(|bounds| {
            let width = u16::try_from((bounds.max_x - bounds.min_x) as u32 + 1).unwrap_or(u16::MAX);
            let height = u16::try_from((bounds.max_y - bounds.min_y) as u32 + 1).unwrap_or(u16::MAX);
            Footprint { origin: Cell::new(bounds.min_x, bounds.min_y), width, height }
        });

        if changed_cells > 0 {
            self.bump_revision();
        }
        let epoch_after = self.epoch();
        Ok(DeltaReceipt { epoch_before, epoch_after, changed_cells, dirty_bounds })
    }

    /// Replace the static base cost of a single cell, updating effective cost
    /// and revision if changed.
    pub fn set_base_cost(&mut self, cell: Cell, cost: CellCost) -> Result<bool, NavError> {
        let idx = self.size.index_of(cell).ok_or(NavError::CellOutOfBounds { cell, size: self.size })?;
        let raw = cost.raw();
        if raw > MAX_CELL_COST {
            return Err(NavError::CostOutOfRange { cost: raw });
        }
        let before = self.effective_costs[idx];
        self.base_costs[idx] = cost;
        let after = self.compute_effective_cost(idx);
        self.effective_costs[idx] = after;
        if after != before {
            self.bump_revision();
            Ok(true)
        } else {
            Ok(false)
        }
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
        out.clear();
        if agent_footprint.width == 0 || agent_footprint.height == 0 || !self.size.contains(from) {
            return;
        }
        for &(dx, dy) in tie_break.directions(topology) {
            let (nx, ny) = match (from.x.checked_add(dx), from.y.checked_add(dy)) {
                (Some(nx), Some(ny)) => (nx, ny),
                _ => continue,
            };
            let next = Cell::new(nx, ny);
            if topology == Topology::EightWayNoCornerCut && dx != 0 && dy != 0 {
                let side_x = Cell::new(nx, from.y);
                let side_y = Cell::new(from.x, ny);
                if !self.can_stand(side_x, agent_footprint) || !self.can_stand(side_y, agent_footprint) {
                    continue;
                }
            }
            if let Some(enter_cost) = self.footprint_enter_cost(next, agent_footprint) {
                out.push((next, topology.step_cost(dx, dy, enter_cost)));
            }
        }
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
        out.clear();
        let enter_cost = match self.footprint_enter_cost(to, agent_footprint) {
            Some(cost) => cost,
            None => return,
        };
        for &(dx, dy) in tie_break.directions(topology) {
            let (px, py) = match (to.x.checked_sub(dx), to.y.checked_sub(dy)) {
                (Some(px), Some(py)) => (px, py),
                _ => continue,
            };
            let pred = Cell::new(px, py);
            if !self.can_stand(pred, agent_footprint) {
                continue;
            }
            if topology == Topology::EightWayNoCornerCut && dx != 0 && dy != 0 {
                let side_x = Cell::new(to.x, py);
                let side_y = Cell::new(px, to.y);
                if !self.can_stand(side_x, agent_footprint) || !self.can_stand(side_y, agent_footprint) {
                    continue;
                }
            }
            out.push((pred, topology.step_cost(dx, dy, enter_cost)));
        }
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
        if goals.is_empty() {
            return Err(NavError::EmptyGoals);
        }
        if agent_footprint.width == 0 || agent_footprint.height == 0 {
            return Err(NavError::InvalidAgentFootprint {
                width: agent_footprint.width,
                height: agent_footprint.height,
            });
        }
        if !self.size.contains(start) {
            return Err(NavError::CellOutOfBounds { cell: start, size: self.size });
        }
        for goal in goals {
            self.validate_footprint(goal.footprint)?;
        }

        if start_policy == StartPolicy::RequirePassable && !self.can_stand(start, agent_footprint) {
            return Ok(Err(PathFailure::StartBlocked));
        }
        if goals.iter().any(|goal| goal.satisfied_by(start, agent_footprint)) {
            return Ok(Ok(()));
        }
        if !goals.iter().any(|goal| self.goal_has_standable_anchor(goal, agent_footprint)) {
            return Ok(Err(PathFailure::GoalBlocked));
        }

        let cell_count = self.size.cell_count();
        let mut visited = vec![0_u64; cell_count.div_ceil(64)];
        let mut queue = VecDeque::new();
        let start_idx = self.size.index_of(start).expect("start cell is validated in bounds");
        visited[start_idx >> 6] |= 1_u64 << (start_idx & 63);
        queue.push_back(start);

        let mut neighbors = Vec::with_capacity(8);
        while let Some(current) = queue.pop_front() {
            self.neighbors(current, topology, agent_footprint, TieBreak::RowMajor, &mut neighbors);
            for &(next, _) in &neighbors {
                let next_idx = self.size.index_of(next).expect("neighbor cell is in bounds");
                let word = next_idx >> 6;
                let mask = 1_u64 << (next_idx & 63);
                if (visited[word] & mask) != 0 {
                    continue;
                }
                if goals.iter().any(|goal| goal.satisfied_by(next, agent_footprint)) {
                    return Ok(Ok(()));
                }
                visited[word] |= mask;
                queue.push_back(next);
            }
        }
        Ok(Err(PathFailure::Disconnected))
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

    fn apply_op(&mut self, idx: usize, op: ObstacleOp) {
        match op {
            ObstacleOp::AddBlocker => self.block_counts[idx] = self.block_counts[idx].saturating_add(1),
            ObstacleOp::RemoveBlocker => self.block_counts[idx] = self.block_counts[idx].saturating_sub(1),
            ObstacleOp::SetCostOverride(override_cost) => self.cost_overrides[idx] = override_cost,
            ObstacleOp::AddCostPenalty(penalty) => self.penalties[idx] = self.penalties[idx].saturating_add(penalty),
            ObstacleOp::RemoveCostPenalty(penalty) => self.penalties[idx] = self.penalties[idx].saturating_sub(penalty),
        }
    }

    fn compute_effective_cost(&self, idx: usize) -> CellCost {
        if self.block_counts[idx] > 0 {
            return CellCost::BLOCKED;
        }
        let base = self.cost_overrides[idx].unwrap_or(self.base_costs[idx]);
        if base.is_blocked() {
            return CellCost::BLOCKED;
        }
        let raw = base.raw().saturating_add(self.penalties[idx]).min(MAX_CELL_COST);
        CellCost::new(raw).expect("clamped effective cost is within MAX_CELL_COST")
    }

    fn bump_revision(&mut self) {
        self.revision = NavRevision(self.revision.0.checked_add(1).expect("navigation revision overflow"));
    }

    fn goal_anchor_bounds(&self, goal: &GoalRegion, agent_footprint: AgentFootprint) -> Option<CellBounds> {
        let max_anchor_x = i64::from(self.size.width) - i64::from(agent_footprint.width);
        let max_anchor_y = i64::from(self.size.height) - i64::from(agent_footprint.height);
        if max_anchor_x < 0 || max_anchor_y < 0 {
            return None;
        }
        let gx0 = i64::from(goal.footprint.origin.x);
        let gy0 = i64::from(goal.footprint.origin.y);
        let gx1 = gx0 + i64::from(goal.footprint.width.saturating_sub(1));
        let gy1 = gy0 + i64::from(goal.footprint.height.saturating_sub(1));
        let agent_span_x = i64::from(agent_footprint.width.saturating_sub(1));
        let agent_span_y = i64::from(agent_footprint.height.saturating_sub(1));

        let (min_x, min_y, max_x, max_y) = match goal.reach {
            ReachMetric::Exact => (gx0, gy0, gx0, gy0),
            ReachMetric::InsideFootprint => (gx0, gy0, gx1, gy1),
            ReachMetric::Euclidean { radius }
            | ReachMetric::Manhattan { radius }
            | ReachMetric::Chebyshev { radius } => {
                let r = i64::from(radius);
                (gx0 - agent_span_x - r, gy0 - agent_span_y - r, gx1 + r, gy1 + r)
            }
        };

        let min_x = min_x.max(0);
        let min_y = min_y.max(0);
        let max_x = max_x.min(max_anchor_x);
        let max_y = max_y.min(max_anchor_y);
        if min_x > max_x || min_y > max_y {
            return None;
        }
        Some(CellBounds { min_x: min_x as i32, min_y: min_y as i32, max_x: max_x as i32, max_y: max_y as i32 })
    }

    fn goal_has_standable_anchor(&self, goal: &GoalRegion, agent_footprint: AgentFootprint) -> bool {
        let bounds = match self.goal_anchor_bounds(goal, agent_footprint) {
            Some(bounds) => bounds,
            None => return false,
        };
        for y in bounds.min_y..=bounds.max_y {
            for x in bounds.min_x..=bounds.max_x {
                let cell = Cell::new(x, y);
                if goal.satisfied_by(cell, agent_footprint) && self.can_stand(cell, agent_footprint) {
                    return true;
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn delta(footprint: Footprint, op: ObstacleOp) -> ObstacleDelta {
        ObstacleDelta { footprint, op }
    }

    #[test]
    fn effective_cost_composition_and_base_cost_updates() {
        let size = GridSize::new(4, 4).unwrap();
        let mut grid = NavGrid::open(size);
        let target = Cell::new(1, 1);

        assert_eq!(grid.revision(), NavRevision(1));
        assert!(grid.set_base_cost(target, CellCost::passable(3).unwrap()).unwrap());
        assert_eq!(grid.revision(), NavRevision(2));
        assert_eq!(grid.cell_cost(target).unwrap(), CellCost::passable(3).unwrap());

        assert!(!grid.set_base_cost(target, CellCost::passable(3).unwrap()).unwrap());
        assert_eq!(grid.revision(), NavRevision(2));

        let oob = Cell::new(4, 0);
        assert_eq!(grid.set_base_cost(oob, CellCost::UNIT), Err(NavError::CellOutOfBounds { cell: oob, size }));
        assert_eq!(grid.revision(), NavRevision(2));

        let add_penalty = [delta(Footprint::single(target), ObstacleOp::AddCostPenalty(5))];
        let receipt = grid.apply_deltas(&add_penalty).unwrap();
        assert_eq!(receipt.changed_cells, 1);
        assert_eq!(grid.cell_cost(target).unwrap(), CellCost::passable(8).unwrap());
        assert_eq!(grid.revision(), NavRevision(3));

        let override_two = CellCost::passable(2).unwrap();
        let set_override = [delta(Footprint::single(target), ObstacleOp::SetCostOverride(Some(override_two)))];
        grid.apply_deltas(&set_override).unwrap();
        assert_eq!(grid.cell_cost(target).unwrap(), CellCost::passable(7).unwrap());
        assert_eq!(grid.revision(), NavRevision(4));

        // Base cost changes underneath an active override without altering effective cost.
        assert!(!grid.set_base_cost(target, CellCost::passable(10).unwrap()).unwrap());
        assert_eq!(grid.cell_cost(target).unwrap(), CellCost::passable(7).unwrap());
        assert_eq!(grid.revision(), NavRevision(4));

        // Clearing the override reveals the updated base cost plus active penalty.
        let clear_override = [delta(Footprint::single(target), ObstacleOp::SetCostOverride(None))];
        grid.apply_deltas(&clear_override).unwrap();
        assert_eq!(grid.cell_cost(target).unwrap(), CellCost::passable(15).unwrap());
        assert_eq!(grid.revision(), NavRevision(5));

        // Blocked override dominates penalties.
        let block_override = [delta(Footprint::single(target), ObstacleOp::SetCostOverride(Some(CellCost::BLOCKED)))];
        grid.apply_deltas(&block_override).unwrap();
        assert_eq!(grid.cell_cost(target).unwrap(), CellCost::BLOCKED);
        assert_eq!(grid.revision(), NavRevision(6));

        grid.apply_deltas(&clear_override).unwrap();
        assert_eq!(grid.cell_cost(target).unwrap(), CellCost::passable(15).unwrap());
        assert_eq!(grid.revision(), NavRevision(7));

        // Saturating penalty clamps effective cost at MAX_CELL_COST.
        let huge_penalty = [delta(Footprint::single(target), ObstacleOp::AddCostPenalty(u32::MAX))];
        grid.apply_deltas(&huge_penalty).unwrap();
        assert_eq!(grid.cell_cost(target).unwrap(), CellCost::MAX);
        assert_eq!(grid.revision(), NavRevision(8));

        let remove_huge = [delta(Footprint::single(target), ObstacleOp::RemoveCostPenalty(u32::MAX))];
        grid.apply_deltas(&remove_huge).unwrap();
        assert_eq!(grid.cell_cost(target).unwrap(), CellCost::passable(10).unwrap());
        assert_eq!(grid.revision(), NavRevision(9));

        // Static blocked terrain ignores penalties, while a passable override can temporarily bridge it.
        let wall = Cell::new(0, 0);
        assert!(grid.set_base_cost(wall, CellCost::BLOCKED).unwrap());
        let wall_penalty = [delta(Footprint::single(wall), ObstacleOp::AddCostPenalty(4))];
        let wall_receipt = grid.apply_deltas(&wall_penalty).unwrap();
        assert_eq!(wall_receipt.changed_cells, 0);
        assert_eq!(grid.cell_cost(wall).unwrap(), CellCost::BLOCKED);

        let bridge_cost = CellCost::passable(3).unwrap();
        let bridge = [delta(Footprint::single(wall), ObstacleOp::SetCostOverride(Some(bridge_cost)))];
        grid.apply_deltas(&bridge).unwrap();
        assert_eq!(grid.cell_cost(wall).unwrap(), CellCost::passable(7).unwrap());

        grid.reset_for_generation(2);
        assert_eq!(grid.world_generation(), 2);
        assert_eq!(grid.revision(), NavRevision(1));
        assert_eq!(grid.cell_cost(target).unwrap(), CellCost::passable(10).unwrap());
        assert_eq!(grid.cell_cost(wall).unwrap(), CellCost::BLOCKED);
    }

    #[test]
    fn reference_counted_overlapping_blockers_and_removal() {
        let mut grid = NavGrid::open(GridSize::new(5, 5).unwrap());
        let first = Footprint::square(Cell::new(1, 1), 2).unwrap();
        let second = Footprint::square(Cell::new(2, 2), 2).unwrap();
        let overlap = Cell::new(2, 2);

        let r1 = grid.apply_deltas(&[delta(first, ObstacleOp::AddBlocker)]).unwrap();
        assert_eq!(r1.changed_cells, 4);
        assert_eq!(r1.dirty_bounds, Some(first));
        assert_eq!(r1.epoch_after.grid_revision, NavRevision(2));
        assert_eq!(grid.blocker_count(overlap).unwrap(), 1);

        let r2 = grid.apply_deltas(&[delta(second, ObstacleOp::AddBlocker)]).unwrap();
        assert_eq!(r2.changed_cells, 3);
        assert_eq!(r2.dirty_bounds, Some(second));
        assert_eq!(r2.epoch_after.grid_revision, NavRevision(3));
        assert_eq!(grid.blocker_count(overlap).unwrap(), 2);
        assert_eq!(grid.cell_cost(overlap).unwrap(), CellCost::BLOCKED);

        let r3 = grid.apply_deltas(&[delta(first, ObstacleOp::RemoveBlocker)]).unwrap();
        assert_eq!(r3.changed_cells, 3);
        assert_eq!(r3.dirty_bounds, Some(first));
        assert_eq!(r3.epoch_after.grid_revision, NavRevision(4));
        assert_eq!(grid.cell_cost(Cell::new(1, 1)).unwrap(), CellCost::UNIT);
        assert_eq!(grid.cell_cost(Cell::new(2, 1)).unwrap(), CellCost::UNIT);
        assert_eq!(grid.cell_cost(Cell::new(1, 2)).unwrap(), CellCost::UNIT);
        assert_eq!(grid.blocker_count(overlap).unwrap(), 1);
        assert_eq!(grid.cell_cost(overlap).unwrap(), CellCost::BLOCKED);

        let r4 = grid.apply_deltas(&[delta(second, ObstacleOp::RemoveBlocker)]).unwrap();
        assert_eq!(r4.changed_cells, 4);
        assert_eq!(r4.dirty_bounds, Some(second));
        assert_eq!(r4.epoch_after.grid_revision, NavRevision(5));
        assert_eq!(grid.blocker_count(overlap).unwrap(), 0);
        assert_eq!(grid.cell_cost(overlap).unwrap(), CellCost::UNIT);

        // Removing a blocker at zero saturates cleanly without changing revision.
        let r5 = grid.apply_deltas(&[delta(second, ObstacleOp::RemoveBlocker)]).unwrap();
        assert_eq!(r5.changed_cells, 0);
        assert_eq!(r5.dirty_bounds, None);
        assert_eq!(r5.epoch_before, r5.epoch_after);
        assert_eq!(grid.blocker_count(overlap).unwrap(), 0);
    }

    #[test]
    fn atomic_batch_validation_has_zero_side_effects_on_error() {
        let size = GridSize::new(4, 4).unwrap();
        let mut grid = NavGrid::open(size);
        let before_epoch = grid.epoch();
        let before_costs = grid.effective_costs().to_vec();

        let oob_fp = Footprint::square(Cell::new(3, 3), 2).unwrap();
        let bad_batch = [
            delta(Footprint::single(Cell::new(0, 0)), ObstacleOp::AddBlocker),
            delta(Footprint::single(Cell::new(1, 1)), ObstacleOp::AddCostPenalty(10)),
            delta(oob_fp, ObstacleOp::AddBlocker),
        ];
        assert_eq!(grid.apply_deltas(&bad_batch), Err(NavError::FootprintOutOfBounds { footprint: oob_fp, size }));
        assert_eq!(grid.epoch(), before_epoch);
        assert_eq!(grid.effective_costs(), before_costs.as_slice());
        assert_eq!(grid.blocker_count(Cell::new(0, 0)).unwrap(), 0);

        let zero_fp = Footprint { origin: Cell::new(0, 0), width: 0, height: 1 };
        let zero_batch = [
            delta(Footprint::single(Cell::new(2, 2)), ObstacleOp::AddBlocker),
            delta(zero_fp, ObstacleOp::AddCostPenalty(3)),
        ];
        assert_eq!(grid.apply_deltas(&zero_batch), Err(NavError::InvalidFootprint { width: 0, height: 1 }));
        assert_eq!(grid.epoch(), before_epoch);
        assert_eq!(grid.effective_costs(), before_costs.as_slice());
        assert_eq!(grid.blocker_count(Cell::new(2, 2)).unwrap(), 0);

        // Confirm no hidden penalty leaked onto (1, 1) from the failed first batch.
        let probe = [delta(Footprint::single(Cell::new(1, 1)), ObstacleOp::AddCostPenalty(1))];
        grid.apply_deltas(&probe).unwrap();
        assert_eq!(grid.cell_cost(Cell::new(1, 1)).unwrap(), CellCost::passable(2).unwrap());
    }

    #[test]
    fn noop_deltas_do_not_increment_revision() {
        let mut grid = NavGrid::open(GridSize::new(4, 4).unwrap());
        let cell = Cell::new(1, 1);

        let empty = grid.apply_deltas(&[]).unwrap();
        assert_eq!(empty.changed_cells, 0);
        assert_eq!(empty.dirty_bounds, None);
        assert_eq!(empty.epoch_before, empty.epoch_after);

        let cancel_blocker = [
            delta(Footprint::single(cell), ObstacleOp::AddBlocker),
            delta(Footprint::single(cell), ObstacleOp::RemoveBlocker),
        ];
        let r1 = grid.apply_deltas(&cancel_blocker).unwrap();
        assert_eq!(r1.changed_cells, 0);
        assert_eq!(r1.dirty_bounds, None);
        assert_eq!(grid.revision(), NavRevision(1));

        let cancel_penalty = [
            delta(Footprint::single(cell), ObstacleOp::AddCostPenalty(7)),
            delta(Footprint::single(cell), ObstacleOp::RemoveCostPenalty(7)),
        ];
        let r2 = grid.apply_deltas(&cancel_penalty).unwrap();
        assert_eq!(r2.changed_cells, 0);
        assert_eq!(r2.dirty_bounds, None);
        assert_eq!(grid.revision(), NavRevision(1));

        let same_override = [delta(Footprint::single(cell), ObstacleOp::SetCostOverride(Some(CellCost::UNIT)))];
        let r3 = grid.apply_deltas(&same_override).unwrap();
        assert_eq!(r3.changed_cells, 0);
        assert_eq!(r3.dirty_bounds, None);
        assert_eq!(grid.revision(), NavRevision(1));

        // Block once (increments revision), then stack a second blocker and a penalty (both no-ops on effective cost).
        grid.apply_deltas(&[delta(Footprint::single(cell), ObstacleOp::AddBlocker)]).unwrap();
        assert_eq!(grid.revision(), NavRevision(2));

        let masked = [
            delta(Footprint::single(cell), ObstacleOp::AddBlocker),
            delta(Footprint::single(cell), ObstacleOp::AddCostPenalty(5)),
        ];
        let r4 = grid.apply_deltas(&masked).unwrap();
        assert_eq!(r4.changed_cells, 0);
        assert_eq!(r4.dirty_bounds, None);
        assert_eq!(grid.revision(), NavRevision(2));
        assert_eq!(grid.blocker_count(cell).unwrap(), 2);
    }

    #[test]
    fn dirty_bounds_tracks_exact_minimal_changed_rectangle() {
        let mut grid = NavGrid::open(GridSize::new(8, 8).unwrap());
        grid.apply_deltas(&[delta(Footprint::single(Cell::new(0, 0)), ObstacleOp::AddBlocker)]).unwrap();

        let batch = [
            delta(Footprint::single(Cell::new(0, 0)), ObstacleOp::AddBlocker),
            delta(Footprint::single(Cell::new(2, 5)), ObstacleOp::AddCostPenalty(3)),
            delta(Footprint::single(Cell::new(6, 1)), ObstacleOp::AddBlocker),
            delta(Footprint::single(Cell::new(7, 7)), ObstacleOp::AddCostPenalty(2)),
            delta(Footprint::single(Cell::new(7, 7)), ObstacleOp::RemoveCostPenalty(2)),
        ];
        let receipt = grid.apply_deltas(&batch).unwrap();
        assert_eq!(receipt.changed_cells, 2);
        assert_eq!(receipt.dirty_bounds, Some(Footprint { origin: Cell::new(2, 1), width: 5, height: 5 }));
    }

    #[test]
    fn two_by_two_footprint_cost_and_no_corner_cutting() {
        let mut grid = NavGrid::open(GridSize::new(5, 5).unwrap());
        let big = AgentFootprint::square(2).unwrap();
        grid.set_base_cost(Cell::new(1, 1), CellCost::passable(2).unwrap()).unwrap();
        grid.set_base_cost(Cell::new(2, 1), CellCost::passable(7).unwrap()).unwrap();
        grid.set_base_cost(Cell::new(1, 2), CellCost::passable(4).unwrap()).unwrap();
        grid.set_base_cost(Cell::new(2, 2), CellCost::passable(3).unwrap()).unwrap();

        assert_eq!(grid.footprint_enter_cost(Cell::new(1, 1), big), Some(7));
        assert_eq!(grid.footprint_enter_cost(Cell::new(3, 3), big), Some(1));
        assert_eq!(grid.footprint_enter_cost(Cell::new(4, 0), big), None);
        assert_eq!(grid.footprint_enter_cost(Cell::new(0, 4), big), None);

        let zero_fp = AgentFootprint { width: 0, height: 2 };
        assert_eq!(grid.footprint_enter_cost(Cell::new(0, 0), zero_fp), None);

        let mut out = vec![(Cell::new(9, 9), 99)];
        grid.neighbors(Cell::new(0, 0), Topology::EightWayNoCornerCut, big, TieBreak::RowMajor, &mut out);
        assert_eq!(out, vec![(Cell::new(1, 0), 70), (Cell::new(0, 1), 40), (Cell::new(1, 1), 98)]);

        grid.neighbors(Cell::new(0, 0), Topology::EightWayNoCornerCut, big, TieBreak::CardinalClockwise, &mut out);
        assert_eq!(out, vec![(Cell::new(1, 0), 70), (Cell::new(0, 1), 40), (Cell::new(1, 1), 98)]);

        // Blocking (2, 0) invalidates intermediate anchor (1, 0) while leaving (0, 0), (0, 1), and (1, 1) standable.
        grid.set_base_cost(Cell::new(2, 0), CellCost::BLOCKED).unwrap();
        assert!(grid.can_stand(Cell::new(0, 0), big));
        assert!(grid.can_stand(Cell::new(1, 1), big));
        assert!(!grid.can_stand(Cell::new(1, 0), big));

        grid.neighbors(Cell::new(0, 0), Topology::EightWayNoCornerCut, big, TieBreak::RowMajor, &mut out);
        assert_eq!(out, vec![(Cell::new(0, 1), 40)]);

        grid.neighbors(Cell::new(0, 0), Topology::EightWayNoCornerCut, zero_fp, TieBreak::RowMajor, &mut out);
        assert!(out.is_empty());
    }

    #[test]
    fn predecessors_and_neighbors_duality_consistency() {
        let size = GridSize::new(6, 6).unwrap();
        let mut grid = NavGrid::open(size);
        for y in 0..6 {
            for x in 0..6 {
                let weight = ((x * 3 + y * 5) % 8 + 1) as u32;
                grid.set_base_cost(Cell::new(x, y), CellCost::passable(weight).unwrap()).unwrap();
            }
        }
        for blocked in [Cell::new(2, 1), Cell::new(1, 2), Cell::new(3, 3), Cell::new(4, 2)] {
            grid.set_base_cost(blocked, CellCost::BLOCKED).unwrap();
        }

        let topologies = [Topology::FourWay, Topology::EightWayNoCornerCut];
        let unit = AgentFootprint::UNIT;
        let big = AgentFootprint::square(2).unwrap();
        let wide = AgentFootprint::new(2, 1).unwrap();
        let footprints = [unit, big, wide];
        let tie_breaks = [TieBreak::RowMajor, TieBreak::CardinalClockwise];

        let mut forward = Vec::new();
        let mut backward = Vec::new();
        for &topology in &topologies {
            for &footprint in &footprints {
                for &tie_break in &tie_breaks {
                    for y in 0..6 {
                        for x in 0..6 {
                            let u = Cell::new(x, y);
                            if grid.can_stand(u, footprint) {
                                grid.neighbors(u, topology, footprint, tie_break, &mut forward);
                                for &(v, cost) in &forward {
                                    assert!(grid.can_stand(v, footprint));
                                    grid.predecessors(v, topology, footprint, tie_break, &mut backward);
                                    assert!(backward.contains(&(u, cost)));
                                }
                            }
                            grid.predecessors(u, topology, footprint, tie_break, &mut backward);
                            if !grid.can_stand(u, footprint) {
                                assert!(backward.is_empty());
                            }
                            for &(pred, cost) in &backward {
                                assert!(grid.can_stand(pred, footprint));
                                grid.neighbors(pred, topology, footprint, tie_break, &mut forward);
                                assert!(forward.contains(&(u, cost)));
                            }
                        }
                    }
                }
            }
        }

        // Verify deterministic predecessor direction ordering on an open center cell.
        let open = NavGrid::open(GridSize::new(5, 5).unwrap());
        let center = Cell::new(2, 2);
        open.predecessors(center, Topology::FourWay, AgentFootprint::UNIT, TieBreak::RowMajor, &mut backward);
        assert_eq!(
            backward,
            vec![(Cell::new(2, 3), 1), (Cell::new(3, 2), 1), (Cell::new(1, 2), 1), (Cell::new(2, 1), 1)]
        );
        open.predecessors(center, Topology::FourWay, AgentFootprint::UNIT, TieBreak::CardinalClockwise, &mut backward);
        assert_eq!(
            backward,
            vec![(Cell::new(2, 3), 1), (Cell::new(1, 2), 1), (Cell::new(2, 1), 1), (Cell::new(3, 2), 1)]
        );
    }

    #[test]
    fn is_reachable_handles_all_failure_modes_and_policies() {
        let size = GridSize::new(5, 5).unwrap();
        let mut grid = NavGrid::open(size);
        let start = Cell::new(0, 0);
        let goal_cell = Cell::new(4, 4);
        let goal = [GoalRegion::cell(goal_cell)];

        // Validation errors.
        assert_eq!(
            grid.is_reachable(start, &[], Topology::FourWay, AgentFootprint::UNIT, StartPolicy::RequirePassable),
            Err(NavError::EmptyGoals)
        );
        let zero_fp = AgentFootprint { width: 0, height: 1 };
        assert_eq!(
            grid.is_reachable(start, &goal, Topology::FourWay, zero_fp, StartPolicy::RequirePassable),
            Err(NavError::InvalidAgentFootprint { width: 0, height: 1 })
        );
        let oob_start = Cell::new(-1, 0);
        assert_eq!(
            grid.is_reachable(oob_start, &goal, Topology::FourWay, AgentFootprint::UNIT, StartPolicy::RequirePassable),
            Err(NavError::CellOutOfBounds { cell: oob_start, size })
        );
        let bad_goal_fp = Footprint::single(Cell::new(5, 5));
        assert_eq!(
            grid.is_reachable(
                start,
                &[GoalRegion::cell(Cell::new(5, 5))],
                Topology::FourWay,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable,
            ),
            Err(NavError::FootprintOutOfBounds { footprint: bad_goal_fp, size })
        );

        // StartBlocked under RequirePassable, even when already on goal.
        grid.set_base_cost(start, CellCost::BLOCKED).unwrap();
        assert_eq!(
            grid.is_reachable(
                start,
                &[GoalRegion::cell(start)],
                Topology::FourWay,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable,
            ),
            Ok(Err(PathFailure::StartBlocked))
        );

        // AllowBlockedStart: already at goal succeeds even when start is blocked.
        assert_eq!(
            grid.is_reachable(
                start,
                &[GoalRegion::cell(start)],
                Topology::FourWay,
                AgentFootprint::UNIT,
                StartPolicy::AllowBlockedStart,
            ),
            Ok(Ok(()))
        );

        // AllowBlockedStart: stepping out cardinally reaches the goal.
        assert_eq!(
            grid.is_reachable(start, &goal, Topology::FourWay, AgentFootprint::UNIT, StartPolicy::AllowBlockedStart),
            Ok(Ok(()))
        );

        // AllowBlockedStart: diagonal escape must still respect no-corner-cutting.
        grid.set_base_cost(Cell::new(1, 0), CellCost::BLOCKED).unwrap();
        grid.set_base_cost(Cell::new(0, 1), CellCost::BLOCKED).unwrap();
        assert_eq!(
            grid.is_reachable(
                start,
                &[GoalRegion::cell(Cell::new(1, 1))],
                Topology::EightWayNoCornerCut,
                AgentFootprint::UNIT,
                StartPolicy::AllowBlockedStart,
            ),
            Ok(Err(PathFailure::Disconnected))
        );

        // Unblock start and corner; verify GoalBlocked on exact blocked cell and 2x2 edge cell.
        grid.set_base_cost(start, CellCost::UNIT).unwrap();
        grid.set_base_cost(Cell::new(1, 0), CellCost::UNIT).unwrap();
        grid.set_base_cost(Cell::new(0, 1), CellCost::UNIT).unwrap();
        grid.set_base_cost(goal_cell, CellCost::BLOCKED).unwrap();
        assert_eq!(
            grid.is_reachable(start, &goal, Topology::FourWay, AgentFootprint::UNIT, StartPolicy::RequirePassable),
            Ok(Err(PathFailure::GoalBlocked))
        );

        let big = AgentFootprint::square(2).unwrap();
        assert_eq!(
            grid.is_reachable(
                start,
                &[GoalRegion::cell(Cell::new(4, 3))],
                Topology::FourWay,
                big,
                StartPolicy::RequirePassable,
            ),
            Ok(Err(PathFailure::GoalBlocked))
        );

        // Multi-goal with one blocked goal and one reachable goal succeeds.
        let multi = [GoalRegion::cell(goal_cell), GoalRegion::cell(Cell::new(3, 3))];
        assert_eq!(
            grid.is_reachable(start, &multi, Topology::FourWay, AgentFootprint::UNIT, StartPolicy::RequirePassable),
            Ok(Ok(()))
        );

        // Blocked building with radius 1: reachable while ring is open, GoalBlocked when sealed.
        let mut ring_grid = NavGrid::open(GridSize::new(5, 5).unwrap());
        let building = Footprint::single(Cell::new(3, 3));
        ring_grid.set_base_cost(Cell::new(3, 3), CellCost::BLOCKED).unwrap();
        let near_building = [GoalRegion::euclidean(building, 1)];
        assert_eq!(
            ring_grid.is_reachable(
                start,
                &near_building,
                Topology::FourWay,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable,
            ),
            Ok(Ok(()))
        );
        for neighbor in [Cell::new(3, 2), Cell::new(2, 3), Cell::new(4, 3), Cell::new(3, 4)] {
            ring_grid.set_base_cost(neighbor, CellCost::BLOCKED).unwrap();
        }
        assert_eq!(
            ring_grid.is_reachable(
                start,
                &near_building,
                Topology::FourWay,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable,
            ),
            Ok(Err(PathFailure::GoalBlocked))
        );

        // Wall with a 1-cell doorway passes 1x1 agents, disconnects 2x2 agents, then passes 2x2 once widened.
        let mut wall_grid = NavGrid::open(GridSize::new(5, 5).unwrap());
        for y in 0..5 {
            if y != 2 {
                wall_grid.set_base_cost(Cell::new(2, y), CellCost::BLOCKED).unwrap();
            }
        }
        let far_goal = [GoalRegion::cell(Cell::new(3, 2))];
        assert_eq!(
            wall_grid.is_reachable(
                start,
                &far_goal,
                Topology::FourWay,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable,
            ),
            Ok(Ok(()))
        );
        assert_eq!(
            wall_grid.is_reachable(start, &far_goal, Topology::FourWay, big, StartPolicy::RequirePassable),
            Ok(Err(PathFailure::Disconnected))
        );
        wall_grid.set_base_cost(Cell::new(2, 3), CellCost::UNIT).unwrap();
        assert_eq!(
            wall_grid.is_reachable(start, &far_goal, Topology::FourWay, big, StartPolicy::RequirePassable),
            Ok(Ok(()))
        );
    }

    #[test]
    fn extreme_coordinates_do_not_overflow() {
        let size = GridSize::new(4, 4).unwrap();
        let mut grid = NavGrid::open(size);
        let min_cell = Cell::new(i32::MIN, i32::MIN);
        let max_cell = Cell::new(i32::MAX, i32::MAX);
        let huge_agent = AgentFootprint { width: u16::MAX, height: u16::MAX };

        assert_eq!(grid.cell_cost(min_cell), Err(NavError::CellOutOfBounds { cell: min_cell, size }));
        assert_eq!(grid.cell_cost(max_cell), Err(NavError::CellOutOfBounds { cell: max_cell, size }));
        assert_eq!(grid.blocker_count(min_cell), Err(NavError::CellOutOfBounds { cell: min_cell, size }));
        assert_eq!(
            grid.set_base_cost(max_cell, CellCost::UNIT),
            Err(NavError::CellOutOfBounds { cell: max_cell, size })
        );

        assert!(!grid.can_stand(min_cell, AgentFootprint::UNIT));
        assert!(!grid.can_stand(max_cell, AgentFootprint::UNIT));
        assert_eq!(grid.footprint_enter_cost(Cell::new(0, 0), huge_agent), None);
        assert_eq!(grid.footprint_enter_cost(max_cell, huge_agent), None);

        let min_fp = Footprint { origin: min_cell, width: u16::MAX, height: u16::MAX };
        let max_fp = Footprint { origin: max_cell, width: u16::MAX, height: u16::MAX };
        assert_eq!(grid.validate_footprint(min_fp), Err(NavError::FootprintOutOfBounds { footprint: min_fp, size }));
        assert_eq!(
            grid.apply_deltas(&[delta(max_fp, ObstacleOp::AddBlocker)]),
            Err(NavError::FootprintOutOfBounds { footprint: max_fp, size })
        );

        let mut out = vec![(Cell::new(0, 0), 1)];
        grid.neighbors(min_cell, Topology::EightWayNoCornerCut, AgentFootprint::UNIT, TieBreak::RowMajor, &mut out);
        assert!(out.is_empty());
        out.push((Cell::new(0, 0), 1));
        grid.neighbors(max_cell, Topology::EightWayNoCornerCut, AgentFootprint::UNIT, TieBreak::RowMajor, &mut out);
        assert!(out.is_empty());
        out.push((Cell::new(0, 0), 1));
        grid.predecessors(min_cell, Topology::EightWayNoCornerCut, AgentFootprint::UNIT, TieBreak::RowMajor, &mut out);
        assert!(out.is_empty());
        out.push((Cell::new(0, 0), 1));
        grid.predecessors(max_cell, Topology::EightWayNoCornerCut, AgentFootprint::UNIT, TieBreak::RowMajor, &mut out);
        assert!(out.is_empty());

        let origin = Cell::new(0, 0);
        let wide_goal = [GoalRegion::euclidean(Footprint::single(Cell::new(3, 3)), u32::MAX)];
        assert_eq!(
            grid.is_reachable(
                origin,
                &wide_goal,
                Topology::EightWayNoCornerCut,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable,
            ),
            Ok(Ok(()))
        );
        let far_exact = [GoalRegion::cell(Cell::new(3, 3))];
        assert_eq!(
            grid.is_reachable(origin, &far_exact, Topology::FourWay, huge_agent, StartPolicy::RequirePassable),
            Ok(Err(PathFailure::StartBlocked))
        );
        assert_eq!(
            grid.is_reachable(origin, &far_exact, Topology::FourWay, huge_agent, StartPolicy::AllowBlockedStart),
            Ok(Err(PathFailure::GoalBlocked))
        );
    }
}
