use simivo_spatial::{Road, RoadNetwork, Route, RouteTree, SpatialError};

use crate::{
    Cell, FlowSample, FlowSpec, FlowStatus, GridSize, NavEpoch, NavError, NavGrid, NavPath, PathFailure, PathOutcome,
    TieBreak,
};

/// Shared-destination / multi-goal deterministic flow field backed by
/// [`simivo_spatial::RoadNetwork`] and [`simivo_spatial::RouteTree`].
#[derive(Debug)]
pub struct FlowField {
    size: GridSize,
    epoch: NavEpoch,
    spec: FlowSpec,
    samples: Box<[FlowSample]>,
    standable: Box<[bool]>,
    has_goal: bool,
}

impl FlowField {
    /// Build a flow field for all cells in `grid` toward `spec.goals`.
    pub fn build(grid: &NavGrid, spec: &FlowSpec) -> Result<Self, NavError> {
        if spec.goals.is_empty() {
            return Err(NavError::EmptyGoals);
        }
        if spec.agent_footprint.width == 0 || spec.agent_footprint.height == 0 {
            return Err(NavError::InvalidAgentFootprint {
                width: spec.agent_footprint.width,
                height: spec.agent_footprint.height,
            });
        }
        for goal in &spec.goals {
            grid.validate_footprint(goal.footprint)?;
        }

        let size = grid.size();
        let cell_count = size.cell_count();
        let sink = u32::try_from(cell_count).map_err(|_| NavError::Spatial(SpatialError::TooManyNodes))?;
        let node_count = sink.checked_add(1).ok_or(NavError::Spatial(SpatialError::TooManyNodes))?;

        let mut standable = Vec::with_capacity(cell_count);
        let mut is_goal = Vec::with_capacity(cell_count);
        let mut has_goal = false;
        let mut roads = Vec::new();
        let mut nbuf = Vec::new();

        for u_idx in 0..cell_count {
            let Some(cell) = size.cell_of(u_idx) else {
                continue;
            };
            if !grid.can_stand(cell, spec.agent_footprint) {
                standable.push(false);
                is_goal.push(false);
                continue;
            }
            standable.push(true);
            let satisfied = spec.goals.iter().any(|goal| goal.satisfied_by(cell, spec.agent_footprint));
            is_goal.push(satisfied);
            if satisfied {
                has_goal = true;
                roads.push(Road::new(u_idx as u32, sink, 0));
            } else {
                nbuf.clear();
                grid.neighbors(cell, spec.topology, spec.agent_footprint, spec.tie_break, &mut nbuf);
                for &(next_cell, step_cost) in &nbuf {
                    if let Some(next_idx) = size.index_of(next_cell) {
                        roads.push(Road::new(u_idx as u32, next_idx as u32, step_cost));
                    }
                }
            }
        }

        let network = RoadNetwork::new(node_count, &roads)?;
        let tree = network.routes_to(sink)?;

        let samples = match spec.tie_break {
            TieBreak::RowMajor => build_row_major_samples(size, &standable, &is_goal, &tree)?,
            TieBreak::CardinalClockwise => build_clockwise_samples(size, spec, &standable, &is_goal, &roads, &tree)?,
        };

        Ok(Self {
            size,
            epoch: grid.epoch(),
            spec: spec.clone(),
            samples,
            standable: standable.into_boxed_slice(),
            has_goal,
        })
    }

    pub const fn size(&self) -> GridSize {
        self.size
    }

    pub const fn epoch(&self) -> NavEpoch {
        self.epoch
    }

    pub fn spec(&self) -> &FlowSpec {
        &self.spec
    }

    /// Report whether this field is fresh or stale relative to `grid`.
    pub fn status(&self, grid: &NavGrid) -> FlowStatus {
        if self.epoch.world_generation != grid.world_generation() {
            return FlowStatus::StaleGeneration {
                field_generation: self.epoch.world_generation,
                grid_generation: grid.world_generation(),
            };
        }
        if self.epoch.grid_revision != grid.revision() {
            return FlowStatus::StaleRevision {
                field_revision: self.epoch.grid_revision,
                grid_revision: grid.revision(),
            };
        }
        FlowStatus::Fresh
    }

    /// Sample guidance at one cell. Rejects out-of-bounds cells.
    pub fn sample(&self, cell: Cell) -> Result<FlowSample, NavError> {
        let idx = self.size.index_of(cell).ok_or(NavError::CellOutOfBounds { cell, size: self.size })?;
        Ok(self.samples[idx])
    }

    /// Sample guidance for a batch of cells into a reusable output buffer.
    /// All input cells are validated before `out` is cleared or modified.
    pub fn sample_batch(&self, cells: &[Cell], out: &mut Vec<FlowSample>) -> Result<(), NavError> {
        for &cell in cells {
            if !self.size.contains(cell) {
                return Err(NavError::CellOutOfBounds { cell, size: self.size });
            }
        }
        out.clear();
        out.reserve(cells.len());
        for &cell in cells {
            out.push(self.sample(cell)?);
        }
        Ok(())
    }

    /// Trace a complete deterministic path from `start` following this flow field.
    pub fn trace_path(&self, start: Cell, max_steps: usize) -> Result<PathOutcome, NavError> {
        let start_idx = self.size.index_of(start).ok_or(NavError::CellOutOfBounds { cell: start, size: self.size })?;
        match self.samples[start_idx] {
            FlowSample::AtGoal => Ok(PathOutcome::AlreadyAtGoal { epoch: self.epoch }),
            FlowSample::Unreachable => {
                let reason = if !self.has_goal {
                    PathFailure::GoalBlocked
                } else if !self.standable[start_idx] {
                    PathFailure::StartBlocked
                } else {
                    PathFailure::Disconnected
                };
                Ok(PathOutcome::Unreachable { reason, epoch: self.epoch })
            }
            FlowSample::Move { next, remaining_cost } => {
                let max_possible = self.size.cell_count().saturating_sub(1);
                let step_limit = max_steps.min(max_possible);
                let mut steps = Vec::new();
                let mut cur = next;
                loop {
                    if steps.len() >= step_limit {
                        let reason = if steps.len() >= max_steps {
                            PathFailure::BudgetExceeded { expanded: u32::try_from(max_steps).unwrap_or(u32::MAX) }
                        } else {
                            PathFailure::Disconnected
                        };
                        return Ok(PathOutcome::Unreachable { reason, epoch: self.epoch });
                    }
                    steps.push(cur);
                    match self.sample(cur)? {
                        FlowSample::AtGoal => {
                            return Ok(PathOutcome::Found(NavPath {
                                epoch: self.epoch,
                                topology: self.spec.topology,
                                agent_footprint: self.spec.agent_footprint,
                                steps,
                                total_cost: remaining_cost,
                            }));
                        }
                        FlowSample::Move { next: following, .. } => {
                            cur = following;
                        }
                        FlowSample::Unreachable => {
                            return Ok(PathOutcome::Unreachable {
                                reason: PathFailure::Disconnected,
                                epoch: self.epoch,
                            });
                        }
                    }
                }
            }
        }
    }
}

fn build_row_major_samples(
    size: GridSize,
    standable: &[bool],
    is_goal: &[bool],
    tree: &RouteTree,
) -> Result<Box<[FlowSample]>, NavError> {
    let cell_count = size.cell_count();
    let sink = tree.destination();
    let mut samples = Vec::with_capacity(cell_count);

    for u_idx in 0..cell_count {
        if !standable[u_idx] {
            samples.push(FlowSample::Unreachable);
            continue;
        }
        if is_goal[u_idx] {
            samples.push(FlowSample::AtGoal);
            continue;
        }
        let sample = match tree.route_from(u_idx as u32)? {
            Some(Route { distance, next_hop: Some(next_node) }) if next_node < sink => {
                size.cell_of(next_node as usize).map_or(FlowSample::Unreachable, |next| FlowSample::Move {
                    next,
                    remaining_cost: u64::try_from(distance).unwrap_or(u64::MAX),
                })
            }
            _ => FlowSample::Unreachable,
        };
        samples.push(sample);
    }

    Ok(samples.into_boxed_slice())
}

fn build_clockwise_samples(
    size: GridSize,
    spec: &FlowSpec,
    standable: &[bool],
    is_goal: &[bool],
    roads: &[Road],
    tree: &RouteTree,
) -> Result<Box<[FlowSample]>, NavError> {
    let cell_count = size.cell_count();
    let sink = tree.destination();

    let mut dists = Vec::with_capacity(cell_count);
    let mut tree_next = Vec::with_capacity(cell_count);
    for u_idx in 0..cell_count {
        match tree.route_from(u_idx as u32)? {
            Some(Route { distance, next_hop: Some(next_node) }) => {
                dists.push(distance);
                tree_next.push(next_node);
            }
            _ => {
                dists.push(u128::MAX);
                tree_next.push(u32::MAX);
            }
        }
    }

    // Reconstruct exact minimum hop count to `sink` from the acyclic RouteTree.
    // Optimal `(distance, hops)` is invariant to tertiary direction tie-breaking.
    let mut hops = vec![u32::MAX; cell_count];
    let mut trail = Vec::new();
    for start in 0..cell_count {
        if dists[start] == u128::MAX || hops[start] != u32::MAX {
            continue;
        }
        trail.clear();
        let mut cur = start;
        let base_hops = loop {
            trail.push(cur);
            let next = tree_next[cur];
            if next >= sink {
                break 0_u32;
            }
            let next_idx = next as usize;
            if hops[next_idx] != u32::MAX {
                break hops[next_idx];
            }
            cur = next_idx;
        };
        let mut step_count = base_hops;
        for &node in trail.iter().rev() {
            step_count += 1;
            hops[node] = step_count;
        }
    }

    // Select the lowest direction_rank outgoing neighbor among all optimal `(distance, hops)` steps.
    let mut best_next = vec![u32::MAX; cell_count];
    let mut best_rank = vec![u8::MAX; cell_count];
    for road in roads {
        if road.to >= sink {
            continue;
        }
        let u = road.from as usize;
        let v = road.to as usize;
        if dists[u] == u128::MAX || dists[v] == u128::MAX || hops[u] == u32::MAX || hops[v] == u32::MAX {
            continue;
        }
        if u128::from(road.cost) + dists[v] != dists[u] || hops[v] + 1 != hops[u] {
            continue;
        }
        let (Some(u_cell), Some(v_cell)) = (size.cell_of(u), size.cell_of(v)) else {
            continue;
        };
        let rank = spec.tie_break.direction_rank(spec.topology, v_cell.x - u_cell.x, v_cell.y - u_cell.y);
        if rank < best_rank[u] {
            best_rank[u] = rank;
            best_next[u] = road.to;
        }
    }

    let samples = (0..cell_count)
        .map(|u_idx| {
            if !standable[u_idx] {
                FlowSample::Unreachable
            } else if is_goal[u_idx] {
                FlowSample::AtGoal
            } else if best_next[u_idx] < sink {
                size.cell_of(best_next[u_idx] as usize).map_or(FlowSample::Unreachable, |next| FlowSample::Move {
                    next,
                    remaining_cost: u64::try_from(dists[u_idx]).unwrap_or(u64::MAX),
                })
            } else {
                FlowSample::Unreachable
            }
        })
        .collect::<Vec<_>>()
        .into_boxed_slice();

    Ok(samples)
}

/// Deterministic bounded cache of [`FlowField`]s with automatic epoch invalidation.
#[derive(Debug)]
pub struct FlowFieldCache {
    max_entries: usize,
    use_counter: u64,
    entries: Vec<(FlowSpec, u64, FlowField)>,
}

impl FlowFieldCache {
    pub fn new(max_entries: usize) -> Self {
        Self { max_entries: max_entries.max(1), use_counter: 0, entries: Vec::new() }
    }

    /// Retrieve a fresh cached field for `(grid.epoch(), spec)` or build and cache one.
    pub fn get_or_build(&mut self, grid: &NavGrid, spec: &FlowSpec) -> Result<&FlowField, NavError> {
        let epoch = grid.epoch();
        let idx = if let Some(hit_idx) = self
            .entries
            .iter()
            .position(|(cached_spec, _, field)| cached_spec == spec && field.epoch() == epoch)
        {
            self.use_counter = self.use_counter.saturating_add(1);
            self.entries[hit_idx].1 = self.use_counter;
            hit_idx
        } else {
            self.prune_stale(grid);
            let field = FlowField::build(grid, spec)?;

            while self.entries.len() >= self.max_entries {
                let Some(evict_idx) = self
                    .entries
                    .iter()
                    .enumerate()
                    .min_by_key(|&(i, entry)| (entry.1, i))
                    .map(|(i, _)| i)
                else {
                    break;
                };
                self.entries.remove(evict_idx);
            }

            self.use_counter = self.use_counter.saturating_add(1);
            self.entries.push((spec.clone(), self.use_counter, field));
            self.entries.len() - 1
        };
        Ok(&self.entries[idx].2)
    }

    /// Drop entries whose epoch no longer matches `grid.epoch()`.
    pub fn prune_stale(&mut self, grid: &NavGrid) -> usize {
        let epoch = grid.epoch();
        let before = self.entries.len();
        self.entries.retain(|(_, _, field)| field.epoch() == epoch);
        before - self.entries.len()
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{AgentFootprint, CellCost, Footprint, GoalRegion, NavRevision, ObstacleDelta, ObstacleOp, Topology};

    fn cost(raw: u32) -> CellCost {
        CellCost::new(raw).expect("valid test cell cost")
    }

    #[test]
    fn single_goal_and_multi_exit_flow_fields() {
        let size = GridSize::new(4, 3).unwrap();
        let grid = NavGrid::open(size);
        let spec = FlowSpec::single(GoalRegion::cell(Cell::new(3, 2)));
        let field = FlowField::build(&grid, &spec).unwrap();

        assert_eq!(field.size(), size);
        assert_eq!(field.epoch(), grid.epoch());
        assert_eq!(field.spec(), &spec);
        assert_eq!(field.status(&grid), FlowStatus::Fresh);
        assert_eq!(field.sample(Cell::new(3, 2)).unwrap(), FlowSample::AtGoal);
        assert_eq!(
            field.sample(Cell::new(0, 0)).unwrap(),
            FlowSample::Move { next: Cell::new(1, 0), remaining_cost: 5 }
        );
        assert_eq!(
            field.trace_path(Cell::new(0, 0), 10).unwrap(),
            PathOutcome::Found(NavPath {
                epoch: grid.epoch(),
                topology: Topology::FourWay,
                agent_footprint: AgentFootprint::UNIT,
                steps: vec![Cell::new(1, 0), Cell::new(2, 0), Cell::new(3, 0), Cell::new(3, 1), Cell::new(3, 2)],
                total_cost: 5,
            })
        );

        // Multi-exit 7x1 corridor: midpoint splits by tie-break.
        let corridor = NavGrid::open(GridSize::new(7, 1).unwrap());
        let exits = [GoalRegion::cell(Cell::new(0, 0)), GoalRegion::cell(Cell::new(6, 0))];
        let rm_spec = FlowSpec::multi(exits.to_vec());
        let cw_spec = FlowSpec::multi(exits.to_vec()).with_tie_break(TieBreak::CardinalClockwise);
        let row_major = FlowField::build(&corridor, &rm_spec).unwrap();
        let clockwise = FlowField::build(&corridor, &cw_spec).unwrap();

        assert_eq!(row_major.sample(Cell::new(0, 0)).unwrap(), FlowSample::AtGoal);
        assert_eq!(row_major.sample(Cell::new(6, 0)).unwrap(), FlowSample::AtGoal);
        assert_eq!(
            row_major.sample(Cell::new(2, 0)).unwrap(),
            FlowSample::Move { next: Cell::new(1, 0), remaining_cost: 2 }
        );
        assert_eq!(
            row_major.sample(Cell::new(4, 0)).unwrap(),
            FlowSample::Move { next: Cell::new(5, 0), remaining_cost: 2 }
        );
        // At (3, 0), W=(2, 0) wins RowMajor while E=(4, 0) wins CardinalClockwise.
        assert_eq!(
            row_major.sample(Cell::new(3, 0)).unwrap(),
            FlowSample::Move { next: Cell::new(2, 0), remaining_cost: 3 }
        );
        assert_eq!(
            clockwise.sample(Cell::new(3, 0)).unwrap(),
            FlowSample::Move { next: Cell::new(4, 0), remaining_cost: 3 }
        );
    }

    #[test]
    fn weighted_terrain_detours_around_mud_and_prefers_fewer_hops_on_cost_tie() {
        // Mud at (1, 0) costs 10; 4-step detour along row 1 costs 4 < 11.
        let size = GridSize::new(3, 2).unwrap();
        let mud_costs = vec![cost(1), cost(10), cost(1), cost(1), cost(1), cost(1)];
        let mud_grid = NavGrid::from_base_costs(size, mud_costs, 1).unwrap();
        let mud_spec = FlowSpec::single(GoalRegion::cell(Cell::new(2, 0)));
        let mud_field = FlowField::build(&mud_grid, &mud_spec).unwrap();

        assert_eq!(
            mud_field.sample(Cell::new(0, 0)).unwrap(),
            FlowSample::Move { next: Cell::new(0, 1), remaining_cost: 4 }
        );
        // Asymmetric entry cost: stepping out of (1, 0) into (2, 0) only pays (2, 0)'s cost (1).
        assert_eq!(
            mud_field.sample(Cell::new(1, 0)).unwrap(),
            FlowSample::Move { next: Cell::new(2, 0), remaining_cost: 1 }
        );

        // Equal cost (4) between 2-hop East path via (1, 1)=3 and 4-hop North detour via row 0.
        // North has rank 0 under both tie-break rules, yet 2 hops must beat 4 hops.
        let tie_costs = vec![cost(1), cost(1), cost(1), cost(1), cost(3), cost(1)];
        let tie_grid = NavGrid::from_base_costs(size, tie_costs, 1).unwrap();
        let goal = GoalRegion::cell(Cell::new(2, 1));
        for tie_break in [TieBreak::RowMajor, TieBreak::CardinalClockwise] {
            let field = FlowField::build(&tie_grid, &FlowSpec::single(goal).with_tie_break(tie_break)).unwrap();
            assert_eq!(
                field.sample(Cell::new(0, 1)).unwrap(),
                FlowSample::Move { next: Cell::new(1, 1), remaining_cost: 4 }
            );
        }
    }

    #[test]
    fn eight_way_uses_octile_costs_and_forbids_corner_cutting() {
        let open = NavGrid::open(GridSize::new(3, 3).unwrap());
        let open_spec =
            FlowSpec::single(GoalRegion::cell(Cell::new(2, 2))).with_topology(Topology::EightWayNoCornerCut);
        let open_field = FlowField::build(&open, &open_spec).unwrap();

        assert_eq!(
            open_field.sample(Cell::new(0, 0)).unwrap(),
            FlowSample::Move { next: Cell::new(1, 1), remaining_cost: 28 }
        );
        assert_eq!(
            open_field.sample(Cell::new(1, 2)).unwrap(),
            FlowSample::Move { next: Cell::new(2, 2), remaining_cost: 10 }
        );

        // Single blocker at (1, 0) forbids both (0, 0)->(1, 1) and (1, 1)->(2, 0) diagonals.
        let size = GridSize::new(3, 2).unwrap();
        let blocked = [false, true, false, false, false, false];
        let grid = NavGrid::from_blocked_mask(size, &blocked, 1).unwrap();
        let spec = FlowSpec::single(GoalRegion::cell(Cell::new(2, 0))).with_topology(Topology::EightWayNoCornerCut);
        let field = FlowField::build(&grid, &spec).unwrap();

        assert_eq!(
            field.trace_path(Cell::new(0, 0), 10).unwrap(),
            PathOutcome::Found(NavPath {
                epoch: grid.epoch(),
                topology: Topology::EightWayNoCornerCut,
                agent_footprint: AgentFootprint::UNIT,
                steps: vec![Cell::new(0, 1), Cell::new(1, 1), Cell::new(2, 1), Cell::new(2, 0)],
                total_cost: 40,
            })
        );
    }

    #[test]
    fn row_major_and_cardinal_clockwise_break_ties_distinctly_with_identical_distances() {
        // 4-way: (2, 0) -> (0, 2) on 3x3 open grid.
        let size3 = GridSize::new(3, 3).unwrap();
        let open3 = NavGrid::open(size3);
        let goal4 = GoalRegion::cell(Cell::new(0, 2));
        let rm4 = FlowField::build(&open3, &FlowSpec::single(goal4).with_tie_break(TieBreak::RowMajor)).unwrap();
        let cw4 =
            FlowField::build(&open3, &FlowSpec::single(goal4).with_tie_break(TieBreak::CardinalClockwise)).unwrap();

        assert_eq!(
            rm4.trace_path(Cell::new(2, 0), 10).unwrap(),
            PathOutcome::Found(NavPath {
                epoch: open3.epoch(),
                topology: Topology::FourWay,
                agent_footprint: AgentFootprint::UNIT,
                steps: vec![Cell::new(1, 0), Cell::new(0, 0), Cell::new(0, 1), Cell::new(0, 2)],
                total_cost: 4,
            })
        );
        assert_eq!(
            cw4.trace_path(Cell::new(2, 0), 10).unwrap(),
            PathOutcome::Found(NavPath {
                epoch: open3.epoch(),
                topology: Topology::FourWay,
                agent_footprint: AgentFootprint::UNIT,
                steps: vec![Cell::new(2, 1), Cell::new(2, 2), Cell::new(1, 2), Cell::new(0, 2)],
                total_cost: 4,
            })
        );

        // 8-way: diagonal NW=(0, 0) vs NE=(2, 0) from (1, 1) tie at cost 14, 1 hop.
        let diag_goals = [GoalRegion::cell(Cell::new(0, 0)), GoalRegion::cell(Cell::new(2, 0))];
        let rm_diag_spec = FlowSpec::multi(diag_goals.to_vec())
            .with_topology(Topology::EightWayNoCornerCut)
            .with_tie_break(TieBreak::RowMajor);
        let cw_diag_spec = FlowSpec::multi(diag_goals.to_vec())
            .with_topology(Topology::EightWayNoCornerCut)
            .with_tie_break(TieBreak::CardinalClockwise);
        let rm8_diag = FlowField::build(&open3, &rm_diag_spec).unwrap();
        let cw8_diag = FlowField::build(&open3, &cw_diag_spec).unwrap();
        assert_eq!(
            rm8_diag.sample(Cell::new(1, 1)).unwrap(),
            FlowSample::Move { next: Cell::new(0, 0), remaining_cost: 14 }
        );
        assert_eq!(
            cw8_diag.sample(Cell::new(1, 1)).unwrap(),
            FlowSample::Move { next: Cell::new(2, 0), remaining_cost: 14 }
        );

        // 8-way weighted tie: NW cost 14*5=70 vs N cost 10*7=70 from (1, 1).
        let wcosts = vec![cost(5), cost(7), cost(1), cost(1), cost(1), cost(1)];
        let wgrid = NavGrid::from_base_costs(GridSize::new(3, 2).unwrap(), wcosts, 1).unwrap();
        let wgoals = [GoalRegion::cell(Cell::new(0, 0)), GoalRegion::cell(Cell::new(1, 0))];
        let rm_w_spec = FlowSpec::multi(wgoals.to_vec())
            .with_topology(Topology::EightWayNoCornerCut)
            .with_tie_break(TieBreak::RowMajor);
        let cw_w_spec = FlowSpec::multi(wgoals.to_vec())
            .with_topology(Topology::EightWayNoCornerCut)
            .with_tie_break(TieBreak::CardinalClockwise);
        let rm_w = FlowField::build(&wgrid, &rm_w_spec).unwrap();
        let cw_w = FlowField::build(&wgrid, &cw_w_spec).unwrap();
        assert_eq!(
            rm_w.sample(Cell::new(1, 1)).unwrap(),
            FlowSample::Move { next: Cell::new(0, 0), remaining_cost: 70 }
        );
        assert_eq!(
            cw_w.sample(Cell::new(1, 1)).unwrap(),
            FlowSample::Move { next: Cell::new(1, 0), remaining_cost: 70 }
        );

        // Cross-check exact distance and hop-count parity across an obstructed weighted 5x5 grid.
        let size5 = GridSize::new(5, 5).unwrap();
        #[rustfmt::skip]
        let weights = vec![
            cost(1), cost(2), cost(0), cost(1), cost(1),
            cost(1), cost(3), cost(0), cost(2), cost(1),
            cost(1), cost(1), cost(1), cost(4), cost(1),
            cost(2), cost(0), cost(1), cost(1), cost(1),
            cost(1), cost(1), cost(1), cost(2), cost(1),
        ];
        let grid5 = NavGrid::from_base_costs(size5, weights, 1).unwrap();
        let goals5 = [GoalRegion::cell(Cell::new(4, 0)), GoalRegion::cell(Cell::new(0, 4))];
        for topology in [Topology::FourWay, Topology::EightWayNoCornerCut] {
            let rm_spec = FlowSpec::multi(goals5.to_vec()).with_topology(topology).with_tie_break(TieBreak::RowMajor);
            let cw_spec = FlowSpec::multi(goals5.to_vec())
                .with_topology(topology)
                .with_tie_break(TieBreak::CardinalClockwise);
            let rm = FlowField::build(&grid5, &rm_spec).unwrap();
            let cw = FlowField::build(&grid5, &cw_spec).unwrap();
            for y in 0..5 {
                for x in 0..5 {
                    let c = Cell::new(x, y);
                    match (rm.sample(c).unwrap(), cw.sample(c).unwrap()) {
                        (FlowSample::AtGoal, FlowSample::AtGoal)
                        | (FlowSample::Unreachable, FlowSample::Unreachable) => {}
                        (
                            FlowSample::Move { remaining_cost: c_rm, .. },
                            FlowSample::Move { remaining_cost: c_cw, .. },
                        ) => {
                            assert_eq!(c_rm, c_cw, "remaining_cost mismatch at {c:?} under {topology:?}");
                            let p_rm = rm.trace_path(c, 32).unwrap();
                            let p_cw = cw.trace_path(c, 32).unwrap();
                            match (p_rm, p_cw) {
                                (PathOutcome::Found(a), PathOutcome::Found(b)) => {
                                    assert_eq!(a.total_cost, b.total_cost);
                                    assert_eq!(a.steps.len(), b.steps.len());
                                }
                                other => panic!("expected both paths Found at {c:?}, got {other:?}"),
                            }
                        }
                        other => panic!("sample kind mismatch at {c:?} under {topology:?}: {other:?}"),
                    }
                }
            }
        }
    }

    #[test]
    fn sample_batch_is_atomic_on_out_of_bounds_and_preserves_duplicates() {
        let size = GridSize::new(4, 4).unwrap();
        let grid = NavGrid::open(size);
        let field = FlowField::build(&grid, &FlowSpec::single(GoalRegion::cell(Cell::new(3, 3)))).unwrap();

        let sentinel = [FlowSample::AtGoal, FlowSample::Unreachable];
        let mut out = sentinel.to_vec();

        let err = field.sample_batch(&[Cell::new(0, 0), Cell::new(4, 0)], &mut out).unwrap_err();
        assert_eq!(err, NavError::CellOutOfBounds { cell: Cell::new(4, 0), size });
        assert_eq!(out, sentinel);

        let err_neg = field.sample_batch(&[Cell::new(1, 1), Cell::new(-1, 2)], &mut out).unwrap_err();
        assert_eq!(err_neg, NavError::CellOutOfBounds { cell: Cell::new(-1, 2), size });
        assert_eq!(out, sentinel);

        let query = [Cell::new(3, 3), Cell::new(2, 3), Cell::new(3, 3), Cell::new(0, 0)];
        field.sample_batch(&query, &mut out).unwrap();
        assert_eq!(
            out,
            [
                FlowSample::AtGoal,
                FlowSample::Move { next: Cell::new(3, 3), remaining_cost: 1 },
                FlowSample::AtGoal,
                FlowSample::Move { next: Cell::new(1, 0), remaining_cost: 6 },
            ]
        );

        field.sample_batch(&[], &mut out).unwrap();
        assert!(out.is_empty());
    }

    #[test]
    fn trace_path_reports_budget_and_all_unreachable_reasons() {
        let size5 = GridSize::new(5, 1).unwrap();
        let open = NavGrid::open(size5);
        let field = FlowField::build(&open, &FlowSpec::single(GoalRegion::cell(Cell::new(4, 0)))).unwrap();

        assert_eq!(
            field.trace_path(Cell::new(4, 0), 0).unwrap(),
            PathOutcome::AlreadyAtGoal { epoch: open.epoch() }
        );
        assert_eq!(
            field.trace_path(Cell::new(0, 0), 4).unwrap(),
            PathOutcome::Found(NavPath {
                epoch: open.epoch(),
                topology: Topology::FourWay,
                agent_footprint: AgentFootprint::UNIT,
                steps: vec![Cell::new(1, 0), Cell::new(2, 0), Cell::new(3, 0), Cell::new(4, 0)],
                total_cost: 4,
            })
        );
        assert_eq!(
            field.trace_path(Cell::new(0, 0), 3).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::BudgetExceeded { expanded: 3 }, epoch: open.epoch() }
        );
        assert_eq!(
            field.trace_path(Cell::new(0, 0), 0).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::BudgetExceeded { expanded: 0 }, epoch: open.epoch() }
        );
        assert_eq!(
            field.trace_path(Cell::new(5, 0), 10).unwrap_err(),
            NavError::CellOutOfBounds { cell: Cell::new(5, 0), size: size5 }
        );

        // StartBlocked and Disconnected when a standable goal exists.
        let split = NavGrid::from_blocked_mask(GridSize::new(4, 1).unwrap(), &[true, false, true, false], 1).unwrap();
        let split_field = FlowField::build(&split, &FlowSpec::single(GoalRegion::cell(Cell::new(3, 0)))).unwrap();
        assert_eq!(
            split_field.trace_path(Cell::new(0, 0), 10).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::StartBlocked, epoch: split.epoch() }
        );
        assert_eq!(
            split_field.trace_path(Cell::new(1, 0), 10).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch: split.epoch() }
        );

        // GoalBlocked when no standable cell satisfies any goal.
        let blocked_goal = NavGrid::from_blocked_mask(GridSize::new(3, 1).unwrap(), &[false, false, true], 1).unwrap();
        let blocked_field =
            FlowField::build(&blocked_goal, &FlowSpec::single(GoalRegion::cell(Cell::new(2, 0)))).unwrap();
        assert_eq!(
            blocked_field.trace_path(Cell::new(0, 0), 10).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::GoalBlocked, epoch: blocked_goal.epoch() }
        );
    }

    #[test]
    fn status_detects_stale_revision_and_stale_generation() {
        let mut grid = NavGrid::open(GridSize::new(4, 4).unwrap());
        let spec = FlowSpec::single(GoalRegion::cell(Cell::new(3, 3)));
        let field = FlowField::build(&grid, &spec).unwrap();
        assert_eq!(field.status(&grid), FlowStatus::Fresh);

        let blocker = ObstacleDelta { footprint: Footprint::single(Cell::new(1, 1)), op: ObstacleOp::AddBlocker };
        grid.apply_deltas(&[blocker]).unwrap();
        assert_eq!(
            field.status(&grid),
            FlowStatus::StaleRevision { field_revision: NavRevision(1), grid_revision: NavRevision(2) }
        );

        grid.reset_for_generation(2);
        assert_eq!(field.status(&grid), FlowStatus::StaleGeneration { field_generation: 1, grid_generation: 2 });
    }

    #[test]
    fn cache_hits_invalidates_and_evicts_lru_deterministically() {
        let mut grid = NavGrid::open(GridSize::new(4, 4).unwrap());
        let mut cache = FlowFieldCache::new(2);
        assert!(cache.is_empty());

        let spec_a = FlowSpec::single(GoalRegion::cell(Cell::new(0, 0)));
        let spec_b = FlowSpec::single(GoalRegion::cell(Cell::new(3, 0)));
        let spec_c = FlowSpec::single(GoalRegion::cell(Cell::new(3, 3)));

        assert_eq!(cache.get_or_build(&grid, &spec_a).unwrap().spec(), &spec_a);
        assert_eq!(cache.len(), 1);
        assert_eq!(cache.get_or_build(&grid, &spec_b).unwrap().spec(), &spec_b);
        assert_eq!(cache.len(), 2);

        // Hit A so B becomes the least-recently-used entry.
        assert_eq!(cache.get_or_build(&grid, &spec_a).unwrap().spec(), &spec_a);
        assert_eq!(cache.len(), 2);
        assert_eq!(cache.entries[0].1, 3);
        assert_eq!(cache.entries[1].1, 2);

        // Inserting C evicts B (used_at = 2), keeping [A, C].
        assert_eq!(cache.get_or_build(&grid, &spec_c).unwrap().spec(), &spec_c);
        assert_eq!(cache.len(), 2);
        assert_eq!(cache.entries[0].0, spec_a);
        assert_eq!(cache.entries[1].0, spec_c);

        // Tie on use_counter evicts the smallest index (0: spec_a), keeping [C, B].
        cache.entries[0].1 = 10;
        cache.entries[1].1 = 10;
        assert_eq!(cache.get_or_build(&grid, &spec_b).unwrap().spec(), &spec_b);
        assert_eq!(cache.len(), 2);
        assert_eq!(cache.entries[0].0, spec_c);
        assert_eq!(cache.entries[1].0, spec_b);

        // Grid revision change invalidates cached entries on next build.
        let blocker = ObstacleDelta { footprint: Footprint::single(Cell::new(1, 1)), op: ObstacleOp::AddBlocker };
        grid.apply_deltas(&[blocker]).unwrap();
        let rebuilt = cache.get_or_build(&grid, &spec_b).unwrap();
        assert_eq!(rebuilt.epoch(), grid.epoch());
        assert_eq!(rebuilt.status(&grid), FlowStatus::Fresh);
        assert_eq!(cache.len(), 1);

        // Generation reset makes remaining entries prunable.
        grid.reset_for_generation(2);
        assert_eq!(cache.prune_stale(&grid), 1);
        assert!(cache.is_empty());

        // Zero capacity clamps to 1 and failed builds do not evict fresh entries.
        let mut single = FlowFieldCache::new(0);
        single.get_or_build(&grid, &spec_a).unwrap();
        assert_eq!(single.len(), 1);
        assert_eq!(single.get_or_build(&grid, &FlowSpec::multi(Vec::new())).unwrap_err(), NavError::EmptyGoals);
        assert_eq!(single.len(), 1);
    }

    #[test]
    fn build_validates_inputs_and_supports_multi_cell_agent_clearance() {
        let size = GridSize::new(5, 5).unwrap();
        let mut grid = NavGrid::open(size);

        assert_eq!(FlowField::build(&grid, &FlowSpec::multi(Vec::new())).unwrap_err(), NavError::EmptyGoals);
        let bad_agent = FlowSpec::single(GoalRegion::cell(Cell::new(0, 0)))
            .with_agent(AgentFootprint { width: 0, height: 1 });
        assert_eq!(
            FlowField::build(&grid, &bad_agent).unwrap_err(),
            NavError::InvalidAgentFootprint { width: 0, height: 1 }
        );
        let bad_goal = GoalRegion::zone(Footprint { origin: Cell::new(0, 0), width: 0, height: 2 });
        assert_eq!(
            FlowField::build(&grid, &FlowSpec::single(bad_goal)).unwrap_err(),
            NavError::InvalidFootprint { width: 0, height: 2 }
        );
        let oob_fp = Footprint::single(Cell::new(5, 0));
        assert_eq!(
            FlowField::build(&grid, &FlowSpec::single(GoalRegion::cell(Cell::new(5, 0)))).unwrap_err(),
            NavError::FootprintOutOfBounds { footprint: oob_fp, size }
        );

        // 2x2 blocked building at (3, 3)..=(4, 4); 2x2 agent approaches to Manhattan gap 1.
        let building = Footprint::square(Cell::new(3, 3), 2).unwrap();
        grid.apply_deltas(&[ObstacleDelta { footprint: building, op: ObstacleOp::AddBlocker }]).unwrap();
        let agent = AgentFootprint::square(2).unwrap();
        let spec = FlowSpec::single(GoalRegion::manhattan(building, 1)).with_agent(agent);
        let field = FlowField::build(&grid, &spec).unwrap();

        assert_eq!(field.sample(Cell::new(4, 0)).unwrap(), FlowSample::Unreachable);
        assert_eq!(field.sample(Cell::new(2, 2)).unwrap(), FlowSample::Unreachable);
        assert_eq!(field.sample(Cell::new(2, 1)).unwrap(), FlowSample::AtGoal);
        assert_eq!(field.sample(Cell::new(1, 2)).unwrap(), FlowSample::AtGoal);
        assert_eq!(
            field.trace_path(Cell::new(2, 2), 10).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::StartBlocked, epoch: grid.epoch() }
        );
        assert_eq!(
            field.trace_path(Cell::new(0, 0), 10).unwrap(),
            PathOutcome::Found(NavPath {
                epoch: grid.epoch(),
                topology: Topology::FourWay,
                agent_footprint: agent,
                steps: vec![Cell::new(1, 0), Cell::new(2, 0), Cell::new(2, 1)],
                total_cost: 3,
            })
        );
    }
}
