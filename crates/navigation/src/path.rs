use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::{
    AgentFootprint, Cell, GoalRegion, GridSize, InvalidationPolicy, NavError, NavGrid, NavPath, OCTILE_CARDINAL_SCALE,
    OCTILE_DIAGONAL_SCALE, PathFailure, PathOutcome, PathRequest, PlanStatus, ReachMetric, ReplanReason, StartPolicy,
    TieBreak, Topology,
};

const NO_CELL: u32 = u32::MAX;

/// Heap entry ordered by `(f_cost, g_cost, hops, node_idx)` inside `Reverse` for a min-heap.
type OpenEntry = Reverse<(u64, u64, u32, u32)>;

/// Reusable search workspace for zero-allocation repeated single-agent queries.
#[derive(Clone, Debug, Default)]
pub struct PathScratch {
    stamp: u32,
    seen: Vec<u32>,
    g_cost: Vec<u64>,
    hops: Vec<u32>,
    best_rank: Vec<u8>,
    next_cell: Vec<u32>,
    open: BinaryHeap<OpenEntry>,
}

impl PathScratch {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_capacity(cell_count: usize) -> Self {
        Self {
            stamp: 0,
            seen: vec![0; cell_count],
            g_cost: vec![u64::MAX; cell_count],
            hops: vec![u32::MAX; cell_count],
            best_rank: vec![u8::MAX; cell_count],
            next_cell: vec![NO_CELL; cell_count],
            open: BinaryHeap::with_capacity(cell_count.min(256)),
        }
    }

    fn prepare(&mut self, cell_count: usize) -> u32 {
        if self.seen.len() < cell_count {
            self.seen.resize(cell_count, 0);
            self.g_cost.resize(cell_count, u64::MAX);
            self.hops.resize(cell_count, u32::MAX);
            self.best_rank.resize(cell_count, u8::MAX);
            self.next_cell.resize(cell_count, NO_CELL);
        }
        if self.stamp == u32::MAX {
            self.seen.fill(0);
            self.stamp = 1;
        } else {
            self.stamp += 1;
        }
        self.open.clear();
        self.stamp
    }
}

fn validate_common_request(grid: &NavGrid, cell: Cell, request: &PathRequest) -> Result<(), NavError> {
    if request.goals.is_empty() {
        return Err(NavError::EmptyGoals);
    }
    let agent = request.agent_footprint;
    if agent.width == 0 || agent.height == 0 {
        return Err(NavError::InvalidAgentFootprint { width: agent.width, height: agent.height });
    }
    if !grid.size().contains(cell) {
        return Err(NavError::CellOutOfBounds { cell, size: grid.size() });
    }
    for goal in &request.goals {
        grid.validate_footprint(goal.footprint)?;
    }
    if request.max_expansions == Some(0) {
        return Err(NavError::ZeroExpansionBudget);
    }
    Ok(())
}

fn heuristic(cell: Cell, start: Cell, topology: Topology) -> u64 {
    match topology {
        Topology::FourWay => cell.manhattan(start),
        Topology::EightWayNoCornerCut => {
            let dx = u64::from(cell.x.abs_diff(start.x));
            let dy = u64::from(cell.y.abs_diff(start.y));
            dx.max(dy) * OCTILE_CARDINAL_SCALE + dx.min(dy) * (OCTILE_DIAGONAL_SCALE - OCTILE_CARDINAL_SCALE)
        }
    }
}

/// Inclusive `(min_x, max_x, min_y, max_y)` anchor bounds clamped to standable grid coordinates.
fn goal_anchor_bounds(size: GridSize, goal: &GoalRegion, agent: AgentFootprint) -> Option<(i32, i32, i32, i32)> {
    let max_anchor_x = i64::from(size.width) - i64::from(agent.width);
    let max_anchor_y = i64::from(size.height) - i64::from(agent.height);
    if max_anchor_x < 0 || max_anchor_y < 0 {
        return None;
    }

    let gx0 = i64::from(goal.footprint.origin.x);
    let gy0 = i64::from(goal.footprint.origin.y);
    let gx1 = gx0 + i64::from(goal.footprint.width.saturating_sub(1));
    let gy1 = gy0 + i64::from(goal.footprint.height.saturating_sub(1));

    let (raw_min_x, raw_max_x, raw_min_y, raw_max_y) = match goal.reach {
        ReachMetric::Exact => (gx0, gx0, gy0, gy0),
        ReachMetric::InsideFootprint => (gx0, gx1, gy0, gy1),
        ReachMetric::Euclidean { radius } | ReachMetric::Manhattan { radius } | ReachMetric::Chebyshev { radius } => {
            let r = i64::from(radius);
            let aw_m1 = i64::from(agent.width.saturating_sub(1));
            let ah_m1 = i64::from(agent.height.saturating_sub(1));
            (gx0 - aw_m1 - r, gx1 + r, gy0 - ah_m1 - r, gy1 + r)
        }
    };

    let min_x = raw_min_x.max(0);
    let max_x = raw_max_x.min(max_anchor_x);
    let min_y = raw_min_y.max(0);
    let max_y = raw_max_y.min(max_anchor_y);
    if min_x > max_x || min_y > max_y {
        return None;
    }
    Some((min_x as i32, max_x as i32, min_y as i32, max_y as i32))
}

fn is_valid_step_offset(from: Cell, to: Cell, topology: Topology) -> bool {
    let (Some(dx), Some(dy)) = (to.x.checked_sub(from.x), to.y.checked_sub(from.y)) else {
        return false;
    };
    TieBreak::RowMajor.directions(topology).contains(&(dx, dy))
}

fn step_enter_cost(
    grid: &NavGrid,
    from: Cell,
    to: Cell,
    topology: Topology,
    agent: AgentFootprint,
) -> Option<(u32, i32, i32)> {
    let enter_cost = grid.footprint_enter_cost(to, agent)?;
    let dx = to.x.checked_sub(from.x)?;
    let dy = to.y.checked_sub(from.y)?;
    if topology == Topology::EightWayNoCornerCut && dx != 0 && dy != 0 {
        let ortho_a = Cell::new(from.x, to.y);
        let ortho_b = Cell::new(to.x, from.y);
        if !grid.can_stand(ortho_a, agent) || !grid.can_stand(ortho_b, agent) {
            return None;
        }
    }
    Some((enter_cost, dx, dy))
}

fn lookahead_end(len: usize, next_step_index: usize, lookahead: usize) -> usize {
    if lookahead == 0 { len } else { next_step_index.saturating_add(lookahead).min(len) }
}

fn min_step_cost(from: Cell, to: Cell, topology: Topology) -> u64 {
    if topology == Topology::EightWayNoCornerCut
        && to.x.checked_sub(from.x).is_some_and(|d| d.unsigned_abs() == 1)
        && to.y.checked_sub(from.y).is_some_and(|d| d.unsigned_abs() == 1)
    {
        OCTILE_DIAGONAL_SCALE
    } else {
        topology.cardinal_scale()
    }
}

/// Deterministic shortest-path query minimizing `(total_cost, hop_count, tie_break)`.
pub fn find_path(grid: &NavGrid, request: &PathRequest, scratch: &mut PathScratch) -> Result<PathOutcome, NavError> {
    validate_common_request(grid, request.start, request)?;

    let epoch = grid.epoch();
    let agent = request.agent_footprint;
    if request.start_policy == StartPolicy::RequirePassable && !grid.can_stand(request.start, agent) {
        return Ok(PathOutcome::Unreachable { reason: PathFailure::StartBlocked, epoch });
    }
    if request.goals.iter().any(|g| g.satisfied_by(request.start, agent)) {
        return Ok(PathOutcome::AlreadyAtGoal { epoch });
    }

    let size = grid.size();
    let width = size.width as usize;
    let stamp = scratch.prepare(size.cell_count());

    for goal in &request.goals {
        let Some((min_x, max_x, min_y, max_y)) = goal_anchor_bounds(size, goal, agent) else {
            continue;
        };
        for y in min_y..=max_y {
            let row_offset = (y as usize) * width;
            for x in min_x..=max_x {
                let idx = row_offset + (x as usize);
                if scratch.seen[idx] == stamp {
                    continue;
                }
                let cell = Cell::new(x, y);
                if !goal.satisfied_by(cell, agent) || !grid.can_stand(cell, agent) {
                    continue;
                }
                scratch.seen[idx] = stamp;
                scratch.g_cost[idx] = 0;
                scratch.hops[idx] = 0;
                scratch.best_rank[idx] = 0;
                scratch.next_cell[idx] = NO_CELL;
                let h = heuristic(cell, request.start, request.topology);
                scratch.open.push(Reverse((h, 0, 0, idx as u32)));
            }
        }
    }

    if scratch.open.is_empty() {
        return Ok(PathOutcome::Unreachable { reason: PathFailure::GoalBlocked, epoch });
    }

    let Some(start_idx) = size.index_of(request.start) else {
        return Err(NavError::CellOutOfBounds { cell: request.start, size });
    };
    let directions = request.tie_break.directions(request.topology);
    let mut expanded: u32 = 0;

    while let Some(Reverse((_, g, hops, v_idx_u32))) = scratch.open.pop() {
        let v_idx = v_idx_u32 as usize;
        if (g, hops) != (scratch.g_cost[v_idx], scratch.hops[v_idx]) {
            continue;
        }
        if v_idx == start_idx {
            let mut steps = Vec::with_capacity(hops as usize);
            let mut cursor = scratch.next_cell[start_idx];
            while cursor != NO_CELL {
                let Some(cell) = size.cell_of(cursor as usize) else {
                    break;
                };
                steps.push(cell);
                cursor = scratch.next_cell[cursor as usize];
            }
            return Ok(PathOutcome::Found(NavPath {
                epoch,
                topology: request.topology,
                agent_footprint: agent,
                steps,
                total_cost: g,
            }));
        }

        if request.max_expansions.is_some_and(|limit| expanded >= limit) {
            return Ok(PathOutcome::Unreachable { reason: PathFailure::BudgetExceeded { expanded }, epoch });
        }
        expanded += 1;

        let Some(v_cell) = size.cell_of(v_idx) else {
            continue;
        };
        let Some(enter_cost) = grid.footprint_enter_cost(v_cell, agent) else {
            continue;
        };

        for (rank, &(dx, dy)) in directions.iter().enumerate() {
            let (Some(pred_x), Some(pred_y)) = (v_cell.x.checked_sub(dx), v_cell.y.checked_sub(dy)) else {
                continue;
            };
            let pred_cell = Cell::new(pred_x, pred_y);
            let Some(pred_idx) = size.index_of(pred_cell) else {
                continue;
            };
            if dx != 0 && dy != 0 {
                let ortho_a = Cell::new(v_cell.x, pred_cell.y);
                let ortho_b = Cell::new(pred_cell.x, v_cell.y);
                if !grid.can_stand(ortho_a, agent) || !grid.can_stand(ortho_b, agent) {
                    continue;
                }
            }
            if pred_idx != start_idx && !grid.can_stand(pred_cell, agent) {
                continue;
            }

            let step_cost = request.topology.step_cost(dx, dy, enter_cost);
            let cand_g = g.saturating_add(step_cost);
            let cand_hops = hops.saturating_add(1);
            let cand_rank = rank as u8;

            let visited = scratch.seen[pred_idx] == stamp;
            let strictly_better = !visited || (cand_g, cand_hops) < (scratch.g_cost[pred_idx], scratch.hops[pred_idx]);
            if strictly_better {
                scratch.seen[pred_idx] = stamp;
                scratch.g_cost[pred_idx] = cand_g;
                scratch.hops[pred_idx] = cand_hops;
                scratch.best_rank[pred_idx] = cand_rank;
                scratch.next_cell[pred_idx] = v_idx_u32;
                let cand_f = cand_g.saturating_add(heuristic(pred_cell, request.start, request.topology));
                scratch.open.push(Reverse((cand_f, cand_g, cand_hops, pred_idx as u32)));
            } else if (cand_g, cand_hops) == (scratch.g_cost[pred_idx], scratch.hops[pred_idx])
                && cand_rank < scratch.best_rank[pred_idx]
            {
                scratch.best_rank[pred_idx] = cand_rank;
                scratch.next_cell[pred_idx] = v_idx_u32;
            }
        }
    }

    Ok(PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch })
}

/// Check whether an existing cached path remains valid under `policy`.
#[allow(clippy::too_many_arguments)]
pub fn validate_path(
    grid: &NavGrid,
    current: Cell,
    request: &PathRequest,
    path: Option<&NavPath>,
    next_step_index: usize,
    waited_ticks: u32,
    max_wait_before_replan: Option<u32>,
    policy: InvalidationPolicy,
) -> Result<PlanStatus, NavError> {
    validate_common_request(grid, current, request)?;

    let agent = request.agent_footprint;
    if request.goals.iter().any(|g| g.satisfied_by(current, agent)) {
        return Ok(PlanStatus::Arrived);
    }

    let Some(p) = path else {
        return Ok(PlanStatus::NeedsReplan(ReplanReason::NoPath));
    };

    if p.epoch.world_generation != grid.world_generation() {
        return Ok(PlanStatus::NeedsReplan(ReplanReason::WorldGenerationMismatch {
            expected: grid.world_generation(),
            found: p.epoch.world_generation,
        }));
    }

    let goal_still_satisfied =
        p.steps.last().is_some_and(|&last| request.goals.iter().any(|g| g.satisfied_by(last, agent)));
    if p.topology != request.topology || p.agent_footprint != agent || !goal_still_satisfied {
        return Ok(PlanStatus::NeedsReplan(ReplanReason::GoalChanged));
    }

    let Some(&expected_next) = p.steps.get(next_step_index) else {
        return Ok(PlanStatus::NeedsReplan(ReplanReason::OffPath { current, expected: None }));
    };
    if !is_valid_step_offset(current, expected_next, request.topology) {
        return Ok(PlanStatus::NeedsReplan(ReplanReason::OffPath { current, expected: Some(expected_next) }));
    }

    if max_wait_before_replan.is_some_and(|limit| waited_ticks >= limit) {
        return Ok(PlanStatus::NeedsReplan(ReplanReason::StuckWaitExceeded { waited: waited_ticks }));
    }

    match policy {
        InvalidationPolicy::AnyGridChange => {
            if p.epoch.grid_revision != grid.revision() {
                return Ok(PlanStatus::NeedsReplan(ReplanReason::GridRevisionChanged {
                    plan_revision: p.epoch.grid_revision,
                    grid_revision: grid.revision(),
                }));
            }
        }
        InvalidationPolicy::BlockedOnly { lookahead } => {
            let end = lookahead_end(p.steps.len(), next_step_index, lookahead);
            let mut prev = current;
            for &step in &p.steps[next_step_index..end] {
                if step_enter_cost(grid, prev, step, request.topology, agent).is_none() {
                    return Ok(PlanStatus::NeedsReplan(ReplanReason::StepBlocked { at: step }));
                }
                prev = step;
            }
        }
        InvalidationPolicy::PathAffected { lookahead } => {
            let end = lookahead_end(p.steps.len(), next_step_index, lookahead);
            let remaining = &p.steps[next_step_index..end];
            let mut prev = current;
            let mut rem_cost: u64 = 0;
            let mut first_costly: Option<Cell> = None;
            for &step in remaining {
                let Some((enter_cost, dx, dy)) = step_enter_cost(grid, prev, step, request.topology, agent) else {
                    return Ok(PlanStatus::NeedsReplan(ReplanReason::StepBlocked { at: step }));
                };
                if first_costly.is_none() && enter_cost > 1 {
                    first_costly = Some(step);
                }
                rem_cost = rem_cost.saturating_add(request.topology.step_cost(dx, dy, enter_cost));
                prev = step;
            }
            if p.epoch.grid_revision != grid.revision() {
                let mut outside_min_cost: u64 = 0;
                if next_step_index > 0 {
                    outside_min_cost = outside_min_cost.saturating_add(request.topology.cardinal_scale());
                    for pair in p.steps[..next_step_index].windows(2) {
                        outside_min_cost =
                            outside_min_cost.saturating_add(min_step_cost(pair[0], pair[1], request.topology));
                    }
                }
                if end < p.steps.len() {
                    let mut tail_prev = p.steps[end - 1];
                    for &step in &p.steps[end..] {
                        outside_min_cost =
                            outside_min_cost.saturating_add(min_step_cost(tail_prev, step, request.topology));
                        tail_prev = step;
                    }
                }
                if rem_cost.saturating_add(outside_min_cost) > p.total_cost {
                    let at = first_costly.unwrap_or(remaining[0]);
                    return Ok(PlanStatus::NeedsReplan(ReplanReason::CostIncreased { at }));
                }
            }
        }
    }

    Ok(PlanStatus::Valid)
}

/// Validate an existing path and automatically compute a replacement when
/// [`validate_path`] reports [`PlanStatus::NeedsReplan`].
#[allow(clippy::too_many_arguments)]
pub fn replan_if_needed(
    grid: &NavGrid,
    current: Cell,
    request: &PathRequest,
    existing: Option<&NavPath>,
    next_step_index: usize,
    waited_ticks: u32,
    max_wait_before_replan: Option<u32>,
    policy: InvalidationPolicy,
    scratch: &mut PathScratch,
) -> Result<(PlanStatus, Option<PathOutcome>), NavError> {
    let status = validate_path(
        grid,
        current,
        request,
        existing,
        next_step_index,
        waited_ticks,
        max_wait_before_replan,
        policy,
    )?;
    if matches!(status, PlanStatus::NeedsReplan(_)) {
        let mut replan_request = request.clone();
        replan_request.start = current;
        let outcome = find_path(grid, &replan_request, scratch)?;
        Ok((status, Some(outcome)))
    } else {
        Ok((status, None))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{CellCost, Footprint, NavRevision, ObstacleDelta, ObstacleOp};

    fn block_cell(grid: &mut NavGrid, cell: Cell) {
        let delta = ObstacleDelta { footprint: Footprint::single(cell), op: ObstacleOp::AddBlocker };
        grid.apply_deltas(&[delta]).unwrap();
    }

    fn penalize_cell(grid: &mut NavGrid, cell: Cell, penalty: u32) {
        let delta = ObstacleDelta { footprint: Footprint::single(cell), op: ObstacleOp::AddCostPenalty(penalty) };
        grid.apply_deltas(&[delta]).unwrap();
    }

    fn check_plan(
        grid: &NavGrid,
        current: Cell,
        req: &PathRequest,
        path: Option<&NavPath>,
        next_idx: usize,
        policy: InvalidationPolicy,
    ) -> PlanStatus {
        validate_path(grid, current, req, path, next_idx, 0, None, policy).unwrap()
    }

    #[test]
    fn four_way_and_eight_way_shortest_paths_forbid_corner_cutting() {
        let open = NavGrid::open(GridSize::new(5, 5).unwrap());
        let mut scratch = PathScratch::new();

        let req_4 = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(3, 2)));
        let PathOutcome::Found(path_4) = find_path(&open, &req_4, &mut scratch).unwrap() else {
            panic!("expected 4-way path");
        };
        assert_eq!(path_4.total_cost, 5);
        assert_eq!(
            path_4.steps,
            vec![Cell::new(1, 0), Cell::new(2, 0), Cell::new(3, 0), Cell::new(3, 1), Cell::new(3, 2)]
        );

        let req_8 = req_4.with_topology(Topology::EightWayNoCornerCut);
        let PathOutcome::Found(path_8) = find_path(&open, &req_8, &mut scratch).unwrap() else {
            panic!("expected 8-way path");
        };
        assert_eq!(path_8.total_cost, 38);
        assert_eq!(path_8.steps, vec![Cell::new(1, 0), Cell::new(2, 1), Cell::new(3, 2)]);

        let size_3 = GridSize::new(3, 3).unwrap();
        let mut pinched = vec![false; size_3.cell_count()];
        pinched[size_3.index_of(Cell::new(1, 0)).unwrap()] = true;
        pinched[size_3.index_of(Cell::new(0, 1)).unwrap()] = true;
        let pinched_grid = NavGrid::from_blocked_mask(size_3, &pinched, 1).unwrap();
        let diag_req = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(1, 1)))
            .with_topology(Topology::EightWayNoCornerCut);
        assert_eq!(
            find_path(&pinched_grid, &diag_req, &mut scratch).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch: pinched_grid.epoch() }
        );

        let mut single_corner = vec![false; size_3.cell_count()];
        single_corner[size_3.index_of(Cell::new(1, 0)).unwrap()] = true;
        let corner_grid = NavGrid::from_blocked_mask(size_3, &single_corner, 1).unwrap();
        let PathOutcome::Found(detour) = find_path(&corner_grid, &diag_req, &mut scratch).unwrap() else {
            panic!("expected corner-avoiding path");
        };
        assert_eq!(detour.total_cost, 20);
        assert_eq!(detour.steps, vec![Cell::new(0, 1), Cell::new(1, 1)]);
    }

    #[test]
    fn weighted_terrain_detours_around_expensive_cells() {
        let size = GridSize::new(4, 3).unwrap();
        let mut costs = vec![CellCost::UNIT; size.cell_count()];
        costs[size.index_of(Cell::new(1, 1)).unwrap()] = CellCost::passable(10).unwrap();
        costs[size.index_of(Cell::new(2, 1)).unwrap()] = CellCost::passable(10).unwrap();
        let grid = NavGrid::from_base_costs(size, costs, 1).unwrap();

        let req = PathRequest::single(Cell::new(0, 1), GoalRegion::cell(Cell::new(3, 1)));
        let mut scratch = PathScratch::new();
        let PathOutcome::Found(path) = find_path(&grid, &req, &mut scratch).unwrap() else {
            panic!("expected detour path");
        };
        assert_eq!(path.total_cost, 5);
        assert_eq!(
            path.steps,
            vec![Cell::new(0, 0), Cell::new(1, 0), Cell::new(2, 0), Cell::new(3, 0), Cell::new(3, 1)]
        );
    }

    #[test]
    fn tie_break_row_major_differs_from_cardinal_clockwise() {
        let grid = NavGrid::open(GridSize::new(4, 3).unwrap());
        let mut scratch = PathScratch::new();

        let req_4_rm = PathRequest::single(Cell::new(1, 1), GoalRegion::cell(Cell::new(0, 2)))
            .with_tie_break(TieBreak::RowMajor);
        let req_4_cw = req_4_rm.clone().with_tie_break(TieBreak::CardinalClockwise);
        let PathOutcome::Found(p4_rm) = find_path(&grid, &req_4_rm, &mut scratch).unwrap() else {
            panic!("expected 4-way RowMajor path");
        };
        let PathOutcome::Found(p4_cw) = find_path(&grid, &req_4_cw, &mut scratch).unwrap() else {
            panic!("expected 4-way CardinalClockwise path");
        };
        assert_eq!(p4_rm.total_cost, 2);
        assert_eq!(p4_cw.total_cost, 2);
        assert_eq!(p4_rm.steps, vec![Cell::new(0, 1), Cell::new(0, 2)]);
        assert_eq!(p4_cw.steps, vec![Cell::new(1, 2), Cell::new(0, 2)]);

        let req_8_rm = PathRequest::single(Cell::new(1, 1), GoalRegion::cell(Cell::new(3, 0)))
            .with_topology(Topology::EightWayNoCornerCut)
            .with_tie_break(TieBreak::RowMajor);
        let req_8_cw = req_8_rm.clone().with_tie_break(TieBreak::CardinalClockwise);
        let PathOutcome::Found(p8_rm) = find_path(&grid, &req_8_rm, &mut scratch).unwrap() else {
            panic!("expected 8-way RowMajor path");
        };
        let PathOutcome::Found(p8_cw) = find_path(&grid, &req_8_cw, &mut scratch).unwrap() else {
            panic!("expected 8-way CardinalClockwise path");
        };
        assert_eq!(p8_rm.total_cost, 24);
        assert_eq!(p8_cw.total_cost, 24);
        assert_eq!(p8_rm.steps, vec![Cell::new(2, 0), Cell::new(3, 0)]);
        assert_eq!(p8_cw.steps, vec![Cell::new(2, 1), Cell::new(3, 0)]);
    }

    #[test]
    fn allow_blocked_start_escapes_without_cutting_corners() {
        let size = GridSize::new(3, 3).unwrap();
        let mut blocked = vec![false; size.cell_count()];
        blocked[size.index_of(Cell::new(0, 0)).unwrap()] = true;
        blocked[size.index_of(Cell::new(1, 0)).unwrap()] = true;
        let grid = NavGrid::from_blocked_mask(size, &blocked, 1).unwrap();
        let mut scratch = PathScratch::new();

        let req_strict = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(1, 1)))
            .with_topology(Topology::EightWayNoCornerCut);
        assert_eq!(
            find_path(&grid, &req_strict, &mut scratch).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::StartBlocked, epoch: grid.epoch() }
        );

        let req_arrived = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(0, 0)))
            .with_start_policy(StartPolicy::AllowBlockedStart);
        assert_eq!(
            find_path(&grid, &req_arrived, &mut scratch).unwrap(),
            PathOutcome::AlreadyAtGoal { epoch: grid.epoch() }
        );

        let req_escape = req_strict.with_start_policy(StartPolicy::AllowBlockedStart);
        let PathOutcome::Found(escaped) = find_path(&grid, &req_escape, &mut scratch).unwrap() else {
            panic!("expected blocked-start escape path");
        };
        assert_eq!(escaped.total_cost, 20);
        assert_eq!(escaped.steps, vec![Cell::new(0, 1), Cell::new(1, 1)]);

        let mut start_only = vec![false; size.cell_count()];
        start_only[size.index_of(Cell::new(0, 0)).unwrap()] = true;
        let grid_open_corner = NavGrid::from_blocked_mask(size, &start_only, 1).unwrap();
        let PathOutcome::Found(diag_escape) = find_path(&grid_open_corner, &req_escape, &mut scratch).unwrap() else {
            panic!("expected diagonal escape when both orthogonal anchors are passable");
        };
        assert_eq!(diag_escape.total_cost, 14);
        assert_eq!(diag_escape.steps, vec![Cell::new(1, 1)]);
    }

    #[test]
    fn budget_exceeded_stops_at_expansion_limit() {
        let grid = NavGrid::open(GridSize::new(10, 1).unwrap());
        let mut scratch = PathScratch::new();

        let base_req = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(9, 0)));
        assert_eq!(
            find_path(&grid, &base_req.clone().with_max_expansions(Some(3)), &mut scratch).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::BudgetExceeded { expanded: 3 }, epoch: grid.epoch() }
        );
        assert_eq!(
            find_path(&grid, &base_req.clone().with_max_expansions(Some(8)), &mut scratch).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::BudgetExceeded { expanded: 8 }, epoch: grid.epoch() }
        );

        let PathOutcome::Found(found) =
            find_path(&grid, &base_req.with_max_expansions(Some(9)), &mut scratch).unwrap()
        else {
            panic!("expected path within exact expansion budget");
        };
        assert_eq!(found.total_cost, 9);
        assert_eq!(found.steps.len(), 9);
    }

    #[test]
    fn path_scratch_reuse_and_stamp_wraparound() {
        let small = NavGrid::open(GridSize::new(5, 5).unwrap());
        let mut scratch = PathScratch::with_capacity(small.size().cell_count());

        let req_a = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(4, 4)));
        let out_a = find_path(&small, &req_a, &mut scratch).unwrap();
        let seen_cap = scratch.seen.capacity();

        let req_b = PathRequest::single(Cell::new(4, 0), GoalRegion::cell(Cell::new(0, 4)));
        let PathOutcome::Found(path_b) = find_path(&small, &req_b, &mut scratch).unwrap() else {
            panic!("expected second reused query to succeed");
        };
        assert_eq!(path_b.total_cost, 8);
        assert_eq!(scratch.seen.capacity(), seen_cap);

        scratch.stamp = u32::MAX;
        let out_a_wrapped = find_path(&small, &req_a, &mut scratch).unwrap();
        assert_eq!(scratch.stamp, 1);
        assert_eq!(scratch.seen.capacity(), seen_cap);
        assert_eq!(out_a_wrapped, out_a);

        let large = NavGrid::open(GridSize::new(8, 8).unwrap());
        let req_large = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(7, 7)));
        let PathOutcome::Found(path_large) = find_path(&large, &req_large, &mut scratch).unwrap() else {
            panic!("expected resized scratch query to succeed");
        };
        assert_eq!(path_large.total_cost, 14);
        assert!(scratch.seen.len() >= large.size().cell_count());
    }

    #[test]
    fn multi_goal_and_large_agent_footprint() {
        let size = GridSize::new(8, 8).unwrap();
        let building = Footprint::square(Cell::new(4, 3), 2).unwrap();
        let mut blocked = vec![false; size.cell_count()];
        for cell in building.cells() {
            blocked[size.index_of(cell).unwrap()] = true;
        }
        let grid = NavGrid::from_blocked_mask(size, &blocked, 1).unwrap();
        let agent = AgentFootprint::square(2).unwrap();
        let mut scratch = PathScratch::new();

        let blocked_only = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(4, 3))).with_agent(agent);
        assert_eq!(
            find_path(&grid, &blocked_only, &mut scratch).unwrap(),
            PathOutcome::Unreachable { reason: PathFailure::GoalBlocked, epoch: grid.epoch() }
        );

        let reach_goal = GoalRegion::manhattan(building, 1);
        let multi = PathRequest::multi(Cell::new(0, 0), vec![GoalRegion::cell(Cell::new(4, 3)), reach_goal])
            .with_agent(agent);
        let PathOutcome::Found(path) = find_path(&grid, &multi, &mut scratch).unwrap() else {
            panic!("expected multi-goal path for 2x2 agent");
        };
        assert_eq!(path.total_cost, 4);
        assert_eq!(path.steps, vec![Cell::new(1, 0), Cell::new(2, 0), Cell::new(3, 0), Cell::new(3, 1)]);
        assert!(reach_goal.satisfied_by(*path.steps.last().unwrap(), agent));
    }

    #[test]
    fn invalidation_policies_and_world_generation_rejection() {
        let mut grid = NavGrid::open(GridSize::new(6, 4).unwrap());
        let mut scratch = PathScratch::new();
        let req = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(5, 0)));
        let PathOutcome::Found(path) = find_path(&grid, &req, &mut scratch).unwrap() else {
            panic!("expected initial path");
        };
        assert_eq!(path.steps.len(), 5);

        let any = InvalidationPolicy::AnyGridChange;
        let blocked_all = InvalidationPolicy::BlockedOnly { lookahead: 0 };
        let affected_all = InvalidationPolicy::PathAffected { lookahead: 0 };

        assert_eq!(check_plan(&grid, Cell::new(5, 0), &req, Some(&path), 5, any), PlanStatus::Arrived);
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &req, None, 0, any),
            PlanStatus::NeedsReplan(ReplanReason::NoPath)
        );
        let changed_req = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(5, 3)));
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &changed_req, Some(&path), 0, any),
            PlanStatus::NeedsReplan(ReplanReason::GoalChanged)
        );
        let changed_topo = req.clone().with_topology(Topology::EightWayNoCornerCut);
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &changed_topo, Some(&path), 0, any),
            PlanStatus::NeedsReplan(ReplanReason::GoalChanged)
        );
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 5, any),
            PlanStatus::NeedsReplan(ReplanReason::OffPath { current: Cell::new(0, 0), expected: None })
        );
        assert_eq!(
            check_plan(&grid, Cell::new(0, 2), &req, Some(&path), 0, any),
            PlanStatus::NeedsReplan(ReplanReason::OffPath {
                current: Cell::new(0, 2),
                expected: Some(Cell::new(1, 0)),
            })
        );
        assert_eq!(
            validate_path(&grid, Cell::new(0, 0), &req, Some(&path), 0, 3, Some(3), blocked_all).unwrap(),
            PlanStatus::NeedsReplan(ReplanReason::StuckWaitExceeded { waited: 3 })
        );

        // Unrelated off-path blocker: only AnyGridChange invalidates.
        block_cell(&mut grid, Cell::new(5, 3));
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, any),
            PlanStatus::NeedsReplan(ReplanReason::GridRevisionChanged {
                plan_revision: NavRevision(1),
                grid_revision: grid.revision(),
            })
        );
        assert_eq!(check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, blocked_all), PlanStatus::Valid);
        assert_eq!(check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, affected_all), PlanStatus::Valid);

        // Cost increase at (4, 0) (step index 3): ignored by BlockedOnly and short lookahead, caught by PathAffected.
        penalize_cell(&mut grid, Cell::new(4, 0), 4);
        assert_eq!(check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, blocked_all), PlanStatus::Valid);
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, InvalidationPolicy::PathAffected { lookahead: 2 }),
            PlanStatus::Valid
        );
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, InvalidationPolicy::PathAffected { lookahead: 4 }),
            PlanStatus::NeedsReplan(ReplanReason::CostIncreased { at: Cell::new(4, 0) })
        );
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, affected_all),
            PlanStatus::NeedsReplan(ReplanReason::CostIncreased { at: Cell::new(4, 0) })
        );
        assert_eq!(
            check_plan(&grid, Cell::new(2, 0), &req, Some(&path), 2, InvalidationPolicy::PathAffected { lookahead: 1 }),
            PlanStatus::Valid
        );
        assert_eq!(
            check_plan(&grid, Cell::new(2, 0), &req, Some(&path), 2, affected_all),
            PlanStatus::NeedsReplan(ReplanReason::CostIncreased { at: Cell::new(4, 0) })
        );

        // Dynamic blocker at (3, 0) (step index 2): respected by lookahead, overrides cost increase when seen.
        block_cell(&mut grid, Cell::new(3, 0));
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, InvalidationPolicy::BlockedOnly { lookahead: 2 }),
            PlanStatus::Valid
        );
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, InvalidationPolicy::BlockedOnly { lookahead: 3 }),
            PlanStatus::NeedsReplan(ReplanReason::StepBlocked { at: Cell::new(3, 0) })
        );
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, affected_all),
            PlanStatus::NeedsReplan(ReplanReason::StepBlocked { at: Cell::new(3, 0) })
        );

        // Generation reset resets revision back to 1; WorldGenerationMismatch must still reject the stale path.
        grid.reset_for_generation(2);
        for policy in [any, blocked_all, affected_all] {
            assert_eq!(
                check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, policy),
                PlanStatus::NeedsReplan(ReplanReason::WorldGenerationMismatch { expected: 2, found: 1 })
            );
        }
    }

    #[test]
    fn validate_path_catches_diagonal_corner_cut_blocker() {
        let mut grid = NavGrid::open(GridSize::new(3, 3).unwrap());
        let mut scratch = PathScratch::new();
        let req = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(2, 2)))
            .with_topology(Topology::EightWayNoCornerCut);
        let PathOutcome::Found(path) = find_path(&grid, &req, &mut scratch).unwrap() else {
            panic!("expected diagonal path");
        };
        assert_eq!(path.steps, vec![Cell::new(1, 1), Cell::new(2, 2)]);

        block_cell(&mut grid, Cell::new(1, 0));
        let blocked_all = InvalidationPolicy::BlockedOnly { lookahead: 0 };
        assert_eq!(
            check_plan(&grid, Cell::new(0, 0), &req, Some(&path), 0, blocked_all),
            PlanStatus::NeedsReplan(ReplanReason::StepBlocked { at: Cell::new(1, 1) })
        );
        assert_eq!(check_plan(&grid, Cell::new(1, 1), &req, Some(&path), 1, blocked_all), PlanStatus::Valid);
    }

    #[test]
    fn replan_if_needed_replans_around_new_obstacle() {
        let mut grid = NavGrid::open(GridSize::new(5, 3).unwrap());
        let mut scratch = PathScratch::new();
        let req = PathRequest::single(Cell::new(0, 1), GoalRegion::cell(Cell::new(4, 1)));
        let PathOutcome::Found(initial) = find_path(&grid, &req, &mut scratch).unwrap() else {
            panic!("expected initial corridor path");
        };
        assert_eq!(initial.steps, vec![Cell::new(1, 1), Cell::new(2, 1), Cell::new(3, 1), Cell::new(4, 1)]);

        let blocked_all = InvalidationPolicy::BlockedOnly { lookahead: 0 };

        // Agent already stepped onto (1, 1); existing path is still valid.
        let (valid_status, valid_outcome) =
            replan_if_needed(&grid, Cell::new(1, 1), &req, Some(&initial), 1, 0, None, blocked_all, &mut scratch)
                .unwrap();
        assert_eq!(valid_status, PlanStatus::Valid);
        assert!(valid_outcome.is_none());

        // Block (2, 1) ahead of the agent and verify automatic replanning from current = (1, 1).
        block_cell(&mut grid, Cell::new(2, 1));
        let (replan_status, replan_outcome) =
            replan_if_needed(&grid, Cell::new(1, 1), &req, Some(&initial), 1, 0, None, blocked_all, &mut scratch)
                .unwrap();
        assert_eq!(replan_status, PlanStatus::NeedsReplan(ReplanReason::StepBlocked { at: Cell::new(2, 1) }));
        let Some(PathOutcome::Found(replanned)) = replan_outcome else {
            panic!("expected replanned detour path");
        };
        assert_eq!(replanned.epoch, grid.epoch());
        assert_eq!(replanned.total_cost, 5);
        assert_eq!(
            replanned.steps,
            vec![Cell::new(1, 0), Cell::new(2, 0), Cell::new(3, 0), Cell::new(4, 0), Cell::new(4, 1)]
        );
        assert_eq!(
            check_plan(&grid, Cell::new(1, 1), &req, Some(&replanned), 0, InvalidationPolicy::AnyGridChange),
            PlanStatus::Valid
        );
    }

    #[test]
    fn input_validation_rejects_invalid_requests() {
        let grid = NavGrid::open(GridSize::new(4, 4).unwrap());
        let mut scratch = PathScratch::new();
        let any = InvalidationPolicy::AnyGridChange;

        let empty_goals = PathRequest::multi(Cell::new(0, 0), Vec::new());
        assert_eq!(find_path(&grid, &empty_goals, &mut scratch), Err(NavError::EmptyGoals));
        assert_eq!(
            validate_path(&grid, Cell::new(0, 0), &empty_goals, None, 0, 0, None, any),
            Err(NavError::EmptyGoals)
        );

        let mut zero_agent = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(3, 3)));
        zero_agent.agent_footprint = AgentFootprint { width: 0, height: 1 };
        assert_eq!(
            find_path(&grid, &zero_agent, &mut scratch),
            Err(NavError::InvalidAgentFootprint { width: 0, height: 1 })
        );

        let oob_start = PathRequest::single(Cell::new(-1, 0), GoalRegion::cell(Cell::new(3, 3)));
        assert_eq!(
            find_path(&grid, &oob_start, &mut scratch),
            Err(NavError::CellOutOfBounds { cell: Cell::new(-1, 0), size: grid.size() })
        );

        let oob_goal = PathRequest::single(
            Cell::new(0, 0),
            GoalRegion::zone(Footprint { origin: Cell::new(3, 3), width: 2, height: 1 }),
        );
        assert!(matches!(find_path(&grid, &oob_goal, &mut scratch), Err(NavError::FootprintOutOfBounds { .. })));

        let zero_budget = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(3, 3)))
            .with_max_expansions(Some(0));
        assert_eq!(find_path(&grid, &zero_budget, &mut scratch), Err(NavError::ZeroExpansionBudget));
        assert_eq!(
            validate_path(&grid, Cell::new(0, 0), &zero_budget, None, 0, 0, None, any),
            Err(NavError::ZeroExpansionBudget)
        );
    }
}
