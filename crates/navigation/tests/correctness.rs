//! Independent black-box and reference-oracle correctness tests for `simivo-navigation`.
//!
//! Uses only the public API re-exported by `simivo_navigation`.

#![forbid(unsafe_code)]

use std::collections::{BTreeMap, BTreeSet};

use simivo_navigation::{
    AgentFootprint, AvoidanceAgent, AvoidanceConfig, AvoidanceResult, Cell, CellCost, FlowField, FlowFieldCache,
    FlowSample, FlowSpec, FlowStatus, Footprint, GoalRegion, GridCrowdConfig, GridSize, GridStepAction, GridStepAgent,
    GridStepDecision, GroupAgentOrigin, GroupSlotAssignment, InvalidationPolicy, LocalAvoidance, MAX_CELL_COST,
    MAX_NAV_CELLS, NAVIGATION_API_VERSION, NavEpoch, NavError, NavGrid, NavPath, NavRevision, ObstacleDelta,
    ObstacleOp, PathFailure, PathOutcome, PathRequest, PathScratch, PlanStatus, Point, ReachMetric, ReplanReason,
    StartPolicy, TieBreak, Topology, assign_group_slots, find_path, replan_if_needed, resolve_grid_crowd,
    validate_path,
};

// ============================================================================
// Pure-integer deterministic helpers (zero floats, zero hash randomization)
// ============================================================================

struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    const fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn range_u32(&mut self, upper: u32) -> u32 {
        (self.next_u64() % u64::from(upper)) as u32
    }

    fn shuffle<T>(&mut self, slice: &mut [T]) {
        for i in (1..slice.len()).rev() {
            let j = (self.next_u64() as usize) % (i + 1);
            slice.swap(i, j);
        }
    }
}

struct Fnv1a64 {
    hash: u64,
}

impl Fnv1a64 {
    const fn new() -> Self {
        Self { hash: 0xcbf2_9ce4_8422_2325 }
    }

    fn write_u64(&mut self, word: u64) {
        self.hash = (self.hash ^ word).wrapping_mul(0x0100_0000_01b3);
    }

    fn write_i32(&mut self, val: i32) {
        self.write_u64(u64::from(val as u32));
    }

    fn write_cell(&mut self, cell: Cell) {
        self.write_i32(cell.x);
        self.write_i32(cell.y);
    }

    fn write_point(&mut self, point: Point) {
        self.write_i32(point.x);
        self.write_i32(point.y);
    }

    const fn finish(&self) -> u64 {
        self.hash
    }
}

// ============================================================================
// Naive zero-optimization reverse Dijkstra reference oracle
// ============================================================================

struct ReferenceEdge {
    from: usize,
    to: usize,
    cost: u64,
    dir_rank: u8,
}

struct ReferenceOracle {
    size: GridSize,
    passable: Vec<bool>,
    is_goal: Vec<bool>,
    dist: Vec<u64>,
    next: Vec<Option<Cell>>,
    has_any_goal: bool,
}

impl ReferenceOracle {
    /// Naive O(V^2 + V*E) reverse Dijkstra that derives footprint passability,
    /// corner-cutting constraints, and step weights purely from `grid.cell_cost`
    /// and directly enumerates all valid directed edges.
    fn build(
        grid: &NavGrid,
        goals: &[GoalRegion],
        topology: Topology,
        agent: AgentFootprint,
        tie_break: TieBreak,
    ) -> Self {
        let size = grid.size();
        let count = size.cell_count();

        let mut enter_cost = vec![None; count];
        for (idx, slot) in enter_cost.iter_mut().enumerate() {
            let anchor = size.cell_of(idx).expect("valid index");
            *slot = naive_footprint_enter_cost(grid, anchor, agent);
        }

        let passable: Vec<bool> = enter_cost.iter().map(Option::is_some).collect();
        let mut is_goal = vec![false; count];
        let mut has_any_goal = false;
        for (idx, &can_stand) in passable.iter().enumerate() {
            if can_stand {
                let anchor = size.cell_of(idx).expect("valid index");
                if goals.iter().any(|goal| goal.satisfied_by(anchor, agent)) {
                    is_goal[idx] = true;
                    has_any_goal = true;
                }
            }
        }

        // Explicitly enumerate every valid directed step u -> v.
        let directions = tie_break.directions(topology);
        let mut edges = Vec::new();
        for (u_idx, &u_ok) in passable.iter().enumerate() {
            if !u_ok {
                continue;
            }
            let u = size.cell_of(u_idx).expect("valid u");
            for (rank, &(dx, dy)) in directions.iter().enumerate() {
                let v = Cell::new(u.x + dx, u.y + dy);
                let Some(v_idx) = size.index_of(v) else {
                    continue;
                };
                let Some(v_cost) = enter_cost[v_idx] else {
                    continue;
                };
                if topology == Topology::EightWayNoCornerCut && dx != 0 && dy != 0 {
                    let mid_x = Cell::new(u.x + dx, u.y);
                    let mid_y = Cell::new(u.x, u.y + dy);
                    let mid_x_ok = size.index_of(mid_x).is_some_and(|i| passable[i]);
                    let mid_y_ok = size.index_of(mid_y).is_some_and(|i| passable[i]);
                    if !mid_x_ok || !mid_y_ok {
                        continue;
                    }
                }
                edges.push(ReferenceEdge {
                    from: u_idx,
                    to: v_idx,
                    cost: topology.step_cost(dx, dy, v_cost),
                    dir_rank: rank as u8,
                });
            }
        }

        let mut dist = vec![u64::MAX; count];
        let mut hops = vec![u32::MAX; count];
        let mut next_rank = vec![u8::MAX; count];
        let mut next = vec![None; count];
        let mut settled = vec![false; count];

        for (idx, &goal_cell) in is_goal.iter().enumerate() {
            if goal_cell {
                dist[idx] = 0;
                hops[idx] = 0;
            }
        }

        // Brute-force minimum selection without a priority queue.
        loop {
            let mut best: Option<(u64, u32, usize)> = None;
            for idx in 0..count {
                if !settled[idx] && dist[idx] < u64::MAX {
                    let key = (dist[idx], hops[idx], idx);
                    if best.is_none_or(|cur| key < cur) {
                        best = Some(key);
                    }
                }
            }
            let Some((v_dist, v_hops, v_idx)) = best else {
                break;
            };
            settled[v_idx] = true;
            let v_cell = size.cell_of(v_idx).expect("valid v");

            for edge in &edges {
                if edge.to != v_idx {
                    continue;
                }
                let u_idx = edge.from;
                let cand = (v_dist + edge.cost, v_hops + 1, edge.dir_rank);
                let current = (dist[u_idx], hops[u_idx], next_rank[u_idx]);
                if cand < current {
                    dist[u_idx] = cand.0;
                    hops[u_idx] = cand.1;
                    next_rank[u_idx] = cand.2;
                    next[u_idx] = Some(v_cell);
                }
            }
        }

        Self { size, passable, is_goal, dist, next, has_any_goal }
    }

    fn sample(&self, cell: Cell) -> FlowSample {
        let idx = self.size.index_of(cell).expect("in-bounds cell");
        if self.is_goal[idx] {
            FlowSample::AtGoal
        } else if let Some(next_cell) = self.next[idx] {
            FlowSample::Move { next: next_cell, remaining_cost: self.dist[idx] }
        } else {
            FlowSample::Unreachable
        }
    }

    fn trace(&self, start: Cell) -> OracleRoute {
        let idx = self.size.index_of(start).expect("in-bounds start");
        if !self.passable[idx] {
            return OracleRoute::StartBlocked;
        }
        if !self.has_any_goal {
            return OracleRoute::GoalBlocked;
        }
        if self.is_goal[idx] {
            return OracleRoute::AlreadyAtGoal;
        }
        if self.dist[idx] == u64::MAX {
            return OracleRoute::Disconnected;
        }
        let mut steps = Vec::new();
        let mut cur = start;
        let limit = self.size.cell_count();
        while !self.is_goal[self.size.index_of(cur).expect("in-bounds")] {
            let nxt = self.next[self.size.index_of(cur).expect("in-bounds")].expect("reachable step");
            steps.push(nxt);
            cur = nxt;
            assert!(steps.len() <= limit, "oracle trace cycled");
        }
        OracleRoute::Found { steps, total_cost: self.dist[idx] }
    }
}

#[derive(Debug, PartialEq, Eq)]
enum OracleRoute {
    AlreadyAtGoal,
    Found { steps: Vec<Cell>, total_cost: u64 },
    StartBlocked,
    GoalBlocked,
    Disconnected,
}

fn naive_footprint_enter_cost(grid: &NavGrid, anchor: Cell, agent: AgentFootprint) -> Option<u32> {
    if !grid.size().contains_footprint(agent.at(anchor)) {
        return None;
    }
    let mut max_cost = 0_u32;
    for dy in 0..i32::from(agent.height) {
        for dx in 0..i32::from(agent.width) {
            let cell = Cell::new(anchor.x + dx, anchor.y + dy);
            let cost = grid.cell_cost(cell).ok()?;
            let weight = cost.weight()?;
            max_cost = max_cost.max(weight);
        }
    }
    Some(max_cost)
}

fn assert_path_geometry_and_cost(
    grid: &NavGrid,
    start: Cell,
    goals: &[GoalRegion],
    path: &NavPath,
    allow_blocked_start: bool,
) {
    assert!(!path.steps.is_empty(), "Found path must contain at least one step");
    if !allow_blocked_start {
        assert!(grid.can_stand(start, path.agent_footprint), "start must be passable");
    }
    let mut prev = start;
    let mut cost_sum = 0_u64;
    for &step in &path.steps {
        let dx = step.x - prev.x;
        let dy = step.y - prev.y;
        match path.topology {
            Topology::FourWay => {
                assert_eq!(dx.abs() + dy.abs(), 1, "invalid 4-way step from {prev:?} to {step:?}");
            }
            Topology::EightWayNoCornerCut => {
                assert!(dx.abs() <= 1 && dy.abs() <= 1 && (dx != 0 || dy != 0), "invalid 8-way step");
                if dx != 0 && dy != 0 {
                    let mid_x = Cell::new(prev.x + dx, prev.y);
                    let mid_y = Cell::new(prev.x, prev.y + dy);
                    assert!(
                        naive_footprint_enter_cost(grid, mid_x, path.agent_footprint).is_some()
                            && naive_footprint_enter_cost(grid, mid_y, path.agent_footprint).is_some(),
                        "corner cut detected from {prev:?} to {step:?}"
                    );
                }
            }
        }
        let enter = naive_footprint_enter_cost(grid, step, path.agent_footprint)
            .expect("every step on a valid path must be passable");
        cost_sum += path.topology.step_cost(dx, dy, enter);
        prev = step;
    }
    assert_eq!(cost_sum, path.total_cost, "path total_cost must equal sum of step costs");
    let end = *path.steps.last().expect("non-empty steps");
    assert!(
        goals.iter().any(|goal| goal.satisfied_by(end, path.agent_footprint)),
        "path end {end:?} does not satisfy any goal region"
    );
}

fn make_random_weighted_grid(width: u32, height: u32, seed: u64, wall_percent: u32) -> NavGrid {
    let size = GridSize::new(width, height).expect("valid size");
    let mut rng = SplitMix64::new(seed);
    let mut costs = Vec::with_capacity(size.cell_count());
    for _ in 0..size.cell_count() {
        let roll = rng.range_u32(100);
        if roll < wall_percent {
            costs.push(CellCost::BLOCKED);
        } else {
            let weight = 1 + rng.range_u32(7);
            costs.push(CellCost::passable(weight).expect("weight in 1..=7"));
        }
    }
    NavGrid::from_base_costs(size, costs, 1).expect("matching length")
}

fn make_rooms_and_exits_grid() -> (NavGrid, Vec<GoalRegion>) {
    let size = GridSize::new(16, 10).expect("valid size");
    let mut rng = SplitMix64::new(0xA11C_E001);
    let mut costs = vec![CellCost::UNIT; size.cell_count()];
    for y in 0..10_i32 {
        for x in 0..16_i32 {
            let idx = size.index_of(Cell::new(x, y)).expect("valid");
            let weight = 1 + rng.range_u32(7);
            costs[idx] = CellCost::passable(weight).expect("1..=7");
        }
    }
    // Vertical divider wall at x = 7 with a 2-cell doorway at y = 4..=5.
    for y in 0..10_i32 {
        if !(4..=5).contains(&y) {
            let idx = size.index_of(Cell::new(7, y)).expect("valid");
            costs[idx] = CellCost::BLOCKED;
        }
    }
    // Horizontal divider wall at y = 5 on the left half with a 1-cell doorway at x = 3.
    for x in 0..7_i32 {
        if x != 3 {
            let idx = size.index_of(Cell::new(x, 5)).expect("valid");
            costs[idx] = CellCost::BLOCKED;
        }
    }
    // Sealed 2x2 pocket in the top-right corner (x = 14..=15, y = 0..=1) walled off.
    for x in 13..=15_i32 {
        let idx = size.index_of(Cell::new(x, 2)).expect("valid");
        costs[idx] = CellCost::BLOCKED;
    }
    for y in 0..=2_i32 {
        let idx = size.index_of(Cell::new(13, y)).expect("valid");
        costs[idx] = CellCost::BLOCKED;
    }

    let grid = NavGrid::from_base_costs(size, costs, 1).expect("valid grid");
    let exit_west = GoalRegion::zone(Footprint::new(Cell::new(0, 0), 2, 2).expect("2x2"));
    let exit_east = GoalRegion::zone(Footprint::new(Cell::new(13, 7), 3, 2).expect("3x2"));
    (grid, vec![exit_west, exit_east])
}

fn make_tie_heavy_symmetric_grid() -> (NavGrid, Vec<GoalRegion>) {
    let size = GridSize::new(11, 11).expect("valid size");
    let mut costs = vec![CellCost::UNIT; size.cell_count()];
    // Symmetric central pillars to create abundant equal-(cost, hops) ties.
    for cell in [Cell::new(5, 3), Cell::new(5, 7), Cell::new(3, 5), Cell::new(7, 5)] {
        let idx = size.index_of(cell).expect("valid");
        costs[idx] = CellCost::BLOCKED;
    }
    let grid = NavGrid::from_base_costs(size, costs, 1).expect("valid");
    let goals = vec![GoalRegion::cell(Cell::new(5, 5)), GoalRegion::cell(Cell::new(1, 9))];
    (grid, goals)
}

fn make_diagonal_checker_weighted_grid() -> (NavGrid, Vec<GoalRegion>) {
    let size = GridSize::new(12, 10).expect("valid size");
    let mut rng = SplitMix64::new(0xD1A6_04A1);
    let mut costs = vec![CellCost::UNIT; size.cell_count()];
    for y in 0..10_i32 {
        for x in 0..12_i32 {
            let idx = size.index_of(Cell::new(x, y)).expect("valid");
            let weight = 1 + rng.range_u32(7);
            costs[idx] = CellCost::passable(weight).expect("1..=7");
        }
    }
    // Partial diagonal barrier and pillars to stress EightWayNoCornerCut.
    for cell in [
        Cell::new(3, 2),
        Cell::new(4, 3),
        Cell::new(5, 4),
        Cell::new(6, 5),
        Cell::new(8, 2),
        Cell::new(8, 6),
        Cell::new(9, 7),
    ] {
        let idx = size.index_of(cell).expect("valid");
        costs[idx] = CellCost::BLOCKED;
    }
    let grid = NavGrid::from_base_costs(size, costs, 1).expect("valid");
    let goals = vec![GoalRegion::euclidean(Footprint::square(Cell::new(10, 4), 2).expect("2x2"), 1)];
    (grid, goals)
}

// ============================================================================
// 1. Three-way cross-validation oracle (find_path == FlowField == naive Dijkstra)
// ============================================================================

#[test]
fn oracle_cross_validates_find_path_and_flow_field_across_all_modes() {
    assert_eq!(NAVIGATION_API_VERSION, 1);

    // Prepare 4 deterministic grids covering weighted random terrain (1..=7),
    // multi-room multi-exit floorplan, uniform symmetric ties, and diagonal corners.
    let mut random_grid = make_random_weighted_grid(12, 10, 0x5EED_0001, 20);
    // Guarantee at least two passable 2x2 goal anchors in the random grid.
    for origin in [Cell::new(1, 1), Cell::new(9, 7)] {
        for cell in Footprint::square(origin, 2).expect("2x2").cells() {
            random_grid.set_base_cost(cell, CellCost::passable(2).expect("2")).expect("in bounds");
        }
    }
    let random_goals = vec![
        GoalRegion::cell(Cell::new(1, 1)),
        GoalRegion::zone(Footprint::square(Cell::new(9, 7), 2).expect("2x2")),
    ];

    let (rooms_grid, rooms_goals) = make_rooms_and_exits_grid();
    let (tie_grid, tie_goals) = make_tie_heavy_symmetric_grid();
    let (diag_grid, diag_goals) = make_diagonal_checker_weighted_grid();

    let scenarios = [
        ("random_weighted", random_grid, random_goals),
        ("rooms_multi_exit", rooms_grid, rooms_goals),
        ("tie_heavy_symmetric", tie_grid, tie_goals),
        ("diagonal_checker", diag_grid, diag_goals),
    ];

    let topologies = [Topology::FourWay, Topology::EightWayNoCornerCut];
    let agents = [AgentFootprint::UNIT, AgentFootprint::square(2).expect("2x2")];
    let tie_breaks = [TieBreak::RowMajor, TieBreak::CardinalClockwise];

    // Single reusable scratch buffer across all grids and configurations.
    let mut scratch = PathScratch::new();
    let mut batch_samples = Vec::new();
    let mut total_checked_paths = 0_usize;
    let mut tie_break_divergences_four_way = 0_usize;
    let mut tie_break_divergences_eight_way = 0_usize;

    for (name, grid, goals) in &scenarios {
        let size = grid.size();
        let all_cells: Vec<Cell> = (0..size.cell_count()).map(|i| size.cell_of(i).expect("valid")).collect();

        for &topology in &topologies {
            for &agent in &agents {
                let mut paths_by_tie_break: [Vec<Option<Vec<Cell>>>; 2] = [Vec::new(), Vec::new()];

                for (tb_idx, &tie_break) in tie_breaks.iter().enumerate() {
                    let oracle = ReferenceOracle::build(grid, goals, topology, agent, tie_break);
                    let spec = FlowSpec::multi(goals.clone())
                        .with_topology(topology)
                        .with_agent(agent)
                        .with_tie_break(tie_break);
                    let flow = FlowField::build(grid, &spec).expect("valid flow spec");
                    assert_eq!(flow.status(grid), FlowStatus::Fresh);

                    flow.sample_batch(&all_cells, &mut batch_samples).expect("valid batch");
                    assert_eq!(batch_samples.len(), all_cells.len());

                    for (cell_idx, &cell) in all_cells.iter().enumerate() {
                        let expected_sample = oracle.sample(cell);
                        assert_eq!(
                            batch_samples[cell_idx], expected_sample,
                            "sample_batch mismatch on {name} {topology:?} {agent:?} {tie_break:?} at {cell:?}"
                        );
                        assert_eq!(
                            flow.sample(cell).expect("valid cell"),
                            expected_sample,
                            "sample mismatch on {name} at {cell:?}"
                        );

                        let req = PathRequest::multi(cell, goals.clone())
                            .with_topology(topology)
                            .with_agent(agent)
                            .with_tie_break(tie_break);
                        let found_outcome = find_path(grid, &req, &mut scratch).expect("valid query");
                        let traced_outcome = flow.trace_path(cell, size.cell_count()).expect("valid trace");

                        match oracle.trace(cell) {
                            OracleRoute::AlreadyAtGoal => {
                                assert_eq!(
                                    found_outcome,
                                    PathOutcome::AlreadyAtGoal { epoch: grid.epoch() },
                                    "find_path AlreadyAtGoal mismatch on {name} at {cell:?}"
                                );
                                assert_eq!(
                                    traced_outcome,
                                    PathOutcome::AlreadyAtGoal { epoch: grid.epoch() },
                                    "trace_path AlreadyAtGoal mismatch on {name} at {cell:?}"
                                );
                                paths_by_tie_break[tb_idx].push(None);
                            }
                            OracleRoute::Found { steps, total_cost } => {
                                let PathOutcome::Found(fp) = found_outcome else {
                                    panic!(
                                        "expected Found from find_path on {name} at {cell:?}, got {found_outcome:?}"
                                    );
                                };
                                let PathOutcome::Found(tp) = traced_outcome else {
                                    panic!(
                                        "expected Found from trace_path on {name} at {cell:?}, got {traced_outcome:?}"
                                    );
                                };
                                assert_eq!(fp.epoch, grid.epoch());
                                assert_eq!(tp.epoch, grid.epoch());
                                assert_eq!(fp.topology, topology);
                                assert_eq!(tp.topology, topology);
                                assert_eq!(fp.agent_footprint, agent);
                                assert_eq!(tp.agent_footprint, agent);
                                assert_eq!(
                                    fp.total_cost, total_cost,
                                    "find_path cost mismatch on {name} {topology:?} {tie_break:?} at {cell:?}"
                                );
                                assert_eq!(
                                    tp.total_cost, total_cost,
                                    "trace_path cost mismatch on {name} {topology:?} {tie_break:?} at {cell:?}"
                                );
                                assert_eq!(fp.steps.len(), steps.len());
                                assert_eq!(tp.steps.len(), steps.len());
                                assert_eq!(
                                    fp.steps, steps,
                                    "find_path steps mismatch on {name} {topology:?} {tie_break:?} at {cell:?}"
                                );
                                assert_eq!(
                                    tp.steps, steps,
                                    "trace_path steps mismatch on {name} {topology:?} {tie_break:?} at {cell:?}"
                                );
                                assert_path_geometry_and_cost(grid, cell, goals, &fp, false);
                                total_checked_paths += 1;
                                paths_by_tie_break[tb_idx].push(Some(fp.steps));
                            }
                            OracleRoute::StartBlocked => {
                                assert_eq!(
                                    found_outcome,
                                    PathOutcome::Unreachable { reason: PathFailure::StartBlocked, epoch: grid.epoch() },
                                    "find_path StartBlocked mismatch on {name} at {cell:?}"
                                );
                                assert!(
                                    matches!(
                                        traced_outcome,
                                        PathOutcome::Unreachable { epoch, .. } if epoch == grid.epoch()
                                    ),
                                    "trace_path should report Unreachable on blocked start {cell:?}"
                                );
                                paths_by_tie_break[tb_idx].push(None);
                            }
                            OracleRoute::GoalBlocked => {
                                assert_eq!(
                                    found_outcome,
                                    PathOutcome::Unreachable { reason: PathFailure::GoalBlocked, epoch: grid.epoch() }
                                );
                                assert!(matches!(traced_outcome, PathOutcome::Unreachable { .. }));
                                paths_by_tie_break[tb_idx].push(None);
                            }
                            OracleRoute::Disconnected => {
                                assert_eq!(
                                    found_outcome,
                                    PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch: grid.epoch() },
                                    "find_path Disconnected mismatch on {name} at {cell:?}"
                                );
                                assert_eq!(
                                    traced_outcome,
                                    PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch: grid.epoch() },
                                    "trace_path Disconnected mismatch on {name} at {cell:?}"
                                );
                                paths_by_tie_break[tb_idx].push(None);
                            }
                        }
                    }
                }

                for (rm, cw) in paths_by_tie_break[0].iter().zip(paths_by_tie_break[1].iter()) {
                    if rm != cw {
                        match topology {
                            Topology::FourWay => tie_break_divergences_four_way += 1,
                            Topology::EightWayNoCornerCut => tie_break_divergences_eight_way += 1,
                        }
                    }
                }
            }
        }
    }

    assert!(total_checked_paths > 1000, "oracle must verify a substantial set of non-trivial paths");
    assert!(tie_break_divergences_four_way > 0, "4-way tie-break policies must actually diverge on ties");
    assert!(tie_break_divergences_eight_way > 0, "8-way tie-break policies must actually diverge on ties");
}

// ============================================================================
// 2. No corner cutting (normal + AllowBlockedStart) & 3x3 footprint reach
// ============================================================================

#[test]
fn no_corner_cutting_for_normal_and_blocked_starts() {
    let mut scratch = PathScratch::new();

    // 2a. Full diagonal barrier prevents crossing under EightWayNoCornerCut.
    let mut diag_wall = NavGrid::open(GridSize::new(6, 6).expect("6x6"));
    for i in 0..6_i32 {
        diag_wall.set_base_cost(Cell::new(5 - i, i), CellCost::BLOCKED).expect("in bounds");
    }
    let req = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(5, 5)))
        .with_topology(Topology::EightWayNoCornerCut);
    assert_eq!(
        find_path(&diag_wall, &req, &mut scratch).expect("valid query"),
        PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch: diag_wall.epoch() }
    );
    assert_eq!(
        diag_wall
            .is_reachable(
                Cell::new(0, 0),
                &[GoalRegion::cell(Cell::new(5, 5))],
                Topology::EightWayNoCornerCut,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable,
            )
            .expect("valid"),
        Err(PathFailure::Disconnected)
    );

    // 2b. Single obstacle next to diagonal step forbids cutting past it (1x1 and 2x2).
    let mut corner = NavGrid::open(GridSize::new(7, 7).expect("7x7"));
    corner.set_base_cost(Cell::new(2, 1), CellCost::BLOCKED).expect("in bounds");
    let goal = GoalRegion::cell(Cell::new(2, 2));
    let req_1x1 = PathRequest::single(Cell::new(1, 1), goal).with_topology(Topology::EightWayNoCornerCut);
    let PathOutcome::Found(path_1x1) = find_path(&corner, &req_1x1, &mut scratch).expect("valid") else {
        panic!("1x1 detour around single obstacle must succeed");
    };
    assert_eq!(path_1x1.steps, [Cell::new(1, 2), Cell::new(2, 2)]);
    assert_eq!(path_1x1.total_cost, 20);
    assert_path_geometry_and_cost(&corner, Cell::new(1, 1), &[goal], &path_1x1, false);

    // 2x2 agent from (1, 1) to (2, 2) with (3, 1) blocked: intermediate (2, 1) hits (3, 1).
    let mut corner_2x2 = NavGrid::open(GridSize::new(7, 7).expect("7x7"));
    corner_2x2.set_base_cost(Cell::new(3, 1), CellCost::BLOCKED).expect("in bounds");
    let req_2x2 = PathRequest::single(Cell::new(1, 1), goal)
        .with_topology(Topology::EightWayNoCornerCut)
        .with_agent(AgentFootprint::square(2).expect("2x2"));
    let PathOutcome::Found(path_2x2) = find_path(&corner_2x2, &req_2x2, &mut scratch).expect("valid") else {
        panic!("2x2 detour around corner obstacle must succeed");
    };
    assert_eq!(path_2x2.steps, [Cell::new(1, 2), Cell::new(2, 2)]);
    assert_eq!(path_2x2.total_cost, 20);
    assert_path_geometry_and_cost(&corner_2x2, Cell::new(1, 1), &[goal], &path_2x2, false);

    // 2c. AllowBlockedStart surrounded on all 4 cardinal sides cannot slip out diagonally.
    let mut boxed_start = NavGrid::open(GridSize::new(5, 5).expect("5x5"));
    for cell in [Cell::new(2, 2), Cell::new(2, 1), Cell::new(3, 2), Cell::new(2, 3), Cell::new(1, 2)] {
        boxed_start.set_base_cost(cell, CellCost::BLOCKED).expect("in bounds");
    }
    let req_boxed = PathRequest::single(Cell::new(2, 2), GoalRegion::cell(Cell::new(1, 1)))
        .with_topology(Topology::EightWayNoCornerCut)
        .with_start_policy(StartPolicy::AllowBlockedStart);
    assert_eq!(
        find_path(&boxed_start, &req_boxed, &mut scratch).expect("valid"),
        PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch: boxed_start.epoch() }
    );

    // 2d. AllowBlockedStart with one orthogonal intermediate blocked cannot cut that corner.
    let mut half_blocked = NavGrid::open(GridSize::new(6, 6).expect("6x6"));
    half_blocked.set_base_cost(Cell::new(2, 2), CellCost::BLOCKED).expect("in bounds");
    half_blocked.set_base_cost(Cell::new(3, 2), CellCost::BLOCKED).expect("in bounds");
    let escape_goal = GoalRegion::cell(Cell::new(3, 3));
    let req_escape = PathRequest::single(Cell::new(2, 2), escape_goal)
        .with_topology(Topology::EightWayNoCornerCut)
        .with_start_policy(StartPolicy::AllowBlockedStart);
    let PathOutcome::Found(escape_path) = find_path(&half_blocked, &req_escape, &mut scratch).expect("valid") else {
        panic!("AllowBlockedStart should escape orthogonally without corner cutting");
    };
    assert_eq!(escape_path.steps, [Cell::new(2, 3), Cell::new(3, 3)]);
    assert_eq!(escape_path.total_cost, 20);
    assert_path_geometry_and_cost(&half_blocked, Cell::new(2, 2), &[escape_goal], &escape_path, true);

    // 2e. AllowBlockedStart CAN step diagonally when both orthogonal intermediates are passable,
    // and returns AlreadyAtGoal if the blocked start already satisfies a goal region.
    let mut single_blocked = NavGrid::open(GridSize::new(6, 6).expect("6x6"));
    single_blocked.set_base_cost(Cell::new(2, 2), CellCost::BLOCKED).expect("in bounds");
    let PathOutcome::Found(diag_escape) = find_path(&single_blocked, &req_escape, &mut scratch).expect("valid") else {
        panic!("diagonal escape with open orthogonal intermediates should succeed");
    };
    assert_eq!(diag_escape.steps, [Cell::new(3, 3)]);
    assert_eq!(diag_escape.total_cost, 14);
    assert_path_geometry_and_cost(&single_blocked, Cell::new(2, 2), &[escape_goal], &diag_escape, true);

    let near_goal = GoalRegion::euclidean(Footprint::single(Cell::new(3, 2)), 1);
    let req_already = PathRequest::single(Cell::new(2, 2), near_goal)
        .with_topology(Topology::EightWayNoCornerCut)
        .with_start_policy(StartPolicy::AllowBlockedStart);
    assert_eq!(
        find_path(&single_blocked, &req_already, &mut scratch).expect("valid"),
        PathOutcome::AlreadyAtGoal { epoch: single_blocked.epoch() }
    );

    // 2f. 2x2 agent with AllowBlockedStart still forbids cutting corners.
    let mut big_blocked = NavGrid::open(GridSize::new(8, 8).expect("8x8"));
    big_blocked.set_base_cost(Cell::new(2, 2), CellCost::BLOCKED).expect("in bounds");
    big_blocked.set_base_cost(Cell::new(4, 2), CellCost::BLOCKED).expect("in bounds");
    let req_big_escape = PathRequest::single(Cell::new(2, 2), escape_goal)
        .with_topology(Topology::EightWayNoCornerCut)
        .with_agent(AgentFootprint::square(2).expect("2x2"))
        .with_start_policy(StartPolicy::AllowBlockedStart);
    let PathOutcome::Found(big_escape) = find_path(&big_blocked, &req_big_escape, &mut scratch).expect("valid") else {
        panic!("2x2 AllowBlockedStart should escape orthogonally");
    };
    assert_eq!(big_escape.steps, [Cell::new(2, 3), Cell::new(3, 3)]);
    assert_eq!(big_escape.total_cost, 20);
    assert_path_geometry_and_cost(&big_blocked, Cell::new(2, 2), &[escape_goal], &big_escape, true);
}

#[test]
fn multi_size_footprint_and_three_by_three_goal_reach_metrics() {
    let mut scratch = PathScratch::new();
    let target = Footprint::square(Cell::new(6, 6), 3).expect("3x3 target");

    // Solid 3x3 structure occupying [6..=8, 6..=8] on a 15x15 grid.
    let mut solid_grid = NavGrid::open(GridSize::new(15, 15).expect("15x15"));
    solid_grid
        .apply_deltas(&[ObstacleDelta { footprint: target, op: ObstacleOp::AddBlocker }])
        .expect("apply solid building");

    let euclid_r1 = GoalRegion::euclidean(target, 1);
    let euclid_r2 = GoalRegion::euclidean(target, 2);

    // 1x1 agent approaching diagonally from (2, 2) under 8-way:
    // - radius 2 stops at (5, 5) where axis gap = (1, 1), dx^2 + dy^2 = 2 <= 4 (cost 3*14 = 42).
    // - radius 1 cannot stop at (5, 5) (2 > 1); needs one more orthogonal step (cost 42 + 10 = 52).
    let req_r2_1x1 = PathRequest::single(Cell::new(2, 2), euclid_r2).with_topology(Topology::EightWayNoCornerCut);
    let PathOutcome::Found(path_r2_1x1) = find_path(&solid_grid, &req_r2_1x1, &mut scratch).expect("valid") else {
        panic!("1x1 euclidean r2 must find path");
    };
    assert_eq!(path_r2_1x1.steps, [Cell::new(3, 3), Cell::new(4, 4), Cell::new(5, 5)]);
    assert_eq!(path_r2_1x1.total_cost, 42);

    let req_r1_1x1 = PathRequest::single(Cell::new(2, 2), euclid_r1).with_topology(Topology::EightWayNoCornerCut);
    let PathOutcome::Found(path_r1_1x1) = find_path(&solid_grid, &req_r1_1x1, &mut scratch).expect("valid") else {
        panic!("1x1 euclidean r1 must find path");
    };
    assert_eq!(path_r1_1x1.total_cost, 52);
    assert_eq!(path_r1_1x1.steps.len(), 4);
    let end_r1 = *path_r1_1x1.steps.last().expect("non-empty");
    assert!(euclid_r1.satisfied_by(end_r1, AgentFootprint::UNIT));
    assert!(!target.contains(end_r1));

    // Boundary check at (4, 5): gap = (2, 1) -> dist_sq = 5 > 4 -> NOT arrived for radius 2.
    let req_boundary = PathRequest::single(Cell::new(4, 5), euclid_r2);
    let PathOutcome::Found(boundary_path) = find_path(&solid_grid, &req_boundary, &mut scratch).expect("valid") else {
        panic!("(4, 5) must take 1 step to satisfy euclidean radius 2");
    };
    assert_eq!(boundary_path.steps.len(), 1);
    assert_eq!(boundary_path.total_cost, 1);

    // 2x2 agent approaching diagonally from (1, 1) under 8-way:
    // At anchor (4, 4) covering [4..=5, 4..=5], gap to [6..=8, 6..=8] is (1, 1), dist_sq = 2.
    let agent_2x2 = AgentFootprint::square(2).expect("2x2");
    let req_r2_2x2 = PathRequest::single(Cell::new(1, 1), euclid_r2)
        .with_topology(Topology::EightWayNoCornerCut)
        .with_agent(agent_2x2);
    let PathOutcome::Found(path_r2_2x2) = find_path(&solid_grid, &req_r2_2x2, &mut scratch).expect("valid") else {
        panic!("2x2 euclidean r2 must find path");
    };
    assert_eq!(path_r2_2x2.steps, [Cell::new(2, 2), Cell::new(3, 3), Cell::new(4, 4)]);
    assert_eq!(path_r2_2x2.total_cost, 42);

    let req_r1_2x2 = PathRequest::single(Cell::new(1, 1), euclid_r1)
        .with_topology(Topology::EightWayNoCornerCut)
        .with_agent(agent_2x2);
    let PathOutcome::Found(path_r1_2x2) = find_path(&solid_grid, &req_r1_2x2, &mut scratch).expect("valid") else {
        panic!("2x2 euclidean r1 must find path");
    };
    assert_eq!(path_r1_2x2.total_cost, 52);
    assert_eq!(path_r1_2x2.steps.len(), 4);
    assert_path_geometry_and_cost(&solid_grid, Cell::new(1, 1), &[euclid_r1], &path_r1_2x2, false);

    // Cross-check FlowField matches find_path on 3x3 Euclidean r1/r2 for 2x2 agents.
    for (goal, expected_path) in [(euclid_r1, &path_r1_2x2), (euclid_r2, &path_r2_2x2)] {
        let spec = FlowSpec::single(goal).with_topology(Topology::EightWayNoCornerCut).with_agent(agent_2x2);
        let flow = FlowField::build(&solid_grid, &spec).expect("valid flow");
        let PathOutcome::Found(traced) = flow.trace_path(Cell::new(1, 1), 64).expect("trace") else {
            panic!("flow trace should find 2x2 path");
        };
        assert_eq!(traced.total_cost, expected_path.total_cost);
        assert_eq!(traced.steps, expected_path.steps);
    }

    // Passable 3x3 region: compare InsideFootprint vs Exact.
    let mut open_grid = NavGrid::open(GridSize::new(15, 15).expect("15x15"));
    let inside_goal = GoalRegion::zone(target);
    let exact_goal = GoalRegion { footprint: target, reach: ReachMetric::Exact };

    let PathOutcome::Found(inside_1x1) =
        find_path(&open_grid, &PathRequest::single(Cell::new(10, 8), inside_goal), &mut scratch).expect("valid")
    else {
        panic!("InsideFootprint should stop at east edge (8, 8)");
    };
    assert_eq!(inside_1x1.steps, [Cell::new(9, 8), Cell::new(8, 8)]);
    assert_eq!(inside_1x1.total_cost, 2);

    let PathOutcome::Found(exact_1x1) =
        find_path(&open_grid, &PathRequest::single(Cell::new(10, 8), exact_goal), &mut scratch).expect("valid")
    else {
        panic!("Exact should walk all the way to origin (6, 6)");
    };
    assert_eq!(exact_1x1.total_cost, 6);
    assert_eq!(exact_1x1.steps.last().copied(), Some(Cell::new(6, 6)));

    // 2x2 agent with InsideFootprint vs Exact from (9, 7).
    let PathOutcome::Found(inside_2x2) = find_path(
        &open_grid,
        &PathRequest::single(Cell::new(9, 7), inside_goal).with_agent(agent_2x2),
        &mut scratch,
    )
    .expect("valid") else {
        panic!("2x2 InsideFootprint should stop at anchor (8, 7)");
    };
    assert_eq!(inside_2x2.steps, [Cell::new(8, 7)]);

    let PathOutcome::Found(exact_2x2) = find_path(
        &open_grid,
        &PathRequest::single(Cell::new(9, 7), exact_goal).with_agent(agent_2x2),
        &mut scratch,
    )
    .expect("valid") else {
        panic!("2x2 Exact should walk to anchor (6, 6)");
    };
    assert_eq!(exact_2x2.total_cost, 4);
    assert_eq!(exact_2x2.steps.last().copied(), Some(Cell::new(6, 6)));

    // Blocking only target.origin (6, 6) blocks Exact, while InsideFootprint stays reachable.
    open_grid.set_base_cost(Cell::new(6, 6), CellCost::BLOCKED).expect("in bounds");
    assert_eq!(
        find_path(&open_grid, &PathRequest::single(Cell::new(10, 8), exact_goal), &mut scratch).expect("valid"),
        PathOutcome::Unreachable { reason: PathFailure::GoalBlocked, epoch: open_grid.epoch() }
    );
    let PathOutcome::Found(still_inside) =
        find_path(&open_grid, &PathRequest::single(Cell::new(10, 8), inside_goal), &mut scratch).expect("valid")
    else {
        panic!("InsideFootprint should still succeed when only origin is blocked");
    };
    assert_eq!(still_inside.steps, [Cell::new(9, 8), Cell::new(8, 8)]);
}

// ============================================================================
// 3. Dynamic obstacle deltas and replanning lifecycle
// ============================================================================

#[test]
fn dynamic_deltas_are_atomic_and_reference_counted() {
    let mut grid = make_random_weighted_grid(10, 10, 0xD317_A001, 0);
    let rev_before = grid.revision();
    let costs_before = grid.effective_costs().to_vec();

    // Mixed batch containing an out-of-bounds footprint must fail atomically.
    let bad_batch = [
        ObstacleDelta { footprint: Footprint::square(Cell::new(2, 2), 2).expect("2x2"), op: ObstacleOp::AddBlocker },
        ObstacleDelta { footprint: Footprint::single(Cell::new(5, 5)), op: ObstacleOp::AddCostPenalty(4) },
        ObstacleDelta {
            footprint: Footprint::square(Cell::new(9, 9), 2).expect("2x2"),
            op: ObstacleOp::SetCostOverride(Some(CellCost::passable(7).expect("7"))),
        },
    ];
    let err = grid.apply_deltas(&bad_batch).expect_err("out-of-bounds delta must fail batch");
    assert!(matches!(err, NavError::FootprintOutOfBounds { .. }));
    assert_eq!(grid.revision(), rev_before);
    assert_eq!(grid.effective_costs(), costs_before.as_slice());
    assert_eq!(grid.blocker_count(Cell::new(2, 2)), Ok(0));

    // Mixed batch containing a manually constructed zero-sized footprint must also fail atomically.
    let zero_fp_batch = [
        ObstacleDelta { footprint: Footprint::single(Cell::new(1, 1)), op: ObstacleOp::AddBlocker },
        ObstacleDelta {
            footprint: Footprint { origin: Cell::new(3, 3), width: 0, height: 1 },
            op: ObstacleOp::AddBlocker,
        },
    ];
    let err = grid.apply_deltas(&zero_fp_batch).expect_err("zero-width footprint must fail");
    assert_eq!(err, NavError::InvalidFootprint { width: 0, height: 1 });
    assert_eq!(grid.revision(), rev_before);
    assert_eq!(grid.effective_costs(), costs_before.as_slice());

    // No-op removal on unblocked cells must not bump revision.
    let noop = grid
        .apply_deltas(&[ObstacleDelta { footprint: Footprint::single(Cell::new(4, 4)), op: ObstacleOp::RemoveBlocker }])
        .expect("noop remove succeeds");
    assert_eq!(noop.changed_cells, 0);
    assert_eq!(noop.dirty_bounds, None);
    assert_eq!(noop.epoch_before, noop.epoch_after);
    assert_eq!(grid.revision(), rev_before);

    // Overlapping AddBlocker reference counting: remove once stays blocked; remove twice restores.
    let fp_a = Footprint::square(Cell::new(3, 3), 2).expect("2x2 A");
    let fp_b = Footprint::square(Cell::new(4, 4), 2).expect("2x2 B");
    let overlap = Cell::new(4, 4);
    let orig_overlap_cost = grid.cell_cost(overlap).expect("valid");
    assert!(orig_overlap_cost.is_passable());

    let r1 = grid.apply_deltas(&[ObstacleDelta { footprint: fp_a, op: ObstacleOp::AddBlocker }]).expect("add A");
    assert_eq!(r1.changed_cells, 4);
    assert!(r1.epoch_after.grid_revision > r1.epoch_before.grid_revision);
    assert_eq!(grid.blocker_count(overlap), Ok(1));
    assert_eq!(grid.cell_cost(overlap), Ok(CellCost::BLOCKED));

    let r2 = grid.apply_deltas(&[ObstacleDelta { footprint: fp_b, op: ObstacleOp::AddBlocker }]).expect("add B");
    // Only the 3 newly blocked cells changed effective cost; (4, 4) was already blocked.
    assert_eq!(r2.changed_cells, 3);
    assert_eq!(grid.blocker_count(overlap), Ok(2));
    assert_eq!(grid.cell_cost(overlap), Ok(CellCost::BLOCKED));

    // Remove A: (4, 4) still has blocker_count == 1 and stays BLOCKED.
    let r3 = grid.apply_deltas(&[ObstacleDelta { footprint: fp_a, op: ObstacleOp::RemoveBlocker }]).expect("remove A");
    assert_eq!(r3.changed_cells, 3);
    assert_eq!(grid.blocker_count(overlap), Ok(1));
    assert_eq!(grid.cell_cost(overlap), Ok(CellCost::BLOCKED));
    assert!(grid.cell_cost(Cell::new(3, 3)).expect("valid").is_passable());

    // Remove B: (4, 4) drops to 0 and restores original terrain cost.
    let r4 = grid.apply_deltas(&[ObstacleDelta { footprint: fp_b, op: ObstacleOp::RemoveBlocker }]).expect("remove B");
    assert_eq!(r4.changed_cells, 4);
    assert_eq!(grid.blocker_count(overlap), Ok(0));
    assert_eq!(grid.cell_cost(overlap), Ok(orig_overlap_cost));

    // Cost penalty + cost override restore cleanly.
    let probe = Cell::new(6, 6);
    let base_probe = grid.cell_cost(probe).expect("valid");
    grid.apply_deltas(&[ObstacleDelta { footprint: Footprint::single(probe), op: ObstacleOp::AddCostPenalty(5) }])
        .expect("add penalty");
    assert_eq!(grid.cell_cost(probe).expect("valid").raw(), base_probe.raw() + 5);
    grid.apply_deltas(&[ObstacleDelta { footprint: Footprint::single(probe), op: ObstacleOp::RemoveCostPenalty(5) }])
        .expect("remove penalty");
    assert_eq!(grid.cell_cost(probe), Ok(base_probe));

    let override_cost = CellCost::passable(9).expect("9");
    grid.apply_deltas(&[ObstacleDelta {
        footprint: Footprint::single(probe),
        op: ObstacleOp::SetCostOverride(Some(override_cost)),
    }])
    .expect("set override");
    assert_eq!(grid.cell_cost(probe), Ok(override_cost));
    grid.apply_deltas(&[ObstacleDelta { footprint: Footprint::single(probe), op: ObstacleOp::SetCostOverride(None) }])
        .expect("clear override");
    assert_eq!(grid.cell_cost(probe), Ok(base_probe));
}

#[test]
fn dynamic_building_replan_detour_and_shortcut_restoration() {
    let mut grid = NavGrid::open(GridSize::new(14, 11).expect("14x11"));
    let mut scratch = PathScratch::new();
    let start = Cell::new(1, 5);
    let goal = GoalRegion::cell(Cell::new(12, 5));

    let initial_req = PathRequest::single(start, goal);
    let PathOutcome::Found(initial_path) = find_path(&grid, &initial_req, &mut scratch).expect("valid") else {
        panic!("open corridor must have straight path");
    };
    assert_eq!(initial_path.steps.len(), 11);
    assert_eq!(initial_path.total_cost, 11);

    // Advance 3 steps along the path to (4, 5), next_step_index = 3 -> (5, 5).
    let current = initial_path.steps[2];
    assert_eq!(current, Cell::new(4, 5));
    let mut live_req = PathRequest::single(current, goal);

    // Unrelated obstacle far from the path: AnyGridChange triggers, BlockedOnly / PathAffected remain Valid.
    grid.apply_deltas(&[ObstacleDelta { footprint: Footprint::single(Cell::new(1, 1)), op: ObstacleOp::AddBlocker }])
        .expect("unrelated blocker");
    assert_eq!(
        validate_path(
            &grid,
            current,
            &live_req,
            Some(&initial_path),
            3,
            0,
            None,
            InvalidationPolicy::BlockedOnly { lookahead: 0 }
        )
        .expect("valid"),
        PlanStatus::Valid
    );
    assert_eq!(
        validate_path(
            &grid,
            current,
            &live_req,
            Some(&initial_path),
            3,
            0,
            None,
            InvalidationPolicy::PathAffected { lookahead: 0 }
        )
        .expect("valid"),
        PlanStatus::Valid
    );
    assert!(matches!(
        validate_path(&grid, current, &live_req, Some(&initial_path), 3, 0, None, InvalidationPolicy::AnyGridChange)
            .expect("valid"),
        PlanStatus::NeedsReplan(ReplanReason::GridRevisionChanged { .. })
    ));

    // Stuck wait timer triggers StuckWaitExceeded even if path cells are passable.
    assert_eq!(
        validate_path(
            &grid,
            current,
            &live_req,
            Some(&initial_path),
            3,
            5,
            Some(3),
            InvalidationPolicy::BlockedOnly { lookahead: 0 }
        )
        .expect("valid"),
        PlanStatus::NeedsReplan(ReplanReason::StuckWaitExceeded { waited: 5 })
    );

    // Drop a 2x2 dynamic building directly across the path at [6..=7, 4..=5].
    let building = Footprint::square(Cell::new(6, 4), 2).expect("2x2 building");
    grid.apply_deltas(&[ObstacleDelta { footprint: building, op: ObstacleOp::AddBlocker }]).expect("place building");

    // Lookahead 1 inspects only (5, 5), still passable; full-path policy catches (6, 5).
    assert_eq!(
        validate_path(
            &grid,
            current,
            &live_req,
            Some(&initial_path),
            3,
            0,
            None,
            InvalidationPolicy::BlockedOnly { lookahead: 1 }
        )
        .expect("valid"),
        PlanStatus::Valid
    );

    let (status, replan_outcome) = replan_if_needed(
        &grid,
        current,
        &live_req,
        Some(&initial_path),
        3,
        0,
        None,
        InvalidationPolicy::PathAffected { lookahead: 0 },
        &mut scratch,
    )
    .expect("replan succeeds");
    assert_eq!(status, PlanStatus::NeedsReplan(ReplanReason::StepBlocked { at: Cell::new(6, 5) }));
    let Some(PathOutcome::Found(detour)) = replan_outcome else {
        panic!("replan_if_needed must produce a detour path");
    };
    assert!(detour.total_cost > 8, "detour around 2x2 building must exceed straight remaining cost 8");
    assert_path_geometry_and_cost(&grid, current, &[goal], &detour, false);
    for &step in &detour.steps {
        assert!(!building.contains(step), "detour step {step:?} pierced dynamic building footprint");
    }

    // Walk the detour to completion and confirm Arrived status at the goal.
    let end_cell = *detour.steps.last().expect("non-empty detour");
    assert_eq!(end_cell, Cell::new(12, 5));
    live_req.start = end_cell;
    assert_eq!(
        validate_path(
            &grid,
            end_cell,
            &live_req,
            Some(&detour),
            detour.steps.len(),
            0,
            None,
            InvalidationPolicy::PathAffected { lookahead: 0 }
        )
        .expect("valid"),
        PlanStatus::Arrived
    );

    // Demolish the 2x2 building: replanning from start restores the straight 11-step shortcut.
    grid.apply_deltas(&[ObstacleDelta { footprint: building, op: ObstacleOp::RemoveBlocker }])
        .expect("remove building");
    let (_, restored_outcome) = replan_if_needed(
        &grid,
        start,
        &initial_req,
        Some(&detour),
        0,
        0,
        None,
        InvalidationPolicy::AnyGridChange,
        &mut scratch,
    )
    .expect("replan after demolition");
    let Some(PathOutcome::Found(restored)) = restored_outcome else {
        panic!("demolition must restore direct shortcut");
    };
    assert_eq!(restored.steps.len(), 11);
    assert_eq!(restored.total_cost, 11);
    assert!(restored.steps.contains(&Cell::new(6, 5)));
    assert!(restored.steps.contains(&Cell::new(7, 5)));

    // Add a heavy cost penalty on (7, 5): BlockedOnly stays Valid, PathAffected flags CostIncreased.
    grid.apply_deltas(&[ObstacleDelta {
        footprint: Footprint::single(Cell::new(7, 5)),
        op: ObstacleOp::AddCostPenalty(20),
    }])
    .expect("add penalty");
    assert_eq!(
        validate_path(
            &grid,
            start,
            &initial_req,
            Some(&restored),
            0,
            0,
            None,
            InvalidationPolicy::BlockedOnly { lookahead: 0 }
        )
        .expect("valid"),
        PlanStatus::Valid
    );
    assert!(matches!(
        validate_path(
            &grid,
            start,
            &initial_req,
            Some(&restored),
            0,
            0,
            None,
            InvalidationPolicy::PathAffected { lookahead: 0 }
        )
        .expect("valid"),
        PlanStatus::NeedsReplan(ReplanReason::CostIncreased { .. })
    ));
}

// ============================================================================
// 4. Error boundaries (NavError) vs reachable failures (PathFailure)
// ============================================================================

#[test]
fn error_boundaries_distinguish_nav_error_from_path_failure() {
    let mut scratch = PathScratch::new();

    // NavError: invalid dimensions, costs, and slices.
    assert_eq!(GridSize::new(0, 4), Err(NavError::InvalidGridSize { width: 0, height: 4 }));
    assert_eq!(GridSize::new(4, 0), Err(NavError::InvalidGridSize { width: 4, height: 0 }));
    assert!(matches!(GridSize::new(MAX_NAV_CELLS, 2), Err(NavError::InvalidGridSize { .. })));
    assert_eq!(CellCost::passable(0), Err(NavError::CostOutOfRange { cost: 0 }));
    assert_eq!(CellCost::new(MAX_CELL_COST + 1), Err(NavError::CostOutOfRange { cost: MAX_CELL_COST + 1 }));

    let size = GridSize::new(10, 10).expect("10x10");
    assert!(matches!(
        NavGrid::from_base_costs(size, vec![CellCost::UNIT; 5], 1),
        Err(NavError::CostSliceLengthMismatch { expected: 100, actual: 5 })
    ));
    assert!(matches!(
        NavGrid::from_blocked_mask(size, &[false; 3], 1),
        Err(NavError::CostSliceLengthMismatch { expected: 100, actual: 3 })
    ));

    let grid = NavGrid::open(size);

    // NavError: out-of-bounds cells & footprints.
    assert!(matches!(grid.cell_cost(Cell::new(-1, 0)), Err(NavError::CellOutOfBounds { .. })));
    assert!(matches!(grid.cell_cost(Cell::new(10, 0)), Err(NavError::CellOutOfBounds { .. })));
    assert!(matches!(
        find_path(&grid, &PathRequest::single(Cell::new(-1, 0), GoalRegion::cell(Cell::new(5, 5))), &mut scratch),
        Err(NavError::CellOutOfBounds { .. })
    ));
    assert!(matches!(
        find_path(&grid, &PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(10, 5))), &mut scratch),
        Err(NavError::FootprintOutOfBounds { .. })
    ));
    assert!(matches!(
        FlowField::build(
            &grid,
            &FlowSpec::single(GoalRegion::zone(Footprint::square(Cell::new(9, 9), 2).expect("2x2")))
        ),
        Err(NavError::FootprintOutOfBounds { .. })
    ));

    // FlowField::sample_batch atomically preserves existing buffer on error.
    let valid_flow = FlowField::build(&grid, &FlowSpec::single(GoalRegion::cell(Cell::new(5, 5)))).expect("valid");
    assert!(matches!(valid_flow.sample(Cell::new(10, 0)), Err(NavError::CellOutOfBounds { .. })));
    let mut batch_buf = vec![FlowSample::AtGoal];
    assert!(matches!(
        valid_flow.sample_batch(&[Cell::new(0, 0), Cell::new(99, 0)], &mut batch_buf),
        Err(NavError::CellOutOfBounds { .. })
    ));
    assert_eq!(batch_buf, [FlowSample::AtGoal], "failed sample_batch must leave out buffer untouched");

    // NavError: empty goals.
    assert_eq!(find_path(&grid, &PathRequest::multi(Cell::new(0, 0), vec![]), &mut scratch), Err(NavError::EmptyGoals));
    assert!(matches!(FlowField::build(&grid, &FlowSpec::multi(vec![])), Err(NavError::EmptyGoals)));
    assert_eq!(
        grid.is_reachable(
            Cell::new(0, 0),
            &[],
            Topology::FourWay,
            AgentFootprint::UNIT,
            StartPolicy::RequirePassable
        ),
        Err(NavError::EmptyGoals)
    );

    // NavError: zero expansion budget.
    let zero_budget_req = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(5, 5)))
        .with_max_expansions(Some(0));
    assert_eq!(find_path(&grid, &zero_budget_req, &mut scratch), Err(NavError::ZeroExpansionBudget));

    // NavError: invalid footprint / agent footprint.
    assert_eq!(Footprint::new(Cell::new(0, 0), 0, 2), Err(NavError::InvalidFootprint { width: 0, height: 2 }));
    assert_eq!(Footprint::new(Cell::new(0, 0), 2, 0), Err(NavError::InvalidFootprint { width: 2, height: 0 }));
    assert_eq!(AgentFootprint::new(0, 1), Err(NavError::InvalidAgentFootprint { width: 0, height: 1 }));
    assert_eq!(AgentFootprint::square(0), Err(NavError::InvalidAgentFootprint { width: 0, height: 0 }));

    let bad_agent = AgentFootprint { width: 0, height: 1 };
    let bad_agent_req =
        PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(5, 5))).with_agent(bad_agent);
    assert_eq!(
        find_path(&grid, &bad_agent_req, &mut scratch),
        Err(NavError::InvalidAgentFootprint { width: 0, height: 1 })
    );
    assert!(matches!(
        FlowField::build(&grid, &FlowSpec::single(GoalRegion::cell(Cell::new(5, 5))).with_agent(bad_agent)),
        Err(NavError::InvalidAgentFootprint { width: 0, height: 1 })
    ));
    let bad_goal = GoalRegion {
        footprint: Footprint { origin: Cell::new(2, 2), width: 1, height: 0 },
        reach: ReachMetric::InsideFootprint,
    };
    assert_eq!(
        find_path(&grid, &PathRequest::single(Cell::new(0, 0), bad_goal), &mut scratch),
        Err(NavError::InvalidFootprint { width: 1, height: 0 })
    );

    // PathFailure::StartBlocked.
    let mut start_blocked_grid = NavGrid::open(size);
    start_blocked_grid.set_base_cost(Cell::new(1, 1), CellCost::BLOCKED).expect("valid");
    let sb_req = PathRequest::single(Cell::new(1, 1), GoalRegion::cell(Cell::new(8, 8)));
    assert_eq!(
        find_path(&start_blocked_grid, &sb_req, &mut scratch).expect("valid"),
        PathOutcome::Unreachable { reason: PathFailure::StartBlocked, epoch: start_blocked_grid.epoch() }
    );
    assert_eq!(
        start_blocked_grid
            .is_reachable(
                Cell::new(1, 1),
                &[GoalRegion::cell(Cell::new(8, 8))],
                Topology::FourWay,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable
            )
            .expect("valid"),
        Err(PathFailure::StartBlocked)
    );

    // PathFailure::GoalBlocked (exact blocked cell AND 2x2 agent with no 2x2-valid goal anchor).
    let mut goal_blocked_grid = NavGrid::open(size);
    goal_blocked_grid.set_base_cost(Cell::new(8, 8), CellCost::BLOCKED).expect("valid");
    let gb_req = PathRequest::single(Cell::new(1, 1), GoalRegion::cell(Cell::new(8, 8)));
    assert_eq!(
        find_path(&goal_blocked_grid, &gb_req, &mut scratch).expect("valid"),
        PathOutcome::Unreachable { reason: PathFailure::GoalBlocked, epoch: goal_blocked_grid.epoch() }
    );
    assert_eq!(
        goal_blocked_grid
            .is_reachable(
                Cell::new(1, 1),
                &[GoalRegion::cell(Cell::new(8, 8))],
                Topology::FourWay,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable
            )
            .expect("valid"),
        Err(PathFailure::GoalBlocked)
    );
    let edge_2x2_req = PathRequest::single(Cell::new(1, 1), GoalRegion::cell(Cell::new(9, 9)))
        .with_agent(AgentFootprint::square(2).expect("2x2"));
    assert_eq!(
        find_path(&grid, &edge_2x2_req, &mut scratch).expect("valid"),
        PathOutcome::Unreachable { reason: PathFailure::GoalBlocked, epoch: grid.epoch() }
    );

    // PathFailure::Disconnected.
    let mut split_grid = NavGrid::open(size);
    for y in 0..10_i32 {
        split_grid.set_base_cost(Cell::new(5, y), CellCost::BLOCKED).expect("valid");
    }
    let disc_req = PathRequest::single(Cell::new(1, 5), GoalRegion::cell(Cell::new(8, 5)));
    assert_eq!(
        find_path(&split_grid, &disc_req, &mut scratch).expect("valid"),
        PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch: split_grid.epoch() }
    );
    assert_eq!(
        split_grid
            .is_reachable(
                Cell::new(1, 5),
                &[GoalRegion::cell(Cell::new(8, 5))],
                Topology::FourWay,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable
            )
            .expect("valid"),
        Err(PathFailure::Disconnected)
    );

    // PathFailure::BudgetExceeded.
    let big_grid = NavGrid::open(GridSize::new(20, 20).expect("20x20"));
    let budget_req = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(19, 19)))
        .with_max_expansions(Some(5));
    let budget_out = find_path(&big_grid, &budget_req, &mut scratch).expect("valid");
    match budget_out {
        PathOutcome::Unreachable { reason: PathFailure::BudgetExceeded { expanded }, epoch } => {
            assert_eq!(epoch, big_grid.epoch());
            assert!((1..=5).contains(&expanded), "expanded {expanded} should respect budget 5");
        }
        other => panic!("expected BudgetExceeded, got {other:?}"),
    }
    let sufficient_req = budget_req.with_max_expansions(Some(500));
    let PathOutcome::Found(full_path) = find_path(&big_grid, &sufficient_req, &mut scratch).expect("valid") else {
        panic!("sufficient budget must find shortest path");
    };
    assert_eq!(full_path.total_cost, 38);
}

// ============================================================================
// 5. Cross-generation invalidation (NavGrid::reset_for_generation)
// ============================================================================

#[test]
fn generation_reset_invalidates_paths_and_flow_fields() {
    let mut grid = NavGrid::open(GridSize::new(12, 12).expect("12x12"));
    let mut scratch = PathScratch::new();
    let mut cache = FlowFieldCache::new(4);

    // Apply a dynamic delta in generation 1 so revision advances to 2.
    grid.apply_deltas(&[ObstacleDelta { footprint: Footprint::single(Cell::new(5, 5)), op: ObstacleOp::AddBlocker }])
        .expect("add blocker");
    assert_eq!(grid.epoch(), NavEpoch { world_generation: 1, grid_revision: NavRevision(2) });

    let req = PathRequest::single(Cell::new(1, 1), GoalRegion::cell(Cell::new(10, 10)));
    let PathOutcome::Found(old_path) = find_path(&grid, &req, &mut scratch).expect("valid") else {
        panic!("gen-1 path must succeed");
    };
    assert_eq!(old_path.epoch, grid.epoch());

    let spec_a = FlowSpec::single(GoalRegion::cell(Cell::new(10, 10)));
    let spec_b = FlowSpec::single(GoalRegion::cell(Cell::new(1, 10)));
    let old_flow = FlowField::build(&grid, &spec_a).expect("valid flow");
    assert_eq!(old_flow.status(&grid), FlowStatus::Fresh);

    assert_eq!(cache.get_or_build(&grid, &spec_a).expect("cache a").status(&grid), FlowStatus::Fresh);
    assert_eq!(cache.get_or_build(&grid, &spec_b).expect("cache b").status(&grid), FlowStatus::Fresh);
    assert_eq!(cache.len(), 2);

    // Same-generation mutation reports StaleRevision.
    grid.apply_deltas(&[ObstacleDelta { footprint: Footprint::single(Cell::new(4, 4)), op: ObstacleOp::AddBlocker }])
        .expect("add second blocker");
    assert_eq!(
        old_flow.status(&grid),
        FlowStatus::StaleRevision { field_revision: NavRevision(2), grid_revision: NavRevision(3) }
    );

    // Reset to generation 2: clears all dynamic layers and resets revision to 1.
    grid.reset_for_generation(2);
    assert_eq!(grid.world_generation(), 2);
    assert_eq!(grid.revision(), NavRevision(1));
    assert_eq!(grid.blocker_count(Cell::new(5, 5)), Ok(0));
    assert_eq!(grid.cell_cost(Cell::new(5, 5)), Ok(CellCost::UNIT));

    // Old path must be rejected with WorldGenerationMismatch under EVERY InvalidationPolicy.
    for policy in [
        InvalidationPolicy::AnyGridChange,
        InvalidationPolicy::PathAffected { lookahead: 0 },
        InvalidationPolicy::BlockedOnly { lookahead: 0 },
    ] {
        assert_eq!(
            validate_path(&grid, Cell::new(1, 1), &req, Some(&old_path), 0, 0, None, policy).expect("valid"),
            PlanStatus::NeedsReplan(ReplanReason::WorldGenerationMismatch { expected: 2, found: 1 })
        );
    }

    // replan_if_needed replaces the stale-generation path with a fresh generation-2 path.
    let (status, outcome) = replan_if_needed(
        &grid,
        Cell::new(1, 1),
        &req,
        Some(&old_path),
        0,
        0,
        None,
        InvalidationPolicy::BlockedOnly { lookahead: 0 },
        &mut scratch,
    )
    .expect("replan valid");
    assert_eq!(status, PlanStatus::NeedsReplan(ReplanReason::WorldGenerationMismatch { expected: 2, found: 1 }));
    let Some(PathOutcome::Found(new_path)) = outcome else {
        panic!("replan should return fresh gen-2 path");
    };
    assert_eq!(new_path.epoch, NavEpoch { world_generation: 2, grid_revision: NavRevision(1) });

    // Old FlowField reports StaleGeneration and FlowFieldCache::prune_stale evicts both old entries.
    assert_eq!(old_flow.status(&grid), FlowStatus::StaleGeneration { field_generation: 1, grid_generation: 2 });
    assert_eq!(cache.prune_stale(&grid), 2);
    assert!(cache.is_empty());

    // Rebuilding into cache produces a fresh generation-2 field that prune_stale preserves.
    let fresh = cache.get_or_build(&grid, &spec_a).expect("rebuild");
    assert_eq!(fresh.status(&grid), FlowStatus::Fresh);
    assert_eq!(fresh.epoch().world_generation, 2);
    assert_eq!(cache.len(), 1);
    assert_eq!(cache.prune_stale(&grid), 0);
}

// ============================================================================
// 6. Local crowd avoidance invariants (LocalAvoidance::solve & solve_on_grid)
// ============================================================================

fn index_avoidance_by_id(results: &[AvoidanceResult]) -> BTreeMap<u64, AvoidanceResult> {
    let mut map = BTreeMap::new();
    for &res in results {
        let prev = map.insert(res.id, res);
        assert!(prev.is_none(), "duplicate agent id {} in AvoidanceResult", res.id);
    }
    map
}

#[test]
fn local_avoidance_invariants_and_grid_sliding() {
    let config = AvoidanceConfig {
        bounds_min: Point::new(0, 0),
        bounds_max: Point::new(255, 191),
        cell_size: 16,
        neighbor_radius: 24,
        max_neighbors: 6,
        separation_weight: 100,
        coincident_salt: 0x1234_5678,
    };

    // Invalid configurations are rejected cleanly.
    let bad_cell_cfg = AvoidanceConfig { cell_size: 0, ..config };
    let mut err_out = Vec::new();
    assert!(LocalAvoidance::solve(&bad_cell_cfg, &[], &mut err_out).is_err());
    let bad_bounds_cfg = AvoidanceConfig { bounds_min: Point::new(100, 0), bounds_max: Point::new(50, 100), ..config };
    assert!(LocalAvoidance::solve(&bad_bounds_cfg, &[], &mut err_out).is_err());

    // 6a. Permutation invariance for both solve() and solve_on_grid().
    let mut grid = NavGrid::open(GridSize::new(16, 12).expect("16x12"));
    // Interior wall with doorway and corner pillars.
    for y in 0..12_i32 {
        if !(5..=6).contains(&y) {
            grid.set_base_cost(Cell::new(8, y), CellCost::BLOCKED).expect("valid");
        }
    }
    grid.set_base_cost(Cell::new(4, 4), CellCost::BLOCKED).expect("valid");
    grid.set_base_cost(Cell::new(11, 7), CellCost::BLOCKED).expect("valid");

    let mut base_agents = Vec::new();
    let mut rng = SplitMix64::new(0xA701_DA9C);
    let mut next_id = 100_u64;
    for gy in [2, 3, 5, 6, 8, 9] {
        for gx in [2, 5, 10, 13] {
            let jitter_x = (rng.range_u32(7) as i32) - 3;
            let jitter_y = (rng.range_u32(7) as i32) - 3;
            let pos = Point::new(gx * 16 + 8 + jitter_x, gy * 16 + 8 + jitter_y);
            let desired_x = if gx < 8 { 4 } else { -4 };
            let desired_y = if gy < 6 { 2 } else { -2 };
            base_agents.push(AvoidanceAgent {
                id: next_id,
                pos,
                desired_velocity: Point::new(desired_x, desired_y),
                radius: 5,
                max_speed: 6,
                priority: (next_id % 4) as u8,
            });
            next_id += 7;
        }
    }
    // Add a coincident pair on a passable cell to exercise tie-breaking under permutations.
    base_agents.push(AvoidanceAgent {
        id: 901,
        pos: Point::new(3 * 16 + 8, 5 * 16 + 8),
        desired_velocity: Point::new(3, 0),
        radius: 5,
        max_speed: 6,
        priority: 2,
    });
    base_agents.push(AvoidanceAgent {
        id: 902,
        pos: Point::new(3 * 16 + 8, 5 * 16 + 8),
        desired_velocity: Point::new(3, 0),
        radius: 5,
        max_speed: 6,
        priority: 2,
    });

    let mut out = Vec::new();
    LocalAvoidance::solve(&config, &base_agents, &mut out).expect("solve baseline");
    let baseline_solve = index_avoidance_by_id(&out);

    LocalAvoidance::solve_on_grid(&config, &grid, 16, &base_agents, &mut out).expect("solve_on_grid baseline");
    let baseline_grid = index_avoidance_by_id(&out);

    // Zero cell_scale rejected by solve_on_grid.
    assert!(LocalAvoidance::solve_on_grid(&config, &grid, 0, &base_agents, &mut out).is_err());

    let mut perm = base_agents.clone();
    for round in 0..4_u64 {
        if round == 0 {
            perm.reverse();
        } else {
            rng.shuffle(&mut perm);
        }
        LocalAvoidance::solve(&config, &perm, &mut out).expect("solve perm");
        assert_eq!(index_avoidance_by_id(&out), baseline_solve, "solve must be permutation-invariant");

        LocalAvoidance::solve_on_grid(&config, &grid, 16, &perm, &mut out).expect("solve_on_grid perm");
        assert_eq!(index_avoidance_by_id(&out), baseline_grid, "solve_on_grid must be permutation-invariant");
    }

    // 6b. Exact coincident agents receive strictly opposite deterministic thrust.
    let pair_a = AvoidanceAgent {
        id: 10,
        pos: Point::new(100, 100),
        desired_velocity: Point::new(0, 0),
        radius: 8,
        max_speed: 8,
        priority: 1,
    };
    let pair_b = AvoidanceAgent { id: 20, ..pair_a };
    let mut pair_out = Vec::new();
    LocalAvoidance::solve(&config, &[pair_a, pair_b], &mut pair_out).expect("coincident pair");
    let pair_map = index_avoidance_by_id(&pair_out);
    let res_a = pair_map[&10];
    let res_b = pair_map[&20];
    assert_ne!(res_a.velocity, Point::new(0, 0), "coincident agent must receive non-zero separation");
    assert_eq!(res_a.velocity.x, -res_b.velocity.x, "coincident X thrust must be strictly opposite");
    assert_eq!(res_a.velocity.y, -res_b.velocity.y, "coincident Y thrust must be strictly opposite");
    assert_ne!(res_a.next_pos, res_b.next_pos, "coincident agents must separate");

    // Reversed input order produces identical per-id vectors.
    LocalAvoidance::solve(&config, &[pair_b, pair_a], &mut pair_out).expect("coincident pair reversed");
    let pair_map_rev = index_avoidance_by_id(&pair_out);
    assert_eq!(pair_map_rev, pair_map);

    // 6c. neighbors_considered <= config.max_neighbors strictly holds in a dense cluster.
    let mut dense = Vec::new();
    for i in 0..30_i32 {
        dense.push(AvoidanceAgent {
            id: (i + 1) as u64,
            pos: Point::new(96 + (i % 6) * 3, 80 + (i / 6) * 3),
            desired_velocity: Point::new(2, 0),
            radius: 4,
            max_speed: 5,
            priority: 1,
        });
    }
    for cap in [1_u16, 4, 8] {
        let cap_cfg = AvoidanceConfig { neighbor_radius: 48, max_neighbors: cap, ..config };
        LocalAvoidance::solve(&cap_cfg, &dense, &mut out).expect("dense solve");
        assert_eq!(out.len(), dense.len());
        let mut saw_cap = false;
        for res in &out {
            assert!(
                res.neighbors_considered <= cap,
                "neighbors_considered {} exceeded max_neighbors {cap}",
                res.neighbors_considered
            );
            assert!(res.neighbors_considered > 0, "dense cluster agent should see at least one neighbor");
            if res.neighbors_considered == cap {
                saw_cap = true;
            }
        }
        assert!(saw_cap, "dense cluster with 29 close neighbors should saturate cap {cap}");
    }

    // 6d. Multi-step solve_on_grid: zero blocked-cell penetrations and forward sliding along walls.
    let mut movers = base_agents;
    // Also add an agent directly pushing diagonally into the vertical wall at x = 8 (y = 2)
    // to confirm axis-separated sliding advances along Y without entering x = 8.
    let slider_id = 999_u64;
    movers.push(AvoidanceAgent {
        id: slider_id,
        pos: Point::new(7 * 16 + 12, 2 * 16 + 8),
        desired_velocity: Point::new(4, 4),
        radius: 4,
        max_speed: 6,
        priority: 3,
    });
    let slider_start_y = 2 * 16 + 8;

    for tick in 0..60_u64 {
        let step_cfg = AvoidanceConfig { coincident_salt: tick ^ 0x51A7, ..config };
        LocalAvoidance::solve_on_grid(&step_cfg, &grid, 16, &movers, &mut out).expect("tick solve_on_grid");
        let by_id = index_avoidance_by_id(&out);
        for agent in &mut movers {
            let res = by_id[&agent.id];
            assert!(
                (step_cfg.bounds_min.x..=step_cfg.bounds_max.x).contains(&res.next_pos.x)
                    && (step_cfg.bounds_min.y..=step_cfg.bounds_max.y).contains(&res.next_pos.y),
                "agent {} escaped bounds at tick {tick}: {:?}",
                agent.id,
                res.next_pos
            );
            let cell = Cell::new(res.next_pos.x / 16, res.next_pos.y / 16);
            assert!(
                grid.cell_cost(cell).expect("in bounds").is_passable(),
                "agent {} entered blocked cell {cell:?} at tick {tick} (pos {:?})",
                agent.id,
                res.next_pos
            );
            agent.pos = res.next_pos;
        }
    }
    let slider = movers.iter().find(|a| a.id == slider_id).expect("slider exists");
    assert!(
        slider.pos.y > slider_start_y + 16,
        "axis-separated wall slider should progress southward along the wall"
    );
}

// ============================================================================
// 7. Discrete grid crowd: corridor Swap & R6 occupied-goal SettleNearby
// ============================================================================

fn index_crowd_by_id(decisions: &[GridStepDecision]) -> BTreeMap<u64, GridStepAction> {
    let mut map = BTreeMap::new();
    for &dec in decisions {
        let prev = map.insert(dec.id, dec.action);
        assert!(prev.is_none(), "duplicate agent id {} in GridStepDecision", dec.id);
    }
    map
}

fn run_corridor_swap_case(corridor_end_x: i32) {
    let width = (corridor_end_x + 2) as u32;
    let mut grid = NavGrid::open(GridSize::new(width, 3).expect("valid corridor grid"));
    for x in 0..width as i32 {
        grid.set_base_cost(Cell::new(x, 0), CellCost::BLOCKED).expect("top wall");
        grid.set_base_cost(Cell::new(x, 2), CellCost::BLOCKED).expect("bottom wall");
    }
    grid.set_base_cost(Cell::new(0, 1), CellCost::BLOCKED).expect("left cap");
    grid.set_base_cost(Cell::new(corridor_end_x + 1, 1), CellCost::BLOCKED).expect("right cap");

    let goal_a = Cell::new(corridor_end_x, 1);
    let goal_b = Cell::new(1, 1);
    let mut pos_a = Cell::new(1, 1);
    let mut pos_b = Cell::new(corridor_end_x, 1);
    let mut prev_a = None;
    let mut prev_b = None;
    let mut wait_a = 0_u16;
    let mut wait_b = 0_u16;

    let mut scratch = PathScratch::new();
    let mut decisions = Vec::new();
    let mut saw_swap = false;

    for tick in 0..35_u64 {
        if pos_a == goal_a && pos_b == goal_b {
            break;
        }
        let next_a = if pos_a == goal_a {
            None
        } else {
            let PathOutcome::Found(p) =
                find_path(&grid, &PathRequest::single(pos_a, GoalRegion::cell(goal_a)), &mut scratch).expect("path a")
            else {
                panic!("agent A must have corridor path");
            };
            Some(p.steps[0])
        };
        let next_b = if pos_b == goal_b {
            None
        } else {
            let PathOutcome::Found(p) =
                find_path(&grid, &PathRequest::single(pos_b, GoalRegion::cell(goal_b)), &mut scratch).expect("path b")
            else {
                panic!("agent B must have corridor path");
            };
            Some(p.steps[0])
        };

        let agents = [
            GridStepAgent {
                id: 1,
                pos: pos_a,
                prev_pos: prev_a,
                desired_next: next_a,
                goal: Some(goal_a),
                wait_ticks: wait_a,
                priority: 1,
                can_move: true,
            },
            GridStepAgent {
                id: 2,
                pos: pos_b,
                prev_pos: prev_b,
                desired_next: next_b,
                goal: Some(goal_b),
                wait_ticks: wait_b,
                priority: 1,
                can_move: true,
            },
        ];

        let cfg = GridCrowdConfig { step_salt: tick, ..GridCrowdConfig::default() };
        resolve_grid_crowd(&grid, &cfg, &agents, &mut decisions).expect("resolve corridor");
        let map = index_crowd_by_id(&decisions);
        let act_a = map[&1];
        let act_b = map[&2];

        let old_a = pos_a;
        let old_b = pos_b;
        match act_a {
            GridStepAction::Step(to) => {
                assert!(grid.cell_cost(to).expect("valid").is_passable());
                prev_a = Some(old_a);
                pos_a = to;
                wait_a = 0;
            }
            GridStepAction::Swap { to, with_agent } => {
                assert_eq!(with_agent, 2);
                assert_eq!(to, old_b);
                assert_eq!(act_b, GridStepAction::Swap { to: old_a, with_agent: 1 });
                saw_swap = true;
                prev_a = Some(old_a);
                pos_a = to;
                wait_a = 0;
            }
            GridStepAction::Wait => {
                wait_a = wait_a.saturating_add(1);
            }
            other => panic!("unexpected corridor action for A at tick {tick}: {other:?}"),
        }
        match act_b {
            GridStepAction::Step(to) => {
                assert!(grid.cell_cost(to).expect("valid").is_passable());
                prev_b = Some(old_b);
                pos_b = to;
                wait_b = 0;
            }
            GridStepAction::Swap { to, with_agent } => {
                assert_eq!(with_agent, 1);
                assert_eq!(to, old_a);
                prev_b = Some(old_b);
                pos_b = to;
                wait_b = 0;
            }
            GridStepAction::Wait => {
                wait_b = wait_b.saturating_add(1);
            }
            other => panic!("unexpected corridor action for B at tick {tick}: {other:?}"),
        }

        assert_ne!(pos_a, pos_b, "agents overlapped in 1-wide corridor at tick {tick}");
    }

    assert!(saw_swap, "opposing corridor agents must execute Swap to pass each other");
    assert_eq!(pos_a, goal_a, "agent A must reach opposite corridor end");
    assert_eq!(pos_b, goal_b, "agent B must reach opposite corridor end");
}

#[derive(Clone, Debug)]
struct FollowerState {
    id: u64,
    pos: Cell,
    prev_pos: Option<Cell>,
    goal: Cell,
    wait_ticks: u16,
    history: Vec<Cell>,
    settled_via_nearby: bool,
}

fn has_two_cell_oscillation(history: &[Cell]) -> bool {
    if history.len() < 4 {
        return false;
    }
    history.windows(4).any(|w| w[0] != w[1] && w[0] == w[2] && w[1] == w[3])
}

#[test]
fn discrete_grid_crowd_corridor_swap_and_occupied_goal_settling() {
    // 7a. Both odd-length and even-length single-cell corridors pass cleanly via Swap.
    run_corridor_swap_case(8);
    run_corridor_swap_case(9);

    // 7b. R6 occupied-goal counterexample: stationary friendly holds exact goal;
    // approaching followers converge via SettleNearby without deadlock or 2-cell oscillation.
    let mut room = NavGrid::open(GridSize::new(11, 7).expect("11x7"));
    for x in 0..11_i32 {
        room.set_base_cost(Cell::new(x, 0), CellCost::BLOCKED).expect("wall");
        room.set_base_cost(Cell::new(x, 6), CellCost::BLOCKED).expect("wall");
    }
    for y in 0..7_i32 {
        room.set_base_cost(Cell::new(0, y), CellCost::BLOCKED).expect("wall");
        room.set_base_cost(Cell::new(10, y), CellCost::BLOCKED).expect("wall");
    }

    let blocker_pos = Cell::new(5, 3);
    let mut followers = [
        FollowerState {
            id: 2,
            pos: Cell::new(2, 3),
            prev_pos: None,
            goal: blocker_pos,
            wait_ticks: 0,
            history: vec![Cell::new(2, 3)],
            settled_via_nearby: false,
        },
        FollowerState {
            id: 3,
            pos: Cell::new(8, 3),
            prev_pos: None,
            goal: blocker_pos,
            wait_ticks: 0,
            history: vec![Cell::new(8, 3)],
            settled_via_nearby: false,
        },
    ];

    let search_radius = 2_u16;
    let mut scratch = PathScratch::new();
    let mut decisions = Vec::new();
    let mut converged_tick = None;

    for tick in 0..35_u64 {
        let mut step_agents = Vec::with_capacity(followers.len() + 1);
        step_agents.push(GridStepAgent {
            id: 1,
            pos: blocker_pos,
            prev_pos: Some(blocker_pos),
            desired_next: None,
            goal: Some(blocker_pos),
            wait_ticks: 0,
            priority: 10,
            can_move: false,
        });

        let mut all_settled = true;
        for f in &followers {
            let desired_next = if f.pos == f.goal {
                None
            } else {
                all_settled = false;
                let PathOutcome::Found(p) =
                    find_path(&room, &PathRequest::single(f.pos, GoalRegion::cell(f.goal)), &mut scratch)
                        .expect("follower path")
                else {
                    panic!("follower {} must have path to {:?}", f.id, f.goal);
                };
                Some(p.steps[0])
            };
            step_agents.push(GridStepAgent {
                id: f.id,
                pos: f.pos,
                prev_pos: f.prev_pos,
                desired_next,
                goal: Some(f.goal),
                wait_ticks: f.wait_ticks,
                priority: 1,
                can_move: true,
            });
        }

        if all_settled {
            converged_tick = Some(tick);
            break;
        }

        let cfg = GridCrowdConfig {
            topology: Topology::FourWay,
            tie_break: TieBreak::RowMajor,
            max_wait_ticks: 2,
            occupied_goal_search_radius: search_radius,
            step_salt: tick,
        };
        resolve_grid_crowd(&room, &cfg, &step_agents, &mut decisions).expect("resolve occupied goal");
        let map = index_crowd_by_id(&decisions);

        for f in &mut followers {
            match map[&f.id] {
                GridStepAction::Step(to) | GridStepAction::Swap { to, .. } => {
                    assert!(room.cell_cost(to).expect("valid").is_passable());
                    f.prev_pos = Some(f.pos);
                    f.pos = to;
                    f.wait_ticks = 0;
                    f.history.push(to);
                }
                GridStepAction::Wait | GridStepAction::Replan => {
                    f.wait_ticks = f.wait_ticks.saturating_add(1);
                }
                GridStepAction::SettleNearby(cell) => {
                    assert_ne!(cell, blocker_pos, "SettleNearby must not target occupied blocker cell");
                    assert!(room.cell_cost(cell).expect("valid").is_passable(), "SettleNearby cell must be passable");
                    assert!(
                        cell.chebyshev(f.goal) <= u32::from(search_radius),
                        "SettleNearby {cell:?} outside search radius {search_radius} of {:?}",
                        f.goal
                    );
                    f.settled_via_nearby = true;
                    f.goal = cell;
                    f.wait_ticks = 0;
                }
            }
        }

        // Verify all occupied cells remain mutually distinct every tick.
        let mut occupied = BTreeSet::new();
        occupied.insert(blocker_pos);
        for f in &followers {
            assert!(occupied.insert(f.pos), "grid crowd collision at {:?} on tick {tick}", f.pos);
        }
    }

    assert!(converged_tick.is_some(), "followers must converge and stop within finite ticks");
    for f in &followers {
        assert!(f.settled_via_nearby, "follower {} must trigger SettleNearby on occupied goal", f.id);
        assert_eq!(f.pos, f.goal);
        assert_ne!(f.pos, blocker_pos);
        assert!(
            !has_two_cell_oscillation(&f.history),
            "follower {} exhibited 2-cell oscillation: {:?}",
            f.id,
            f.history
        );
    }

    // 7c. Input permutation invariance for resolve_grid_crowd.
    let snapshot = [
        GridStepAgent {
            id: 11,
            pos: Cell::new(2, 2),
            prev_pos: Some(Cell::new(1, 2)),
            desired_next: Some(Cell::new(3, 2)),
            goal: Some(Cell::new(8, 2)),
            wait_ticks: 0,
            priority: 2,
            can_move: true,
        },
        GridStepAgent {
            id: 12,
            pos: Cell::new(4, 2),
            prev_pos: Some(Cell::new(5, 2)),
            desired_next: Some(Cell::new(3, 2)),
            goal: Some(Cell::new(1, 2)),
            wait_ticks: 0,
            priority: 2,
            can_move: true,
        },
        GridStepAgent {
            id: 13,
            pos: Cell::new(2, 4),
            prev_pos: Some(Cell::new(1, 4)),
            desired_next: Some(Cell::new(3, 4)),
            goal: Some(Cell::new(5, 4)),
            wait_ticks: 1,
            priority: 1,
            can_move: true,
        },
        GridStepAgent {
            id: 14,
            pos: Cell::new(3, 4),
            prev_pos: Some(Cell::new(4, 4)),
            desired_next: Some(Cell::new(2, 4)),
            goal: Some(Cell::new(1, 4)),
            wait_ticks: 1,
            priority: 1,
            can_move: true,
        },
        GridStepAgent {
            id: 15,
            pos: Cell::new(7, 4),
            prev_pos: Some(Cell::new(7, 4)),
            desired_next: None,
            goal: Some(Cell::new(7, 4)),
            wait_ticks: 0,
            priority: 5,
            can_move: false,
        },
        GridStepAgent {
            id: 16,
            pos: Cell::new(6, 4),
            prev_pos: Some(Cell::new(5, 4)),
            desired_next: Some(Cell::new(7, 4)),
            goal: Some(Cell::new(7, 4)),
            wait_ticks: 3,
            priority: 1,
            can_move: true,
        },
    ];
    let perm_cfg = GridCrowdConfig { step_salt: 77, max_wait_ticks: 2, ..GridCrowdConfig::default() };
    resolve_grid_crowd(&room, &perm_cfg, &snapshot, &mut decisions).expect("baseline crowd");
    let baseline = index_crowd_by_id(&decisions);

    let mut perm = snapshot;
    let mut rng = SplitMix64::new(0xC80D_5EED);
    for round in 0..5_u32 {
        if round == 0 {
            perm.reverse();
        } else {
            rng.shuffle(&mut perm);
        }
        resolve_grid_crowd(&room, &perm_cfg, &perm, &mut decisions).expect("perm crowd");
        assert_eq!(index_crowd_by_id(&decisions), baseline, "resolve_grid_crowd must be permutation-invariant");
    }
}

// ============================================================================
// 8. Group slot assignment (assign_group_slots)
// ============================================================================

fn index_slots_by_id(assignments: &[GroupSlotAssignment]) -> BTreeMap<u64, GroupSlotAssignment> {
    let mut map = BTreeMap::new();
    for &item in assignments {
        let prev = map.insert(item.id, item);
        assert!(prev.is_none(), "duplicate agent id {} in GroupSlotAssignment", item.id);
    }
    map
}

#[test]
fn group_slot_assignment_respects_components_boxed_in_and_permutations() {
    let mut grid = NavGrid::open(GridSize::new(15, 9).expect("15x9"));
    let mut scratch = PathScratch::new();

    // Solid north-south mountain ridge dividing West (x < 7) and East (x > 7).
    for y in 0..9_i32 {
        grid.set_base_cost(Cell::new(7, y), CellCost::BLOCKED).expect("ridge");
    }

    // Entombed 3x3 solid rock block around (1, 1) -> zero passable cells reachable.
    for dy in 0..=2_i32 {
        for dx in 0..=2_i32 {
            grid.set_base_cost(Cell::new(dx, dy), CellCost::BLOCKED).expect("entombed");
        }
    }

    // Sealed 1x1 passable pocket at (4, 1) surrounded by walls on all sides.
    for dy in 0..=2_i32 {
        for dx in 3..=5_i32 {
            if !(dx == 4 && dy == 1) {
                grid.set_base_cost(Cell::new(dx, dy), CellCost::BLOCKED).expect("pocket wall");
            }
        }
    }

    let center = Cell::new(8, 4); // East side, immediately adjacent to the ridge.

    // 8a. Split across the mountain ridge: East agents stay East and reachable; West agents never cross the ridge.
    let ridge_origins = [
        GroupAgentOrigin { id: 1, origin: Cell::new(10, 1) },
        GroupAgentOrigin { id: 2, origin: Cell::new(11, 2) },
        GroupAgentOrigin { id: 3, origin: Cell::new(12, 4) },
        GroupAgentOrigin { id: 4, origin: Cell::new(11, 6) },
        GroupAgentOrigin { id: 5, origin: Cell::new(10, 7) },
        GroupAgentOrigin { id: 6, origin: Cell::new(2, 5) },
        GroupAgentOrigin { id: 7, origin: Cell::new(3, 6) },
        GroupAgentOrigin { id: 8, origin: Cell::new(4, 7) },
    ];
    let assigned = assign_group_slots(
        &grid,
        center,
        &ridge_origins,
        Topology::FourWay,
        AgentFootprint::UNIT,
        TieBreak::RowMajor,
    )
    .expect("valid ridge group assignment");
    let by_id = index_slots_by_id(&assigned);
    assert_eq!(by_id.len(), ridge_origins.len());

    let mut used_slots = BTreeSet::new();
    for origin in &ridge_origins {
        let item = by_id[&origin.id];
        assert!(used_slots.insert(item.slot), "overlapping assigned slot {:?}", item.slot);
        if origin.origin.x > 7 {
            assert!(item.reachable, "East agent {} must be reachable", origin.id);
            assert!(item.slot.x > 7, "East agent {} must stay on East side of ridge", origin.id);
            assert!(grid.can_stand(item.slot, AgentFootprint::UNIT));
            let outcome = find_path(
                &grid,
                &PathRequest::single(origin.origin, GoalRegion::cell(item.slot)),
                &mut scratch,
            )
            .expect("valid path check");
            assert!(
                matches!(outcome, PathOutcome::Found(_) | PathOutcome::AlreadyAtGoal { .. }),
                "assigned East slot {:?} must be reachable from {:?}",
                item.slot,
                origin.origin
            );
        } else {
            assert!(item.slot.x < 7, "West agent {} must NEVER be assigned across the ridge", origin.id);
            if item.reachable {
                assert!(grid.can_stand(item.slot, AgentFootprint::UNIT));
                let outcome = find_path(
                    &grid,
                    &PathRequest::single(origin.origin, GoalRegion::cell(item.slot)),
                    &mut scratch,
                )
                .expect("valid path check");
                assert!(matches!(outcome, PathOutcome::Found(_) | PathOutcome::AlreadyAtGoal { .. }));
            } else {
                assert_eq!(item.slot, origin.origin, "unreachable agent must fall back to its origin");
            }
        }
    }

    // 8b. Completely walled-in / boxed-in agents return reachable == false and fall back to origin.
    let boxed_origins = [
        GroupAgentOrigin { id: 100, origin: Cell::new(1, 1) },
        GroupAgentOrigin { id: 101, origin: Cell::new(10, 4) },
    ];
    let boxed_res = assign_group_slots(
        &grid,
        center,
        &boxed_origins,
        Topology::FourWay,
        AgentFootprint::UNIT,
        TieBreak::RowMajor,
    )
    .expect("boxed assignment");
    let boxed_map = index_slots_by_id(&boxed_res);
    assert_eq!(boxed_map[&100], GroupSlotAssignment { id: 100, slot: Cell::new(1, 1), reachable: false });
    assert!(boxed_map[&101].reachable);

    // 2x2 agent trapped inside a 1x1 passable pocket also cannot stand -> reachable == false.
    let boxed_2x2 = assign_group_slots(
        &grid,
        center,
        &[GroupAgentOrigin { id: 200, origin: Cell::new(4, 1) }],
        Topology::EightWayNoCornerCut,
        AgentFootprint::square(2).expect("2x2"),
        TieBreak::CardinalClockwise,
    )
    .expect("2x2 boxed assignment");
    assert_eq!(boxed_2x2, [GroupSlotAssignment { id: 200, slot: Cell::new(4, 1), reachable: false }]);

    // Two 1x1 agents squeezed into the same 1-cell pocket: at least one must report reachable == false.
    let crowded_pocket = assign_group_slots(
        &grid,
        center,
        &[
            GroupAgentOrigin { id: 301, origin: Cell::new(4, 1) },
            GroupAgentOrigin { id: 302, origin: Cell::new(4, 1) },
        ],
        Topology::FourWay,
        AgentFootprint::UNIT,
        TieBreak::RowMajor,
    )
    .expect("pocket assignment");
    assert!(crowded_pocket.iter().all(|a| a.slot == Cell::new(4, 1)));
    assert!(crowded_pocket.iter().any(|a| !a.reachable));

    // 8c. Permutation invariance across mixed ridge + boxed-in origins.
    let mut mixed = ridge_origins.to_vec();
    mixed.push(GroupAgentOrigin { id: 99, origin: Cell::new(1, 1) });
    let baseline = index_slots_by_id(
        &assign_group_slots(
            &grid,
            center,
            &mixed,
            Topology::EightWayNoCornerCut,
            AgentFootprint::UNIT,
            TieBreak::CardinalClockwise,
        )
        .expect("baseline mixed"),
    );

    let mut rng = SplitMix64::new(0xF083_A710);
    for round in 0..5_u32 {
        if round == 0 {
            mixed.reverse();
        } else {
            rng.shuffle(&mut mixed);
        }
        let current = index_slots_by_id(
            &assign_group_slots(
                &grid,
                center,
                &mixed,
                Topology::EightWayNoCornerCut,
                AgentFootprint::UNIT,
                TieBreak::CardinalClockwise,
            )
            .expect("perm mixed"),
        );
        assert_eq!(current, baseline, "assign_group_slots must be invariant to input permutation");
    }

    // 8d. Out-of-bounds center / origin and invalid footprint return Err.
    assert!(matches!(
        assign_group_slots(&grid, Cell::new(20, 0), &[], Topology::FourWay, AgentFootprint::UNIT, TieBreak::RowMajor),
        Err(NavError::CellOutOfBounds { .. })
    ));
    assert!(matches!(
        assign_group_slots(
            &grid,
            center,
            &[GroupAgentOrigin { id: 1, origin: Cell::new(-1, 0) }],
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor
        ),
        Err(NavError::CellOutOfBounds { .. })
    ));
    assert!(matches!(
        assign_group_slots(
            &grid,
            center,
            &[],
            Topology::FourWay,
            AgentFootprint { width: 0, height: 1 },
            TieBreak::RowMajor
        ),
        Err(NavError::InvalidAgentFootprint { width: 0, height: 1 })
    ));
}

// ============================================================================
// 9. Dual independent run per-tick deterministic digest
// ============================================================================

struct SingleTrackedAgent {
    id: u64,
    pos: Cell,
    goal: GoalRegion,
    footprint: AgentFootprint,
    topology: Topology,
    path: Option<NavPath>,
    step_idx: usize,
}

struct DiscreteTrackedAgent {
    id: u64,
    pos: Cell,
    prev_pos: Option<Cell>,
    goal: Cell,
    wait_ticks: u16,
    can_move: bool,
}

struct DynamicScenarioReport {
    tick_hashes: Vec<u64>,
    replans: usize,
    flow_rebuilds: usize,
    moves_completed: usize,
}

fn run_complex_dynamic_scenario() -> DynamicScenarioReport {
    let size = GridSize::new(24, 18).expect("24x18");
    let mut grid = make_random_weighted_grid(24, 18, 0xDE7E_8001, 0);
    // Border walls and central partition with two wide doorways (y = 4..=6 and y = 11..=13).
    for x in 0..24_i32 {
        grid.set_base_cost(Cell::new(x, 0), CellCost::BLOCKED).expect("wall");
        grid.set_base_cost(Cell::new(x, 17), CellCost::BLOCKED).expect("wall");
    }
    for y in 0..18_i32 {
        grid.set_base_cost(Cell::new(0, y), CellCost::BLOCKED).expect("wall");
        grid.set_base_cost(Cell::new(23, y), CellCost::BLOCKED).expect("wall");
        if !(4..=6).contains(&y) && !(11..=13).contains(&y) {
            grid.set_base_cost(Cell::new(12, y), CellCost::BLOCKED).expect("divider");
        }
    }

    let exit_north = GoalRegion::zone(Footprint::new(Cell::new(20, 3), 2, 3).expect("2x3"));
    let exit_south = GoalRegion::zone(Footprint::new(Cell::new(20, 12), 2, 3).expect("2x3"));
    let flow_spec = FlowSpec::multi(vec![exit_north, exit_south])
        .with_topology(Topology::EightWayNoCornerCut)
        .with_tie_break(TieBreak::RowMajor);

    let mut scratch = PathScratch::new();
    let mut cache = FlowFieldCache::new(4);
    let mut last_flow_epoch: Option<NavEpoch> = None;
    let mut flow_rebuilds = 0_usize;
    let mut replans = 0_usize;
    let mut moves_completed = 0_usize;

    let agent_2x2 = AgentFootprint::square(2).expect("2x2");
    let mut single_agents = [
        SingleTrackedAgent {
            id: 1,
            pos: Cell::new(2, 5),
            goal: exit_north,
            footprint: AgentFootprint::UNIT,
            topology: Topology::FourWay,
            path: None,
            step_idx: 0,
        },
        SingleTrackedAgent {
            id: 2,
            pos: Cell::new(2, 12),
            goal: exit_south,
            footprint: AgentFootprint::UNIT,
            topology: Topology::EightWayNoCornerCut,
            path: None,
            step_idx: 0,
        },
        SingleTrackedAgent {
            id: 3,
            pos: Cell::new(4, 4),
            goal: exit_north,
            footprint: agent_2x2,
            topology: Topology::FourWay,
            path: None,
            step_idx: 0,
        },
        SingleTrackedAgent {
            id: 4,
            pos: Cell::new(4, 11),
            goal: exit_south,
            footprint: agent_2x2,
            topology: Topology::EightWayNoCornerCut,
            path: None,
            step_idx: 0,
        },
    ];

    // 16 continuous-space agents starting in the west wing (cx <= 8 -> well west of x = 12 at tick 4).
    let cell_scale = 16_u32;
    let mut flow_agents = Vec::with_capacity(16);
    for idx in 0..16_i32 {
        let cx = 2 + (idx % 4) * 2;
        let cy = 3 + (idx / 4) * 3;
        flow_agents.push(AvoidanceAgent {
            id: (idx + 1) as u64,
            pos: Point::new(cx * 16 + 8, cy * 16 + 8),
            desired_velocity: Point::new(0, 0),
            radius: 4,
            max_speed: 4,
            priority: (idx % 3) as u8,
        });
    }

    // 6 discrete grid crowd agents confined to the south doorway region (y = 11..=13),
    // cleanly disjoint from the north doorway dynamic_block (y = 4..=5).
    let mut discrete_agents = [
        DiscreteTrackedAgent {
            id: 1,
            pos: Cell::new(9, 11),
            prev_pos: None,
            goal: Cell::new(16, 11),
            wait_ticks: 0,
            can_move: true,
        },
        DiscreteTrackedAgent {
            id: 2,
            pos: Cell::new(15, 11),
            prev_pos: None,
            goal: Cell::new(9, 11),
            wait_ticks: 0,
            can_move: true,
        },
        DiscreteTrackedAgent {
            id: 3,
            pos: Cell::new(10, 12),
            prev_pos: None,
            goal: Cell::new(17, 12),
            wait_ticks: 0,
            can_move: true,
        },
        DiscreteTrackedAgent {
            id: 4,
            pos: Cell::new(14, 12),
            prev_pos: None,
            goal: Cell::new(9, 12),
            wait_ticks: 0,
            can_move: true,
        },
        DiscreteTrackedAgent {
            id: 5,
            pos: Cell::new(10, 13),
            prev_pos: None,
            goal: Cell::new(16, 13),
            wait_ticks: 0,
            can_move: true,
        },
        DiscreteTrackedAgent {
            id: 6,
            pos: Cell::new(16, 13),
            prev_pos: Some(Cell::new(16, 13)),
            goal: Cell::new(16, 13),
            wait_ticks: 0,
            can_move: false,
        },
    ];

    let dynamic_block = Footprint::square(Cell::new(12, 4), 2).expect("2x2 north gate block");
    let smoke_zone = Footprint::new(Cell::new(14, 4), 4, 3).expect("smoke");

    let mut sample_cells = Vec::new();
    let mut sample_out = Vec::new();
    let mut avoid_out = Vec::new();
    let mut crowd_out = Vec::new();
    let mut tick_hashes = Vec::with_capacity(60);

    for tick in 0..60_u64 {
        match tick {
            4 => {
                // At tick 4 every west-wing agent has x <= 9, so dropping a 2x2 block at [12..=13, 4..=5]
                // never lands on top of an existing agent.
                assert!(flow_agents.iter().all(|a| !dynamic_block.contains(Cell::new(a.pos.x / 16, a.pos.y / 16))));
                grid.apply_deltas(&[
                    ObstacleDelta { footprint: dynamic_block, op: ObstacleOp::AddBlocker },
                    ObstacleDelta { footprint: smoke_zone, op: ObstacleOp::AddCostPenalty(5) },
                ])
                .expect("tick 4 deltas");
            }
            24 => {
                grid.apply_deltas(&[ObstacleDelta { footprint: dynamic_block, op: ObstacleOp::RemoveBlocker }])
                    .expect("tick 24 deltas");
            }
            36 => {
                grid.apply_deltas(&[ObstacleDelta { footprint: smoke_zone, op: ObstacleOp::RemoveCostPenalty(5) }])
                    .expect("tick 36 deltas");
            }
            48 => {
                grid.reset_for_generation(2);
                cache.prune_stale(&grid);
            }
            _ => {}
        }

        let mut digest = Fnv1a64::new();
        digest.write_u64(tick);
        digest.write_u64(grid.world_generation());
        digest.write_u64(grid.revision().0);

        // 1. Update single-agent routes via replan_if_needed.
        for tracked in &mut single_agents {
            let req = PathRequest::single(tracked.pos, tracked.goal)
                .with_topology(tracked.topology)
                .with_agent(tracked.footprint);
            let (status, maybe_outcome) = replan_if_needed(
                &grid,
                tracked.pos,
                &req,
                tracked.path.as_ref(),
                tracked.step_idx,
                0,
                None,
                InvalidationPolicy::PathAffected { lookahead: 0 },
                &mut scratch,
            )
            .expect("replan valid");
            if let Some(outcome) = maybe_outcome {
                replans += 1;
                match outcome {
                    PathOutcome::Found(new_path) => {
                        tracked.path = Some(new_path);
                        tracked.step_idx = 0;
                    }
                    PathOutcome::AlreadyAtGoal { .. } | PathOutcome::Unreachable { .. } => {
                        tracked.path = None;
                        tracked.step_idx = 0;
                    }
                }
            }
            if status != PlanStatus::Arrived
                && let Some(path) = &tracked.path
                && tracked.step_idx < path.steps.len()
            {
                let next_cell = path.steps[tracked.step_idx];
                if grid.can_stand(next_cell, tracked.footprint) {
                    tracked.pos = next_cell;
                    tracked.step_idx += 1;
                    moves_completed += 1;
                }
            }
            digest.write_u64(tracked.id);
            digest.write_cell(tracked.pos);
            digest.write_u64(tracked.step_idx as u64);
        }

        // 2. Sample shared FlowField and advance continuous agents via LocalAvoidance::solve_on_grid.
        {
            let field = cache.get_or_build(&grid, &flow_spec).expect("flow field");
            if last_flow_epoch != Some(field.epoch()) {
                last_flow_epoch = Some(field.epoch());
                flow_rebuilds += 1;
            }
            sample_cells.clear();
            for agent in &flow_agents {
                sample_cells.push(Cell::new(agent.pos.x / 16, agent.pos.y / 16));
            }
            field.sample_batch(&sample_cells, &mut sample_out).expect("sample batch");
        }
        for (agent, &sample) in flow_agents.iter_mut().zip(sample_out.iter()) {
            agent.desired_velocity = match sample {
                FlowSample::Move { next, .. } => {
                    let target = Point::new(next.x * 16 + 8, next.y * 16 + 8);
                    let dx = target.x - agent.pos.x;
                    let dy = target.y - agent.pos.y;
                    Point::new(dx.clamp(-4, 4), dy.clamp(-4, 4))
                }
                FlowSample::AtGoal | FlowSample::Unreachable => Point::new(0, 0),
            };
        }
        let avoid_cfg = AvoidanceConfig {
            bounds_min: Point::new(0, 0),
            bounds_max: Point::new(size.width as i32 * 16 - 1, size.height as i32 * 16 - 1),
            cell_size: 16,
            neighbor_radius: 14,
            max_neighbors: 6,
            separation_weight: 60,
            coincident_salt: tick ^ 0x51A7_CAFE,
        };
        LocalAvoidance::solve_on_grid(&avoid_cfg, &grid, cell_scale, &flow_agents, &mut avoid_out)
            .expect("solve_on_grid");
        let avoid_map = index_avoidance_by_id(&avoid_out);
        for agent in &mut flow_agents {
            let res = avoid_map[&agent.id];
            let cell = Cell::new(res.next_pos.x / 16, res.next_pos.y / 16);
            assert!(grid.cell_cost(cell).expect("valid").is_passable());
            if res.next_pos != agent.pos {
                moves_completed += 1;
            }
            agent.pos = res.next_pos;
            digest.write_u64(res.id);
            digest.write_point(res.next_pos);
            digest.write_point(res.velocity);
            digest.write_u64(u64::from(res.neighbors_considered));
            digest.write_u64(u64::from(res.crowded));
        }

        // 3. Advance discrete grid crowd via resolve_grid_crowd.
        let mut crowd_agents = Vec::with_capacity(discrete_agents.len());
        for d in &discrete_agents {
            let desired_next = if !d.can_move || d.pos == d.goal {
                None
            } else {
                match find_path(&grid, &PathRequest::single(d.pos, GoalRegion::cell(d.goal)), &mut scratch)
                    .expect("discrete path")
                {
                    PathOutcome::Found(p) => Some(p.steps[0]),
                    PathOutcome::AlreadyAtGoal { .. } | PathOutcome::Unreachable { .. } => None,
                }
            };
            crowd_agents.push(GridStepAgent {
                id: d.id,
                pos: d.pos,
                prev_pos: d.prev_pos,
                desired_next,
                goal: Some(d.goal),
                wait_ticks: d.wait_ticks,
                priority: if d.can_move { 1 } else { 5 },
                can_move: d.can_move,
            });
        }
        let crowd_cfg = GridCrowdConfig { step_salt: tick ^ 0xC0DE_1234, ..GridCrowdConfig::default() };
        resolve_grid_crowd(&grid, &crowd_cfg, &crowd_agents, &mut crowd_out).expect("resolve crowd");
        let crowd_map = index_crowd_by_id(&crowd_out);
        for d in &mut discrete_agents {
            match crowd_map[&d.id] {
                GridStepAction::Step(to) | GridStepAction::Swap { to, .. } => {
                    d.prev_pos = Some(d.pos);
                    d.pos = to;
                    d.wait_ticks = 0;
                    moves_completed += 1;
                }
                GridStepAction::Wait | GridStepAction::Replan => {
                    d.wait_ticks = d.wait_ticks.saturating_add(1);
                }
                GridStepAction::SettleNearby(cell) => {
                    digest.write_cell(cell);
                    d.goal = cell;
                    d.wait_ticks = 0;
                }
            }
            digest.write_cell(d.pos);
        }

        // 4. Periodic group slot assignment folded into the tick digest.
        if tick.is_multiple_of(20) {
            let origins: Vec<GroupAgentOrigin> =
                single_agents.iter().map(|s| GroupAgentOrigin { id: s.id, origin: s.pos }).collect();
            let slots = assign_group_slots(
                &grid,
                Cell::new(18, 8),
                &origins,
                Topology::FourWay,
                AgentFootprint::UNIT,
                TieBreak::RowMajor,
            )
            .expect("group slots");
            for item in index_slots_by_id(&slots).values() {
                digest.write_u64(item.id);
                digest.write_cell(item.slot);
                digest.write_u64(u64::from(item.reachable));
            }
        }

        tick_hashes.push(digest.finish());
    }

    DynamicScenarioReport { tick_hashes, replans, flow_rebuilds, moves_completed }
}

#[test]
fn independent_complex_dynamic_runs_match_per_tick_digest() {
    let run_a = run_complex_dynamic_scenario();
    let run_b = run_complex_dynamic_scenario();

    assert_eq!(run_a.tick_hashes.len(), 60);
    assert_eq!(run_a.tick_hashes, run_b.tick_hashes, "independent runs must match on every single tick digest");
    assert_eq!(run_a.replans, run_b.replans);
    assert_eq!(run_a.flow_rebuilds, run_b.flow_rebuilds);
    assert_eq!(run_a.moves_completed, run_b.moves_completed);

    assert!(run_a.replans >= 4, "scenario must trigger initial planning and dynamic replans");
    assert!(run_a.flow_rebuilds >= 4, "scenario must trigger dynamic delta and generation flow rebuilds");
    assert!(run_a.moves_completed > 200, "scenario must exhibit substantial agent progress");
}
