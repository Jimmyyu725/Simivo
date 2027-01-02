//! Round 7 independent black-box and adversarial verification suite for `simivo-navigation`.
//!
//! Uses only the frozen public API exported from `simivo_navigation::*` with zero
//! references to internal modules or game-specific types.

#![forbid(unsafe_code)]

use std::collections::{BTreeMap, BTreeSet};

use simivo_navigation::{
    AgentFootprint, AvoidanceAgent, AvoidanceConfig, AvoidanceResult, Cell, CellCost, FlowField, FlowFieldCache,
    FlowSample, FlowSpec, FlowStatus, Footprint, GoalRegion, GridCrowdConfig, GridSize, GridStepAction, GridStepAgent,
    GridStepDecision, GroupAgentOrigin, GroupSlotAssignment, InvalidationPolicy, LocalAvoidance, MAX_CELL_COST,
    MAX_NAV_CELLS, NAVIGATION_API_VERSION, NavError, NavGrid, NavPath, NavRevision, OCTILE_CARDINAL_SCALE,
    OCTILE_DIAGONAL_SCALE, ObstacleDelta, ObstacleOp, PathFailure, PathOutcome, PathRequest, PathScratch, PlanStatus,
    Point, ReachMetric, ReplanReason, StartPolicy, TieBreak, Topology, assign_group_slots, find_path, replan_if_needed,
    resolve_grid_crowd, validate_path,
};

// ---------------------------------------------------------------------------
// Shared Black-Box Helpers
// ---------------------------------------------------------------------------

fn grid_from_ascii(rows: &[&str], world_generation: u64) -> NavGrid {
    assert!(!rows.is_empty(), "ASCII grid must have at least one row");
    let width = rows[0].len() as u32;
    let height = rows.len() as u32;
    let size = GridSize::new(width, height).expect("valid ASCII grid dimensions");
    let mut costs = Vec::with_capacity(size.cell_count());
    for row in rows {
        assert_eq!(row.len() as u32, width, "all ASCII rows must have equal width");
        for ch in row.chars() {
            let cost = match ch {
                '.' => CellCost::UNIT,
                '#' => CellCost::BLOCKED,
                '1'..='9' => CellCost::passable(ch.to_digit(10).expect("ASCII digit")).expect("digit cost valid"),
                other => panic!("unexpected ASCII map tile '{other}'"),
            };
            costs.push(cost);
        }
    }
    NavGrid::from_base_costs(size, costs, world_generation).expect("valid base costs")
}

fn delta(footprint: Footprint, op: ObstacleOp) -> ObstacleDelta {
    ObstacleDelta { footprint, op }
}

fn assert_valid_step(grid: &NavGrid, from: Cell, to: Cell, topology: Topology, agent: AgentFootprint) -> u64 {
    let dx = to.x - from.x;
    let dy = to.y - from.y;
    assert!(dx.abs() <= 1 && dy.abs() <= 1 && (dx != 0 || dy != 0), "non-adjacent step {from:?} -> {to:?}");
    match topology {
        Topology::FourWay => {
            assert_eq!(dx.abs() + dy.abs(), 1, "diagonal step {from:?} -> {to:?} is illegal under FourWay");
        }
        Topology::EightWayNoCornerCut => {
            if dx != 0 && dy != 0 {
                let ortho_x = Cell::new(from.x + dx, from.y);
                let ortho_y = Cell::new(from.x, from.y + dy);
                assert!(
                    grid.can_stand(ortho_x, agent) && grid.can_stand(ortho_y, agent),
                    "corner-cutting step {from:?} -> {to:?} across blocked intermediate anchor {ortho_x:?} or {ortho_y:?}"
                );
            }
        }
    }
    let fp = agent.at(to);
    assert!(grid.size().contains_footprint(fp), "step footprint {fp:?} exceeds grid bounds {:?}", grid.size());
    let mut expected_enter = 0_u32;
    for covered in fp.cells() {
        let cell_cost = grid.cell_cost(covered).expect("covered cell in bounds");
        assert!(cell_cost.is_passable(), "step {to:?} enters blocked cell {covered:?}");
        expected_enter = expected_enter.max(cell_cost.raw());
    }
    let enter_cost = grid.footprint_enter_cost(to, agent).expect("passable anchor must return Some(enter_cost)");
    assert_eq!(enter_cost, expected_enter, "footprint_enter_cost must equal max covered cell cost");
    topology.step_cost(dx, dy, enter_cost)
}

fn assert_path_valid(grid: &NavGrid, start: Cell, req: &PathRequest, path: &NavPath) {
    assert_eq!(path.epoch, grid.epoch(), "path epoch must match grid epoch");
    assert_eq!(path.topology, req.topology, "path topology must match request");
    assert_eq!(path.agent_footprint, req.agent_footprint, "path agent footprint must match request");
    assert!(!path.steps.is_empty(), "Found path must contain at least one step");

    let mut cur = start;
    let mut total = 0_u64;
    for &step in &path.steps {
        total += assert_valid_step(grid, cur, step, req.topology, req.agent_footprint);
        cur = step;
    }
    assert_eq!(path.total_cost, total, "reported total_cost must match sum of exact step costs");
    assert!(
        req.goals.iter().any(|g| g.satisfied_by(cur, req.agent_footprint)),
        "final step {cur:?} must satisfy at least one GoalRegion"
    );
}

fn expect_found(outcome: PathOutcome) -> NavPath {
    match outcome {
        PathOutcome::Found(path) => path,
        other => panic!("expected PathOutcome::Found, got {other:?}"),
    }
}

fn decision_map(decisions: &[GridStepDecision]) -> BTreeMap<u64, GridStepAction> {
    let mut map = BTreeMap::new();
    for d in decisions {
        assert!(map.insert(d.id, d.action).is_none(), "duplicate decision for agent id {}", d.id);
    }
    map
}

fn avoidance_map(results: &[AvoidanceResult]) -> BTreeMap<u64, AvoidanceResult> {
    let mut map = BTreeMap::new();
    for &r in results {
        assert!(map.insert(r.id, r).is_none(), "duplicate avoidance result for agent id {}", r.id);
    }
    map
}

fn slot_map(assignments: &[GroupSlotAssignment]) -> BTreeMap<u64, (Cell, bool)> {
    let mut map = BTreeMap::new();
    for &a in assignments {
        assert!(map.insert(a.id, (a.slot, a.reachable)).is_none(), "duplicate slot assignment for agent id {}", a.id);
    }
    map
}

fn footprints_overlap(a: Footprint, b: Footprint) -> bool {
    let ax0 = i64::from(a.origin.x);
    let ay0 = i64::from(a.origin.y);
    let ax1 = ax0 + i64::from(a.width);
    let ay1 = ay0 + i64::from(a.height);
    let bx0 = i64::from(b.origin.x);
    let by0 = i64::from(b.origin.y);
    let bx1 = bx0 + i64::from(b.width);
    let by1 = by0 + i64::from(b.height);
    ax0 < bx1 && bx0 < ax1 && ay0 < by1 && by0 < ay1
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct SimGridAgent {
    id: u64,
    pos: Cell,
    prev_pos: Option<Cell>,
    goal: Cell,
    wait_ticks: u16,
    priority: u8,
    history: Vec<Cell>,
}

/// Drive a group of grid agents to their destinations through `resolve_grid_crowd`
/// and `find_path`, asserting zero overlap, zero wall clipping, no infinite
/// 2-cell oscillation, and completion within `max_ticks`.
fn simulate_grid_corridor_crossing(
    grid: &NavGrid,
    initial: &[(u64, Cell, Cell, u8)],
    config_base: GridCrowdConfig,
    max_ticks: u32,
) -> (u32, Vec<(u64, Cell)>) {
    let mut agents: Vec<SimGridAgent> = initial
        .iter()
        .map(|&(id, start, goal, priority)| SimGridAgent {
            id,
            pos: start,
            prev_pos: None,
            goal,
            wait_ticks: 0,
            priority,
            history: vec![start],
        })
        .collect();

    let mut scratch = PathScratch::with_capacity(grid.size().cell_count());
    let mut decisions = Vec::new();
    let mut force_detour: BTreeSet<u64> = BTreeSet::new();
    let mut completed_tick = None;

    for tick in 0..max_ticks {
        if agents.iter().all(|a| a.pos == a.goal) {
            completed_tick = Some(tick);
            break;
        }

        let occupied: BTreeSet<Cell> = agents.iter().map(|a| a.pos).collect();
        let mut step_inputs = Vec::with_capacity(agents.len());

        for agent in &agents {
            let desired_next = if agent.pos == agent.goal {
                None
            } else {
                let req = PathRequest::single(agent.pos, GoalRegion::cell(agent.goal))
                    .with_topology(config_base.topology)
                    .with_tie_break(config_base.tie_break);
                let outcome = if force_detour.contains(&agent.id) {
                    let mut temp = grid.clone();
                    let deltas: Vec<ObstacleDelta> = occupied
                        .iter()
                        .copied()
                        .filter(|&c| c != agent.pos && c != agent.goal)
                        .map(|c| delta(Footprint::single(c), ObstacleOp::AddCostPenalty(8)))
                        .collect();
                    if !deltas.is_empty() {
                        temp.apply_deltas(&deltas).expect("valid temporary penalty deltas");
                    }
                    find_path(&temp, &req, &mut scratch).expect("valid crowd detour path query")
                } else {
                    find_path(grid, &req, &mut scratch).expect("valid crowd path query")
                };
                match outcome {
                    PathOutcome::Found(path) => path.steps.first().copied(),
                    PathOutcome::AlreadyAtGoal { .. } | PathOutcome::Unreachable { .. } => None,
                }
            };
            step_inputs.push(GridStepAgent {
                id: agent.id,
                pos: agent.pos,
                prev_pos: agent.prev_pos,
                desired_next,
                goal: Some(agent.goal),
                wait_ticks: agent.wait_ticks,
                priority: agent.priority,
                can_move: true,
            });
        }

        let tick_cfg = GridCrowdConfig { step_salt: config_base.step_salt ^ u64::from(tick), ..config_base };
        resolve_grid_crowd(grid, &tick_cfg, &step_inputs, &mut decisions).expect("crowd resolution succeeds");
        let decs = decision_map(&decisions);
        assert_eq!(decs.len(), agents.len(), "every agent must receive a decision");

        // Validate mutual swap consistency before applying positions.
        let pos_by_id: BTreeMap<u64, Cell> = agents.iter().map(|a| (a.id, a.pos)).collect();
        for (&id, &action) in &decs {
            if let GridStepAction::Swap { to, with_agent } = action {
                let my_pos = pos_by_id[&id];
                let partner_pos = *pos_by_id.get(&with_agent).expect("swap partner exists");
                assert_eq!(to, partner_pos, "swap destination must be partner's current cell");
                assert_eq!(
                    decs.get(&with_agent).copied(),
                    Some(GridStepAction::Swap { to: my_pos, with_agent: id }),
                    "swap must be reciprocal between {id} and {with_agent}"
                );
            }
        }

        force_detour.clear();
        for agent in &mut agents {
            let action = decs[&agent.id];
            match action {
                GridStepAction::Step(next) => {
                    assert_valid_step(grid, agent.pos, next, config_base.topology, AgentFootprint::UNIT);
                    agent.prev_pos = Some(agent.pos);
                    agent.pos = next;
                    agent.wait_ticks = 0;
                }
                GridStepAction::Swap { to, .. } => {
                    assert_valid_step(grid, agent.pos, to, config_base.topology, AgentFootprint::UNIT);
                    agent.prev_pos = Some(agent.pos);
                    agent.pos = to;
                    agent.wait_ticks = 0;
                }
                GridStepAction::Wait => {
                    agent.wait_ticks = agent.wait_ticks.saturating_add(1);
                }
                GridStepAction::SettleNearby(cell) => {
                    assert!(
                        grid.cell_cost(cell).expect("settle cell in bounds").is_passable(),
                        "SettleNearby must pick a passable cell"
                    );
                    agent.goal = cell;
                    agent.wait_ticks = 0;
                }
                GridStepAction::Replan => {
                    force_detour.insert(agent.id);
                    agent.wait_ticks = agent.wait_ticks.saturating_add(1);
                }
            }
            agent.history.push(agent.pos);

            // Guard against infinite 2-cell ping-pong oscillation (A -> B -> A -> B -> A -> B -> A -> B).
            let len = agent.history.len();
            if len >= 8 {
                let tail = &agent.history[len - 8..];
                let alternating = tail[0] != tail[1]
                    && tail[0] == tail[2]
                    && tail[2] == tail[4]
                    && tail[4] == tail[6]
                    && tail[1] == tail[3]
                    && tail[3] == tail[5]
                    && tail[5] == tail[7];
                assert!(
                    !alternating,
                    "agent {} fell into 2-cell oscillation loop between {:?} and {:?} at tick {tick}",
                    agent.id, tail[0], tail[1]
                );
            }
        }

        // Strict post-tick invariants: zero overlap and zero wall clipping.
        let mut seen_cells = BTreeSet::new();
        for agent in &agents {
            assert!(
                grid.cell_cost(agent.pos).expect("agent in bounds").is_passable(),
                "agent {} clipped into blocked cell {:?} at tick {tick}",
                agent.id,
                agent.pos
            );
            assert!(seen_cells.insert(agent.pos), "two agents overlapped on cell {:?} at tick {tick}", agent.pos);
        }
    }

    let ticks_used = completed_tick.unwrap_or_else(|| {
        let positions: Vec<_> = agents.iter().map(|a| (a.id, a.pos, a.goal)).collect();
        panic!("corridor crossing did not complete within {max_ticks} ticks: {positions:?}");
    });
    let final_positions = agents.iter().map(|a| (a.id, a.pos)).collect();
    (ticks_used, final_positions)
}

// ---------------------------------------------------------------------------
// 1. Normal Pathfinding, Footprints, Reach Metrics & Corner-Cutting Ban
// ---------------------------------------------------------------------------

#[test]
fn four_way_and_eight_way_weighted_cost_scaling_exact() {
    assert_eq!(NAVIGATION_API_VERSION, 1);

    // Direct east path (0,1)->(1,1)->(2,1)->(3,1) hits a cost-9 swamp at (1,1) and (2,1).
    // Detouring north through cost-1 cells is cheaper under FourWay; weighted diagonal
    // costs under EightWayNoCornerCut must use exact 10*c and 14*c scaling.
    let grid = grid_from_ascii(
        &[
            "....", // y = 0
            "5992", // y = 1: start (0,1) has cost 5 (never charged on start), goal (3,1) has cost 2
            "####", // y = 2
        ],
        1,
    );
    let mut scratch = PathScratch::new();

    // FourWay: (0,1) -> (0,0)[1] -> (1,0)[1] -> (2,0)[1] -> (3,0)[1] -> (3,1)[2] = 6.
    // Direct east would be 9 + 9 + 2 = 20.
    let req4 = PathRequest::single(Cell::new(0, 1), GoalRegion::cell(Cell::new(3, 1)))
        .with_topology(Topology::FourWay)
        .with_tie_break(TieBreak::RowMajor);
    let path4 = expect_found(find_path(&grid, &req4, &mut scratch).expect("FourWay weighted query"));
    assert_path_valid(&grid, req4.start, &req4, &path4);
    assert_eq!(path4.total_cost, 6);
    assert_eq!(path4.steps, vec![Cell::new(0, 0), Cell::new(1, 0), Cell::new(2, 0), Cell::new(3, 0), Cell::new(3, 1),]);

    // EightWayNoCornerCut on the same grid:
    // (0,1) -> (1,0)[14*1] -> (2,0)[10*1] -> (3,1)[14*2] = 14 + 10 + 28 = 52.
    // Notice (0,1)->(1,0) is legal because both (0,0) and (1,1) are passable, and
    // (2,0)->(3,1) is legal because both (3,0) and (2,1) are passable!
    let req8 = PathRequest::single(Cell::new(0, 1), GoalRegion::cell(Cell::new(3, 1)))
        .with_topology(Topology::EightWayNoCornerCut)
        .with_tie_break(TieBreak::RowMajor);
    let path8 = expect_found(find_path(&grid, &req8, &mut scratch).expect("EightWay weighted query"));
    assert_path_valid(&grid, req8.start, &req8, &path8);
    assert_eq!(path8.total_cost, OCTILE_DIAGONAL_SCALE + OCTILE_CARDINAL_SCALE + OCTILE_DIAGONAL_SCALE * 2);
    assert_eq!(path8.steps, vec![Cell::new(1, 0), Cell::new(2, 0), Cell::new(3, 1)]);

    // Verify exact weighted octile cost when entering a cost-3 cell diagonally vs cardinally.
    let weighted = grid_from_ascii(
        &[
            ".3.", // y = 0
            "#1#", // y = 1
        ],
        1,
    );
    let req_w = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(2, 0)))
        .with_topology(Topology::EightWayNoCornerCut);
    let path_w = expect_found(find_path(&weighted, &req_w, &mut scratch).expect("weighted cardinal query"));
    assert_path_valid(&weighted, req_w.start, &req_w, &path_w);
    // (0,0)->(1,1) is forbidden because (0,1) is blocked, so it MUST take cardinal (0,0)->(1,0)->(2,0).
    assert_eq!(path_w.steps, vec![Cell::new(1, 0), Cell::new(2, 0)]);
    assert_eq!(path_w.total_cost, OCTILE_CARDINAL_SCALE * 3 + OCTILE_CARDINAL_SCALE);
}

#[test]
fn eight_way_forbids_corner_cutting_across_single_and_diagonal_walls() {
    // Part A: Single orthogonal wall at (1,0) must prevent diagonal (0,0) -> (1,1).
    let single_corner = grid_from_ascii(
        &[
            ".#.", // (1,0) blocked
            "...", // (0,1) open
        ],
        1,
    );
    let mut scratch = PathScratch::new();
    let req = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(1, 1)))
        .with_topology(Topology::EightWayNoCornerCut);
    let path = expect_found(find_path(&single_corner, &req, &mut scratch).expect("single corner query"));
    assert_path_valid(&single_corner, req.start, &req, &path);
    assert_eq!(path.steps, vec![Cell::new(0, 1), Cell::new(1, 1)]);
    assert_eq!(path.total_cost, OCTILE_CARDINAL_SCALE * 2);

    // Verify NavGrid::neighbors and predecessors directly exclude corner-cutting diagonals.
    let mut nbrs = Vec::new();
    single_corner.neighbors(
        Cell::new(0, 0),
        Topology::EightWayNoCornerCut,
        AgentFootprint::UNIT,
        TieBreak::RowMajor,
        &mut nbrs,
    );
    assert_eq!(nbrs, vec![(Cell::new(0, 1), OCTILE_CARDINAL_SCALE)]);

    let mut preds = Vec::new();
    single_corner.predecessors(
        Cell::new(1, 1),
        Topology::EightWayNoCornerCut,
        AgentFootprint::UNIT,
        TieBreak::RowMajor,
        &mut preds,
    );
    assert!(
        !preds.iter().any(|&(c, _)| c == Cell::new(0, 0)),
        "predecessors of (1,1) must not include corner-cutting (0,0)"
    );
    assert!(preds.iter().any(|&(c, cost)| c == Cell::new(0, 1) && cost == OCTILE_CARDINAL_SCALE));

    // Part B: Diagonal checkerboard barrier completely disconnects (0,0) from (2,2).
    let checkerboard = grid_from_ascii(
        &[
            ".#.", // y = 0
            "#..", // y = 1: (1,0) and (0,1) form a diagonal wall isolating (0,0)
            "...", // y = 2
        ],
        1,
    );
    let req_disc = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(2, 2)))
        .with_topology(Topology::EightWayNoCornerCut);
    let outcome = find_path(&checkerboard, &req_disc, &mut scratch).expect("checkerboard query");
    assert_eq!(outcome, PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch: checkerboard.epoch() });
}

#[test]
fn tie_break_row_major_and_cardinal_clockwise_exact_paths() {
    let grid = NavGrid::open(GridSize::new(5, 5).expect("valid 5x5 grid"));
    let mut scratch = PathScratch::new();

    // FourWay: (2,0) -> (0,2) has equal-cost optimal options W (-1,0) vs S (0,1).
    // RowMajor order: N, W, E, S -> picks W first: (1,0), (0,0), (0,1), (0,2).
    // CardinalClockwise order: N, E, S, W -> picks S first: (2,1), (2,2), (1,2), (0,2).
    let req4_rm = PathRequest::single(Cell::new(2, 0), GoalRegion::cell(Cell::new(0, 2)))
        .with_topology(Topology::FourWay)
        .with_tie_break(TieBreak::RowMajor);
    let path4_rm = expect_found(find_path(&grid, &req4_rm, &mut scratch).expect("FourWay RowMajor"));
    assert_path_valid(&grid, req4_rm.start, &req4_rm, &path4_rm);
    assert_eq!(path4_rm.steps, vec![Cell::new(1, 0), Cell::new(0, 0), Cell::new(0, 1), Cell::new(0, 2)]);
    assert_eq!(path4_rm.total_cost, 4);

    let req4_cw = req4_rm.with_tie_break(TieBreak::CardinalClockwise);
    let path4_cw = expect_found(find_path(&grid, &req4_cw, &mut scratch).expect("FourWay CardinalClockwise"));
    assert_path_valid(&grid, req4_cw.start, &req4_cw, &path4_cw);
    assert_eq!(path4_cw.steps, vec![Cell::new(2, 1), Cell::new(2, 2), Cell::new(1, 2), Cell::new(0, 2)]);
    assert_eq!(path4_cw.total_cost, 4);

    // EightWayNoCornerCut: (2,2) -> (0,1) has two 2-hop paths of cost 24:
    //   NW (-1,-1) then W (-1,0): (1,1), (0,1)
    //   W  (-1, 0) then NW (-1,-1): (1,2), (0,1)
    // RowMajor prefers NW (rank 0) over W (rank 3).
    // CardinalClockwise prefers W (rank 3) over NW (rank 7).
    let req8_rm = PathRequest::single(Cell::new(2, 2), GoalRegion::cell(Cell::new(0, 1)))
        .with_topology(Topology::EightWayNoCornerCut)
        .with_tie_break(TieBreak::RowMajor);
    let path8_rm = expect_found(find_path(&grid, &req8_rm, &mut scratch).expect("EightWay RowMajor"));
    assert_path_valid(&grid, req8_rm.start, &req8_rm, &path8_rm);
    assert_eq!(path8_rm.steps, vec![Cell::new(1, 1), Cell::new(0, 1)]);
    assert_eq!(path8_rm.total_cost, OCTILE_DIAGONAL_SCALE + OCTILE_CARDINAL_SCALE);

    let req8_cw = req8_rm.with_tie_break(TieBreak::CardinalClockwise);
    let path8_cw = expect_found(find_path(&grid, &req8_cw, &mut scratch).expect("EightWay CardinalClockwise"));
    assert_path_valid(&grid, req8_cw.start, &req8_cw, &path8_cw);
    assert_eq!(path8_cw.steps, vec![Cell::new(1, 2), Cell::new(0, 1)]);
    assert_eq!(path8_cw.total_cost, OCTILE_CARDINAL_SCALE + OCTILE_DIAGONAL_SCALE);
}

#[test]
fn agent_footprint_2x2_clearance_cost_and_corner_cut_ban() {
    // Wall at x = 3 has a 1-cell gap at y = 1 (too narrow for 2x2) and a 2-cell gap at y = 4..=5.
    // Cell (4, 4) has weight 4, so a 2x2 anchor covering (4, 4) must incur enter_cost = 4.
    let grid = grid_from_ascii(
        &[
            "...#....", // y = 0
            "........", // y = 1: 1-cell gap at (3,1)
            "...#....", // y = 2
            "...#....", // y = 3
            "....4...", // y = 4: 2-cell gap at (3,4)-(3,5); (4,4) has cost 4
            "........", // y = 5
            "...#....", // y = 6
        ],
        1,
    );
    let fp2 = AgentFootprint::square(2).expect("valid 2x2 footprint");

    // Border clearance: anchors on the last column or bottom row cannot hold a 2x2 footprint.
    assert!(!grid.can_stand(Cell::new(7, 0), fp2));
    assert!(!grid.can_stand(Cell::new(0, 6), fp2));
    assert!(grid.can_stand(Cell::new(6, 5), fp2));
    assert_eq!(grid.footprint_enter_cost(Cell::new(3, 4), fp2), Some(4));
    assert_eq!(grid.footprint_enter_cost(Cell::new(3, 1), fp2), None);

    let mut scratch = PathScratch::new();
    let req = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(5, 0)))
        .with_topology(Topology::FourWay)
        .with_agent(fp2);
    let path = expect_found(find_path(&grid, &req, &mut scratch).expect("2x2 path query"));
    assert_path_valid(&grid, req.start, &req, &path);

    // Must cross x = 3 at y = 4 (only 2-cell-tall gap), never y = 1.
    assert!(path.steps.contains(&Cell::new(3, 4)), "2x2 agent must use the 2-cell gap at (3,4)");
    assert!(!path.steps.contains(&Cell::new(3, 1)), "2x2 agent must not squeeze through 1-cell gap");

    // 2x2 corner-cutting ban: anchor (0,0) and (1,1) are both passable, but (2,0) is blocked,
    // which blocks intermediate anchor (1,0) and must forbid diagonal step (0,0) -> (1,1).
    let corner2 = grid_from_ascii(
        &[
            "..#.", // (2,0) blocked -> anchor (1,0) invalid for 2x2
            "....", "....",
        ],
        1,
    );
    let mut nbrs = Vec::new();
    corner2.neighbors(Cell::new(0, 0), Topology::EightWayNoCornerCut, fp2, TieBreak::RowMajor, &mut nbrs);
    assert!(
        !nbrs.iter().any(|&(c, _)| c == Cell::new(1, 1)),
        "2x2 diagonal (0,0)->(1,1) must be forbidden when intermediate anchor (1,0) hits blocked (2,0)"
    );
    let req_c2 = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(1, 1)))
        .with_topology(Topology::EightWayNoCornerCut)
        .with_agent(fp2);
    let path_c2 = expect_found(find_path(&corner2, &req_c2, &mut scratch).expect("2x2 corner query"));
    assert_path_valid(&corner2, req_c2.start, &req_c2, &path_c2);
    assert_eq!(path_c2.steps, vec![Cell::new(0, 1), Cell::new(1, 1)]);
    assert_eq!(path_c2.total_cost, OCTILE_CARDINAL_SCALE * 2);
}

#[test]
fn goal_region_all_reach_metrics_against_multicell_footprints() {
    let mut grid = NavGrid::open(GridSize::new(12, 12).expect("12x12 grid"));
    let mut scratch = PathScratch::new();

    // Open 2x2 zone at (8,2): compare Exact vs InsideFootprint from (6,3).
    let open_zone = Footprint::square(Cell::new(8, 2), 2).expect("2x2 zone");
    let req_exact =
        PathRequest::single(Cell::new(6, 3), GoalRegion { footprint: open_zone, reach: ReachMetric::Exact });
    let path_exact = expect_found(find_path(&grid, &req_exact, &mut scratch).expect("Exact goal query"));
    assert_path_valid(&grid, req_exact.start, &req_exact, &path_exact);
    assert_eq!(path_exact.steps.last().copied(), Some(Cell::new(8, 2)));
    assert_eq!(path_exact.total_cost, 3);

    let req_inside = PathRequest::single(Cell::new(6, 3), GoalRegion::zone(open_zone));
    let path_inside = expect_found(find_path(&grid, &req_inside, &mut scratch).expect("InsideFootprint query"));
    assert_path_valid(&grid, req_inside.start, &req_inside, &path_inside);
    assert_eq!(path_inside.steps.last().copied(), Some(Cell::new(8, 3)));
    assert_eq!(path_inside.total_cost, 2);

    // Blocked 3x3 building at (5,5)..=(7,7): test Chebyshev, Manhattan, and Euclidean reach.
    let building = Footprint::square(Cell::new(5, 5), 3).expect("3x3 building");
    grid.apply_deltas(&[delta(building, ObstacleOp::AddBlocker)]).expect("place 3x3 building");

    // Diagonal approach from (2,2) under EightWayNoCornerCut:
    // - Chebyshev(1): corner (4,4) has gap (1,1) -> max=1 <= 1 -> stops at (4,4), cost 28.
    let req_cheb = PathRequest::single(Cell::new(2, 2), GoalRegion::chebyshev(building, 1))
        .with_topology(Topology::EightWayNoCornerCut);
    let path_cheb = expect_found(find_path(&grid, &req_cheb, &mut scratch).expect("Chebyshev(1) query"));
    assert_path_valid(&grid, req_cheb.start, &req_cheb, &path_cheb);
    assert_eq!(path_cheb.steps.last().copied(), Some(Cell::new(4, 4)));
    assert_eq!(path_cheb.total_cost, OCTILE_DIAGONAL_SCALE * 2);

    // - Manhattan(1): corner (4,4) has gap 1+1=2 > 1 -> must reach edge cell (4,5) or (5,4), cost 38.
    let req_man = PathRequest::single(Cell::new(2, 2), GoalRegion::manhattan(building, 1))
        .with_topology(Topology::EightWayNoCornerCut);
    let path_man = expect_found(find_path(&grid, &req_man, &mut scratch).expect("Manhattan(1) query"));
    assert_path_valid(&grid, req_man.start, &req_man, &path_man);
    let man_end = path_man.steps.last().copied().expect("non-empty path");
    assert!(man_end == Cell::new(4, 5) || man_end == Cell::new(5, 4));
    assert_eq!(path_man.total_cost, OCTILE_DIAGONAL_SCALE * 2 + OCTILE_CARDINAL_SCALE);

    // - Euclidean(1): corner (4,4) has 1^2+1^2 = 2 > 1 -> must also reach edge cell, cost 38.
    let req_euc1 = PathRequest::single(Cell::new(2, 2), GoalRegion::euclidean(building, 1))
        .with_topology(Topology::EightWayNoCornerCut);
    let path_euc1 = expect_found(find_path(&grid, &req_euc1, &mut scratch).expect("Euclidean(1) query"));
    assert_path_valid(&grid, req_euc1.start, &req_euc1, &path_euc1);
    assert_eq!(path_euc1.total_cost, OCTILE_DIAGONAL_SCALE * 2 + OCTILE_CARDINAL_SCALE);

    // - Euclidean(2): from (0,6) heading east, (3,6) has gap (2,0) -> 4 <= 4, stops at (3,6), cost 30.
    let req_euc2 = PathRequest::single(Cell::new(0, 6), GoalRegion::euclidean(building, 2))
        .with_topology(Topology::EightWayNoCornerCut);
    let path_euc2 = expect_found(find_path(&grid, &req_euc2, &mut scratch).expect("Euclidean(2) query"));
    assert_path_valid(&grid, req_euc2.start, &req_euc2, &path_euc2);
    assert_eq!(path_euc2.steps.last().copied(), Some(Cell::new(3, 6)));
    assert_eq!(path_euc2.total_cost, OCTILE_CARDINAL_SCALE * 3);

    // - 2x2 agent approaching blocked 3x3 building with Manhattan(1):
    //   Anchor (3,5) occupies [3..=4, 5..=6], leaving axis_gap = (1, 0) to building [5..=7, 5..=7].
    let fp2 = AgentFootprint::square(2).expect("2x2 agent");
    let req_2x2 = PathRequest::single(Cell::new(0, 5), GoalRegion::manhattan(building, 1))
        .with_topology(Topology::FourWay)
        .with_agent(fp2);
    let path_2x2 = expect_found(find_path(&grid, &req_2x2, &mut scratch).expect("2x2 Manhattan(1) query"));
    assert_path_valid(&grid, req_2x2.start, &req_2x2, &path_2x2);
    assert_eq!(path_2x2.steps.last().copied(), Some(Cell::new(3, 5)));
    assert_eq!(path_2x2.total_cost, 3);
}

#[test]
fn start_policy_allow_blocked_start_vs_require_passable() {
    // Row 0: (0,0) blocked start, (1,0) blocked wall, (2,0) open
    // Row 1: all open
    let grid = grid_from_ascii(
        &[
            "##.", // (0,0) and (1,0) blocked
            "...", // (0,1), (1,1), (2,1) open
        ],
        1,
    );
    let mut scratch = PathScratch::new();

    // RequirePassable rejects blocked start with PathFailure::StartBlocked.
    let req_strict = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(1, 1)))
        .with_topology(Topology::EightWayNoCornerCut)
        .with_start_policy(StartPolicy::RequirePassable);
    assert_eq!(
        find_path(&grid, &req_strict, &mut scratch).expect("RequirePassable blocked start"),
        PathOutcome::Unreachable { reason: PathFailure::StartBlocked, epoch: grid.epoch() }
    );

    // AllowBlockedStart can step out to (0,1), but MUST NOT corner-cut diagonally to (1,1) across blocked (1,0)!
    let req_allow = req_strict.with_start_policy(StartPolicy::AllowBlockedStart);
    let path = expect_found(find_path(&grid, &req_allow, &mut scratch).expect("AllowBlockedStart query"));
    assert_path_valid(&grid, req_allow.start, &req_allow, &path);
    assert_eq!(path.steps, vec![Cell::new(0, 1), Cell::new(1, 1)]);
    assert_eq!(path.total_cost, OCTILE_CARDINAL_SCALE * 2);

    // AllowBlockedStart returns AlreadyAtGoal if blocked start already satisfies goal.
    let req_at_goal = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(0, 0)))
        .with_start_policy(StartPolicy::AllowBlockedStart);
    assert_eq!(
        find_path(&grid, &req_at_goal, &mut scratch).expect("AllowBlockedStart already at goal"),
        PathOutcome::AlreadyAtGoal { epoch: grid.epoch() }
    );

    // Surrounded blocked start: both (1,0) and (0,1) are blocked while (1,1) is open.
    // Even with AllowBlockedStart + EightWayNoCornerCut, it MUST NOT diagonally clip out!
    let sealed_start = grid_from_ascii(
        &[
            "##.", // (0,0) and (1,0) blocked
            "#..", // (0,1) blocked, (1,1) open
        ],
        1,
    );
    let req_sealed = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(1, 1)))
        .with_topology(Topology::EightWayNoCornerCut)
        .with_start_policy(StartPolicy::AllowBlockedStart);
    let sealed_outcome = find_path(&sealed_start, &req_sealed, &mut scratch).expect("sealed AllowBlockedStart");
    assert!(
        matches!(
            sealed_outcome,
            PathOutcome::Unreachable { reason: PathFailure::Disconnected | PathFailure::StartBlocked, .. }
        ),
        "blocked start boxed in by orthogonal walls must remain Unreachable without corner-cut, got {sealed_outcome:?}"
    );
}

// ---------------------------------------------------------------------------
// 2. Unreachable & Invalid-Input Distinction (Adversarial Negative Cases)
// ---------------------------------------------------------------------------

#[test]
fn invalid_inputs_return_nav_error_without_panicking() {
    // GridSize validation
    assert_eq!(GridSize::new(0, 10), Err(NavError::InvalidGridSize { width: 0, height: 10 }));
    assert_eq!(GridSize::new(10, 0), Err(NavError::InvalidGridSize { width: 10, height: 0 }));
    assert_eq!(GridSize::new(MAX_NAV_CELLS, 2), Err(NavError::InvalidGridSize { width: MAX_NAV_CELLS, height: 2 }));
    assert_eq!(GridSize::new(u32::MAX, 2), Err(NavError::InvalidGridSize { width: u32::MAX, height: 2 }));

    // CellCost validation
    assert_eq!(CellCost::new(MAX_CELL_COST + 1), Err(NavError::CostOutOfRange { cost: MAX_CELL_COST + 1 }));
    assert_eq!(CellCost::passable(0), Err(NavError::CostOutOfRange { cost: 0 }));
    assert_eq!(CellCost::passable(MAX_CELL_COST + 1), Err(NavError::CostOutOfRange { cost: MAX_CELL_COST + 1 }));

    // NavGrid constructor mismatches
    let size = GridSize::new(4, 4).expect("4x4 grid");
    assert_eq!(
        NavGrid::from_base_costs(size, vec![CellCost::UNIT; 15], 1).unwrap_err(),
        NavError::CostSliceLengthMismatch { expected: 16, actual: 15 }
    );
    assert_eq!(
        NavGrid::from_blocked_mask(size, &[false; 17], 1).unwrap_err(),
        NavError::CostSliceLengthMismatch { expected: 16, actual: 17 }
    );

    // Footprint & AgentFootprint constructors
    assert_eq!(Footprint::new(Cell::new(0, 0), 0, 2), Err(NavError::InvalidFootprint { width: 0, height: 2 }));
    assert_eq!(Footprint::square(Cell::new(0, 0), 0), Err(NavError::InvalidFootprint { width: 0, height: 0 }));
    assert_eq!(AgentFootprint::new(2, 0), Err(NavError::InvalidAgentFootprint { width: 2, height: 0 }));
    assert_eq!(AgentFootprint::square(0), Err(NavError::InvalidAgentFootprint { width: 0, height: 0 }));

    // Grid queries with OOB coordinates
    let mut grid = NavGrid::open(size);
    assert_eq!(grid.cell_cost(Cell::new(-1, 0)), Err(NavError::CellOutOfBounds { cell: Cell::new(-1, 0), size }));
    assert_eq!(grid.blocker_count(Cell::new(4, 0)), Err(NavError::CellOutOfBounds { cell: Cell::new(4, 0), size }));
    assert_eq!(
        grid.set_base_cost(Cell::new(0, 4), CellCost::BLOCKED),
        Err(NavError::CellOutOfBounds { cell: Cell::new(0, 4), size })
    );

    // PathRequest invalid inputs
    let mut scratch = PathScratch::new();
    let empty_goals = PathRequest::multi(Cell::new(0, 0), Vec::new());
    assert_eq!(find_path(&grid, &empty_goals, &mut scratch), Err(NavError::EmptyGoals));
    assert_eq!(
        grid.is_reachable(Cell::new(0, 0), &[], Topology::FourWay, AgentFootprint::UNIT, StartPolicy::RequirePassable),
        Err(NavError::EmptyGoals)
    );

    let oob_start = PathRequest::single(Cell::new(-1, 2), GoalRegion::cell(Cell::new(2, 2)));
    assert_eq!(
        find_path(&grid, &oob_start, &mut scratch),
        Err(NavError::CellOutOfBounds { cell: Cell::new(-1, 2), size })
    );

    let oob_goal_fp = Footprint::square(Cell::new(3, 3), 2).expect("2x2 fp");
    let oob_goal = PathRequest::single(Cell::new(0, 0), GoalRegion::zone(oob_goal_fp));
    assert_eq!(
        find_path(&grid, &oob_goal, &mut scratch),
        Err(NavError::FootprintOutOfBounds { footprint: oob_goal_fp, size })
    );

    let zero_budget =
        PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(3, 3))).with_max_expansions(Some(0));
    assert_eq!(find_path(&grid, &zero_budget, &mut scratch), Err(NavError::ZeroExpansionBudget));

    let raw_zero_agent = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(3, 3)))
        .with_agent(AgentFootprint { width: 0, height: 1 });
    assert_eq!(
        find_path(&grid, &raw_zero_agent, &mut scratch),
        Err(NavError::InvalidAgentFootprint { width: 0, height: 1 })
    );

    let raw_zero_goal_fp = Footprint { origin: Cell::new(1, 1), width: 1, height: 0 };
    let req_zero_goal_fp = PathRequest::single(Cell::new(0, 0), GoalRegion::zone(raw_zero_goal_fp));
    assert_eq!(
        find_path(&grid, &req_zero_goal_fp, &mut scratch),
        Err(NavError::InvalidFootprint { width: 1, height: 0 })
    );

    // FlowField invalid inputs
    assert_eq!(FlowField::build(&grid, &FlowSpec::multi(Vec::new())).unwrap_err(), NavError::EmptyGoals);
    assert_eq!(
        FlowField::build(&grid, &FlowSpec::single(GoalRegion::zone(oob_goal_fp))).unwrap_err(),
        NavError::FootprintOutOfBounds { footprint: oob_goal_fp, size }
    );

    // assign_group_slots invalid inputs
    assert_eq!(
        assign_group_slots(
            &grid,
            Cell::new(4, 1),
            &[GroupAgentOrigin { id: 1, origin: Cell::new(0, 0) }],
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        ),
        Err(NavError::CellOutOfBounds { cell: Cell::new(4, 1), size })
    );
    assert_eq!(
        assign_group_slots(
            &grid,
            Cell::new(1, 1),
            &[GroupAgentOrigin { id: 1, origin: Cell::new(-2, 0) }],
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        ),
        Err(NavError::CellOutOfBounds { cell: Cell::new(-2, 0), size })
    );

    // resolve_grid_crowd OOB agent position
    let mut crowd_out = Vec::new();
    let bad_crowd_agent = GridStepAgent {
        id: 1,
        pos: Cell::new(9, 0),
        prev_pos: None,
        desired_next: None,
        goal: None,
        wait_ticks: 0,
        priority: 0,
        can_move: true,
    };
    assert_eq!(
        resolve_grid_crowd(&grid, &GridCrowdConfig::default(), &[bad_crowd_agent], &mut crowd_out),
        Err(NavError::CellOutOfBounds { cell: Cell::new(9, 0), size })
    );

    // LocalAvoidance invalid configs and OOB agent
    let mut avoid_out = Vec::new();
    let inverted_bounds = AvoidanceConfig {
        bounds_min: Point::new(100, 0),
        bounds_max: Point::new(50, 100),
        cell_size: 10,
        neighbor_radius: 20,
        max_neighbors: 4,
        separation_weight: 100,
        coincident_salt: 0,
    };
    assert!(LocalAvoidance::solve(&inverted_bounds, &[], &mut avoid_out).is_err());

    let zero_cell = AvoidanceConfig {
        bounds_min: Point::new(0, 0),
        bounds_max: Point::new(100, 100),
        cell_size: 0,
        neighbor_radius: 20,
        max_neighbors: 4,
        separation_weight: 100,
        coincident_salt: 0,
    };
    assert!(LocalAvoidance::solve(&zero_cell, &[], &mut avoid_out).is_err());

    let valid_cfg = AvoidanceConfig {
        bounds_min: Point::new(0, 0),
        bounds_max: Point::new(399, 399),
        cell_size: 100,
        neighbor_radius: 50,
        max_neighbors: 4,
        separation_weight: 100,
        coincident_salt: 0,
    };
    let oob_agent = AvoidanceAgent {
        id: 1,
        pos: Point::new(500, 10),
        desired_velocity: Point::new(0, 0),
        radius: 10,
        max_speed: 20,
        priority: 1,
    };
    assert!(LocalAvoidance::solve(&valid_cfg, &[oob_agent], &mut avoid_out).is_err());
    assert!(LocalAvoidance::solve_on_grid(&valid_cfg, &grid, 0, &[], &mut avoid_out).is_err());
}

#[test]
fn unreachable_queries_distinguish_all_path_failure_reasons() {
    // 10x5 map with a full ridge at x = 4 (completely separating left and right halves),
    // a blocked cell at (0,0) for StartBlocked, and a blocked 2x2 block at (7,1) for GoalBlocked.
    let grid = grid_from_ascii(
        &[
            "#...#.....", // y = 0: (0,0) blocked, ridge at x=4
            "....#..##.", // y = 1: (7,1)-(8,2) blocked 2x2
            "....#..##.", // y = 2
            "....#.....", // y = 3
            "....#.....", // y = 4
        ],
        1,
    );
    let mut scratch = PathScratch::new();

    // 1) StartBlocked
    let req_start_blocked = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(2, 2)));
    assert_eq!(
        find_path(&grid, &req_start_blocked, &mut scratch).expect("valid StartBlocked query"),
        PathOutcome::Unreachable { reason: PathFailure::StartBlocked, epoch: grid.epoch() }
    );
    assert_eq!(
        grid.is_reachable(
            Cell::new(0, 0),
            &req_start_blocked.goals,
            Topology::FourWay,
            AgentFootprint::UNIT,
            StartPolicy::RequirePassable
        )
        .expect("is_reachable StartBlocked"),
        Err(PathFailure::StartBlocked)
    );

    // 2) GoalBlocked (both exact cell and multi-cell blocked zone)
    let blocked_zone = Footprint::square(Cell::new(7, 1), 2).expect("2x2 blocked zone");
    let req_goal_blocked = PathRequest::single(Cell::new(6, 0), GoalRegion::zone(blocked_zone));
    assert_eq!(
        find_path(&grid, &req_goal_blocked, &mut scratch).expect("valid GoalBlocked query"),
        PathOutcome::Unreachable { reason: PathFailure::GoalBlocked, epoch: grid.epoch() }
    );
    assert_eq!(
        grid.is_reachable(
            Cell::new(6, 0),
            &req_goal_blocked.goals,
            Topology::FourWay,
            AgentFootprint::UNIT,
            StartPolicy::RequirePassable
        )
        .expect("is_reachable GoalBlocked"),
        Err(PathFailure::GoalBlocked)
    );

    // 3) Disconnected (across solid mountain ridge; zero wall clipping under both topologies)
    for topology in [Topology::FourWay, Topology::EightWayNoCornerCut] {
        let req_disc = PathRequest::single(Cell::new(1, 2), GoalRegion::cell(Cell::new(9, 2))).with_topology(topology);
        assert_eq!(
            find_path(&grid, &req_disc, &mut scratch).expect("valid Disconnected query"),
            PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch: grid.epoch() }
        );
        assert_eq!(
            grid.is_reachable(
                Cell::new(1, 2),
                &req_disc.goals,
                topology,
                AgentFootprint::UNIT,
                StartPolicy::RequirePassable
            )
            .expect("is_reachable Disconnected"),
            Err(PathFailure::Disconnected)
        );
    }

    // 4) BudgetExceeded on a long open grid with a small expansion cap.
    let open = NavGrid::open(GridSize::new(30, 30).expect("30x30 grid"));
    let req_budget =
        PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(29, 29))).with_max_expansions(Some(5));
    match find_path(&open, &req_budget, &mut scratch).expect("valid BudgetExceeded query") {
        PathOutcome::Unreachable { reason: PathFailure::BudgetExceeded { expanded }, epoch } => {
            assert_eq!(epoch, open.epoch());
            assert!(expanded > 0 && expanded <= 5, "expanded {expanded} must respect budget 5");
        }
        other => panic!("expected BudgetExceeded, got {other:?}"),
    }
}

// ---------------------------------------------------------------------------
// 3. Dynamic Building Deltas, Atomic Rollback, Replanning & Demolish Recovery
// ---------------------------------------------------------------------------

#[test]
fn apply_deltas_is_atomic_on_invalid_batch_and_leaves_grid_unchanged() {
    let mut grid = NavGrid::open(GridSize::new(10, 10).expect("10x10 grid"));
    let epoch_before = grid.epoch();
    let costs_before = grid.effective_costs().to_vec();

    // Batch mixes two valid mutations with one out-of-bounds footprint at the end.
    let bad_oob = Footprint::square(Cell::new(9, 9), 2).expect("2x2 fp");
    let batch_oob = [
        delta(Footprint::square(Cell::new(2, 2), 2).expect("valid 2x2"), ObstacleOp::AddBlocker),
        delta(Footprint::single(Cell::new(5, 5)), ObstacleOp::AddCostPenalty(7)),
        delta(bad_oob, ObstacleOp::AddBlocker),
    ];
    assert_eq!(
        grid.apply_deltas(&batch_oob),
        Err(NavError::FootprintOutOfBounds { footprint: bad_oob, size: grid.size() })
    );
    assert_eq!(grid.epoch(), epoch_before, "failed batch must not advance revision");
    assert_eq!(grid.effective_costs(), costs_before.as_slice(), "failed batch must leave costs unchanged");
    assert_eq!(grid.blocker_count(Cell::new(2, 2)).expect("in bounds"), 0);
    assert_eq!(grid.cell_cost(Cell::new(5, 5)).expect("in bounds"), CellCost::UNIT);

    // Batch with a raw zero-dimension footprint must also fail atomically.
    let bad_zero = Footprint { origin: Cell::new(1, 1), width: 0, height: 2 };
    let batch_zero =
        [delta(Footprint::single(Cell::new(0, 0)), ObstacleOp::AddBlocker), delta(bad_zero, ObstacleOp::AddBlocker)];
    assert_eq!(grid.apply_deltas(&batch_zero), Err(NavError::InvalidFootprint { width: 0, height: 2 }));
    assert_eq!(grid.epoch(), epoch_before);
    assert_eq!(grid.blocker_count(Cell::new(0, 0)).expect("in bounds"), 0);
    assert_eq!(grid.cell_cost(Cell::new(0, 0)).expect("in bounds"), CellCost::UNIT);
}

#[test]
fn apply_deltas_refcounted_blockers_overrides_penalties_and_dirty_bounds() {
    let mut grid = NavGrid::open(GridSize::new(10, 10).expect("10x10 grid"));
    let fp = Footprint::square(Cell::new(3, 3), 2).expect("2x2 fp");

    // 1st AddBlocker: transitions 4 open cells -> blocked, bumps revision by 1.
    let r1 = grid.apply_deltas(&[delta(fp, ObstacleOp::AddBlocker)]).expect("1st AddBlocker");
    assert_eq!(r1.epoch_before.grid_revision, NavRevision(1));
    assert_eq!(r1.epoch_after.grid_revision, NavRevision(2));
    assert_eq!(r1.changed_cells, 4);
    assert_eq!(r1.dirty_bounds, Some(fp));
    assert_eq!(grid.blocker_count(Cell::new(3, 3)).expect("in bounds"), 1);
    assert_eq!(grid.cell_cost(Cell::new(3, 3)).expect("in bounds"), CellCost::BLOCKED);

    // 2nd AddBlocker on exact same footprint: refcount becomes 2, effective state unchanged -> no revision bump!
    let r2 = grid.apply_deltas(&[delta(fp, ObstacleOp::AddBlocker)]).expect("2nd AddBlocker");
    assert_eq!(r2.epoch_after, r2.epoch_before, "redundant blocker must not bump revision");
    assert_eq!(r2.changed_cells, 0);
    assert_eq!(r2.dirty_bounds, None);
    assert_eq!(grid.blocker_count(Cell::new(4, 4)).expect("in bounds"), 2);

    // 1st RemoveBlocker: refcount drops 2 -> 1, still blocked -> no revision bump!
    let r3 = grid.apply_deltas(&[delta(fp, ObstacleOp::RemoveBlocker)]).expect("1st RemoveBlocker");
    assert_eq!(r3.epoch_after, r3.epoch_before, "still-blocked cell must not bump revision");
    assert_eq!(r3.changed_cells, 0);
    assert_eq!(r3.dirty_bounds, None);
    assert_eq!(grid.blocker_count(Cell::new(3, 3)).expect("in bounds"), 1);
    assert_eq!(grid.cell_cost(Cell::new(3, 3)).expect("in bounds"), CellCost::BLOCKED);

    // 2nd RemoveBlocker: refcount drops 1 -> 0, restores passability, bumps revision.
    let r4 = grid.apply_deltas(&[delta(fp, ObstacleOp::RemoveBlocker)]).expect("2nd RemoveBlocker");
    assert_eq!(r4.epoch_after.grid_revision, NavRevision(3));
    assert_eq!(r4.changed_cells, 4);
    assert_eq!(r4.dirty_bounds, Some(fp));
    assert_eq!(grid.blocker_count(Cell::new(3, 3)).expect("in bounds"), 0);
    assert_eq!(grid.cell_cost(Cell::new(3, 3)).expect("in bounds"), CellCost::UNIT);

    // Extra RemoveBlocker saturates at 0 without bumping revision.
    let r5 = grid.apply_deltas(&[delta(fp, ObstacleOp::RemoveBlocker)]).expect("saturating RemoveBlocker");
    assert_eq!(r5.epoch_after, r5.epoch_before);
    assert_eq!(r5.changed_cells, 0);
    assert_eq!(r5.dirty_bounds, None);

    // Disjoint dirty_bounds + penalty + cost override checks.
    let disjoint = [
        delta(Footprint::single(Cell::new(1, 1)), ObstacleOp::AddCostPenalty(4)),
        delta(
            Footprint::single(Cell::new(4, 3)),
            ObstacleOp::SetCostOverride(Some(CellCost::passable(7).expect("cost 7"))),
        ),
    ];
    let r6 = grid.apply_deltas(&disjoint).expect("disjoint cost deltas");
    assert_eq!(r6.changed_cells, 2);
    assert_eq!(r6.dirty_bounds, Some(Footprint::new(Cell::new(1, 1), 4, 3).expect("4x3 bounds")));
    assert_eq!(grid.cell_cost(Cell::new(1, 1)).expect("penalty cell").raw(), 5);
    assert_eq!(grid.cell_cost(Cell::new(4, 3)).expect("override cell").raw(), 7);

    // Clear penalty and override; verify base cost restoration and set_base_cost behavior.
    let clear = [
        delta(Footprint::single(Cell::new(1, 1)), ObstacleOp::RemoveCostPenalty(4)),
        delta(Footprint::single(Cell::new(4, 3)), ObstacleOp::SetCostOverride(None)),
    ];
    let r7 = grid.apply_deltas(&clear).expect("clear cost deltas");
    assert_eq!(r7.changed_cells, 2);
    assert_eq!(grid.cell_cost(Cell::new(1, 1)).expect("restored"), CellCost::UNIT);
    assert_eq!(grid.cell_cost(Cell::new(4, 3)).expect("restored"), CellCost::UNIT);

    let rev_before_base = grid.revision();
    assert!(grid.set_base_cost(Cell::new(0, 0), CellCost::passable(3).expect("cost 3")).expect("set_base_cost"));
    assert_eq!(grid.revision().0, rev_before_base.0 + 1);
    assert_eq!(grid.cell_cost(Cell::new(0, 0)).expect("base updated").raw(), 3);
    // Setting the exact same base cost again returns false and keeps revision unchanged.
    let rev_same = grid.revision();
    assert!(!grid.set_base_cost(Cell::new(0, 0), CellCost::passable(3).expect("cost 3")).expect("no-op base"));
    assert_eq!(grid.revision(), rev_same);
}

#[test]
fn dynamic_building_invalidation_policies_replan_and_demolish_recovery() {
    let mut grid = NavGrid::open(GridSize::new(14, 9).expect("14x9 grid"));
    let mut scratch = PathScratch::new();

    let start = Cell::new(1, 4);
    let goal = Cell::new(11, 4);
    let req = PathRequest::single(start, GoalRegion::cell(goal)).with_topology(Topology::FourWay);
    let original = expect_found(find_path(&grid, &req, &mut scratch).expect("initial path"));
    assert_path_valid(&grid, start, &req, &original);
    assert_eq!(original.total_cost, 10);

    // Baseline validate_path states: NoPath, Arrived, OffPath, GoalChanged, StuckWaitExceeded.
    assert_eq!(
        validate_path(&grid, start, &req, None, 0, 0, None, InvalidationPolicy::BlockedOnly { lookahead: 0 })
            .expect("NoPath"),
        PlanStatus::NeedsReplan(ReplanReason::NoPath)
    );
    assert_eq!(
        validate_path(
            &grid,
            goal,
            &req,
            Some(&original),
            original.steps.len(),
            0,
            None,
            InvalidationPolicy::AnyGridChange
        )
        .expect("Arrived"),
        PlanStatus::Arrived
    );
    assert!(matches!(
        validate_path(
            &grid,
            Cell::new(1, 0),
            &req,
            Some(&original),
            2,
            0,
            None,
            InvalidationPolicy::BlockedOnly { lookahead: 0 }
        )
        .expect("OffPath"),
        PlanStatus::NeedsReplan(ReplanReason::OffPath { current, .. }) if current == Cell::new(1, 0)
    ));
    let moved_goal_req = PathRequest::single(start, GoalRegion::cell(Cell::new(11, 7)));
    assert_eq!(
        validate_path(
            &grid,
            start,
            &moved_goal_req,
            Some(&original),
            0,
            0,
            None,
            InvalidationPolicy::BlockedOnly { lookahead: 0 }
        )
        .expect("GoalChanged"),
        PlanStatus::NeedsReplan(ReplanReason::GoalChanged)
    );
    assert_eq!(
        validate_path(
            &grid,
            start,
            &req,
            Some(&original),
            0,
            5,
            Some(3),
            InvalidationPolicy::BlockedOnly { lookahead: 0 }
        )
        .expect("StuckWaitExceeded"),
        PlanStatus::NeedsReplan(ReplanReason::StuckWaitExceeded { waited: 5 })
    );

    // Mutation 1: Unrelated cell far from the path -> only AnyGridChange invalidates.
    grid.apply_deltas(&[delta(Footprint::single(Cell::new(0, 0)), ObstacleOp::AddBlocker)]).expect("unrelated blocker");
    assert_eq!(
        validate_path(&grid, start, &req, Some(&original), 0, 0, None, InvalidationPolicy::AnyGridChange)
            .expect("AnyGridChange on unrelated change"),
        PlanStatus::NeedsReplan(ReplanReason::GridRevisionChanged {
            plan_revision: original.epoch.grid_revision,
            grid_revision: grid.revision(),
        })
    );
    assert_eq!(
        validate_path(
            &grid,
            start,
            &req,
            Some(&original),
            0,
            0,
            None,
            InvalidationPolicy::PathAffected { lookahead: 0 }
        )
        .expect("PathAffected ignores unrelated change"),
        PlanStatus::Valid
    );
    assert_eq!(
        validate_path(
            &grid,
            start,
            &req,
            Some(&original),
            0,
            0,
            None,
            InvalidationPolicy::BlockedOnly { lookahead: 0 }
        )
        .expect("BlockedOnly ignores unrelated change"),
        PlanStatus::Valid
    );

    // Mutation 2: Add cost penalty on step index 5 ((7,4)):
    // - BlockedOnly remains Valid (still passable).
    // - PathAffected { lookahead: 0 } detects CostIncreased.
    let penalty_cell = original.steps[5];
    grid.apply_deltas(&[delta(Footprint::single(penalty_cell), ObstacleOp::AddCostPenalty(6))])
        .expect("add path penalty");
    assert_eq!(
        validate_path(
            &grid,
            start,
            &req,
            Some(&original),
            0,
            0,
            None,
            InvalidationPolicy::BlockedOnly { lookahead: 0 }
        )
        .expect("BlockedOnly ignores passable penalty"),
        PlanStatus::Valid
    );
    assert!(matches!(
        validate_path(
            &grid,
            start,
            &req,
            Some(&original),
            0,
            0,
            None,
            InvalidationPolicy::PathAffected { lookahead: 0 }
        )
        .expect("PathAffected full lookahead detects cost increase"),
        PlanStatus::NeedsReplan(ReplanReason::CostIncreased { .. })
    ));
    // Remove penalty before placing building.
    grid.apply_deltas(&[delta(Footprint::single(penalty_cell), ObstacleOp::RemoveCostPenalty(6))])
        .expect("remove penalty");

    // Mutation 3: Place a 3x3 building mid-route at (5,3)..=(7,5), blocking row y = 4 at steps[3..=5].
    let building = Footprint::square(Cell::new(5, 3), 3).expect("3x3 building");
    grid.apply_deltas(&[delta(building, ObstacleOp::AddBlocker)]).expect("place mid-route building");

    // Short lookahead (2 steps: (2,4) and (3,4)) sees no blocked step yet, whereas lookahead 0 detects StepBlocked.
    assert_eq!(
        validate_path(
            &grid,
            start,
            &req,
            Some(&original),
            0,
            0,
            None,
            InvalidationPolicy::BlockedOnly { lookahead: 2 }
        )
        .expect("BlockedOnly short lookahead ignores distant building"),
        PlanStatus::Valid
    );
    assert!(matches!(
        validate_path(
            &grid,
            start,
            &req,
            Some(&original),
            0,
            0,
            None,
            InvalidationPolicy::BlockedOnly { lookahead: 0 }
        )
        .expect("BlockedOnly full lookahead detects building"),
        PlanStatus::NeedsReplan(ReplanReason::StepBlocked { .. })
    ));

    // Advance agent to step 1 ((3,4), next_step_index = 2) and call replan_if_needed.
    let mid_pos = original.steps[1];
    let (status, maybe_outcome) = replan_if_needed(
        &grid,
        mid_pos,
        &req,
        Some(&original),
        2,
        0,
        None,
        InvalidationPolicy::BlockedOnly { lookahead: 0 },
        &mut scratch,
    )
    .expect("replan around 3x3 building");
    assert!(matches!(status, PlanStatus::NeedsReplan(ReplanReason::StepBlocked { .. })));
    let detour = expect_found(maybe_outcome.expect("replan_if_needed must produce a replacement path"));
    let mid_req = PathRequest::single(mid_pos, GoalRegion::cell(goal)).with_topology(Topology::FourWay);
    assert_path_valid(&grid, mid_pos, &mid_req, &detour);
    for &step in &detour.steps {
        assert!(!building.contains(step), "detour step {step:?} must not intersect 3x3 building");
    }
    assert!(detour.total_cost > 8, "detour around 3x3 building must cost more than direct 8-step remainder");

    // Mutation 4: Demolish the building -> AnyGridChange detects revision bump and recovers shortcut!
    grid.apply_deltas(&[delta(building, ObstacleOp::RemoveBlocker)]).expect("demolish 3x3 building");
    let (demolish_status, maybe_mid_restored) = replan_if_needed(
        &grid,
        mid_pos,
        &mid_req,
        Some(&detour),
        0,
        0,
        None,
        InvalidationPolicy::AnyGridChange,
        &mut scratch,
    )
    .expect("replan mid-route after demolish");
    assert_eq!(
        demolish_status,
        PlanStatus::NeedsReplan(ReplanReason::GridRevisionChanged {
            plan_revision: detour.epoch.grid_revision,
            grid_revision: grid.revision(),
        })
    );
    let mid_restored = expect_found(maybe_mid_restored.expect("restored mid-route shortcut"));
    assert_path_valid(&grid, mid_pos, &mid_req, &mid_restored);
    assert_eq!(mid_restored.total_cost, 8);

    let full_restored = expect_found(find_path(&grid, &req, &mut scratch).expect("full shortcut after demolish"));
    assert_path_valid(&grid, start, &req, &full_restored);
    assert_eq!(full_restored.total_cost, original.total_cost);
    assert_eq!(full_restored.steps, original.steps);
}

// ---------------------------------------------------------------------------
// 4. Generation / Epoch Invalidation & Old Handle Rejection
// ---------------------------------------------------------------------------

#[test]
fn world_generation_reset_invalidates_paths_flow_fields_and_cache() {
    let mut grid = NavGrid::open(GridSize::new(10, 8).expect("10x8 grid"));
    assert_eq!(grid.world_generation(), 1);

    let dyn_fp = Footprint::square(Cell::new(4, 3), 2).expect("2x2 dynamic obstacle");
    grid.apply_deltas(&[
        delta(dyn_fp, ObstacleOp::AddBlocker),
        delta(Footprint::single(Cell::new(2, 2)), ObstacleOp::AddCostPenalty(9)),
        delta(
            Footprint::single(Cell::new(7, 2)),
            ObstacleOp::SetCostOverride(Some(CellCost::passable(6).expect("cost 6"))),
        ),
    ])
    .expect("apply gen-1 dynamic layers");

    let mut scratch = PathScratch::new();
    let req = PathRequest::single(Cell::new(1, 3), GoalRegion::cell(Cell::new(8, 3)));
    let gen1_path = expect_found(find_path(&grid, &req, &mut scratch).expect("gen-1 path"));
    assert_eq!(gen1_path.epoch.world_generation, 1);

    let spec = FlowSpec::single(GoalRegion::cell(Cell::new(8, 3)));
    let gen1_field = FlowField::build(&grid, &spec).expect("gen-1 flow field");
    assert_eq!(gen1_field.status(&grid), FlowStatus::Fresh);

    let mut cache = FlowFieldCache::new(4);
    assert_eq!(cache.get_or_build(&grid, &spec).expect("populate cache").epoch(), grid.epoch());
    assert_eq!(cache.len(), 1);

    // Advance world generation 1 -> 2: clears dynamic layers and resets revision to 1.
    grid.reset_for_generation(2);
    assert_eq!(grid.world_generation(), 2);
    assert_eq!(grid.revision(), NavRevision(1));
    assert_eq!(grid.blocker_count(Cell::new(4, 3)).expect("cleared blocker"), 0);
    assert_eq!(grid.cell_cost(Cell::new(4, 3)).expect("cleared cost"), CellCost::UNIT);
    assert_eq!(grid.cell_cost(Cell::new(2, 2)).expect("cleared penalty"), CellCost::UNIT);
    assert_eq!(grid.cell_cost(Cell::new(7, 2)).expect("cleared override"), CellCost::UNIT);

    // Old-generation NavPath MUST be rejected under EVERY InvalidationPolicy!
    for policy in [
        InvalidationPolicy::AnyGridChange,
        InvalidationPolicy::PathAffected { lookahead: 0 },
        InvalidationPolicy::BlockedOnly { lookahead: 0 },
    ] {
        assert_eq!(
            validate_path(&grid, req.start, &req, Some(&gen1_path), 0, 0, None, policy)
                .expect("validate stale-gen path"),
            PlanStatus::NeedsReplan(ReplanReason::WorldGenerationMismatch { expected: 2, found: 1 })
        );
    }

    let (replan_status, replan_outcome) = replan_if_needed(
        &grid,
        req.start,
        &req,
        Some(&gen1_path),
        0,
        0,
        None,
        InvalidationPolicy::BlockedOnly { lookahead: 0 },
        &mut scratch,
    )
    .expect("replan stale-gen path");
    assert_eq!(replan_status, PlanStatus::NeedsReplan(ReplanReason::WorldGenerationMismatch { expected: 2, found: 1 }));
    let gen2_path = expect_found(replan_outcome.expect("replacement gen-2 path"));
    assert_path_valid(&grid, req.start, &req, &gen2_path);
    assert_eq!(gen2_path.epoch.world_generation, 2);
    assert!(gen2_path.total_cost < gen1_path.total_cost, "cleared obstacle must allow shorter gen-2 path");

    // Old-generation FlowField MUST report StaleGeneration.
    assert_eq!(gen1_field.status(&grid), FlowStatus::StaleGeneration { field_generation: 1, grid_generation: 2 });

    // FlowFieldCache MUST NOT serve the stale gen-1 entry.
    let fresh_field = cache.get_or_build(&grid, &spec).expect("cache rebuild on new generation");
    assert_eq!(fresh_field.epoch().world_generation, 2);
    assert_eq!(fresh_field.status(&grid), FlowStatus::Fresh);
    assert_eq!(cache.prune_stale(&grid), 0, "fresh gen-2 entry remains after prune");

    // Advance generation again (2 -> 3) and confirm prune_stale evicts stale entries.
    grid.reset_for_generation(3);
    assert!(cache.prune_stale(&grid) >= 1);
    assert!(cache.is_empty());
}

// ---------------------------------------------------------------------------
// 5. FlowField Parity with `find_path` & Group Slot Assignment
// ---------------------------------------------------------------------------

#[test]
fn flow_field_matches_find_path_cell_for_cell_single_and_multi_goal() {
    let grid = grid_from_ascii(
        &[
            "....#.....", // y = 0
            ".3..#..4..", // y = 1
            "....#.....", // y = 2
            "..2...2...", // y = 3
            "....#..#..", // y = 4
            "....#..#..", // y = 5
            "..........", // y = 6
        ],
        1,
    );
    let mut scratch = PathScratch::new();

    let single_goals = vec![GoalRegion::cell(Cell::new(8, 1))];
    let multi_goals = vec![
        GoalRegion::cell(Cell::new(0, 0)),
        GoalRegion::zone(Footprint::new(Cell::new(8, 5), 2, 2).expect("2x2 exit")),
    ];

    let sample_starts =
        [Cell::new(0, 6), Cell::new(2, 1), Cell::new(5, 3), Cell::new(9, 0), Cell::new(7, 6), Cell::new(8, 1)];

    for goals in [&single_goals, &multi_goals] {
        for topology in [Topology::FourWay, Topology::EightWayNoCornerCut] {
            for tie_break in [TieBreak::RowMajor, TieBreak::CardinalClockwise] {
                let spec = FlowSpec::multi(goals.clone()).with_topology(topology).with_tie_break(tie_break);
                let field = FlowField::build(&grid, &spec).expect("build FlowField");
                assert_eq!(field.status(&grid), FlowStatus::Fresh);
                assert_eq!(field.size(), grid.size());
                assert_eq!(field.spec(), &spec);

                for &start in &sample_starts {
                    let req =
                        PathRequest::multi(start, goals.clone()).with_topology(topology).with_tie_break(tie_break);
                    let direct = find_path(&grid, &req, &mut scratch).expect("direct find_path");
                    let traced = field.trace_path(start, 256).expect("FlowField::trace_path");
                    assert_eq!(
                        traced, direct,
                        "FlowField::trace_path diverged from find_path at start={start:?}, topology={topology:?}, tie_break={tie_break:?}"
                    );
                }

                // Batch sampling must match individual sample() calls.
                let mut batch = Vec::new();
                field.sample_batch(&sample_starts, &mut batch).expect("sample_batch");
                assert_eq!(batch.len(), sample_starts.len());
                for (&cell, &got) in sample_starts.iter().zip(&batch) {
                    assert_eq!(got, field.sample(cell).expect("single sample"));
                }

                // Atomic error preservation on sample_batch: OOB cell leaves `batch` unmodified!
                let before_err = batch.clone();
                let bad_cells = [Cell::new(0, 0), Cell::new(99, 0)];
                assert_eq!(
                    field.sample_batch(&bad_cells, &mut batch),
                    Err(NavError::CellOutOfBounds { cell: Cell::new(99, 0), size: grid.size() })
                );
                assert_eq!(batch, before_err, "failed sample_batch must not mutate caller buffer");
            }
        }
    }

    // Multi-cell 2x2 agent FlowField parity with find_path on an open/weighted grid.
    let wide_grid = grid_from_ascii(&["........", "..#.....", "..#..3..", "........", "........", "........"], 1);
    let fp2 = AgentFootprint::square(2).expect("2x2 agent");
    let spec2 = FlowSpec::single(GoalRegion::cell(Cell::new(6, 4)))
        .with_topology(Topology::EightWayNoCornerCut)
        .with_agent(fp2)
        .with_tie_break(TieBreak::RowMajor);
    let field2 = FlowField::build(&wide_grid, &spec2).expect("2x2 FlowField");
    let req2 = PathRequest::single(Cell::new(0, 0), GoalRegion::cell(Cell::new(6, 4)))
        .with_topology(Topology::EightWayNoCornerCut)
        .with_agent(fp2)
        .with_tie_break(TieBreak::RowMajor);
    let direct2 = find_path(&wide_grid, &req2, &mut scratch).expect("2x2 find_path");
    let traced2 = field2.trace_path(Cell::new(0, 0), 128).expect("2x2 trace_path");
    assert_eq!(traced2, direct2, "2x2 FlowField::trace_path must match find_path");

    // trace_path with too-small max_steps returns Unreachable rather than looping or truncating as Found.
    let short_trace = field2.trace_path(Cell::new(0, 0), 1).expect("short trace_path");
    assert!(matches!(short_trace, PathOutcome::Unreachable { .. }));

    // FlowFieldCache respects max_entries bound.
    let mut cache = FlowFieldCache::new(2);
    for gx in 0..4 {
        let s = FlowSpec::single(GoalRegion::cell(Cell::new(gx, 0)));
        let _ = cache.get_or_build(&wide_grid, &s).expect("cache build");
        assert!(cache.len() <= 2, "cache length {} exceeded max_entries 2", cache.len());
    }
    cache.clear();
    assert!(cache.is_empty());
}

#[test]
fn assign_group_slots_unique_reachable_component_aware_and_order_invariant() {
    // Two components separated by a full wall at x = 6, plus a sealed 1-cell prison at (0,0)
    // and a completely boxed-in blocked corner at (11,0).
    let grid = grid_from_ascii(
        &[
            ".#....#...##", // y = 0: (0,0) sealed pocket; (1,0) escapable blocked; (11,0) boxed-in blocked
            "##....#...##", // y = 1: (10,0) and (11,1) wall off (11,0) completely
            "......#.....", // y = 2: left component x=0..5, right component x=7..11
            "......#.....", // y = 3
            "......#.....", // y = 4
            "......#.....", // y = 5
        ],
        1,
    );

    // Empty origins returns empty assignment vector.
    let empty =
        assign_group_slots(&grid, Cell::new(3, 3), &[], Topology::FourWay, AgentFootprint::UNIT, TieBreak::RowMajor)
            .expect("empty group slots");
    assert!(empty.is_empty());

    let origins = [
        GroupAgentOrigin { id: 101, origin: Cell::new(2, 2) },
        GroupAgentOrigin { id: 102, origin: Cell::new(2, 3) },
        GroupAgentOrigin { id: 103, origin: Cell::new(2, 4) },
        GroupAgentOrigin { id: 104, origin: Cell::new(3, 2) },
        GroupAgentOrigin { id: 105, origin: Cell::new(3, 4) },
        GroupAgentOrigin { id: 201, origin: Cell::new(9, 2) }, // Right island (separated from center (4,3))
        GroupAgentOrigin { id: 301, origin: Cell::new(0, 0) }, // Sealed 1-cell pocket (agent 1)
        GroupAgentOrigin { id: 302, origin: Cell::new(0, 0) }, // Sealed 1-cell pocket (agent 2: capacity overflow)
        GroupAgentOrigin { id: 303, origin: Cell::new(1, 0) }, // Blocked origin adjacent to passable cells (AllowBlockedStart escape)
        GroupAgentOrigin { id: 304, origin: Cell::new(11, 0) }, // Completely boxed-in blocked origin (no passable neighbor)
    ];

    let baseline = assign_group_slots(
        &grid,
        Cell::new(4, 3),
        &origins,
        Topology::FourWay,
        AgentFootprint::UNIT,
        TieBreak::RowMajor,
    )
    .expect("assign_group_slots baseline");
    let base_map = slot_map(&baseline);
    assert_eq!(base_map.len(), origins.len());

    // Verify component-aware uniqueness, passability, reachability, AllowBlockedStart escape, and boxed-in fallback.
    let mut scratch = PathScratch::new();
    let mut used_reachable_slots = BTreeSet::new();
    for o in &origins {
        let (slot, reachable) = base_map[&o.id];
        if o.id < 200 {
            assert!(reachable, "left-island agent {} must be reachable", o.id);
            assert!(slot.x <= 5, "left-island agent {} slot {slot:?} must remain on left island", o.id);
            assert!(grid.can_stand(slot, AgentFootprint::UNIT), "assigned slot {slot:?} must be passable");
            assert!(used_reachable_slots.insert(slot), "duplicate slot {slot:?} assigned to reachable agent");
            let req = PathRequest::single(o.origin, GoalRegion::cell(slot)).with_topology(Topology::FourWay);
            let outcome = find_path(&grid, &req, &mut scratch).expect("verify slot reachability");
            assert!(
                matches!(outcome, PathOutcome::Found(_) | PathOutcome::AlreadyAtGoal { .. }),
                "slot {slot:?} is not reachable from {:?}",
                o.origin
            );
        } else if o.id == 201 {
            // Right-island agent must NEVER be assigned a slot across the wall on the left island.
            assert!(slot.x >= 7, "right-island agent 201 must not cross wall to {slot:?}");
            if reachable {
                assert!(grid.can_stand(slot, AgentFootprint::UNIT));
                assert!(used_reachable_slots.insert(slot));
                let req = PathRequest::single(o.origin, GoalRegion::cell(slot)).with_topology(Topology::FourWay);
                let outcome = find_path(&grid, &req, &mut scratch).expect("verify right-island reachability");
                assert!(matches!(outcome, PathOutcome::Found(_) | PathOutcome::AlreadyAtGoal { .. }));
            } else {
                assert_eq!(slot, o.origin, "unreachable right-island agent must fall back to its origin");
            }
        } else if o.id == 303 {
            // Blocked origin adjacent to open cells follows AllowBlockedStart escape semantics.
            assert!(reachable, "blocked origin adjacent to open cells must escape via AllowBlockedStart");
            assert!(slot.x <= 5, "escaped agent 303 slot {slot:?} must not cross wall at x=6");
            assert!(grid.can_stand(slot, AgentFootprint::UNIT), "escaped slot {slot:?} must be passable");
            assert!(used_reachable_slots.insert(slot), "duplicate slot {slot:?} assigned to escaped agent 303");
            let req = PathRequest::single(o.origin, GoalRegion::cell(slot))
                .with_topology(Topology::FourWay)
                .with_start_policy(StartPolicy::AllowBlockedStart);
            let outcome = find_path(&grid, &req, &mut scratch).expect("verify AllowBlockedStart escape");
            assert!(
                matches!(outcome, PathOutcome::Found(_)),
                "escaped slot {slot:?} must be reachable from blocked origin {:?} via AllowBlockedStart",
                o.origin
            );
        } else if o.id == 304 {
            // Completely boxed-in blocked origin (all 4-way neighbors blocked) must fail back to origin.
            assert!(!reachable, "completely boxed-in blocked origin must report reachable = false");
            assert_eq!(slot, o.origin, "completely boxed-in blocked origin must fall back to its origin");
        } else {
            // Agents 301 & 302 share a sealed 1-cell pocket at (0,0): neither may teleport outside (0,0).
            assert_eq!(slot, Cell::new(0, 0), "boxed-in agent {} cannot leave sealed pocket (0,0)", o.id);
            if reachable {
                assert!(used_reachable_slots.insert(slot), "duplicate slot {slot:?} in sealed pocket");
            }
        }
    }
    // Two agents in a 1-cell sealed pocket cannot both claim distinct reachable slots.
    let pocket_reachable = [base_map[&301].1, base_map[&302].1].into_iter().filter(|&r| r).count();
    assert!(pocket_reachable <= 1, "at most one agent can claim the single cell in a 1-cell sealed pocket");

    // Strict input-order invariance across reversed, rotated, and interleaved permutations.
    let mut reversed = origins;
    reversed.reverse();
    let mut rotated = origins;
    rotated.rotate_left(4);
    let interleaved = [
        origins[9], origins[8], origins[2], origins[6], origins[0], origins[7], origins[4], origins[1], origins[5],
        origins[3],
    ];
    for perm in [&reversed[..], &rotated[..], &interleaved[..]] {
        let got = assign_group_slots(
            &grid,
            Cell::new(4, 3),
            perm,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .expect("assign_group_slots permutation");
        assert_eq!(slot_map(&got), base_map, "group slot assignment must be invariant to origins order");
    }

    // 2x2 agent footprints must receive mutually non-overlapping reachable slots.
    let open = NavGrid::open(GridSize::new(16, 16).expect("16x16 open grid"));
    let fp2 = AgentFootprint::square(2).expect("2x2 agent");
    let big_origins = [
        GroupAgentOrigin { id: 1, origin: Cell::new(0, 0) },
        GroupAgentOrigin { id: 2, origin: Cell::new(0, 4) },
        GroupAgentOrigin { id: 3, origin: Cell::new(4, 0) },
        GroupAgentOrigin { id: 4, origin: Cell::new(4, 4) },
    ];
    let big_slots = assign_group_slots(
        &open,
        Cell::new(8, 8),
        &big_origins,
        Topology::EightWayNoCornerCut,
        fp2,
        TieBreak::RowMajor,
    )
    .expect("2x2 group slots");
    let mut assigned_fps = Vec::new();
    for a in &big_slots {
        assert!(a.reachable, "2x2 agent {} must be reachable on open grid", a.id);
        assert!(open.can_stand(a.slot, fp2), "2x2 slot {:?} must fit inside open grid", a.slot);
        let candidate_fp = fp2.at(a.slot);
        for &prev in &assigned_fps {
            assert!(
                !footprints_overlap(prev, candidate_fp),
                "2x2 group slots {prev:?} and {candidate_fp:?} must not overlap"
            );
        }
        assigned_fps.push(candidate_fp);
    }
}

// ---------------------------------------------------------------------------
// 6. Narrow Chokepoint Congestion, Ally-Occupied Goal & Continuous Avoidance
// ---------------------------------------------------------------------------

#[test]
fn resolve_grid_crowd_head_on_chokepoint_swap_and_immovable_guard() {
    // 1-cell-wide corridor at y = 1.
    let grid = grid_from_ascii(&["#######", ".......", "#######"], 1);
    let cfg = GridCrowdConfig::default();
    let a = GridStepAgent {
        id: 10,
        pos: Cell::new(2, 1),
        prev_pos: Some(Cell::new(1, 1)),
        desired_next: Some(Cell::new(3, 1)),
        goal: Some(Cell::new(5, 1)),
        wait_ticks: 0,
        priority: 1,
        can_move: true,
    };
    let b = GridStepAgent {
        id: 20,
        pos: Cell::new(3, 1),
        prev_pos: Some(Cell::new(4, 1)),
        desired_next: Some(Cell::new(2, 1)),
        goal: Some(Cell::new(1, 1)),
        wait_ticks: 0,
        priority: 1,
        can_move: true,
    };

    let mut out1 = Vec::new();
    resolve_grid_crowd(&grid, &cfg, &[a, b], &mut out1).expect("head-on swap");
    let m1 = decision_map(&out1);
    assert_eq!(m1[&10], GridStepAction::Swap { to: Cell::new(3, 1), with_agent: 20 });
    assert_eq!(m1[&20], GridStepAction::Swap { to: Cell::new(2, 1), with_agent: 10 });

    // Reversed input order yields exact same Swap decisions.
    let mut out2 = Vec::new();
    resolve_grid_crowd(&grid, &cfg, &[b, a], &mut out2).expect("head-on swap reversed");
    assert_eq!(decision_map(&out2), m1);

    // If partner cannot move, Swap MUST NOT happen and agent 10 must not step onto (3,1).
    let b_frozen = GridStepAgent { can_move: false, ..b };
    let mut out_frozen = Vec::new();
    resolve_grid_crowd(&grid, &cfg, &[a, b_frozen], &mut out_frozen).expect("immovable guard");
    let mf = decision_map(&out_frozen);
    assert_eq!(mf[&20], GridStepAction::Wait);
    assert!(
        !matches!(mf[&10], GridStepAction::Step(c) if c == Cell::new(3, 1))
            && !matches!(mf[&10], GridStepAction::Swap { .. }),
        "moving agent must not swap with or overlap an immovable agent, got {:?}",
        mf[&10]
    );
}

#[test]
fn resolve_grid_crowd_narrow_corridor_multi_agent_crossing_without_oscillation() {
    // 16x6 map with a central wall at x = 7..=8 and a 2-cell-tall gap at y = 2..=3.
    let grid = grid_from_ascii(
        &[
            ".......##.......", // y = 0
            ".......##.......", // y = 1
            "................", // y = 2: 2-cell gap
            "................", // y = 3: 2-cell gap
            ".......##.......", // y = 4
            ".......##.......", // y = 5
        ],
        1,
    );
    // 8 agents (4 left -> right, 4 right -> left); front agents target farther columns.
    let initial = [
        (1, Cell::new(4, 2), Cell::new(12, 2), 1),
        (2, Cell::new(3, 2), Cell::new(11, 2), 1),
        (3, Cell::new(4, 3), Cell::new(12, 3), 1),
        (4, Cell::new(3, 3), Cell::new(11, 3), 1),
        (5, Cell::new(11, 2), Cell::new(3, 2), 1),
        (6, Cell::new(12, 2), Cell::new(4, 2), 1),
        (7, Cell::new(11, 3), Cell::new(3, 3), 1),
        (8, Cell::new(12, 3), Cell::new(4, 3), 1),
    ];
    let cfg = GridCrowdConfig {
        topology: Topology::FourWay,
        tie_break: TieBreak::RowMajor,
        max_wait_ticks: 2,
        occupied_goal_search_radius: 2,
        step_salt: 17,
    };

    let (ticks_used, final_pos) = simulate_grid_corridor_crossing(&grid, &initial, cfg, 100);
    assert!(ticks_used <= 100);
    for &(id, _, goal, _) in &initial {
        assert!(final_pos.contains(&(id, goal)), "agent {id} did not reach expected goal {goal:?}");
    }

    // Targeted prev_pos anti-oscillation check: when desired_next (3,2) is held by an
    // immovable blocker and lateral sidesteps (2,1) / (2,3) are open, agent must not
    // immediately bounce backward onto prev_pos (1,2).
    let open = NavGrid::open(GridSize::new(7, 5).expect("7x5 open grid"));
    let blocker = GridStepAgent {
        id: 1,
        pos: Cell::new(3, 2),
        prev_pos: None,
        desired_next: None,
        goal: Some(Cell::new(3, 2)),
        wait_ticks: 0,
        priority: 2,
        can_move: false,
    };
    let mover = GridStepAgent {
        id: 2,
        pos: Cell::new(2, 2),
        prev_pos: Some(Cell::new(1, 2)),
        desired_next: Some(Cell::new(3, 2)),
        goal: Some(Cell::new(5, 2)),
        wait_ticks: 3,
        priority: 1,
        can_move: true,
    };
    let mut out = Vec::new();
    resolve_grid_crowd(&open, &GridCrowdConfig::default(), &[blocker, mover], &mut out)
        .expect("anti-oscillation sidestep");
    let map = decision_map(&out);
    assert_ne!(map[&2], GridStepAction::Step(Cell::new(1, 2)), "must not oscillate backward onto prev_pos");
    assert_ne!(map[&2], GridStepAction::Step(Cell::new(3, 2)), "must not overlap immovable blocker");
    assert!(
        matches!(map[&2], GridStepAction::Step(c) if c == Cell::new(2, 1) || c == Cell::new(2, 3))
            || matches!(map[&2], GridStepAction::Replan),
        "expected lateral sidestep or Replan, got {:?}",
        map[&2]
    );
}

#[test]
fn resolve_grid_crowd_ally_occupied_goal_recovers_without_eternal_stall() {
    let grid = NavGrid::open(GridSize::new(9, 9).expect("9x9 open grid"));
    let cfg = GridCrowdConfig {
        topology: Topology::FourWay,
        tie_break: TieBreak::RowMajor,
        max_wait_ticks: 3,
        occupied_goal_search_radius: 2,
        step_salt: 5,
    };

    let ally = GridStepAgent {
        id: 10,
        pos: Cell::new(5, 5),
        prev_pos: None,
        desired_next: None,
        goal: Some(Cell::new(5, 5)),
        wait_ticks: 0,
        priority: 2,
        can_move: false,
    };

    // Multi-tick progression starting from wait_ticks = 0: must recover to SettleNearby or Replan
    // within max_wait_ticks + 2 ticks and NEVER illegally step onto the ally!
    let mut out = Vec::new();
    let mut recovered = None;
    for waited in 0..=(cfg.max_wait_ticks + 2) {
        let mover = GridStepAgent {
            id: 20,
            pos: Cell::new(4, 5),
            prev_pos: Some(Cell::new(3, 5)),
            desired_next: Some(Cell::new(5, 5)),
            goal: Some(Cell::new(5, 5)),
            wait_ticks: waited,
            priority: 1,
            can_move: true,
        };
        resolve_grid_crowd(&grid, &cfg, &[ally, mover], &mut out).expect("ally-occupied goal resolve");
        let decs = decision_map(&out);
        assert_eq!(decs[&10], GridStepAction::Wait, "stationary ally stays on goal");
        assert_ne!(
            decs[&20],
            GridStepAction::Step(Cell::new(5, 5)),
            "approaching agent must never overlap ally on occupied goal"
        );
        match decs[&20] {
            GridStepAction::SettleNearby(cell) => {
                assert!(grid.cell_cost(cell).expect("settle in bounds").is_passable());
                assert_ne!(cell, Cell::new(5, 5), "SettleNearby must not select ally's occupied cell");
                assert!(
                    cell.chebyshev(Cell::new(5, 5)) <= u32::from(cfg.occupied_goal_search_radius),
                    "SettleNearby {cell:?} exceeded search radius {}",
                    cfg.occupied_goal_search_radius
                );
                recovered = Some(decs[&20]);
                break;
            }
            GridStepAction::Replan => {
                recovered = Some(decs[&20]);
                break;
            }
            GridStepAction::Wait => {}
            other => panic!("unexpected action while recovering from ally-occupied goal: {other:?}"),
        }
    }
    assert!(recovered.is_some(), "approaching agent stalled eternally against stationary ally occupying its goal");

    // In a 2-cell dead-end alcove with occupied_goal_search_radius == 0, neither a nearby settle
    // cell nor a lateral sidestep exists, so after max_wait_ticks it must cleanly emit Replan.
    let alcove = grid_from_ascii(
        &[
            "####", "#..#", // only (1,1) and (2,1) are passable
            "####",
        ],
        1,
    );
    let zero_radius_cfg = GridCrowdConfig { occupied_goal_search_radius: 0, ..cfg };
    let alcove_ally = GridStepAgent {
        id: 10,
        pos: Cell::new(2, 1),
        prev_pos: None,
        desired_next: None,
        goal: Some(Cell::new(2, 1)),
        wait_ticks: 0,
        priority: 2,
        can_move: false,
    };
    let alcove_mover = GridStepAgent {
        id: 20,
        pos: Cell::new(1, 1),
        prev_pos: None,
        desired_next: Some(Cell::new(2, 1)),
        goal: Some(Cell::new(2, 1)),
        wait_ticks: zero_radius_cfg.max_wait_ticks + 1,
        priority: 1,
        can_move: true,
    };
    resolve_grid_crowd(&alcove, &zero_radius_cfg, &[alcove_ally, alcove_mover], &mut out)
        .expect("zero-radius dead-end occupied goal resolve");
    let decs_zero = decision_map(&out);
    assert_eq!(decs_zero[&20], GridStepAction::Replan);
}

#[test]
fn resolve_grid_crowd_is_invariant_to_agent_slice_permutation() {
    let grid = NavGrid::open(GridSize::new(9, 9).expect("9x9 open grid"));
    let cfg = GridCrowdConfig {
        topology: Topology::FourWay,
        tie_break: TieBreak::RowMajor,
        max_wait_ticks: 2,
        occupied_goal_search_radius: 2,
        step_salt: 99,
    };

    let agents = [
        // Two agents contesting cell (4,4) from North and West
        GridStepAgent {
            id: 1,
            pos: Cell::new(4, 3),
            prev_pos: Some(Cell::new(4, 2)),
            desired_next: Some(Cell::new(4, 4)),
            goal: Some(Cell::new(4, 7)),
            wait_ticks: 1,
            priority: 1,
            can_move: true,
        },
        GridStepAgent {
            id: 2,
            pos: Cell::new(3, 4),
            prev_pos: Some(Cell::new(2, 4)),
            desired_next: Some(Cell::new(4, 4)),
            goal: Some(Cell::new(7, 4)),
            wait_ticks: 1,
            priority: 1,
            can_move: true,
        },
        // Opposing pair wanting to swap between (6,4) and (7,4)
        GridStepAgent {
            id: 3,
            pos: Cell::new(6, 4),
            prev_pos: None,
            desired_next: Some(Cell::new(7, 4)),
            goal: Some(Cell::new(8, 4)),
            wait_ticks: 0,
            priority: 2,
            can_move: true,
        },
        GridStepAgent {
            id: 4,
            pos: Cell::new(7, 4),
            prev_pos: None,
            desired_next: Some(Cell::new(6, 4)),
            goal: Some(Cell::new(5, 4)),
            wait_ticks: 0,
            priority: 2,
            can_move: true,
        },
        // Stationary ally on (1,7) with approaching agent at (1,6)
        GridStepAgent {
            id: 5,
            pos: Cell::new(1, 7),
            prev_pos: None,
            desired_next: None,
            goal: Some(Cell::new(1, 7)),
            wait_ticks: 0,
            priority: 3,
            can_move: false,
        },
        GridStepAgent {
            id: 6,
            pos: Cell::new(1, 6),
            prev_pos: Some(Cell::new(1, 5)),
            desired_next: Some(Cell::new(1, 7)),
            goal: Some(Cell::new(1, 7)),
            wait_ticks: 3,
            priority: 1,
            can_move: true,
        },
    ];

    let mut base_out = Vec::new();
    resolve_grid_crowd(&grid, &cfg, &agents, &mut base_out).expect("base permutation");
    let base_map = decision_map(&base_out);

    let mut rev = agents;
    rev.reverse();
    let mut rot = agents;
    rot.rotate_left(2);
    let mixed = [agents[5], agents[1], agents[3], agents[0], agents[4], agents[2]];

    for perm in [&rev[..], &rot[..], &mixed[..]] {
        let mut out = Vec::new();
        resolve_grid_crowd(&grid, &cfg, perm, &mut out).expect("permuted resolve_grid_crowd");
        assert_eq!(decision_map(&out), base_map, "resolve_grid_crowd decisions must be invariant to agent slice order");
    }
}

#[test]
fn local_avoidance_coincident_agents_opposite_repulsion_and_order_invariance() {
    let cfg = AvoidanceConfig {
        bounds_min: Point::new(0, 0),
        bounds_max: Point::new(1000, 1000),
        cell_size: 100,
        neighbor_radius: 150,
        max_neighbors: 4,
        separation_weight: 100,
        coincident_salt: 42,
    };

    // Part A: Exact coincident pair must receive deterministic opposite non-zero repulsion.
    let a = AvoidanceAgent {
        id: 10,
        pos: Point::new(500, 500),
        desired_velocity: Point::new(0, 0),
        radius: 40,
        max_speed: 60,
        priority: 1,
    };
    let b = AvoidanceAgent { id: 20, ..a };

    let mut out_ab = Vec::new();
    LocalAvoidance::solve(&cfg, &[a, b], &mut out_ab).expect("coincident pair [a, b]");
    let map_ab = avoidance_map(&out_ab);

    let ra = map_ab[&10];
    let rb = map_ab[&20];
    assert_ne!(ra.velocity, Point::new(0, 0), "coincident agents must receive non-zero repulsion");
    assert_eq!(ra.velocity.x, -rb.velocity.x, "coincident repulsion X must be exact opposite");
    assert_eq!(ra.velocity.y, -rb.velocity.y, "coincident repulsion Y must be exact opposite");
    assert_ne!(ra.next_pos, rb.next_pos, "coincident agents must separate");
    assert_eq!(ra.neighbors_considered, 1);
    assert_eq!(rb.neighbors_considered, 1);

    let speed_sq = i64::from(ra.velocity.x).pow(2) + i64::from(ra.velocity.y).pow(2);
    assert!(speed_sq <= i64::from(a.max_speed).pow(2), "velocity must respect max_speed");

    // Reversing slice order must produce identical per-id AvoidanceResults.
    let mut out_ba = Vec::new();
    LocalAvoidance::solve(&cfg, &[b, a], &mut out_ba).expect("coincident pair [b, a]");
    assert_eq!(avoidance_map(&out_ba), map_ab);

    // Part B: 12 tightly clustered agents with max_neighbors = 4: verify neighbor cap,
    // speed clamp, bounds clamp, and permutation invariance.
    let mut cluster = Vec::with_capacity(12);
    for idx in 0..12_u64 {
        let row = (idx / 4) as i32;
        let col = (idx % 4) as i32;
        cluster.push(AvoidanceAgent {
            id: 100 + idx,
            pos: Point::new(480 + col * 12, 480 + row * 12),
            desired_velocity: Point::new(25, -15),
            radius: 30,
            max_speed: 45,
            priority: (idx % 3) as u8,
        });
    }

    let mut base_out = Vec::new();
    LocalAvoidance::solve(&cfg, &cluster, &mut base_out).expect("cluster avoidance");
    let base_map = avoidance_map(&base_out);
    for r in base_map.values() {
        assert!(r.neighbors_considered <= cfg.max_neighbors, "exceeded max_neighbors cap");
        assert!(
            r.next_pos.x >= cfg.bounds_min.x
                && r.next_pos.x <= cfg.bounds_max.x
                && r.next_pos.y >= cfg.bounds_min.y
                && r.next_pos.y <= cfg.bounds_max.y,
            "next_pos {:?} left configured bounds",
            r.next_pos
        );
        let v2 = i64::from(r.velocity.x).pow(2) + i64::from(r.velocity.y).pow(2);
        assert!(v2 <= 45_i64 * 45_i64, "velocity {:?} exceeded max_speed 45", r.velocity);
    }

    let mut rev_cluster = cluster.clone();
    rev_cluster.reverse();
    let mut rot_cluster = cluster;
    rot_cluster.rotate_left(5);
    for perm in [&rev_cluster[..], &rot_cluster[..]] {
        let mut perm_out = Vec::new();
        LocalAvoidance::solve(&cfg, perm, &mut perm_out).expect("permuted cluster avoidance");
        assert_eq!(avoidance_map(&perm_out), base_map, "LocalAvoidance::solve must be permutation-invariant");
    }

    // Part C: Bounds clamping at world edge.
    let edge_agent = AvoidanceAgent {
        id: 77,
        pos: Point::new(995, 5),
        desired_velocity: Point::new(40, -40),
        radius: 10,
        max_speed: 60,
        priority: 1,
    };
    let mut edge_out = Vec::new();
    LocalAvoidance::solve(&cfg, &[edge_agent], &mut edge_out).expect("bounds clamp solve");
    assert!(edge_out[0].next_pos.x <= cfg.bounds_max.x);
    assert!(edge_out[0].next_pos.y >= cfg.bounds_min.y);
}

#[test]
fn local_avoidance_solve_on_grid_slides_along_walls_without_penetration() {
    // 10x10 grid with a solid wall down column x = 5 (world x in 500..600).
    let mut grid = NavGrid::open(GridSize::new(10, 10).expect("10x10 grid"));
    let wall = Footprint::new(Cell::new(5, 0), 1, 10).expect("vertical wall");
    grid.apply_deltas(&[delta(wall, ObstacleOp::AddBlocker)]).expect("place wall");

    let cell_scale = 100_u32;
    let cfg = AvoidanceConfig {
        bounds_min: Point::new(0, 0),
        bounds_max: Point::new(999, 999),
        cell_size: 100,
        neighbor_radius: 120,
        max_neighbors: 6,
        separation_weight: 100,
        coincident_salt: 7,
    };

    // Single agent pushing diagonally (+x into wall, +y along open corridor):
    // must stay in passable x < 500 while sliding positively along y!
    let slider = AvoidanceAgent {
        id: 1,
        pos: Point::new(475, 450),
        desired_velocity: Point::new(45, 30),
        radius: 12,
        max_speed: 60,
        priority: 1,
    };
    let mut out = Vec::new();
    LocalAvoidance::solve_on_grid(&cfg, &grid, cell_scale, &[slider], &mut out).expect("single axis-slide");
    let res = out[0];
    let res_cell = Cell::new(res.next_pos.x / cell_scale as i32, res.next_pos.y / cell_scale as i32);
    assert!(
        grid.cell_cost(res_cell).expect("in bounds").is_passable(),
        "axis-sliding agent penetrated wall at {:?} (cell {res_cell:?})",
        res.next_pos
    );
    assert!(res.next_pos.x < 500, "agent must remain west of blocked column x=5");
    assert!(res.next_pos.y > 450, "agent must slide along free +y axis, got {:?}", res.next_pos);

    // Crowd of 9 agents pressing hard against the wall over 15 ticks: zero wall penetration!
    let mut crowd: Vec<AvoidanceAgent> = (0..9_u64)
        .map(|i| AvoidanceAgent {
            id: 10 + i,
            pos: Point::new(435 + ((i % 3) as i32) * 18, 360 + ((i / 3) as i32) * 35),
            desired_velocity: Point::new(35, 20),
            radius: 15,
            max_speed: 45,
            priority: 1,
        })
        .collect();

    for tick in 0..15_u64 {
        let tick_cfg = AvoidanceConfig { coincident_salt: 7 ^ tick, ..cfg };
        LocalAvoidance::solve_on_grid(&tick_cfg, &grid, cell_scale, &crowd, &mut out)
            .expect("crowd solve_on_grid tick");
        let results = avoidance_map(&out);
        for agent in &mut crowd {
            let r = results[&agent.id];
            let cell = Cell::new(r.next_pos.x / cell_scale as i32, r.next_pos.y / cell_scale as i32);
            assert!(
                grid.cell_cost(cell).expect("crowd cell in bounds").is_passable(),
                "agent {} clipped into blocked cell {cell:?} at world {:?} on tick {tick}",
                agent.id,
                r.next_pos
            );
            agent.pos = r.next_pos;
        }
    }
}

// ---------------------------------------------------------------------------
// 7. Dual-Gameplay Black-Box Scenarios Using the Exact Same Public API
// ---------------------------------------------------------------------------

#[derive(Debug, PartialEq, Eq)]
struct RtsScenarioDigest {
    initial_cost: u64,
    detour_cost: u64,
    recovered_cost: u64,
    group_slots: BTreeMap<u64, (Cell, bool)>,
    choke_ticks: u32,
    choke_final_positions: Vec<(u64, Cell)>,
    gen2_cost: u64,
}

fn run_rts_ridge_scenario() -> RtsScenarioDigest {
    let size = GridSize::new(64, 40).expect("64x40 ridge map");
    let mut base_costs = vec![CellCost::UNIT; size.cell_count()];

    // Central mountain ridge across x = 30..=33 with two openings:
    //   North pass: y = 8..=10 (3 cells tall)
    //   South pass: y = 28..=29 (2 cells tall)
    for y in 0..40_i32 {
        let in_north_pass = (8..=10).contains(&y);
        let in_south_pass = (28..=29).contains(&y);
        if !in_north_pass && !in_south_pass {
            for x in 30..=33_i32 {
                let idx = size.index_of(Cell::new(x, y)).expect("ridge cell in bounds");
                base_costs[idx] = CellCost::BLOCKED;
            }
        }
    }
    let mut grid = NavGrid::from_base_costs(size, base_costs, 1).expect("build 64x40 ridge grid");

    // Place 2x2 and 3x3 structures dynamically.
    let west_struct = Footprint::square(Cell::new(6, 18), 3).expect("west 3x3");
    let mid_struct = Footprint::square(Cell::new(24, 12), 2).expect("mid 2x2");
    let east_struct = Footprint::square(Cell::new(54, 18), 3).expect("east 3x3");
    let receipt = grid
        .apply_deltas(&[
            delta(west_struct, ObstacleOp::AddBlocker),
            delta(mid_struct, ObstacleOp::AddBlocker),
            delta(east_struct, ObstacleOp::AddBlocker),
        ])
        .expect("place initial structures");
    assert_eq!(receipt.changed_cells, 9 + 4 + 9);

    let mut scratch = PathScratch::with_capacity(size.cell_count());
    let start = Cell::new(10, 9);
    let east_goal = GoalRegion::manhattan(east_struct, 1);
    let req = PathRequest::single(start, east_goal).with_topology(Topology::EightWayNoCornerCut);

    // 1) Initial shortest route crosses the North pass.
    let initial_path = expect_found(find_path(&grid, &req, &mut scratch).expect("initial ridge path"));
    assert_path_valid(&grid, start, &req, &initial_path);
    assert!(
        initial_path.steps.iter().any(|c| c.x == 31 && (8..=10).contains(&c.y)),
        "initial path should cross the nearer North pass"
    );

    // 2) Dynamically barricade the North pass with a 3x3 footprint -> replan detours via South pass.
    let north_barricade = Footprint::square(Cell::new(30, 8), 3).expect("north 3x3 barricade");
    grid.apply_deltas(&[delta(north_barricade, ObstacleOp::AddBlocker)]).expect("seal north pass");

    let (replan_status, replan_outcome) = replan_if_needed(
        &grid,
        start,
        &req,
        Some(&initial_path),
        0,
        0,
        None,
        InvalidationPolicy::BlockedOnly { lookahead: 0 },
        &mut scratch,
    )
    .expect("replan after north barricade");
    assert!(matches!(replan_status, PlanStatus::NeedsReplan(ReplanReason::StepBlocked { .. })));
    let detour_path = expect_found(replan_outcome.expect("south pass detour"));
    assert_path_valid(&grid, start, &req, &detour_path);
    assert!(
        detour_path.steps.iter().any(|c| c.x == 31 && (28..=29).contains(&c.y)),
        "detour must cross the South pass"
    );
    assert!(detour_path.total_cost > initial_path.total_cost);

    // 3) Barricade the South pass too -> completely disconnected, zero wall clipping.
    let south_barricade = Footprint::square(Cell::new(30, 28), 2).expect("south 2x2 barricade");
    grid.apply_deltas(&[delta(south_barricade, ObstacleOp::AddBlocker)]).expect("seal south pass");
    assert_eq!(
        find_path(&grid, &req, &mut scratch).expect("sealed ridge query"),
        PathOutcome::Unreachable { reason: PathFailure::Disconnected, epoch: grid.epoch() }
    );

    // 4) Demolish both barricades -> exact original shortcut restored.
    grid.apply_deltas(&[
        delta(north_barricade, ObstacleOp::RemoveBlocker),
        delta(south_barricade, ObstacleOp::RemoveBlocker),
    ])
    .expect("demolish barricades");
    let recovered = expect_found(find_path(&grid, &req, &mut scratch).expect("post-demolish path"));
    assert_path_valid(&grid, start, &req, &recovered);
    assert_eq!(recovered.total_cost, initial_path.total_cost);
    assert_eq!(recovered.steps, initial_path.steps);

    // 5) Shared FlowField parity + group slot assignment near east structure.
    let flow_spec = FlowSpec::single(east_goal).with_topology(Topology::EightWayNoCornerCut);
    let gen1_flow = FlowField::build(&grid, &flow_spec).expect("build ridge flow field");
    assert_eq!(gen1_flow.trace_path(start, 256).expect("trace ridge flow"), PathOutcome::Found(recovered.clone()));

    let squad_origins: Vec<GroupAgentOrigin> =
        (0..6_u64).map(|i| GroupAgentOrigin { id: 100 + i, origin: Cell::new(10, 16 + i as i32) }).collect();
    let slots = assign_group_slots(
        &grid,
        Cell::new(50, 18),
        &squad_origins,
        Topology::EightWayNoCornerCut,
        AgentFootprint::UNIT,
        TieBreak::RowMajor,
    )
    .expect("assign ridge group slots");
    let group_slots = slot_map(&slots);
    let unique_slots: BTreeSet<Cell> = group_slots
        .values()
        .map(|&(cell, reachable)| {
            assert!(reachable);
            cell
        })
        .collect();
    assert_eq!(unique_slots.len(), squad_origins.len());

    // 6) Opposing 8-agent crossing through the 2-cell South pass.
    let choke_agents = [
        (1, Cell::new(28, 28), Cell::new(37, 28), 1),
        (2, Cell::new(27, 28), Cell::new(36, 28), 1),
        (3, Cell::new(28, 29), Cell::new(37, 29), 1),
        (4, Cell::new(27, 29), Cell::new(36, 29), 1),
        (5, Cell::new(36, 28), Cell::new(27, 28), 1),
        (6, Cell::new(37, 28), Cell::new(28, 28), 1),
        (7, Cell::new(36, 29), Cell::new(27, 29), 1),
        (8, Cell::new(37, 29), Cell::new(28, 29), 1),
    ];
    let (choke_ticks, choke_final_positions) = simulate_grid_corridor_crossing(
        &grid,
        &choke_agents,
        GridCrowdConfig {
            topology: Topology::FourWay,
            tie_break: TieBreak::RowMajor,
            max_wait_ticks: 2,
            occupied_goal_search_radius: 2,
            step_salt: 101,
        },
        120,
    );

    // 7) Reset across world generations 1 -> 2 and verify old handles are rejected.
    grid.reset_for_generation(2);
    assert_eq!(grid.world_generation(), 2);
    assert_eq!(grid.blocker_count(east_struct.origin).expect("cleared dynamic struct"), 0);
    assert_eq!(grid.cell_cost(Cell::new(30, 0)).expect("static ridge preserved"), CellCost::BLOCKED);
    assert_eq!(
        validate_path(
            &grid,
            start,
            &req,
            Some(&recovered),
            0,
            0,
            None,
            InvalidationPolicy::BlockedOnly { lookahead: 0 }
        )
        .expect("reject gen-1 path"),
        PlanStatus::NeedsReplan(ReplanReason::WorldGenerationMismatch { expected: 2, found: 1 })
    );
    assert_eq!(gen1_flow.status(&grid), FlowStatus::StaleGeneration { field_generation: 1, grid_generation: 2 });

    let gen2_path = expect_found(find_path(&grid, &req, &mut scratch).expect("gen-2 path"));
    assert_path_valid(&grid, start, &req, &gen2_path);
    assert_eq!(gen2_path.epoch.world_generation, 2);

    RtsScenarioDigest {
        initial_cost: initial_path.total_cost,
        detour_cost: detour_path.total_cost,
        recovered_cost: recovered.total_cost,
        group_slots,
        choke_ticks,
        choke_final_positions,
        gen2_cost: gen2_path.total_cost,
    }
}

#[test]
fn scenario_a_rts_ridge_map_dynamic_structures_choke_and_generation_reset() {
    let run1 = run_rts_ridge_scenario();
    let run2 = run_rts_ridge_scenario();
    assert_eq!(run1, run2, "Scenario A must be bit-for-bit deterministic across repeated runs");
}

#[derive(Debug, PartialEq, Eq)]
struct EvacuationScenarioDigest {
    evac_batch_samples: Vec<FlowSample>,
    courier_steps: Vec<Cell>,
    rerouted_exit_cell: Cell,
    avoidance_final_positions: Vec<(u64, Point)>,
}

fn run_evacuation_and_courier_scenario() -> EvacuationScenarioDigest {
    let size = GridSize::new(40, 24).expect("40x24 warehouse floorplan");
    let mut base_costs = vec![CellCost::UNIT; size.cell_count()];

    // Vertical divider wall at x = 16 with:
    //   - 1-cell narrow pedestrian doorway at y = 6
    //   - 3-cell wide freight doorway at y = 16..=18
    for y in 0..24_i32 {
        if y != 6 && !(16..=18).contains(&y) {
            let idx = size.index_of(Cell::new(16, y)).expect("divider cell");
            base_costs[idx] = CellCost::BLOCKED;
        }
    }
    // Horizontal corridor wall at y = 8, x = 17..=34 with a 3-cell hallway opening at x = 20..=22.
    for x in 17..=34_i32 {
        if !(20..=22).contains(&x) {
            let idx = size.index_of(Cell::new(x, 8)).expect("corridor wall cell");
            base_costs[idx] = CellCost::BLOCKED;
        }
    }
    // Weighted slow sorting floor at x = 24..=30, y = 10..=15 (cost 5).
    let slow_cost = CellCost::passable(5).expect("cost 5");
    for y in 10..=15_i32 {
        for x in 24..=30_i32 {
            let idx = size.index_of(Cell::new(x, y)).expect("slow zone cell");
            base_costs[idx] = slow_cost;
        }
    }

    let mut grid = NavGrid::from_base_costs(size, base_costs, 1).expect("build warehouse grid");
    let mut scratch = PathScratch::with_capacity(size.cell_count());

    // Two multi-cell InsideFootprint evacuation exits.
    let north_exit_fp = Footprint::new(Cell::new(19, 0), 4, 2).expect("north exit 4x2");
    let east_exit_fp = Footprint::new(Cell::new(38, 10), 2, 4).expect("east exit 2x4");
    let north_exit = GoalRegion::zone(north_exit_fp);
    let east_exit = GoalRegion::zone(east_exit_fp);

    let evac_spec = FlowSpec::multi(vec![north_exit, east_exit])
        .with_topology(Topology::EightWayNoCornerCut)
        .with_tie_break(TieBreak::RowMajor);

    let mut cache = FlowFieldCache::new(4);
    let field_rev1 = cache.get_or_build(&grid, &evac_spec).expect("build cached evacuation field");
    assert_eq!(field_rev1.status(&grid), FlowStatus::Fresh);

    // Check FlowField::trace_path vs find_path parity and exit selection.
    let probe_cells =
        [Cell::new(21, 5), Cell::new(21, 12), Cell::new(34, 12), Cell::new(10, 6), Cell::new(10, 17), Cell::new(20, 1)];
    for &start in &probe_cells {
        let req = PathRequest::multi(start, vec![north_exit, east_exit])
            .with_topology(Topology::EightWayNoCornerCut)
            .with_tie_break(TieBreak::RowMajor);
        let direct = find_path(&grid, &req, &mut scratch).expect("warehouse direct find_path");
        let traced = field_rev1.trace_path(start, 256).expect("warehouse flow trace");
        assert_eq!(traced, direct, "warehouse FlowField must match find_path at {start:?}");
    }

    // Evacuee at (21,12) currently exits via North hallway -> north_exit_fp.
    let north_traced = expect_found(field_rev1.trace_path(Cell::new(21, 12), 256).expect("north evac"));
    assert!(
        north_exit_fp.contains(*north_traced.steps.last().expect("non-empty")),
        "evacuee at (21,12) should choose nearer North exit while hallway is open"
    );
    // Evacuee at (34,12) exits via east_exit_fp.
    let east_traced = expect_found(field_rev1.trace_path(Cell::new(34, 12), 256).expect("east evac"));
    assert!(
        east_exit_fp.contains(*east_traced.steps.last().expect("non-empty")),
        "evacuee at (34,12) should choose nearer East exit"
    );

    let mut evac_batch_samples = Vec::new();
    field_rev1.sample_batch(&probe_cells, &mut evac_batch_samples).expect("evac sample_batch");
    assert_eq!(evac_batch_samples.len(), probe_cells.len());

    // Continuous crowd evacuation over the floorplan using LocalAvoidance::solve_on_grid.
    let cell_scale = 100_u32;
    let avoid_cfg = AvoidanceConfig {
        bounds_min: Point::new(0, 0),
        bounds_max: Point::new((size.width * cell_scale - 1) as i32, (size.height * cell_scale - 1) as i32),
        cell_size: 100,
        neighbor_radius: 140,
        max_neighbors: 6,
        separation_weight: 100,
        coincident_salt: 31,
    };
    let mut evacuees: Vec<AvoidanceAgent> = (0..8_u64)
        .map(|i| {
            let (wx, wy) = if i < 4 {
                (2050 + ((i % 2) as i32) * 70, 520 + ((i / 2) as i32) * 70)
            } else {
                let k = i - 4;
                (3350 + ((k % 2) as i32) * 70, 1120 + ((k / 2) as i32) * 70)
            };
            AvoidanceAgent {
                id: 500 + i,
                pos: Point::new(wx, wy),
                desired_velocity: Point::new(0, 0),
                radius: 18,
                max_speed: 35,
                priority: 1,
            }
        })
        .collect();

    let remaining_sum = |agents: &[AvoidanceAgent], field: &FlowField| -> u64 {
        agents
            .iter()
            .map(|a| {
                let cell = Cell::new(a.pos.x / cell_scale as i32, a.pos.y / cell_scale as i32);
                match field.sample(cell).expect("evacuee cell valid") {
                    FlowSample::AtGoal => 0,
                    FlowSample::Move { remaining_cost, .. } => remaining_cost,
                    FlowSample::Unreachable => panic!("evacuee landed in unreachable cell {cell:?}"),
                }
            })
            .sum()
    };
    let initial_remaining = remaining_sum(&evacuees, field_rev1);
    let mut avoid_out = Vec::new();
    for tick in 0..16_u64 {
        for agent in &mut evacuees {
            let cell = Cell::new(agent.pos.x / cell_scale as i32, agent.pos.y / cell_scale as i32);
            agent.desired_velocity = match field_rev1.sample(cell).expect("evac cell") {
                FlowSample::AtGoal | FlowSample::Unreachable => Point::new(0, 0),
                FlowSample::Move { next, .. } => {
                    let tx = next.x * cell_scale as i32 + (cell_scale as i32 / 2);
                    let ty = next.y * cell_scale as i32 + (cell_scale as i32 / 2);
                    let dx = (tx - agent.pos.x).clamp(-30, 30);
                    let dy = (ty - agent.pos.y).clamp(-30, 30);
                    Point::new(dx, dy)
                }
            };
        }
        let tick_cfg = AvoidanceConfig { coincident_salt: 31 ^ tick, ..avoid_cfg };
        LocalAvoidance::solve_on_grid(&tick_cfg, &grid, cell_scale, &evacuees, &mut avoid_out)
            .expect("evacuation solve_on_grid");
        let results = avoidance_map(&avoid_out);
        for agent in &mut evacuees {
            let r = results[&agent.id];
            assert!(r.neighbors_considered <= avoid_cfg.max_neighbors);
            let next_cell = Cell::new(r.next_pos.x / cell_scale as i32, r.next_pos.y / cell_scale as i32);
            assert!(
                grid.cell_cost(next_cell).expect("evacuee in bounds").is_passable(),
                "evacuee {} clipped wall at {:?} (cell {next_cell:?}) on tick {tick}",
                agent.id,
                r.next_pos
            );
            agent.pos = r.next_pos;
        }
    }
    let final_remaining = remaining_sum(&evacuees, field_rev1);
    assert!(
        final_remaining < initial_remaining,
        "continuous crowd evacuation should reduce remaining cost ({initial_remaining} -> {final_remaining})"
    );

    // Warehouse 2x2 courier vs 1x1 pedestrian across the divider wall at x = 16:
    // 1x1 takes narrow doorway (16,6); 2x2 must detour through wide freight doorway y = 16..=18.
    let ped_req = PathRequest::single(Cell::new(10, 6), GoalRegion::cell(Cell::new(20, 6)))
        .with_topology(Topology::EightWayNoCornerCut);
    let ped_path = expect_found(find_path(&grid, &ped_req, &mut scratch).expect("1x1 pedestrian path"));
    assert_path_valid(&grid, ped_req.start, &ped_req, &ped_path);
    assert!(ped_path.steps.contains(&Cell::new(16, 6)), "1x1 pedestrian uses narrow doorway (16,6)");

    let fp2 = AgentFootprint::square(2).expect("2x2 pallet cart");
    let courier_req = PathRequest::single(Cell::new(10, 6), GoalRegion::cell(Cell::new(20, 5)))
        .with_topology(Topology::EightWayNoCornerCut)
        .with_agent(fp2);
    let courier_path = expect_found(find_path(&grid, &courier_req, &mut scratch).expect("2x2 courier path"));
    assert_path_valid(&grid, courier_req.start, &courier_req, &courier_path);
    assert!(
        courier_path.steps.iter().any(|c| c.x == 16 && (16..=17).contains(&c.y)),
        "2x2 courier must cross x=16 via the 3-cell freight doorway"
    );

    // Dynamic hallway blockage: close the north hallway at (20..=22, 8) and verify cache invalidation + reroute.
    let standalone_old = FlowField::build(&grid, &evac_spec).expect("snapshot rev-1 field");
    let hallway_block = Footprint::new(Cell::new(20, 8), 3, 1).expect("3x1 hallway blocker");
    let rev_before = grid.revision();
    grid.apply_deltas(&[delta(hallway_block, ObstacleOp::AddBlocker)]).expect("block north hallway");
    assert_eq!(
        standalone_old.status(&grid),
        FlowStatus::StaleRevision { field_revision: rev_before, grid_revision: grid.revision() }
    );
    assert!(cache.prune_stale(&grid) >= 1, "prune_stale must drop stale-revision cached fields");

    let field_rev2 = cache.get_or_build(&grid, &evac_spec).expect("rebuild evacuation field after blockage");
    assert_eq!(field_rev2.status(&grid), FlowStatus::Fresh);
    assert_eq!(field_rev2.epoch(), grid.epoch());

    // Evacuee at (21,12) must now reroute to East exit (and bypass the cost-5 sorting floor!).
    let rerouted = expect_found(field_rev2.trace_path(Cell::new(21, 12), 256).expect("rerouted evac"));
    let rerouted_exit_cell = *rerouted.steps.last().expect("non-empty rerouted path");
    assert!(
        east_exit_fp.contains(rerouted_exit_cell),
        "blocked north hallway must reroute (21,12) to East exit, got {rerouted_exit_cell:?}"
    );
    let avoided_slow_zone = rerouted.steps.iter().all(|c| !((24..=30).contains(&c.x) && (10..=15).contains(&c.y)));
    assert!(avoided_slow_zone, "rerouted path should bypass the cost-5 sorting floor");

    EvacuationScenarioDigest {
        evac_batch_samples,
        courier_steps: courier_path.steps,
        rerouted_exit_cell,
        avoidance_final_positions: evacuees.into_iter().map(|a| (a.id, a.pos)).collect(),
    }
}

#[test]
fn scenario_b_evacuation_and_courier_routing_with_cache_and_local_avoidance() {
    let run1 = run_evacuation_and_courier_scenario();
    let run2 = run_evacuation_and_courier_scenario();
    assert_eq!(run1, run2, "Scenario B must be bit-for-bit deterministic across repeated runs");
}
