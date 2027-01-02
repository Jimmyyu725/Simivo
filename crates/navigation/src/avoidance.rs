use std::cmp::{Ordering, Reverse};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

use simivo_spatial::PointGrid;

use crate::{
    AvoidanceAgent, AvoidanceConfig, AvoidanceResult, Cell, CellCost, GridCrowdConfig, GridStepAction, GridStepAgent,
    GridStepDecision, NavError, NavGrid, Point, TieBreak, Topology,
};

const COINCIDENT_DIRS: [(i128, i128); 8] = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)];

/// Deterministic local crowd avoidance backed by [`simivo_spatial::PointGrid`].
#[derive(Debug, Default)]
pub struct LocalAvoidance;

#[derive(Clone, Copy)]
struct NeighborCandidate {
    dist_sq: u128,
    id: u64,
    pos_y: i32,
    pos_x: i32,
    index: usize,
}

impl LocalAvoidance {
    /// Compute permutation-invariant integer avoidance velocities and next
    /// positions inside `config.bounds_min..=config.bounds_max`.
    pub fn solve(
        config: &AvoidanceConfig,
        agents: &[AvoidanceAgent],
        out: &mut Vec<AvoidanceResult>,
    ) -> Result<(), NavError> {
        if config.cell_size == 0 {
            return Err(NavError::InvalidAvoidanceConfig("cell_size must be positive"));
        }
        if config.bounds_min.x > config.bounds_max.x || config.bounds_min.y > config.bounds_max.y {
            return Err(NavError::InvalidAvoidanceConfig("invalid bounds"));
        }
        if agents.is_empty() {
            out.clear();
            return Ok(());
        }

        let mut points = Vec::with_capacity(agents.len());
        let mut max_agent_radius = 0_u32;
        for agent in agents {
            points.push(agent.pos);
            max_agent_radius = max_agent_radius.max(agent.radius);
        }
        let point_grid = PointGrid::new(config.bounds_min, config.bounds_max, config.cell_size, &points)?;

        out.clear();
        out.reserve(agents.len());

        let mut hits = Vec::new();
        let mut neighbors: Vec<NeighborCandidate> = Vec::new();
        let min_x = i64::from(config.bounds_min.x);
        let max_x = i64::from(config.bounds_max.x);
        let min_y = i64::from(config.bounds_min.y);
        let max_y = i64::from(config.bounds_max.y);

        for (agent_idx, agent) in agents.iter().enumerate() {
            let mut sep_x: i128 = 0;
            let mut sep_y: i128 = 0;
            let mut neighbors_considered: u16 = 0;

            if config.max_neighbors > 0 {
                let query_r = config.neighbor_radius.max(agent.radius.saturating_add(max_agent_radius));
                point_grid.query_radius(agent.pos, query_r, &mut hits);

                neighbors.clear();
                for &hit_u32 in &hits {
                    let hit_idx = hit_u32 as usize;
                    if hit_idx == agent_idx {
                        continue;
                    }
                    let other = &agents[hit_idx];
                    let pair_r = config.neighbor_radius.max(agent.radius.saturating_add(other.radius));
                    let pair_r_sq = u128::from(pair_r) * u128::from(pair_r);
                    let dx_abs = u128::from(agent.pos.x.abs_diff(other.pos.x));
                    let dy_abs = u128::from(agent.pos.y.abs_diff(other.pos.y));
                    let dist_sq = dx_abs * dx_abs + dy_abs * dy_abs;
                    if dist_sq < pair_r_sq {
                        neighbors.push(NeighborCandidate {
                            dist_sq,
                            id: other.id,
                            pos_y: other.pos.y,
                            pos_x: other.pos.x,
                            index: hit_idx,
                        });
                    }
                }

                neighbors.sort_unstable_by_key(|n| (n.dist_sq, n.id, n.pos_y, n.pos_x));
                neighbors.truncate(usize::from(config.max_neighbors));
                neighbors_considered = neighbors.len() as u16;

                for candidate in &neighbors {
                    let other = &agents[candidate.index];
                    let pair_r = config.neighbor_radius.max(agent.radius.saturating_add(other.radius));
                    let yield_num: i128 = match agent.priority.cmp(&other.priority) {
                        Ordering::Less => 3,
                        Ordering::Equal => 2,
                        Ordering::Greater => 1,
                    };

                    if candidate.dist_sq == 0 {
                        let (dir_x, dir_y) = coincident_direction(agent.id, other.id, config.coincident_salt);
                        let sign: i128 = if agent.id < other.id { -1 } else { 1 };
                        let mag = i128::from(pair_r.max(1).min(agent.max_speed.max(1)));
                        let push = ((mag * yield_num) / 4).max(1);
                        sep_x += dir_x * sign * push;
                        sep_y += dir_y * sign * push;
                    } else {
                        let dist = candidate.dist_sq.isqrt().max(1);
                        let overlap = u128::from(pair_r).saturating_sub(dist);
                        let dx = i128::from(agent.pos.x) - i128::from(other.pos.x);
                        let dy = i128::from(agent.pos.y) - i128::from(other.pos.y);
                        let denom = (dist as i128) * 4;
                        sep_x += (dx * (overlap as i128) * yield_num) / denom;
                        sep_y += (dy * (overlap as i128) * yield_num) / denom;
                    }
                }
            }

            let raw_vx = i128::from(agent.desired_velocity.x) + (sep_x * i128::from(config.separation_weight)) / 100;
            let raw_vy = i128::from(agent.desired_velocity.y) + (sep_y * i128::from(config.separation_weight)) / 100;
            let (vx, vy) = clamp_velocity(raw_vx, raw_vy, agent.max_speed);

            let next_x = (i64::from(agent.pos.x) + vx).clamp(min_x, max_x) as i32;
            let next_y = (i64::from(agent.pos.y) + vy).clamp(min_y, max_y) as i32;
            let next_pos = Point::new(next_x, next_y);
            let velocity = Point::new(
                clamp_i64_to_i32(i64::from(next_pos.x) - i64::from(agent.pos.x)),
                clamp_i64_to_i32(i64::from(next_pos.y) - i64::from(agent.pos.y)),
            );

            out.push(AvoidanceResult {
                id: agent.id,
                velocity,
                next_pos,
                neighbors_considered,
                crowded: sep_x != 0 || sep_y != 0,
            });
        }

        Ok(())
    }

    /// Same as [`Self::solve`], plus axis-separated obstacle sliding against `grid`
    /// where each grid cell spans `cell_scale x cell_scale` world units.
    pub fn solve_on_grid(
        config: &AvoidanceConfig,
        grid: &NavGrid,
        cell_scale: u32,
        agents: &[AvoidanceAgent],
        out: &mut Vec<AvoidanceResult>,
    ) -> Result<(), NavError> {
        if cell_scale == 0 {
            return Err(NavError::InvalidAvoidanceConfig("cell_scale must be positive"));
        }
        Self::solve(config, agents, out)?;

        let scale = i64::from(cell_scale);
        for (agent, result) in agents.iter().zip(out.iter_mut()) {
            let start_x = i64::from(agent.pos.x);
            let start_y = i64::from(agent.pos.y);
            let target_x = i64::from(result.next_pos.x);
            let target_y = i64::from(result.next_pos.y);

            let moved_x = slide_x(grid, scale, start_x, target_x, start_y);
            let moved_y = slide_y(grid, scale, moved_x, start_y, target_y);
            let next_pos = Point::new(moved_x as i32, moved_y as i32);
            let velocity = Point::new(clamp_i64_to_i32(moved_x - start_x), clamp_i64_to_i32(moved_y - start_y));
            result.next_pos = next_pos;
            result.velocity = velocity;
        }

        Ok(())
    }
}

/// Resolve discrete tile-step contention, opposing corridor passing,
/// anti-oscillation, and occupied-goal settling deterministically.
pub fn resolve_grid_crowd(
    grid: &NavGrid,
    config: &GridCrowdConfig,
    agents: &[GridStepAgent],
    out: &mut Vec<GridStepDecision>,
) -> Result<(), NavError> {
    let size = grid.size();
    for agent in agents {
        if !size.contains(agent.pos) {
            return Err(NavError::CellOutOfBounds { cell: agent.pos, size });
        }
    }
    if agents.is_empty() {
        out.clear();
        return Ok(());
    }

    let mut order: Vec<usize> = (0..agents.len()).collect();
    order.sort_unstable_by_key(|&idx| {
        let agent = &agents[idx];
        (Reverse(agent.priority), Reverse(agent.wait_ticks), splitmix64(agent.id ^ config.step_salt), agent.id)
    });

    let mut state = CrowdState::new(grid, config, agents, &order);
    state.run_swaps(&order);
    state.run_convoy_steps(&order);
    state.run_fallbacks(&order);

    out.clear();
    out.reserve(agents.len());
    for (idx, agent) in agents.iter().enumerate() {
        out.push(GridStepDecision { id: agent.id, action: state.decisions[idx].unwrap_or(GridStepAction::Wait) });
    }
    Ok(())
}

fn clamp_i64_to_i32(value: i64) -> i32 {
    value.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
}

const fn splitmix64(mut value: u64) -> u64 {
    value = value.wrapping_add(0x9E37_79B9_7F4A_7C15);
    value = (value ^ (value >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    value ^ (value >> 31)
}

fn coincident_direction(id_a: u64, id_b: u64, salt: u64) -> (i128, i128) {
    let lo = id_a.min(id_b);
    let hi = id_a.max(id_b);
    let mixed = splitmix64(lo ^ splitmix64(hi.wrapping_add(0x9E37_79B9_7F4A_7C15)) ^ splitmix64(salt));
    COINCIDENT_DIRS[(mixed as usize) & 7]
}

fn clamp_velocity(mut vx: i128, mut vy: i128, max_speed: u32) -> (i64, i64) {
    if max_speed == 0 || (vx == 0 && vy == 0) {
        return (0, 0);
    }

    const SCALE_LIMIT: u128 = 1_u128 << 62;
    while vx.unsigned_abs() > SCALE_LIMIT || vy.unsigned_abs() > SCALE_LIMIT {
        vx /= 2;
        vy /= 2;
    }

    let max_s = u128::from(max_speed);
    let max_sq = max_s * max_s;
    let ax = vx.unsigned_abs();
    let ay = vy.unsigned_abs();
    let len_sq = ax * ax + ay * ay;
    if len_sq <= max_sq {
        return (vx as i64, vy as i64);
    }

    let floor_norm = len_sq.isqrt().max(1);
    let max_s_i128 = i128::from(max_speed);
    let mut sx = (vx * max_s_i128) / (floor_norm as i128);
    let mut sy = (vy * max_s_i128) / (floor_norm as i128);
    let sx_abs = sx.unsigned_abs();
    let sy_abs = sy.unsigned_abs();
    if sx_abs * sx_abs + sy_abs * sy_abs > max_sq {
        let ceil_norm = floor_norm + 1;
        sx = (vx * max_s_i128) / (ceil_norm as i128);
        sy = (vy * max_s_i128) / (ceil_norm as i128);
    }
    if sx == 0 && sy == 0 {
        if ax >= ay {
            sx = vx.signum();
        } else {
            sy = vy.signum();
        }
    }
    (sx as i64, sy as i64)
}

fn is_cell_passable_i64(grid: &NavGrid, cx: i64, cy: i64) -> bool {
    let Ok(x) = i32::try_from(cx) else {
        return false;
    };
    let Ok(y) = i32::try_from(cy) else {
        return false;
    };
    grid.cell_cost(Cell::new(x, y)).is_ok_and(CellCost::is_passable)
}

fn slide_x(grid: &NavGrid, scale: i64, start_x: i64, target_x: i64, fixed_y: i64) -> i64 {
    let cy = fixed_y.div_euclid(scale);
    let start_cx = start_x.div_euclid(scale);
    if !is_cell_passable_i64(grid, start_cx, cy) || start_x == target_x {
        return start_x;
    }
    let target_cx = target_x.div_euclid(scale);
    match target_cx.cmp(&start_cx) {
        Ordering::Equal => target_x,
        Ordering::Greater => {
            for cx in (start_cx + 1)..=target_cx {
                if !is_cell_passable_i64(grid, cx, cy) {
                    return cx * scale - 1;
                }
            }
            target_x
        }
        Ordering::Less => {
            for cx in (target_cx..start_cx).rev() {
                if !is_cell_passable_i64(grid, cx, cy) {
                    return (cx + 1) * scale;
                }
            }
            target_x
        }
    }
}

fn slide_y(grid: &NavGrid, scale: i64, fixed_x: i64, start_y: i64, target_y: i64) -> i64 {
    let cx = fixed_x.div_euclid(scale);
    let start_cy = start_y.div_euclid(scale);
    if !is_cell_passable_i64(grid, cx, start_cy) || start_y == target_y {
        return start_y;
    }
    let target_cy = target_y.div_euclid(scale);
    match target_cy.cmp(&start_cy) {
        Ordering::Equal => target_y,
        Ordering::Greater => {
            for cy in (start_cy + 1)..=target_cy {
                if !is_cell_passable_i64(grid, cx, cy) {
                    return cy * scale - 1;
                }
            }
            target_y
        }
        Ordering::Less => {
            for cy in (target_cy..start_cy).rev() {
                if !is_cell_passable_i64(grid, cx, cy) {
                    return (cy + 1) * scale;
                }
            }
            target_y
        }
    }
}

fn is_grid_cell_passable(grid: &NavGrid, cell: Cell) -> bool {
    grid.cell_cost(cell).is_ok_and(CellCost::is_passable)
}

fn legal_step(grid: &NavGrid, from: Cell, to: Cell, topology: Topology) -> bool {
    let dx64 = i64::from(to.x) - i64::from(from.x);
    let dy64 = i64::from(to.y) - i64::from(from.y);
    if !(-1..=1).contains(&dx64) || !(-1..=1).contains(&dy64) || (dx64 == 0 && dy64 == 0) {
        return false;
    }
    let offset = (dx64 as i32, dy64 as i32);
    if !TieBreak::RowMajor.directions(topology).contains(&offset) || !is_grid_cell_passable(grid, to) {
        return false;
    }
    if topology == Topology::EightWayNoCornerCut && offset.0 != 0 && offset.1 != 0 {
        let ortho_x = Cell::new(to.x, from.y);
        let ortho_y = Cell::new(from.x, to.y);
        if !is_grid_cell_passable(grid, ortho_x) || !is_grid_cell_passable(grid, ortho_y) {
            return false;
        }
    }
    true
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct SettleCandidate {
    depth: u16,
    dist_to_goal_sq: u64,
    dist_to_agent_sq: u64,
    row_major: (i32, i32),
    cell: Cell,
}

struct CrowdState<'a> {
    grid: &'a NavGrid,
    config: &'a GridCrowdConfig,
    agents: &'a [GridStepAgent],
    occupants: BTreeMap<Cell, Vec<usize>>,
    reserved_cells: BTreeSet<Cell>,
    decisions: Vec<Option<GridStepAction>>,
}

impl<'a> CrowdState<'a> {
    fn new(grid: &'a NavGrid, config: &'a GridCrowdConfig, agents: &'a [GridStepAgent], order: &[usize]) -> Self {
        let mut occupants: BTreeMap<Cell, Vec<usize>> = BTreeMap::new();
        let mut reserved_cells = BTreeSet::new();
        let mut decisions = vec![None; agents.len()];

        for &idx in order {
            let agent = &agents[idx];
            occupants.entry(agent.pos).or_default().push(idx);
            let stays_idle = !agent.can_move
                || agent.desired_next == Some(agent.pos)
                || (agent.desired_next.is_none() && agent.goal.is_none_or(|g| g == agent.pos));
            if stays_idle {
                decisions[idx] = Some(GridStepAction::Wait);
                reserved_cells.insert(agent.pos);
            }
        }

        Self { grid, config, agents, occupants, reserved_cells, decisions }
    }

    fn is_occupied(&self, cell: Cell) -> bool {
        self.occupants.get(&cell).is_some_and(|list| !list.is_empty())
    }

    fn remove_occupant(&mut self, cell: Cell, idx: usize) {
        if let Some(list) = self.occupants.get_mut(&cell) {
            list.retain(|&entry| entry != idx);
            if list.is_empty() {
                self.occupants.remove(&cell);
            }
        }
    }

    fn has_settled_occupant(&self, cell: Cell, requester_id: u64) -> bool {
        let Some(list) = self.occupants.get(&cell) else {
            return false;
        };
        list.iter().any(|&occ_idx| {
            if matches!(self.decisions[occ_idx], Some(GridStepAction::Swap { .. })) {
                return false;
            }
            let occ = self.agents[occ_idx];
            occ.id != requester_id && (!occ.can_move || occ.desired_next.is_none() || occ.goal == Some(cell))
        })
    }

    fn run_swaps(&mut self, order: &[usize]) {
        for &a_idx in order {
            if self.decisions[a_idx].is_some() {
                continue;
            }
            let a = self.agents[a_idx];
            let Some(b_pos) = a.desired_next else {
                continue;
            };
            if b_pos == a.pos || self.reserved_cells.contains(&a.pos) || self.reserved_cells.contains(&b_pos) {
                continue;
            }
            if !legal_step(self.grid, a.pos, b_pos, self.config.topology)
                || !legal_step(self.grid, b_pos, a.pos, self.config.topology)
            {
                continue;
            }
            let partner = self.occupants.get(&b_pos).and_then(|list| {
                list.iter().copied().find(|&b_idx| {
                    let b = self.agents[b_idx];
                    b_idx != a_idx
                        && self.decisions[b_idx].is_none()
                        && b.can_move
                        && b.id != a.id
                        && b.desired_next == Some(a.pos)
                })
            });
            if let Some(b_idx) = partner {
                let b = self.agents[b_idx];
                self.decisions[a_idx] = Some(GridStepAction::Swap { to: b.pos, with_agent: b.id });
                self.decisions[b_idx] = Some(GridStepAction::Swap { to: a.pos, with_agent: a.id });
                self.reserved_cells.insert(a.pos);
                self.reserved_cells.insert(b.pos);
            }
        }
    }

    fn run_convoy_steps(&mut self, order: &[usize]) {
        let mut waiting_for: BTreeMap<Cell, Vec<usize>> = BTreeMap::new();
        for &idx in order {
            if self.decisions[idx].is_some() {
                continue;
            }
            let agent = self.agents[idx];
            let Some(to) = agent.desired_next else {
                continue;
            };
            if to != agent.pos && legal_step(self.grid, agent.pos, to, self.config.topology) {
                waiting_for.entry(to).or_default().push(idx);
            }
        }

        let mut vacating: Vec<(usize, Cell)> = Vec::new();
        for (&target, waiters) in &waiting_for {
            if self.reserved_cells.contains(&target) || self.is_occupied(target) {
                continue;
            }
            if let Some(&winner) = waiters.first() {
                self.decisions[winner] = Some(GridStepAction::Step(target));
                self.reserved_cells.insert(target);
                vacating.push((winner, self.agents[winner].pos));
            }
        }

        while !vacating.is_empty() {
            let mut newly_vacated = BTreeSet::new();
            for (idx, from) in vacating.drain(..) {
                self.remove_occupant(from, idx);
                if !self.is_occupied(from) && !self.reserved_cells.contains(&from) {
                    newly_vacated.insert(from);
                }
            }

            for cell in newly_vacated {
                if self.reserved_cells.contains(&cell) || self.is_occupied(cell) {
                    continue;
                }
                let winner = waiting_for
                    .get(&cell)
                    .and_then(|waiters| waiters.iter().copied().find(|&idx| self.decisions[idx].is_none()));
                if let Some(winner) = winner {
                    self.decisions[winner] = Some(GridStepAction::Step(cell));
                    self.reserved_cells.insert(cell);
                    vacating.push((winner, self.agents[winner].pos));
                }
            }
        }
    }

    fn run_fallbacks(&mut self, order: &[usize]) {
        for &a_idx in order {
            if self.decisions[a_idx].is_some() {
                continue;
            }
            let agent = self.agents[a_idx];
            let occupied_goal = agent
                .goal
                .filter(|&goal| goal != agent.pos)
                .filter(|&goal| self.has_settled_occupant(goal, agent.id));

            if let Some(goal) = occupied_goal {
                if agent.wait_ticks >= self.config.max_wait_ticks {
                    if let Some(action) = self.try_settle_occupied_goal(a_idx, goal) {
                        self.decisions[a_idx] = Some(action);
                        continue;
                    }
                } else if legal_step(self.grid, agent.pos, goal, self.config.topology) {
                    self.decisions[a_idx] = Some(GridStepAction::Wait);
                    self.reserved_cells.insert(agent.pos);
                    continue;
                }
            }

            let allow_lateral = occupied_goal.is_none();
            let sidestep = agent
                .desired_next
                .filter(|&next| next != agent.pos)
                .and_then(|next| self.try_sidestep(a_idx, next, allow_lateral));
            if let Some(cand) = sidestep {
                self.decisions[a_idx] = Some(GridStepAction::Step(cand));
                continue;
            }

            let action = if agent.desired_next.is_some_and(|next| next != agent.pos)
                && agent.wait_ticks >= self.config.max_wait_ticks
            {
                GridStepAction::Replan
            } else {
                GridStepAction::Wait
            };
            self.decisions[a_idx] = Some(action);
            self.reserved_cells.insert(agent.pos);
        }
    }

    fn try_settle_occupied_goal(&mut self, a_idx: usize, goal: Cell) -> Option<GridStepAction> {
        let max_radius = self.config.occupied_goal_search_radius;
        if max_radius == 0 {
            return None;
        }
        let agent = self.agents[a_idx];
        if legal_step(self.grid, agent.pos, goal, self.config.topology) {
            self.reserved_cells.insert(agent.pos);
            return Some(GridStepAction::SettleNearby(agent.pos));
        }

        let (agent_within_radius, best_alt) = self.search_nearby_settle(goal, agent.pos, max_radius);
        if agent_within_radius {
            if let Some(closer) = self.find_immediate_closer_cell(agent.pos, goal) {
                self.reserved_cells.insert(agent.pos);
                self.reserved_cells.insert(closer);
                return Some(GridStepAction::SettleNearby(closer));
            }
            self.reserved_cells.insert(agent.pos);
            return Some(GridStepAction::SettleNearby(agent.pos));
        }

        if let Some(alt) = best_alt {
            self.reserved_cells.insert(agent.pos);
            self.reserved_cells.insert(alt);
            return Some(GridStepAction::SettleNearby(alt));
        }
        None
    }

    fn find_immediate_closer_cell(&self, pos: Cell, goal: Cell) -> Option<Cell> {
        let cur_dist = pos.dist_sq(goal);
        let mut best: Option<(u64, usize, Cell)> = None;
        for (dir_idx, &(dx, dy)) in self.config.tie_break.directions(self.config.topology).iter().enumerate() {
            let (Some(nx), Some(ny)) = (pos.x.checked_add(dx), pos.y.checked_add(dy)) else {
                continue;
            };
            let cand = Cell::new(nx, ny);
            if cand == goal
                || !legal_step(self.grid, pos, cand, self.config.topology)
                || self.is_occupied(cand)
                || self.reserved_cells.contains(&cand)
            {
                continue;
            }
            let cand_dist = cand.dist_sq(goal);
            if cand_dist < cur_dist
                && best.is_none_or(|(best_dist, best_rank, _)| (cand_dist, dir_idx) < (best_dist, best_rank))
            {
                best = Some((cand_dist, dir_idx, cand));
            }
        }
        best.map(|(_, _, cell)| cell)
    }

    fn search_nearby_settle(&self, goal: Cell, agent_pos: Cell, max_radius: u16) -> (bool, Option<Cell>) {
        let mut visited = BTreeSet::new();
        let mut queue = VecDeque::new();
        visited.insert(goal);
        queue.push_back((goal, 0_u16));

        let can_reach_agent = agent_pos.chebyshev(goal) <= u32::from(max_radius);
        let mut agent_within_radius = false;
        let mut best_alt: Option<SettleCandidate> = None;

        while let Some((cur, depth)) = queue.pop_front() {
            if depth >= max_radius {
                continue;
            }
            if !can_reach_agent && best_alt.is_some_and(|best| depth >= best.depth) {
                break;
            }
            let next_depth = depth + 1;
            for &(dx, dy) in self.config.tie_break.directions(self.config.topology) {
                let (Some(nx), Some(ny)) = (cur.x.checked_add(dx), cur.y.checked_add(dy)) else {
                    continue;
                };
                let next = Cell::new(nx, ny);
                if !legal_step(self.grid, cur, next, self.config.topology) || !visited.insert(next) {
                    continue;
                }
                if next == agent_pos {
                    agent_within_radius = true;
                }
                if !self.is_occupied(next) && !self.reserved_cells.contains(&next) {
                    let candidate = SettleCandidate {
                        depth: next_depth,
                        dist_to_goal_sq: next.dist_sq(goal),
                        dist_to_agent_sq: next.dist_sq(agent_pos),
                        row_major: next.row_major_key(),
                        cell: next,
                    };
                    if best_alt.is_none_or(|best| candidate < best) {
                        best_alt = Some(candidate);
                    }
                }
                if next_depth < max_radius && (can_reach_agent || best_alt.is_none()) {
                    queue.push_back((next, next_depth));
                }
            }
        }

        (agent_within_radius, best_alt.map(|c| c.cell))
    }

    fn try_sidestep(&mut self, a_idx: usize, desired_next: Cell, allow_lateral: bool) -> Option<Cell> {
        let agent = self.agents[a_idx];
        let target = agent.goal.unwrap_or(desired_next);
        let cur_dist = agent.pos.dist_sq(target);
        let desired_dx = i64::from(desired_next.x) - i64::from(agent.pos.x);
        let desired_dy = i64::from(desired_next.y) - i64::from(agent.pos.y);

        let mut best: Option<(u64, usize, Cell)> = None;
        for (dir_idx, &(dx, dy)) in self.config.tie_break.directions(self.config.topology).iter().enumerate() {
            let (Some(nx), Some(ny)) = (agent.pos.x.checked_add(dx), agent.pos.y.checked_add(dy)) else {
                continue;
            };
            let cand = Cell::new(nx, ny);
            if Some(cand) == agent.prev_pos
                || !legal_step(self.grid, agent.pos, cand, self.config.topology)
                || self.is_occupied(cand)
                || self.reserved_cells.contains(&cand)
            {
                continue;
            }

            let cand_dist = cand.dist_sq(target);
            let strictly_closer = cand_dist < cur_dist;
            let dot = i64::from(dx) * desired_dx + i64::from(dy) * desired_dy;
            let acceptable = strictly_closer || (allow_lateral && agent.wait_ticks > 0 && dot >= 0);
            if !acceptable {
                continue;
            }

            if best.is_none_or(|(best_dist, best_rank, _)| (cand_dist, dir_idx) < (best_dist, best_rank)) {
                best = Some((cand_dist, dir_idx, cand));
            }
        }

        if let Some((_, _, cand)) = best {
            self.remove_occupant(agent.pos, a_idx);
            self.reserved_cells.insert(cand);
            return Some(cand);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use simivo_spatial::SpatialError;

    use super::*;
    use crate::GridSize;

    fn sample_avoidance_config() -> AvoidanceConfig {
        AvoidanceConfig {
            bounds_min: Point::new(0, 0),
            bounds_max: Point::new(200, 200),
            cell_size: 16,
            neighbor_radius: 20,
            max_neighbors: 8,
            separation_weight: 100,
            coincident_salt: 42,
        }
    }

    fn grid_from_ascii(rows: &[&str]) -> NavGrid {
        let height = rows.len() as u32;
        let width = rows[0].len() as u32;
        let size = GridSize::new(width, height).unwrap();
        let mut blocked = Vec::with_capacity(size.cell_count());
        for row in rows {
            for byte in row.bytes() {
                blocked.push(byte == b'#');
            }
        }
        NavGrid::from_blocked_mask(size, &blocked, 1).unwrap()
    }

    fn results_by_id(results: &[AvoidanceResult]) -> BTreeMap<u64, AvoidanceResult> {
        results.iter().copied().map(|res| (res.id, res)).collect()
    }

    fn decisions_by_id(decisions: &[GridStepDecision]) -> BTreeMap<u64, GridStepAction> {
        decisions.iter().copied().map(|dec| (dec.id, dec.action)).collect()
    }

    #[test]
    fn local_avoidance_validation_is_atomic_and_handles_empty() {
        let sentinel = AvoidanceResult {
            id: 99,
            velocity: Point::new(1, 2),
            next_pos: Point::new(3, 4),
            neighbors_considered: 1,
            crowded: true,
        };
        let mut out = vec![sentinel];

        let mut bad_cell = sample_avoidance_config();
        bad_cell.cell_size = 0;
        assert_eq!(
            LocalAvoidance::solve(&bad_cell, &[], &mut out),
            Err(NavError::InvalidAvoidanceConfig("cell_size must be positive"))
        );
        assert_eq!(out, [sentinel]);

        let mut bad_bounds = sample_avoidance_config();
        bad_bounds.bounds_min = Point::new(10, 0);
        bad_bounds.bounds_max = Point::new(5, 10);
        assert_eq!(
            LocalAvoidance::solve(&bad_bounds, &[], &mut out),
            Err(NavError::InvalidAvoidanceConfig("invalid bounds"))
        );
        assert_eq!(out, [sentinel]);

        let oob_agent = [AvoidanceAgent {
            id: 1,
            pos: Point::new(250, 10),
            desired_velocity: Point::new(0, 0),
            radius: 5,
            max_speed: 10,
            priority: 1,
        }];
        let cfg = sample_avoidance_config();
        assert_eq!(
            LocalAvoidance::solve(&cfg, &oob_agent, &mut out),
            Err(NavError::Spatial(SpatialError::PointOutOfBounds { index: 0 }))
        );
        assert_eq!(out, [sentinel]);

        let grid = NavGrid::open(GridSize::new(4, 4).unwrap());
        assert_eq!(
            LocalAvoidance::solve_on_grid(&cfg, &grid, 0, &[], &mut out),
            Err(NavError::InvalidAvoidanceConfig("cell_scale must be positive"))
        );
        assert_eq!(out, [sentinel]);

        LocalAvoidance::solve(&cfg, &[], &mut out).unwrap();
        assert!(out.is_empty());
    }

    #[test]
    fn local_avoidance_is_permutation_invariant() {
        let cfg = AvoidanceConfig { max_neighbors: 3, ..sample_avoidance_config() };
        let base_agents = [
            AvoidanceAgent {
                id: 10,
                pos: Point::new(100, 100),
                desired_velocity: Point::new(5, 2),
                radius: 8,
                max_speed: 12,
                priority: 1,
            },
            AvoidanceAgent {
                id: 20,
                pos: Point::new(100, 100),
                desired_velocity: Point::new(-4, 3),
                radius: 8,
                max_speed: 12,
                priority: 1,
            },
            AvoidanceAgent {
                id: 30,
                pos: Point::new(108, 100),
                desired_velocity: Point::new(0, -6),
                radius: 10,
                max_speed: 10,
                priority: 3,
            },
            AvoidanceAgent {
                id: 40,
                pos: Point::new(94, 105),
                desired_velocity: Point::new(6, -1),
                radius: 6,
                max_speed: 10,
                priority: 2,
            },
            AvoidanceAgent {
                id: 50,
                pos: Point::new(102, 92),
                desired_velocity: Point::new(1, 7),
                radius: 7,
                max_speed: 10,
                priority: 0,
            },
            AvoidanceAgent {
                id: 60,
                pos: Point::new(112, 106),
                desired_velocity: Point::new(-3, -3),
                radius: 8,
                max_speed: 10,
                priority: 2,
            },
        ];

        let mut base_out = Vec::new();
        LocalAvoidance::solve(&cfg, &base_agents, &mut base_out).unwrap();
        let baseline = results_by_id(&base_out);

        let permutations = [[5, 4, 3, 2, 1, 0], [2, 0, 4, 1, 5, 3], [3, 5, 1, 4, 0, 2]];
        let mut perm_out = Vec::new();
        for perm in permutations {
            let reordered: Vec<AvoidanceAgent> = perm.into_iter().map(|i| base_agents[i]).collect();
            LocalAvoidance::solve(&cfg, &reordered, &mut perm_out).unwrap();
            assert_eq!(results_by_id(&perm_out), baseline);
        }
    }

    #[test]
    fn local_avoidance_coincident_agents_push_strictly_opposite_and_respect_speed() {
        let cfg = sample_avoidance_config();
        let agents = [
            AvoidanceAgent {
                id: 7,
                pos: Point::new(80, 80),
                desired_velocity: Point::new(0, 0),
                radius: 10,
                max_speed: 10,
                priority: 2,
            },
            AvoidanceAgent {
                id: 19,
                pos: Point::new(80, 80),
                desired_velocity: Point::new(0, 0),
                radius: 10,
                max_speed: 10,
                priority: 2,
            },
        ];

        let mut out = Vec::new();
        LocalAvoidance::solve(&cfg, &agents, &mut out).unwrap();
        assert_eq!(out.len(), 2);
        assert!(out[0].crowded && out[1].crowded);
        assert_eq!(out[0].neighbors_considered, 1);
        assert_eq!(out[1].neighbors_considered, 1);
        assert_ne!(out[0].velocity, Point::new(0, 0));
        assert_eq!(out[0].velocity.x, -out[1].velocity.x);
        assert_eq!(out[0].velocity.y, -out[1].velocity.y);
        assert_ne!(out[0].next_pos, out[1].next_pos);

        // Verify exact Euclidean speed clamp even for max_speed = 1 on diagonal vectors.
        let slow_agents = [AvoidanceAgent { max_speed: 1, ..agents[0] }, AvoidanceAgent { max_speed: 1, ..agents[1] }];
        LocalAvoidance::solve(&cfg, &slow_agents, &mut out).unwrap();
        for res in &out {
            let speed_sq = i64::from(res.velocity.x).pow(2) + i64::from(res.velocity.y).pow(2);
            assert!(speed_sq <= 1, "velocity {:?} exceeded max_speed=1", res.velocity);
        }
        assert_ne!(out[0].velocity, Point::new(0, 0));
        assert_eq!(out[0].velocity.x, -out[1].velocity.x);
        assert_eq!(out[0].velocity.y, -out[1].velocity.y);
    }

    #[test]
    fn local_avoidance_caps_neighbors_strictly() {
        let cfg = AvoidanceConfig { neighbor_radius: 40, max_neighbors: 4, ..sample_avoidance_config() };
        let mut agents = vec![AvoidanceAgent {
            id: 1,
            pos: Point::new(100, 100),
            desired_velocity: Point::new(0, 0),
            radius: 10,
            max_speed: 15,
            priority: 1,
        }];
        for idx in 0..12_i32 {
            let x = 100 + (idx % 4 - 2) * 5;
            let y = 100 + (idx / 4 - 1) * 5;
            agents.push(AvoidanceAgent {
                id: u64::try_from(idx + 2).unwrap(),
                pos: Point::new(x, y),
                desired_velocity: Point::new(0, 0),
                radius: 10,
                max_speed: 15,
                priority: 1,
            });
        }

        let mut out = Vec::new();
        LocalAvoidance::solve(&cfg, &agents, &mut out).unwrap();
        for res in &out {
            assert!(res.neighbors_considered <= cfg.max_neighbors);
        }
        assert_eq!(out[0].neighbors_considered, 4);

        let zero_cfg = AvoidanceConfig { max_neighbors: 0, ..cfg };
        LocalAvoidance::solve(&zero_cfg, &agents, &mut out).unwrap();
        assert_eq!(out[0].neighbors_considered, 0);
        assert!(!out[0].crowded);
        assert_eq!(out[0].velocity, Point::new(0, 0));
    }

    #[test]
    fn solve_on_grid_prevents_wall_tunneling_and_corner_cutting() {
        // 4x4 grid with cell_scale = 10:
        // (1,0) and (0,1) form a diagonal barrier around (0,0);
        // (2,1) is a thin vertical wall between (1,1) and (3,1).
        let grid = grid_from_ascii(&[".#..", "#.#.", "....", "...."]);
        let cfg = AvoidanceConfig {
            bounds_min: Point::new(0, 0),
            bounds_max: Point::new(39, 39),
            cell_size: 10,
            neighbor_radius: 4,
            max_neighbors: 4,
            separation_weight: 100,
            coincident_salt: 1,
        };
        let agents = [
            // Attempts diagonal corner cut from (0,0) to (1,1) across blocked (1,0) and (0,1).
            AvoidanceAgent {
                id: 1,
                pos: Point::new(5, 5),
                desired_velocity: Point::new(10, 10),
                radius: 1,
                max_speed: 20,
                priority: 1,
            },
            // Attempts high-speed tunnel from (1,1) through thin wall (2,1) into (3,1).
            AvoidanceAgent {
                id: 2,
                pos: Point::new(15, 11),
                desired_velocity: Point::new(20, 0),
                radius: 1,
                max_speed: 25,
                priority: 1,
            },
            // Slides along Y after X hits blocked (0,1) -> starts at (1,1) moving left-down to (1,2).
            AvoidanceAgent {
                id: 3,
                pos: Point::new(15, 19),
                desired_velocity: Point::new(-10, 10),
                radius: 1,
                max_speed: 20,
                priority: 1,
            },
        ];

        let mut out = Vec::new();
        LocalAvoidance::solve_on_grid(&cfg, &grid, 10, &agents, &mut out).unwrap();

        // Agent 1 stopped at (9, 9) inside cell (0, 0): neither entered walls nor jumped to (1, 1).
        assert_eq!(out[0].next_pos, Point::new(9, 9));
        assert_eq!(out[0].velocity, Point::new(4, 4));

        // Agent 2 stopped at x = 19 (right boundary of cell (1, 1)) without tunneling past (2, 1).
        assert_eq!(out[1].next_pos, Point::new(19, 11));
        assert_eq!(out[1].velocity, Point::new(4, 0));

        // Agent 3 stopped at x = 10 against blocked (0, 1), then slid down Y into open (1, 2).
        assert_eq!(out[2].next_pos, Point::new(10, 29));
        assert_eq!(out[2].velocity, Point::new(-5, 10));

        for res in &out {
            let cell = Cell::new(res.next_pos.x.div_euclid(10), res.next_pos.y.div_euclid(10));
            assert!(grid.cell_cost(cell).unwrap().is_passable());
        }
    }

    #[test]
    fn resolve_grid_crowd_swaps_opposing_agents_in_single_tile_corridor() {
        let grid = grid_from_ascii(&["#####", ".....", "#####"]);
        let cfg = GridCrowdConfig::default();
        let agents = [
            GridStepAgent {
                id: 1,
                pos: Cell::new(1, 1),
                prev_pos: None,
                desired_next: Some(Cell::new(2, 1)),
                goal: Some(Cell::new(4, 1)),
                wait_ticks: 0,
                priority: 1,
                can_move: true,
            },
            GridStepAgent {
                id: 2,
                pos: Cell::new(2, 1),
                prev_pos: None,
                desired_next: Some(Cell::new(1, 1)),
                goal: Some(Cell::new(0, 1)),
                wait_ticks: 0,
                priority: 1,
                can_move: true,
            },
            // Trailing agent must not collide into swapped cell (1, 1).
            GridStepAgent {
                id: 3,
                pos: Cell::new(0, 1),
                prev_pos: None,
                desired_next: Some(Cell::new(1, 1)),
                goal: Some(Cell::new(4, 1)),
                wait_ticks: 0,
                priority: 5,
                can_move: true,
            },
        ];

        let mut out = Vec::new();
        resolve_grid_crowd(&grid, &cfg, &agents, &mut out).unwrap();
        assert_eq!(out[0].action, GridStepAction::Swap { to: Cell::new(2, 1), with_agent: 2 });
        assert_eq!(out[1].action, GridStepAction::Swap { to: Cell::new(1, 1), with_agent: 1 });
        assert_eq!(out[2].action, GridStepAction::Wait);
    }

    #[test]
    fn resolve_grid_crowd_advances_single_file_convoy_in_same_tick_and_respects_merge_priority() {
        let grid = grid_from_ascii(&["######", ".....#", "######"]);
        let cfg = GridCrowdConfig::default();
        // Deliberately ordered back-to-front in input slice.
        let convoy = [
            GridStepAgent {
                id: 1,
                pos: Cell::new(0, 1),
                prev_pos: None,
                desired_next: Some(Cell::new(1, 1)),
                goal: Some(Cell::new(4, 1)),
                wait_ticks: 0,
                priority: 4,
                can_move: true,
            },
            GridStepAgent {
                id: 2,
                pos: Cell::new(1, 1),
                prev_pos: None,
                desired_next: Some(Cell::new(2, 1)),
                goal: Some(Cell::new(4, 1)),
                wait_ticks: 0,
                priority: 3,
                can_move: true,
            },
            GridStepAgent {
                id: 3,
                pos: Cell::new(2, 1),
                prev_pos: None,
                desired_next: Some(Cell::new(3, 1)),
                goal: Some(Cell::new(4, 1)),
                wait_ticks: 0,
                priority: 2,
                can_move: true,
            },
            GridStepAgent {
                id: 4,
                pos: Cell::new(3, 1),
                prev_pos: None,
                desired_next: Some(Cell::new(4, 1)),
                goal: Some(Cell::new(4, 1)),
                wait_ticks: 0,
                priority: 1,
                can_move: true,
            },
        ];

        let mut out = Vec::new();
        resolve_grid_crowd(&grid, &cfg, &convoy, &mut out).unwrap();
        assert_eq!(out[0].action, GridStepAction::Step(Cell::new(1, 1)));
        assert_eq!(out[1].action, GridStepAction::Step(Cell::new(2, 1)));
        assert_eq!(out[2].action, GridStepAction::Step(Cell::new(3, 1)));
        assert_eq!(out[3].action, GridStepAction::Step(Cell::new(4, 1)));

        // Y-junction merge: high-priority C (prio 10) must beat low-priority B (prio 1)
        // for the cell vacated by medium-priority A (prio 5).
        let junction = grid_from_ascii(&[".....", ".....", "....."]);
        let merge_agents = [
            GridStepAgent {
                id: 10,
                pos: Cell::new(1, 0),
                prev_pos: None,
                desired_next: Some(Cell::new(1, 1)),
                goal: Some(Cell::new(4, 1)),
                wait_ticks: 0,
                priority: 10,
                can_move: true,
            },
            GridStepAgent {
                id: 20,
                pos: Cell::new(1, 1),
                prev_pos: None,
                desired_next: Some(Cell::new(2, 1)),
                goal: Some(Cell::new(4, 1)),
                wait_ticks: 0,
                priority: 5,
                can_move: true,
            },
            GridStepAgent {
                id: 30,
                pos: Cell::new(0, 1),
                prev_pos: None,
                desired_next: Some(Cell::new(1, 1)),
                goal: Some(Cell::new(4, 1)),
                wait_ticks: 0,
                priority: 1,
                can_move: true,
            },
        ];
        resolve_grid_crowd(&junction, &cfg, &merge_agents, &mut out).unwrap();
        assert_eq!(out[0].action, GridStepAction::Step(Cell::new(1, 1)));
        assert_eq!(out[1].action, GridStepAction::Step(Cell::new(2, 1)));
        assert_ne!(out[2].action, GridStepAction::Step(Cell::new(1, 1)));
    }

    #[test]
    fn resolve_grid_crowd_prevents_two_cell_prev_pos_oscillation() {
        // Vertical alley with (1, 0) open above, (1, 2) walled below, and (2, 1) blocked by immobile unit.
        let grid = grid_from_ascii(&["#.#.", "....", "####"]);
        let cfg = GridCrowdConfig { max_wait_ticks: 2, ..GridCrowdConfig::default() };

        // Came from (1, 0); cannot bounce back to prev_pos = (1, 0), so waits then replans.
        let agents_wait = [
            GridStepAgent {
                id: 1,
                pos: Cell::new(1, 1),
                prev_pos: Some(Cell::new(1, 0)),
                desired_next: Some(Cell::new(2, 1)),
                goal: Some(Cell::new(3, 1)),
                wait_ticks: 1,
                priority: 1,
                can_move: true,
            },
            GridStepAgent {
                id: 2,
                pos: Cell::new(2, 1),
                prev_pos: None,
                desired_next: None,
                goal: None,
                wait_ticks: 0,
                priority: 1,
                can_move: false,
            },
        ];

        let mut out = Vec::new();
        resolve_grid_crowd(&grid, &cfg, &agents_wait, &mut out).unwrap();
        assert_eq!(out[0].action, GridStepAction::Wait);

        // Once wait_ticks reaches max_wait_ticks, emits Replan instead of oscillating back to (1, 0).
        let agents_replan = [GridStepAgent { wait_ticks: 2, ..agents_wait[0] }, agents_wait[1]];
        resolve_grid_crowd(&grid, &cfg, &agents_replan, &mut out).unwrap();
        assert_eq!(out[0].action, GridStepAction::Replan);

        // Without prev_pos blocking (1, 0), lateral sidestep to (1, 0) is allowed when waiting.
        let agents_sidestep = [GridStepAgent { prev_pos: None, ..agents_wait[0] }, agents_wait[1]];
        resolve_grid_crowd(&grid, &cfg, &agents_sidestep, &mut out).unwrap();
        assert_eq!(out[0].action, GridStepAction::Step(Cell::new(1, 0)));
    }

    #[test]
    fn resolve_grid_crowd_settles_boundedly_around_occupied_goal() {
        let grid = NavGrid::open(GridSize::new(9, 9).unwrap());
        let cfg = GridCrowdConfig {
            topology: Topology::FourWay,
            tie_break: TieBreak::RowMajor,
            max_wait_ticks: 2,
            occupied_goal_search_radius: 2,
            step_salt: 7,
        };
        let goal = Cell::new(4, 4);

        // Far blocked agent whose goal is occupied by a stationary ally gets SettleNearby(alt) near goal.
        let far_case = [
            GridStepAgent {
                id: 1,
                pos: goal,
                prev_pos: None,
                desired_next: None,
                goal: Some(goal),
                wait_ticks: 0,
                priority: 1,
                can_move: false,
            },
            GridStepAgent {
                id: 2,
                pos: Cell::new(1, 4),
                prev_pos: None,
                desired_next: None,
                goal: None,
                wait_ticks: 0,
                priority: 1,
                can_move: false,
            },
            GridStepAgent {
                id: 3,
                pos: Cell::new(0, 4),
                prev_pos: None,
                desired_next: Some(Cell::new(1, 4)),
                goal: Some(goal),
                wait_ticks: 2,
                priority: 1,
                can_move: true,
            },
        ];
        let mut out = Vec::new();
        resolve_grid_crowd(&grid, &cfg, &far_case, &mut out).unwrap();
        match out[2].action {
            GridStepAction::SettleNearby(alt) => {
                assert_ne!(alt, goal);
                assert!(alt.manhattan(goal) <= u64::from(cfg.occupied_goal_search_radius));
            }
            other => panic!("expected SettleNearby for far agent, got {other:?}"),
        }

        // Multi-tick simulation: 5 moving agents converge on the same goal held by stationary ally,
        // covering both in-radius settling and out-of-radius SettleNearby retargeting.
        let mut agents = [
            GridStepAgent {
                id: 100,
                pos: goal,
                prev_pos: None,
                desired_next: None,
                goal: Some(goal),
                wait_ticks: 0,
                priority: 5,
                can_move: false,
            },
            GridStepAgent {
                id: 101,
                pos: Cell::new(2, 4),
                prev_pos: None,
                desired_next: None,
                goal: Some(goal),
                wait_ticks: 0,
                priority: 1,
                can_move: true,
            },
            GridStepAgent {
                id: 102,
                pos: Cell::new(1, 4),
                prev_pos: None,
                desired_next: None,
                goal: Some(goal),
                wait_ticks: 0,
                priority: 1,
                can_move: true,
            },
            GridStepAgent {
                id: 103,
                pos: Cell::new(4, 2),
                prev_pos: None,
                desired_next: None,
                goal: Some(goal),
                wait_ticks: 0,
                priority: 1,
                can_move: true,
            },
            GridStepAgent {
                id: 104,
                pos: Cell::new(6, 4),
                prev_pos: None,
                desired_next: None,
                goal: Some(goal),
                wait_ticks: 0,
                priority: 1,
                can_move: true,
            },
            GridStepAgent {
                id: 105,
                pos: Cell::new(0, 4),
                prev_pos: None,
                desired_next: None,
                goal: Some(goal),
                wait_ticks: 0,
                priority: 1,
                can_move: true,
            },
        ];

        let mut settled = [false; 6];
        settled[0] = true;

        for tick in 0..32_u64 {
            for (idx, agent) in agents.iter_mut().enumerate() {
                if settled[idx] {
                    agent.desired_next = None;
                    continue;
                }
                let target = agent.goal.unwrap();
                if agent.pos == target {
                    settled[idx] = true;
                    agent.desired_next = None;
                } else {
                    let next = if agent.pos.x != target.x {
                        Cell::new(agent.pos.x + (target.x - agent.pos.x).signum(), agent.pos.y)
                    } else {
                        Cell::new(agent.pos.x, agent.pos.y + (target.y - agent.pos.y).signum())
                    };
                    agent.desired_next = Some(next);
                }
            }
            if settled.iter().all(|&done| done) {
                break;
            }

            let tick_cfg = GridCrowdConfig { step_salt: tick, ..cfg };
            resolve_grid_crowd(&grid, &tick_cfg, &agents, &mut out).unwrap();

            for (idx, dec) in out.iter().enumerate() {
                match dec.action {
                    GridStepAction::Step(to) | GridStepAction::Swap { to, .. } => {
                        agents[idx].prev_pos = Some(agents[idx].pos);
                        agents[idx].pos = to;
                        agents[idx].wait_ticks = 0;
                    }
                    GridStepAction::SettleNearby(cell) => {
                        agents[idx].goal = Some(cell);
                        agents[idx].wait_ticks = 0;
                        if cell == agents[idx].pos {
                            settled[idx] = true;
                        }
                    }
                    GridStepAction::Wait | GridStepAction::Replan => {
                        agents[idx].wait_ticks = agents[idx].wait_ticks.saturating_add(1);
                    }
                }
            }

            let occupied: BTreeSet<Cell> = agents.iter().map(|a| a.pos).collect();
            assert_eq!(occupied.len(), agents.len(), "collision detected at tick {tick}");
        }

        assert!(settled.iter().all(|&done| done), "all agents should converge within bounded ticks");
        for agent in &agents {
            assert!(agent.pos.manhattan(goal) <= u64::from(cfg.occupied_goal_search_radius));
        }
    }

    #[test]
    fn resolve_grid_crowd_is_permutation_invariant_and_validates_bounds_atomically() {
        let grid = grid_from_ascii(&["......", "..#...", "......", "......"]);
        let cfg = GridCrowdConfig {
            topology: Topology::EightWayNoCornerCut,
            tie_break: TieBreak::CardinalClockwise,
            max_wait_ticks: 2,
            occupied_goal_search_radius: 2,
            step_salt: 12345,
        };

        // Atomic bounds check leaves out untouched.
        let sentinel = GridStepDecision { id: 777, action: GridStepAction::Replan };
        let mut out = vec![sentinel];
        let oob = [GridStepAgent {
            id: 1,
            pos: Cell::new(6, 0),
            prev_pos: None,
            desired_next: None,
            goal: None,
            wait_ticks: 0,
            priority: 1,
            can_move: true,
        }];
        assert_eq!(
            resolve_grid_crowd(&grid, &cfg, &oob, &mut out),
            Err(NavError::CellOutOfBounds { cell: Cell::new(6, 0), size: grid.size() })
        );
        assert_eq!(out, [sentinel]);

        // Includes swap pair, convoy, diagonal corner-cut attempt across (2, 1), and occupied goal.
        let base_agents = [
            GridStepAgent {
                id: 1,
                pos: Cell::new(0, 0),
                prev_pos: None,
                desired_next: Some(Cell::new(1, 0)),
                goal: Some(Cell::new(5, 0)),
                wait_ticks: 0,
                priority: 2,
                can_move: true,
            },
            GridStepAgent {
                id: 2,
                pos: Cell::new(1, 0),
                prev_pos: None,
                desired_next: Some(Cell::new(0, 0)),
                goal: Some(Cell::new(0, 0)),
                wait_ticks: 0,
                priority: 2,
                can_move: true,
            },
            GridStepAgent {
                id: 3,
                pos: Cell::new(1, 1),
                prev_pos: None,
                desired_next: Some(Cell::new(2, 0)),
                goal: Some(Cell::new(5, 0)),
                wait_ticks: 0,
                priority: 3,
                can_move: true,
            },
            GridStepAgent {
                id: 4,
                pos: Cell::new(4, 2),
                prev_pos: None,
                desired_next: Some(Cell::new(5, 2)),
                goal: Some(Cell::new(5, 2)),
                wait_ticks: 2,
                priority: 1,
                can_move: true,
            },
            GridStepAgent {
                id: 5,
                pos: Cell::new(5, 2),
                prev_pos: None,
                desired_next: None,
                goal: Some(Cell::new(5, 2)),
                wait_ticks: 0,
                priority: 1,
                can_move: false,
            },
            GridStepAgent {
                id: 6,
                pos: Cell::new(3, 3),
                prev_pos: None,
                desired_next: Some(Cell::new(4, 3)),
                goal: Some(Cell::new(5, 3)),
                wait_ticks: 1,
                priority: 2,
                can_move: true,
            },
            GridStepAgent {
                id: 7,
                pos: Cell::new(4, 3),
                prev_pos: None,
                desired_next: Some(Cell::new(5, 3)),
                goal: Some(Cell::new(5, 3)),
                wait_ticks: 0,
                priority: 2,
                can_move: true,
            },
        ];

        resolve_grid_crowd(&grid, &cfg, &base_agents, &mut out).unwrap();
        let baseline = decisions_by_id(&out);

        // Opposing pair (1, 2) swaps cleanly.
        assert_eq!(baseline[&1], GridStepAction::Swap { to: Cell::new(1, 0), with_agent: 2 });
        assert_eq!(baseline[&2], GridStepAction::Swap { to: Cell::new(0, 0), with_agent: 1 });
        // Agent 3 at (1, 1) must not cut the corner across blocked (2, 1) into (2, 0).
        assert_ne!(baseline[&3], GridStepAction::Step(Cell::new(2, 0)));
        // Agent 4 adjacent to occupied goal (5, 2) settles in place.
        assert_eq!(baseline[&4], GridStepAction::SettleNearby(Cell::new(4, 2)));
        // Convoy 6 -> 7 -> (5, 3) advances together.
        assert_eq!(baseline[&6], GridStepAction::Step(Cell::new(4, 3)));
        assert_eq!(baseline[&7], GridStepAction::Step(Cell::new(5, 3)));

        let permutations = [[6, 5, 4, 3, 2, 1, 0], [3, 0, 6, 1, 4, 2, 5], [4, 2, 5, 0, 6, 3, 1]];
        let mut perm_out = Vec::new();
        for perm in permutations {
            let reordered: Vec<GridStepAgent> = perm.into_iter().map(|i| base_agents[i]).collect();
            resolve_grid_crowd(&grid, &cfg, &reordered, &mut perm_out).unwrap();
            assert_eq!(decisions_by_id(&perm_out), baseline);
        }
    }
}
