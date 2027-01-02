use std::cmp::{Ordering, Reverse};
use std::collections::VecDeque;

use crate::{
    AgentFootprint, Cell, GridSize, GroupAgentOrigin, GroupSlotAssignment, NavError, NavGrid, TieBreak, Topology,
};

const UNSEEN: u32 = u32::MAX;
const EXACT_ASSIGNMENT_LIMIT: usize = 128;
const HUNGARIAN_INF: i128 = i128::MAX / 4;

#[derive(Clone, Copy, Debug)]
struct Member {
    id: u64,
    origin: Cell,
    orig_idx: usize,
}

impl Member {
    const fn canonical_key(self) -> ((i32, i32), u64, usize) {
        (self.origin.row_major_key(), self.id, self.orig_idx)
    }
}

struct FormationEnv<'a> {
    grid: &'a NavGrid,
    size: GridSize,
    center: Cell,
    topology: Topology,
    agent_footprint: AgentFootprint,
    tie_break: TieBreak,
    is_unit_footprint: bool,
}

impl<'a> FormationEnv<'a> {
    fn new(
        grid: &'a NavGrid,
        center: Cell,
        topology: Topology,
        agent_footprint: AgentFootprint,
        tie_break: TieBreak,
    ) -> Self {
        Self {
            grid,
            size: grid.size(),
            center,
            topology,
            agent_footprint,
            tie_break,
            is_unit_footprint: agent_footprint == AgentFootprint::UNIT,
        }
    }

    fn slot_key(&self, cell: Cell) -> (u64, (i32, i32)) {
        (cell.dist_sq(self.center), cell.row_major_key())
    }

    fn neighbors(&self, from: Cell, nbuf: &mut Vec<(Cell, u64)>) {
        nbuf.clear();
        self.grid.neighbors(from, self.topology, self.agent_footprint, self.tie_break, nbuf);
    }
}

struct StampGrid {
    stamps: Vec<u32>,
    current: u32,
}

impl StampGrid {
    fn new(cell_count: usize) -> Self {
        Self { stamps: vec![0; cell_count], current: 0 }
    }

    fn next_stamp(&mut self) -> u32 {
        if self.current == u32::MAX {
            self.stamps.fill(0);
            self.current = 0;
        }
        self.current += 1;
        self.current
    }

    fn mark_if_unvisited(&mut self, idx: usize, stamp: u32) -> bool {
        if self.stamps[idx] == stamp {
            return false;
        }
        self.stamps[idx] = stamp;
        true
    }
}

struct Occupancy {
    size: GridSize,
    agent_footprint: AgentFootprint,
    is_unit_footprint: bool,
    taken: Vec<bool>,
    cell_occupied: Vec<bool>,
}

impl Occupancy {
    fn new(size: GridSize, agent_footprint: AgentFootprint) -> Self {
        let cell_count = size.cell_count();
        let is_unit_footprint = agent_footprint == AgentFootprint::UNIT;
        let cell_occupied = if is_unit_footprint { Vec::new() } else { vec![false; cell_count] };
        Self { size, agent_footprint, is_unit_footprint, taken: vec![false; cell_count], cell_occupied }
    }

    fn is_taken(&self, idx: usize) -> bool {
        self.taken[idx]
    }

    fn is_disjoint(&self, anchor: Cell, idx: usize) -> bool {
        if self.taken[idx] {
            return false;
        }
        if self.is_unit_footprint {
            return true;
        }
        if !self.size.contains_footprint(self.agent_footprint.at(anchor)) {
            return false;
        }
        let width = self.size.width as usize;
        let x0 = anchor.x as usize;
        let y0 = anchor.y as usize;
        let fw = usize::from(self.agent_footprint.width);
        let fh = usize::from(self.agent_footprint.height);
        for dy in 0..fh {
            let row = (y0 + dy) * width + x0;
            if self.cell_occupied[row..row + fw].contains(&true) {
                return false;
            }
        }
        true
    }

    fn mark_taken(&mut self, anchor: Cell, idx: usize) {
        self.taken[idx] = true;
        if self.is_unit_footprint || !self.size.contains_footprint(self.agent_footprint.at(anchor)) {
            return;
        }
        let width = self.size.width as usize;
        let x0 = anchor.x as usize;
        let y0 = anchor.y as usize;
        let fw = usize::from(self.agent_footprint.width);
        let fh = usize::from(self.agent_footprint.height);
        for dy in 0..fh {
            let row = (y0 + dy) * width + x0;
            self.cell_occupied[row..row + fw].fill(true);
        }
    }
}

struct Component {
    seed: Cell,
    contains_center: bool,
    best_dist_sq: u64,
    nearest_seeds: Vec<Cell>,
    members: Vec<Member>,
    sorted_cells: Option<Vec<Cell>>,
    next_disjoint_cursor: usize,
    next_anchor_cursor: usize,
}

struct SearchState {
    comp_of: Vec<u32>,
    components: Vec<Component>,
    occupancy: Occupancy,
    stamps: StampGrid,
    nbuf: Vec<(Cell, u64)>,
}

impl SearchState {
    fn new(size: GridSize, agent_footprint: AgentFootprint) -> Self {
        let cell_count = size.cell_count();
        Self {
            comp_of: vec![UNSEEN; cell_count],
            components: Vec::new(),
            occupancy: Occupancy::new(size, agent_footprint),
            stamps: StampGrid::new(cell_count),
            nbuf: Vec::with_capacity(8),
        }
    }
}

struct CenterBfsState {
    visited: Vec<bool>,
    frontier: Vec<Cell>,
    ordered: Vec<Cell>,
    disjoint_cursor: usize,
    anchor_cursor: usize,
}

impl CenterBfsState {
    fn new(env: &FormationEnv<'_>) -> Self {
        let mut visited = vec![false; env.size.cell_count()];
        let center_idx = env.size.index_of(env.center).expect("validated center is in bounds");
        visited[center_idx] = true;
        Self {
            visited,
            frontier: vec![env.center],
            ordered: Vec::new(),
            disjoint_cursor: 0,
            anchor_cursor: 0,
        }
    }

    fn expand_one_layer(&mut self, env: &FormationEnv<'_>, nbuf: &mut Vec<(Cell, u64)>) {
        self.frontier.sort_unstable_by_key(|&cell| env.slot_key(cell));
        self.ordered.extend_from_slice(&self.frontier);
        let mut next_frontier = Vec::new();
        for &cell in &self.frontier {
            env.neighbors(cell, nbuf);
            for &(nbr, _) in nbuf.iter() {
                let Some(nbr_idx) = env.size.index_of(nbr) else {
                    continue;
                };
                if !self.visited[nbr_idx] && env.grid.can_stand(nbr, env.agent_footprint) {
                    self.visited[nbr_idx] = true;
                    next_frontier.push(nbr);
                }
            }
        }
        self.frontier = next_frontier;
    }

    fn next_free(
        &mut self,
        env: &FormationEnv<'_>,
        occupancy: &Occupancy,
        nbuf: &mut Vec<(Cell, u64)>,
    ) -> Option<Cell> {
        loop {
            while self.disjoint_cursor < self.ordered.len() {
                let cell = self.ordered[self.disjoint_cursor];
                let idx = env.size.index_of(cell).expect("ordered cell is in bounds");
                if occupancy.is_disjoint(cell, idx) {
                    return Some(cell);
                }
                self.disjoint_cursor += 1;
            }
            if self.frontier.is_empty() {
                break;
            }
            self.expand_one_layer(env, nbuf);
        }

        if !env.is_unit_footprint {
            while self.anchor_cursor < self.ordered.len() {
                let cell = self.ordered[self.anchor_cursor];
                let idx = env.size.index_of(cell).expect("ordered cell is in bounds");
                if !occupancy.is_taken(idx) {
                    return Some(cell);
                }
                self.anchor_cursor += 1;
            }
        }
        None
    }
}

/// Deterministically assign distinct, reachable, passable destination slots near
/// `center` for a group of agents. Invariant to the input order of `origins`;
/// boxed-in agents fall back to their original cell with `reachable = false`.
pub fn assign_group_slots(
    grid: &NavGrid,
    center: Cell,
    origins: &[GroupAgentOrigin],
    topology: Topology,
    agent_footprint: AgentFootprint,
    tie_break: TieBreak,
) -> Result<Vec<GroupSlotAssignment>, NavError> {
    if agent_footprint.width == 0 || agent_footprint.height == 0 {
        return Err(NavError::InvalidAgentFootprint {
            width: agent_footprint.width,
            height: agent_footprint.height,
        });
    }
    let size = grid.size();
    if !size.contains(center) {
        return Err(NavError::CellOutOfBounds { cell: center, size });
    }
    for entry in origins {
        if !size.contains(entry.origin) {
            return Err(NavError::CellOutOfBounds { cell: entry.origin, size });
        }
    }
    if origins.is_empty() {
        return Ok(Vec::new());
    }

    let env = FormationEnv::new(grid, center, topology, agent_footprint, tie_break);
    let mut state = SearchState::new(size, agent_footprint);
    let mut out: Vec<GroupSlotAssignment> = origins
        .iter()
        .map(|entry| GroupSlotAssignment { id: entry.id, slot: entry.origin, reachable: false })
        .collect();

    let mut members: Vec<Member> = origins
        .iter()
        .enumerate()
        .map(|(orig_idx, entry)| Member { id: entry.id, origin: entry.origin, orig_idx })
        .collect();
    members.sort_unstable_by_key(|member| member.canonical_key());

    let mut blocked_origins = Vec::new();
    for member in members {
        if !env.grid.can_stand(member.origin, env.agent_footprint) {
            blocked_origins.push(member);
            continue;
        }
        let idx = env.size.index_of(member.origin).expect("validated origin is in bounds");
        let comp_id = if state.comp_of[idx] == UNSEEN {
            flood_component(&env, member.origin, idx, &mut state)
        } else {
            state.comp_of[idx]
        };
        state.components[comp_id as usize].members.push(member);
    }

    let mut comp_order: Vec<usize> = (0..state.components.len()).collect();
    comp_order.sort_unstable_by_key(|&cid| {
        let comp = &state.components[cid];
        (!comp.contains_center, comp.best_dist_sq, comp.seed.row_major_key())
    });

    for comp_idx in comp_order {
        let slots = collect_component_slots(&env, comp_idx, &mut state);
        assign_members_to_slots(env.center, &state.components[comp_idx].members, &slots, &mut out);
    }

    assign_blocked_origins(&env, &blocked_origins, &mut state, &mut out);
    Ok(out)
}

fn flood_component(env: &FormationEnv<'_>, start: Cell, start_idx: usize, state: &mut SearchState) -> u32 {
    let comp_id = state.components.len() as u32;
    let mut queue = VecDeque::new();
    state.comp_of[start_idx] = comp_id;
    queue.push_back(start);

    let mut contains_center = false;
    let mut best_dist_sq = u64::MAX;
    let mut nearest_seeds = Vec::new();

    while let Some(cell) = queue.pop_front() {
        if cell == env.center {
            contains_center = true;
        }
        let dist_sq = cell.dist_sq(env.center);
        match dist_sq.cmp(&best_dist_sq) {
            Ordering::Less => {
                best_dist_sq = dist_sq;
                nearest_seeds.clear();
                nearest_seeds.push(cell);
            }
            Ordering::Equal => {
                nearest_seeds.push(cell);
            }
            Ordering::Greater => {}
        }

        env.neighbors(cell, &mut state.nbuf);
        for &(nbr, _) in &state.nbuf {
            let Some(nbr_idx) = env.size.index_of(nbr) else {
                continue;
            };
            if state.comp_of[nbr_idx] == UNSEEN && env.grid.can_stand(nbr, env.agent_footprint) {
                state.comp_of[nbr_idx] = comp_id;
                queue.push_back(nbr);
            }
        }
    }

    nearest_seeds.sort_unstable_by_key(|cell| cell.row_major_key());
    let seed = nearest_seeds[0];
    state.components.push(Component {
        seed,
        contains_center,
        best_dist_sq,
        nearest_seeds,
        members: Vec::new(),
        sorted_cells: None,
        next_disjoint_cursor: 0,
        next_anchor_cursor: 0,
    });
    comp_id
}

fn collect_component_slots(env: &FormationEnv<'_>, comp_idx: usize, state: &mut SearchState) -> Vec<Cell> {
    let needed = state.components[comp_idx].members.len();
    if needed == 0 {
        return Vec::new();
    }

    let stamp = state.stamps.next_stamp();
    let mut current_layer: Vec<Cell> = if state.components[comp_idx].contains_center {
        vec![env.center]
    } else {
        state.components[comp_idx].nearest_seeds.clone()
    };
    for &cell in &current_layer {
        let idx = env.size.index_of(cell).expect("seed cell is in bounds");
        state.stamps.mark_if_unvisited(idx, stamp);
    }

    let mut chosen: Vec<(u32, Cell)> = Vec::with_capacity(needed);
    let mut fallback: Vec<(u32, Cell)> = Vec::new();
    let mut next_layer: Vec<Cell> = Vec::new();
    let mut layer: u32 = 0;

    while !current_layer.is_empty() && chosen.len() < needed {
        current_layer.sort_unstable_by_key(|&cell| env.slot_key(cell));
        for &cell in &current_layer {
            if chosen.len() == needed {
                break;
            }
            let idx = env.size.index_of(cell).expect("component cell is in bounds");
            if state.occupancy.is_taken(idx) {
                continue;
            }
            if state.occupancy.is_disjoint(cell, idx) {
                state.occupancy.mark_taken(cell, idx);
                chosen.push((layer, cell));
            } else if fallback.len() < needed - chosen.len() {
                fallback.push((layer, cell));
            }
        }
        if chosen.len() >= needed {
            break;
        }

        next_layer.clear();
        for &cell in &current_layer {
            env.neighbors(cell, &mut state.nbuf);
            for &(nbr, _) in &state.nbuf {
                let Some(nbr_idx) = env.size.index_of(nbr) else {
                    continue;
                };
                if state.stamps.mark_if_unvisited(nbr_idx, stamp) && env.grid.can_stand(nbr, env.agent_footprint) {
                    next_layer.push(nbr);
                }
            }
        }
        std::mem::swap(&mut current_layer, &mut next_layer);
        layer += 1;
    }

    if chosen.len() < needed {
        let deficit = needed - chosen.len();
        for (fb_layer, cell) in fallback.into_iter().take(deficit) {
            let idx = env.size.index_of(cell).expect("fallback cell is in bounds");
            if !state.occupancy.is_taken(idx) {
                state.occupancy.mark_taken(cell, idx);
                chosen.push((fb_layer, cell));
            }
        }
        chosen.sort_unstable_by_key(|&(slot_layer, cell)| (slot_layer, env.slot_key(cell)));
    }

    chosen.into_iter().map(|(_, cell)| cell).collect()
}

fn assign_members_to_slots(center: Cell, members: &[Member], slots: &[Cell], out: &mut [GroupSlotAssignment]) {
    if members.is_empty() || slots.is_empty() {
        return;
    }
    debug_assert!(slots.len() <= members.len());

    if members.len() <= EXACT_ASSIGNMENT_LIMIT {
        assign_exact_hungarian(members, slots, out);
    } else {
        assign_greedy_two_opt(center, members, slots, out);
    }
}

fn assign_exact_hungarian(members: &[Member], slots: &[Cell], out: &mut [GroupSlotAssignment]) {
    if members.len() == slots.len() {
        let assignment = solve_hungarian(members.len(), slots.len(), |r, c| {
            i128::from(members[r].origin.dist_sq(slots[c]))
        });
        for (member_idx, &slot_idx) in assignment.iter().enumerate() {
            let member = members[member_idx];
            out[member.orig_idx].slot = slots[slot_idx];
            out[member.orig_idx].reachable = true;
        }
    } else {
        // Fewer available slots than members in this component: match every slot
        // to a distinct member minimizing total squared distance.
        let assignment = solve_hungarian(slots.len(), members.len(), |r, c| {
            i128::from(members[c].origin.dist_sq(slots[r]))
        });
        for (slot_idx, &member_idx) in assignment.iter().enumerate() {
            let member = members[member_idx];
            out[member.orig_idx].slot = slots[slot_idx];
            out[member.orig_idx].reachable = true;
        }
    }
}

/// Exact deterministic Hungarian assignment for `1 <= rows <= cols`.
/// Returns `row_to_col` of length `rows` minimizing `sum_r cost(r, row_to_col[r])`.
fn solve_hungarian(rows: usize, cols: usize, cost: impl Fn(usize, usize) -> i128) -> Vec<usize> {
    debug_assert!(rows > 0 && rows <= cols);
    let mut u = vec![0_i128; rows + 1];
    let mut v = vec![0_i128; cols + 1];
    let mut p = vec![0_usize; cols + 1];
    let mut way = vec![0_usize; cols + 1];
    let mut minv = vec![HUNGARIAN_INF; cols + 1];
    let mut used = vec![false; cols + 1];

    for i in 1..=rows {
        p[0] = i;
        let mut j0 = 0_usize;
        minv.fill(HUNGARIAN_INF);
        used.fill(false);

        loop {
            used[j0] = true;
            let i0 = p[j0];
            let mut delta = HUNGARIAN_INF;
            let mut j1 = 0_usize;
            for j in 1..=cols {
                if !used[j] {
                    let cur = cost(i0 - 1, j - 1) - u[i0] - v[j];
                    if cur < minv[j] {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if minv[j] < delta {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }
            for j in 0..=cols {
                if used[j] {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
            if p[j0] == 0 {
                break;
            }
        }

        loop {
            let j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
            if j0 == 0 {
                break;
            }
        }
    }

    let mut row_to_col = vec![0_usize; rows];
    for (j, &row) in p.iter().enumerate().skip(1) {
        if row > 0 {
            row_to_col[row - 1] = j - 1;
        }
    }
    row_to_col
}

fn assign_greedy_two_opt(center: Cell, members: &[Member], slots: &[Cell], out: &mut [GroupSlotAssignment]) {
    let slot_count = slots.len();
    let member_count = members.len();
    let mut slot_owner = vec![usize::MAX; slot_count];

    if slot_count == member_count {
        let mut member_order: Vec<usize> = (0..member_count).collect();
        member_order.sort_unstable_by_key(|&idx| (Reverse(members[idx].origin.dist_sq(center)), idx));

        for member_idx in member_order {
            let origin = members[member_idx].origin;
            let mut best_slot = 0_usize;
            let mut best_dist = u64::MAX;
            let mut found = false;
            for (slot_idx, &slot) in slots.iter().enumerate() {
                if slot_owner[slot_idx] != usize::MAX {
                    continue;
                }
                let dist = origin.dist_sq(slot);
                if !found || dist < best_dist {
                    found = true;
                    best_dist = dist;
                    best_slot = slot_idx;
                }
            }
            slot_owner[best_slot] = member_idx;
        }
    } else {
        let mut member_used = vec![false; member_count];
        for (slot_idx, &slot) in slots.iter().enumerate() {
            let mut best_member = 0_usize;
            let mut best_dist = u64::MAX;
            let mut found = false;
            for (member_idx, member) in members.iter().enumerate() {
                if member_used[member_idx] {
                    continue;
                }
                let dist = member.origin.dist_sq(slot);
                if !found || dist < best_dist {
                    found = true;
                    best_dist = dist;
                    best_member = member_idx;
                }
            }
            member_used[best_member] = true;
            slot_owner[slot_idx] = best_member;
        }
    }

    for _ in 0..2 {
        let mut improved = false;
        for a in 0..slot_count {
            for b in (a + 1)..slot_count {
                let ma = slot_owner[a];
                let mb = slot_owner[b];
                let cur = u128::from(members[ma].origin.dist_sq(slots[a]))
                    + u128::from(members[mb].origin.dist_sq(slots[b]));
                let swapped = u128::from(members[ma].origin.dist_sq(slots[b]))
                    + u128::from(members[mb].origin.dist_sq(slots[a]));
                if swapped < cur {
                    slot_owner.swap(a, b);
                    improved = true;
                }
            }
        }
        if !improved {
            break;
        }
    }

    for (slot_idx, &member_idx) in slot_owner.iter().enumerate() {
        let member = members[member_idx];
        out[member.orig_idx].slot = slots[slot_idx];
        out[member.orig_idx].reachable = true;
    }
}

fn ensure_sorted_cells(
    comp: &mut Component,
    env: &FormationEnv<'_>,
    stamps: &mut StampGrid,
    nbuf: &mut Vec<(Cell, u64)>,
) {
    if comp.sorted_cells.is_some() {
        return;
    }
    let stamp = stamps.next_stamp();
    let seed_idx = env.size.index_of(comp.seed).expect("component seed is in bounds");
    stamps.mark_if_unvisited(seed_idx, stamp);
    let mut cells = vec![comp.seed];
    let mut head = 0_usize;
    while head < cells.len() {
        let cell = cells[head];
        head += 1;
        env.neighbors(cell, nbuf);
        for &(nbr, _) in nbuf.iter() {
            let Some(nbr_idx) = env.size.index_of(nbr) else {
                continue;
            };
            if stamps.mark_if_unvisited(nbr_idx, stamp) && env.grid.can_stand(nbr, env.agent_footprint) {
                cells.push(nbr);
            }
        }
    }
    cells.sort_unstable_by_key(|&cell| env.slot_key(cell));
    comp.sorted_cells = Some(cells);
}

fn peek_best_free_in_component(
    comp: &mut Component,
    env: &FormationEnv<'_>,
    occupancy: &Occupancy,
    stamps: &mut StampGrid,
    nbuf: &mut Vec<(Cell, u64)>,
) -> (Option<Cell>, Option<Cell>) {
    ensure_sorted_cells(comp, env, stamps, nbuf);
    let cells = comp.sorted_cells.as_deref().expect("sorted_cells populated above");

    while comp.next_disjoint_cursor < cells.len() {
        let cell = cells[comp.next_disjoint_cursor];
        let idx = env.size.index_of(cell).expect("component cell is in bounds");
        if occupancy.is_disjoint(cell, idx) {
            break;
        }
        comp.next_disjoint_cursor += 1;
    }
    let best_disjoint = cells.get(comp.next_disjoint_cursor).copied();
    if best_disjoint.is_some() || env.is_unit_footprint {
        return (best_disjoint, best_disjoint);
    }

    while comp.next_anchor_cursor < cells.len() {
        let cell = cells[comp.next_anchor_cursor];
        let idx = env.size.index_of(cell).expect("component cell is in bounds");
        if !occupancy.is_taken(idx) {
            break;
        }
        comp.next_anchor_cursor += 1;
    }
    let best_anchor = cells.get(comp.next_anchor_cursor).copied();
    (None, best_anchor)
}

fn update_best_slot(env: &FormationEnv<'_>, best: &mut Option<Cell>, cand: Option<Cell>) {
    if let Some(cell) = cand
        && best.is_none_or(|cur| env.slot_key(cell) < env.slot_key(cur))
    {
        *best = Some(cell);
    }
}

fn assign_blocked_origins(
    env: &FormationEnv<'_>,
    blocked_origins: &[Member],
    state: &mut SearchState,
    out: &mut [GroupSlotAssignment],
) {
    if blocked_origins.is_empty() {
        return;
    }
    let mut adj_neighbors = Vec::with_capacity(8);
    let mut adj_comps = Vec::with_capacity(8);
    let mut center_bfs: Option<CenterBfsState> = None;

    for &member in blocked_origins {
        env.neighbors(member.origin, &mut state.nbuf);
        adj_neighbors.clear();
        adj_neighbors.extend(state.nbuf.iter().map(|&(cell, _)| cell));

        adj_comps.clear();
        for &nbr in &adj_neighbors {
            let Some(nbr_idx) = env.size.index_of(nbr) else {
                continue;
            };
            if !env.grid.can_stand(nbr, env.agent_footprint) {
                continue;
            }
            let cid = if state.comp_of[nbr_idx] == UNSEEN {
                flood_component(env, nbr, nbr_idx, state)
            } else {
                state.comp_of[nbr_idx]
            };
            if !adj_comps.contains(&cid) {
                adj_comps.push(cid);
            }
        }
        if adj_comps.is_empty() {
            continue;
        }
        adj_comps.sort_unstable();

        let has_center_comp = adj_comps.iter().any(|&cid| state.components[cid as usize].contains_center);
        if has_center_comp {
            let bfs = center_bfs.get_or_insert_with(|| CenterBfsState::new(env));
            if let Some(slot) = bfs.next_free(env, &state.occupancy, &mut state.nbuf) {
                let slot_idx = env.size.index_of(slot).expect("center bfs slot is in bounds");
                state.occupancy.mark_taken(slot, slot_idx);
                out[member.orig_idx].slot = slot;
                out[member.orig_idx].reachable = true;
                continue;
            }
        }

        let mut best_disjoint: Option<Cell> = None;
        let mut best_anchor: Option<Cell> = None;
        for &cid in &adj_comps {
            let comp = &mut state.components[cid as usize];
            if comp.contains_center {
                continue;
            }
            let (cand_disjoint, cand_anchor) =
                peek_best_free_in_component(comp, env, &state.occupancy, &mut state.stamps, &mut state.nbuf);
            update_best_slot(env, &mut best_disjoint, cand_disjoint);
            if best_disjoint.is_none() {
                update_best_slot(env, &mut best_anchor, cand_anchor);
            }
        }

        if let Some(slot) = best_disjoint.or(best_anchor) {
            let slot_idx = env.size.index_of(slot).expect("component slot is in bounds");
            state.occupancy.mark_taken(slot, slot_idx);
            out[member.orig_idx].slot = slot;
            out[member.orig_idx].reachable = true;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Footprint;

    fn grid_with_blocked(width: u32, height: u32, walls: &[Cell]) -> NavGrid {
        let size = GridSize::new(width, height).unwrap();
        let mut blocked = vec![false; size.cell_count()];
        for &wall in walls {
            let idx = size.index_of(wall).unwrap();
            blocked[idx] = true;
        }
        NavGrid::from_blocked_mask(size, &blocked, 1).unwrap()
    }

    fn sorted_by_id(mut assignments: Vec<GroupSlotAssignment>) -> Vec<GroupSlotAssignment> {
        assignments.sort_unstable_by_key(|item| item.id);
        assignments
    }

    fn assert_distinct_slots(assignments: &[GroupSlotAssignment]) {
        let mut slots: Vec<Cell> = assignments.iter().filter(|item| item.reachable).map(|item| item.slot).collect();
        let count = slots.len();
        slots.sort_unstable();
        slots.dedup();
        assert_eq!(slots.len(), count, "reachable agents must receive distinct slots");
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

    #[test]
    fn open_grid_compact_formation() {
        let grid = NavGrid::open(GridSize::new(9, 9).unwrap());
        let center = Cell::new(4, 4);
        let origins = [
            GroupAgentOrigin { id: 1, origin: Cell::new(4, 1) },
            GroupAgentOrigin { id: 2, origin: Cell::new(1, 4) },
            GroupAgentOrigin { id: 3, origin: Cell::new(7, 4) },
            GroupAgentOrigin { id: 4, origin: Cell::new(4, 7) },
            GroupAgentOrigin { id: 5, origin: Cell::new(4, 4) },
        ];

        let result = assign_group_slots(
            &grid,
            center,
            &origins,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        assert_eq!(result.len(), 5);
        assert_distinct_slots(&result);
        assert_eq!(result[0], GroupSlotAssignment { id: 1, slot: Cell::new(4, 3), reachable: true });
        assert_eq!(result[1], GroupSlotAssignment { id: 2, slot: Cell::new(3, 4), reachable: true });
        assert_eq!(result[2], GroupSlotAssignment { id: 3, slot: Cell::new(5, 4), reachable: true });
        assert_eq!(result[3], GroupSlotAssignment { id: 4, slot: Cell::new(4, 5), reachable: true });
        assert_eq!(result[4], GroupSlotAssignment { id: 5, slot: Cell::new(4, 4), reachable: true });
    }

    #[test]
    fn blocked_center_surrounding_ring() {
        let center = Cell::new(4, 4);
        let grid = grid_with_blocked(9, 9, &[center]);
        let origins: Vec<GroupAgentOrigin> =
            (0..8).map(|i| GroupAgentOrigin { id: (i + 1) as u64, origin: Cell::new(i, 0) }).collect();

        let result = assign_group_slots(
            &grid,
            center,
            &origins,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        assert_eq!(result.len(), 8);
        assert_distinct_slots(&result);
        for item in &result {
            assert!(item.reachable);
            assert_ne!(item.slot, center);
            assert_eq!(item.slot.chebyshev(center), 1);
            assert!(grid.can_stand(item.slot, AgentFootprint::UNIT));
        }
    }

    #[test]
    fn ridge_splits_two_components() {
        let walls: Vec<Cell> = (0..7).map(|y| Cell::new(5, y)).collect();
        let grid = grid_with_blocked(11, 7, &walls);
        let center = Cell::new(8, 3);
        let origins = [
            GroupAgentOrigin { id: 1, origin: Cell::new(1, 1) },
            GroupAgentOrigin { id: 2, origin: Cell::new(1, 3) },
            GroupAgentOrigin { id: 3, origin: Cell::new(1, 5) },
            GroupAgentOrigin { id: 4, origin: Cell::new(10, 1) },
            GroupAgentOrigin { id: 5, origin: Cell::new(10, 3) },
            GroupAgentOrigin { id: 6, origin: Cell::new(10, 5) },
        ];

        let result = assign_group_slots(
            &grid,
            center,
            &origins,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        assert_distinct_slots(&result);
        assert_eq!(result[0], GroupSlotAssignment { id: 1, slot: Cell::new(4, 2), reachable: true });
        assert_eq!(result[1], GroupSlotAssignment { id: 2, slot: Cell::new(4, 3), reachable: true });
        assert_eq!(result[2], GroupSlotAssignment { id: 3, slot: Cell::new(4, 4), reachable: true });
        for item in &result[3..] {
            assert!(item.reachable);
            assert!(item.slot.x > 5);
            assert!(item.slot.dist_sq(center) <= 1);
        }
    }

    #[test]
    fn boxed_in_returns_unreachable_and_blocked_edge_recovers() {
        let walls = [
            Cell::new(1, 0),
            Cell::new(0, 1),
            Cell::new(1, 1),
            Cell::new(2, 1),
            Cell::new(1, 2),
        ];
        let grid = grid_with_blocked(7, 7, &walls);
        let center = Cell::new(5, 3);
        let origins = [
            GroupAgentOrigin { id: 10, origin: Cell::new(1, 1) },
            GroupAgentOrigin { id: 20, origin: Cell::new(5, 5) },
            GroupAgentOrigin { id: 30, origin: Cell::new(2, 1) },
        ];

        let result = assign_group_slots(
            &grid,
            center,
            &origins,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        assert_eq!(result[0], GroupSlotAssignment { id: 10, slot: Cell::new(1, 1), reachable: false });
        assert_eq!(result[1], GroupSlotAssignment { id: 20, slot: Cell::new(5, 3), reachable: true });
        assert_eq!(result[2], GroupSlotAssignment { id: 30, slot: Cell::new(5, 2), reachable: true });
        assert_distinct_slots(&result);
    }

    #[test]
    fn blocked_origin_falls_back_to_non_center_adjacent_component() {
        let mut walls: Vec<Cell> = (0..5).map(|y| Cell::new(4, y)).collect();
        walls.push(Cell::new(1, 2));
        let grid = grid_with_blocked(9, 5, &walls);
        let center = Cell::new(7, 2);
        let origins = [
            GroupAgentOrigin { id: 1, origin: Cell::new(2, 2) },
            GroupAgentOrigin { id: 2, origin: Cell::new(1, 2) },
            GroupAgentOrigin { id: 3, origin: Cell::new(8, 2) },
        ];

        let result = assign_group_slots(
            &grid,
            center,
            &origins,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        assert_eq!(result[0], GroupSlotAssignment { id: 1, slot: Cell::new(3, 2), reachable: true });
        assert_eq!(result[1], GroupSlotAssignment { id: 2, slot: Cell::new(3, 1), reachable: true });
        assert_eq!(result[2], GroupSlotAssignment { id: 3, slot: Cell::new(7, 2), reachable: true });
        assert_distinct_slots(&result);
    }

    #[test]
    fn permutation_invariance_small_and_large_groups() {
        // Mixed small group (Hungarian path): two components, duplicate origin, and blocked origins.
        let mut walls: Vec<Cell> = (0..9).map(|y| Cell::new(4, y)).collect();
        walls.push(Cell::new(1, 1));
        walls.push(Cell::new(1, 0));
        walls.push(Cell::new(0, 1));
        walls.push(Cell::new(2, 1));
        walls.push(Cell::new(1, 2));
        let grid = grid_with_blocked(10, 9, &walls);
        let center = Cell::new(7, 4);
        let base_origins = [
            GroupAgentOrigin { id: 101, origin: Cell::new(2, 3) },
            GroupAgentOrigin { id: 102, origin: Cell::new(2, 3) },
            GroupAgentOrigin { id: 103, origin: Cell::new(3, 6) },
            GroupAgentOrigin { id: 104, origin: Cell::new(6, 2) },
            GroupAgentOrigin { id: 105, origin: Cell::new(8, 2) },
            GroupAgentOrigin { id: 106, origin: Cell::new(6, 6) },
            GroupAgentOrigin { id: 107, origin: Cell::new(8, 6) },
            GroupAgentOrigin { id: 108, origin: Cell::new(1, 1) },
            GroupAgentOrigin { id: 109, origin: Cell::new(4, 4) },
        ];

        let res_base = assign_group_slots(
            &grid,
            center,
            &base_origins,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        let mut reversed = base_origins.to_vec();
        reversed.reverse();
        let res_rev = assign_group_slots(
            &grid,
            center,
            &reversed,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        let stride: Vec<GroupAgentOrigin> =
            (0..base_origins.len()).map(|i| base_origins[(i * 5 + 3) % base_origins.len()]).collect();
        let res_stride = assign_group_slots(
            &grid,
            center,
            &stride,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        assert_eq!(sorted_by_id(res_base.clone()), sorted_by_id(res_rev));
        assert_eq!(sorted_by_id(res_base), sorted_by_id(res_stride));

        // Large group (> 128 agents, greedy + 2-opt path).
        let large_grid = NavGrid::open(GridSize::new(20, 20).unwrap());
        let large_center = Cell::new(10, 10);
        let mut large_origins = Vec::with_capacity(140);
        for i in 0..140_u32 {
            large_origins.push(GroupAgentOrigin {
                id: u64::from(i) + 1,
                origin: Cell::new((i % 20) as i32, (i / 20) as i32),
            });
        }
        let large_res = assign_group_slots(
            &large_grid,
            large_center,
            &large_origins,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        let mut large_rev_origins = large_origins;
        large_rev_origins.reverse();
        let large_rev_res = assign_group_slots(
            &large_grid,
            large_center,
            &large_rev_origins,
            Topology::FourWay,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        assert_distinct_slots(&large_res);
        assert!(large_res.iter().all(|item| item.reachable));
        assert_eq!(sorted_by_id(large_res), sorted_by_id(large_rev_res));
    }

    #[test]
    fn large_footprint_2x2_prefers_non_overlapping_and_falls_back_to_distinct_anchors() {
        let fp = AgentFootprint::square(2).unwrap();

        // Open space: all 4 agents receive non-overlapping 2x2 footprints.
        let open_grid = NavGrid::open(GridSize::new(10, 10).unwrap());
        let origins = [
            GroupAgentOrigin { id: 1, origin: Cell::new(0, 0) },
            GroupAgentOrigin { id: 2, origin: Cell::new(8, 0) },
            GroupAgentOrigin { id: 3, origin: Cell::new(0, 8) },
            GroupAgentOrigin { id: 4, origin: Cell::new(8, 8) },
        ];
        let open_res = assign_group_slots(
            &open_grid,
            Cell::new(4, 4),
            &origins,
            Topology::FourWay,
            fp,
            TieBreak::RowMajor,
        )
        .unwrap();

        assert_distinct_slots(&open_res);
        for (i, a) in open_res.iter().enumerate() {
            assert!(a.reachable);
            assert!(open_grid.can_stand(a.slot, fp));
            for b in &open_res[(i + 1)..] {
                assert!(!footprints_overlap(fp.at(a.slot), fp.at(b.slot)));
            }
        }

        // Tight 3x3 grid has only 4 valid 2x2 anchors, all pairwise overlapping:
        // 4 agents get distinct anchors and a 5th falls back to unreachable.
        let tight_grid = NavGrid::open(GridSize::new(3, 3).unwrap());
        let tight_origins = [
            GroupAgentOrigin { id: 1, origin: Cell::new(0, 0) },
            GroupAgentOrigin { id: 2, origin: Cell::new(1, 0) },
            GroupAgentOrigin { id: 3, origin: Cell::new(0, 1) },
            GroupAgentOrigin { id: 4, origin: Cell::new(1, 1) },
            GroupAgentOrigin { id: 5, origin: Cell::new(0, 0) },
        ];
        let tight_res = assign_group_slots(
            &tight_grid,
            Cell::new(0, 0),
            &tight_origins,
            Topology::FourWay,
            fp,
            TieBreak::RowMajor,
        )
        .unwrap();

        assert_distinct_slots(&tight_res);
        assert_eq!(tight_res.iter().filter(|item| item.reachable).count(), 4);
        assert_eq!(tight_res.iter().filter(|item| !item.reachable).count(), 1);
        for item in tight_res.iter().filter(|item| item.reachable) {
            assert!(tight_grid.can_stand(item.slot, fp));
        }
    }

    #[test]
    fn eight_way_topology_and_no_corner_cut() {
        // Open 7x7 under 8-way: 9 agents fill the exact 3x3 neighborhood around center.
        let open_grid = NavGrid::open(GridSize::new(7, 7).unwrap());
        let center = Cell::new(3, 3);
        let origins: Vec<GroupAgentOrigin> =
            (0..9).map(|i| GroupAgentOrigin { id: (i + 1) as u64, origin: Cell::new(i % 7, i / 7) }).collect();
        let open_res = assign_group_slots(
            &open_grid,
            center,
            &origins,
            Topology::EightWayNoCornerCut,
            AgentFootprint::UNIT,
            TieBreak::CardinalClockwise,
        )
        .unwrap();

        assert_distinct_slots(&open_res);
        for item in &open_res {
            assert!(item.reachable);
            assert!(item.slot.chebyshev(center) <= 1);
        }

        // Diagonal barrier `(1, 0)` + `(0, 1)` isolates `(0, 0)` under EightWayNoCornerCut.
        let barrier_grid = grid_with_blocked(5, 5, &[Cell::new(1, 0), Cell::new(0, 1)]);
        let barrier_origins = [
            GroupAgentOrigin { id: 1, origin: Cell::new(0, 0) },
            GroupAgentOrigin { id: 2, origin: Cell::new(4, 4) },
        ];
        let barrier_res = assign_group_slots(
            &barrier_grid,
            Cell::new(3, 3),
            &barrier_origins,
            Topology::EightWayNoCornerCut,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        )
        .unwrap();

        assert_eq!(barrier_res[0], GroupSlotAssignment { id: 1, slot: Cell::new(0, 0), reachable: true });
        assert_eq!(barrier_res[1], GroupSlotAssignment { id: 2, slot: Cell::new(3, 3), reachable: true });
    }

    #[test]
    fn validation_errors_and_empty_origins() {
        let size = GridSize::new(4, 4).unwrap();
        let grid = NavGrid::open(size);

        assert_eq!(
            assign_group_slots(
                &grid,
                Cell::new(0, 0),
                &[],
                Topology::FourWay,
                AgentFootprint { width: 0, height: 1 },
                TieBreak::RowMajor,
            ),
            Err(NavError::InvalidAgentFootprint { width: 0, height: 1 })
        );
        assert_eq!(
            assign_group_slots(
                &grid,
                Cell::new(0, 0),
                &[],
                Topology::FourWay,
                AgentFootprint { width: 1, height: 0 },
                TieBreak::RowMajor,
            ),
            Err(NavError::InvalidAgentFootprint { width: 1, height: 0 })
        );
        assert_eq!(
            assign_group_slots(
                &grid,
                Cell::new(-1, 0),
                &[],
                Topology::FourWay,
                AgentFootprint::UNIT,
                TieBreak::RowMajor,
            ),
            Err(NavError::CellOutOfBounds { cell: Cell::new(-1, 0), size })
        );
        assert_eq!(
            assign_group_slots(
                &grid,
                Cell::new(4, 0),
                &[],
                Topology::FourWay,
                AgentFootprint::UNIT,
                TieBreak::RowMajor,
            ),
            Err(NavError::CellOutOfBounds { cell: Cell::new(4, 0), size })
        );
        assert_eq!(
            assign_group_slots(
                &grid,
                Cell::new(1, 1),
                &[GroupAgentOrigin { id: 1, origin: Cell::new(1, 4) }],
                Topology::FourWay,
                AgentFootprint::UNIT,
                TieBreak::RowMajor,
            ),
            Err(NavError::CellOutOfBounds { cell: Cell::new(1, 4), size })
        );
        assert_eq!(
            assign_group_slots(
                &grid,
                Cell::new(1, 1),
                &[],
                Topology::FourWay,
                AgentFootprint::UNIT,
                TieBreak::RowMajor,
            ),
            Ok(Vec::new())
        );
    }
}
