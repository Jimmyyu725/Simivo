//! Non-combat multi-exit public building evacuation example for `simivo-navigation`.
//!
//! Demonstrates a 48x32 floorplan with rooms, corridors, structural columns,
//! two multi-cell emergency exits (`GoalRegion::zone`), 80 civilian agents in
//! continuous integer space (`cell_scale = 16`), batched flow-field sampling
//! (`FlowFieldCache` + `FlowField::sample_batch`), obstacle-sliding local
//! avoidance (`LocalAvoidance::solve_on_grid`), a tick-25 fire/collapse event
//! blocking Exit A with corridor smoke (`NavGrid::apply_deltas` +
//! `FlowStatus::StaleRevision`), and a post-evacuation generation reset
//! (`NavGrid::reset_for_generation(2)` + `FlowStatus::StaleGeneration`).

#![forbid(unsafe_code)]

use std::collections::BTreeMap;

use simivo_navigation::{
    AvoidanceAgent, AvoidanceConfig, AvoidanceResult, Cell, CellCost, FlowFieldCache, FlowSample, FlowSpec, FlowStatus,
    Footprint, GoalRegion, GridSize, LocalAvoidance, NavError, NavGrid, ObstacleDelta, ObstacleOp, Point, TieBreak,
    Topology,
};

const GRID_WIDTH: u32 = 48;
const GRID_HEIGHT: u32 = 32;
const CELL_SCALE: u32 = 16;
const CELL_SCALE_I32: i32 = 16;
const HALF_CELL: i32 = 8;
const CIVILIAN_SPEED: u32 = 4;
const CIVILIAN_RADIUS: u32 = 3;
const INCIDENT_TICK: u64 = 25;
const MAX_TICKS: u64 = 800;

struct Civilian {
    id: u64,
    pos: Point,
}

struct EvacuationSummary {
    total_civilians: usize,
    evacuated_via_exit_a: usize,
    evacuated_via_exit_b: usize,
    ticks_elapsed: u64,
    flow_rebuilds: usize,
    state_digest: u64,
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

    fn write_i32(&mut self, value: i32) {
        self.write_u64(u64::from(value as u32));
    }

    const fn finish(&self) -> u64 {
        self.hash
    }
}

fn world_to_cell(pos: Point) -> Cell {
    Cell::new(pos.x / CELL_SCALE_I32, pos.y / CELL_SCALE_I32)
}

fn cell_center(cell: Cell) -> Point {
    Point::new(cell.x * CELL_SCALE_I32 + HALF_CELL, cell.y * CELL_SCALE_I32 + HALF_CELL)
}

fn ceil_isqrt(value: u64) -> u64 {
    let root = value.isqrt();
    if root * root < value { root + 1 } else { root }
}

/// Pure-integer velocity vector steering from `pos` toward `target` within `max_speed`.
fn steer_toward(pos: Point, target: Point, max_speed: u32) -> Point {
    let dx = target.x - pos.x;
    let dy = target.y - pos.y;
    if dx == 0 && dy == 0 {
        return Point::new(0, 0);
    }
    let adx = u64::from(dx.unsigned_abs());
    let ady = u64::from(dy.unsigned_abs());
    let dist_sq = adx * adx + ady * ady;
    let speed = u64::from(max_speed);
    if dist_sq <= speed * speed {
        return Point::new(dx, dy);
    }
    let dist = ceil_isqrt(dist_sq).max(1);
    let mut vx = (adx * speed) / dist;
    let mut vy = (ady * speed) / dist;
    let speed_sq = speed * speed;
    if adx > 0 && vx == 0 && (1 + vy * vy) <= speed_sq {
        vx = 1;
    }
    if ady > 0 && vy == 0 && (vx * vx + 1) <= speed_sq {
        vy = 1;
    }
    let sx = if dx < 0 { -(vx as i32) } else { vx as i32 };
    let sy = if dy < 0 { -(vy as i32) } else { vy as i32 };
    Point::new(sx, sy)
}

fn build_public_building() -> Result<(NavGrid, Footprint, Footprint, Footprint), NavError> {
    let size = GridSize::new(GRID_WIDTH, GRID_HEIGHT)?;
    let mut costs = vec![CellCost::UNIT; size.cell_count()];

    let mut block = |x: i32, y: i32| {
        let idx = size.index_of(Cell::new(x, y)).expect("floorplan coordinate in bounds");
        costs[idx] = CellCost::BLOCKED;
    };

    // Outer building perimeter walls.
    for x in 0..GRID_WIDTH as i32 {
        block(x, 0);
        block(x, GRID_HEIGHT as i32 - 1);
    }
    for y in 0..GRID_HEIGHT as i32 {
        block(0, y);
        block(GRID_WIDTH as i32 - 1, y);
    }

    // North and South walls bordering the 6-cell-wide central concourse (y = 13..=18),
    // each with three 4-cell-wide room doorways.
    for x in 1..(GRID_WIDTH as i32 - 1) {
        let is_doorway = (7..=10).contains(&x) || (22..=25).contains(&x) || (37..=40).contains(&x);
        if !is_doorway {
            block(x, 12);
            block(x, 19);
        }
    }

    // Interior room partitions in the North Wing (y = 1..=11) with 3-cell connecting doorways.
    for y in 1..=11 {
        if !(5..=7).contains(&y) {
            block(16, y);
            block(31, y);
        }
    }

    // Interior room partitions in the South Wing (y = 20..=30) with 3-cell connecting doorways.
    for y in 20..=30 {
        if !(24..=26).contains(&y) {
            block(16, y);
            block(31, y);
        }
    }

    // Structural columns: two 2x2 concourse pillars and four 1x1 hall columns.
    for origin in [Cell::new(14, 15), Cell::new(32, 15)] {
        for cell in Footprint::square(origin, 2)?.cells() {
            block(cell.x, cell.y);
        }
    }
    for column in [Cell::new(20, 5), Cell::new(27, 5), Cell::new(20, 25), Cell::new(27, 25)] {
        block(column.x, column.y);
    }

    let grid = NavGrid::from_base_costs(size, costs, 1)?;
    let exit_a = Footprint::new(Cell::new(1, 13), 2, 6)?;
    let exit_b = Footprint::new(Cell::new(45, 13), 2, 6)?;
    let smoke_corridor = Footprint::new(Cell::new(5, 13), 8, 6)?;
    Ok((grid, exit_a, exit_b, smoke_corridor))
}

fn spawn_civilians(grid: &NavGrid, exit_a: Footprint, exit_b: Footprint) -> Result<Vec<Civilian>, NavError> {
    let mut cells = Vec::with_capacity(80);

    // 6 rooms x 12 occupants = 72 room occupants.
    let room_grids: [(&[i32], &[i32]); 6] = [
        (&[4, 7, 10, 13], &[3, 6, 9]),
        (&[18, 22, 25, 29], &[3, 7, 10]),
        (&[34, 37, 40, 43], &[3, 6, 9]),
        (&[4, 7, 10, 13], &[22, 25, 28]),
        (&[18, 22, 25, 29], &[21, 24, 28]),
        (&[34, 37, 40, 43], &[22, 25, 28]),
    ];
    for (xs, ys) in room_grids {
        for &y in ys {
            for &x in xs {
                cells.push(Cell::new(x, y));
            }
        }
    }

    // 8 concourse visitors near West and East exits.
    for y in [14, 17] {
        for x in [5, 7, 40, 42] {
            cells.push(Cell::new(x, y));
        }
    }

    assert_eq!(cells.len(), 80, "expected exactly 80 civilian spawn cells");
    let mut civilians = Vec::with_capacity(cells.len());
    for (idx, cell) in cells.into_iter().enumerate() {
        assert!(grid.cell_cost(cell)?.is_passable(), "spawn cell {cell:?} must be passable");
        assert!(!exit_a.contains(cell) && !exit_b.contains(cell), "spawn cell {cell:?} must start outside exits");
        civilians.push(Civilian { id: (idx + 1) as u64, pos: cell_center(cell) });
    }
    Ok(civilians)
}

fn run_evacuation() -> Result<EvacuationSummary, NavError> {
    let (mut grid, exit_a_fp, exit_b_fp, smoke_fp) = build_public_building()?;
    let mut active = spawn_civilians(&grid, exit_a_fp, exit_b_fp)?;
    let total_civilians = active.len();

    let evac_spec = FlowSpec::multi(vec![GoalRegion::zone(exit_a_fp), GoalRegion::zone(exit_b_fp)])
        .with_topology(Topology::EightWayNoCornerCut)
        .with_tie_break(TieBreak::RowMajor);

    let mut cache = FlowFieldCache::new(4);
    let mut flow_rebuilds = 0_usize;
    let mut last_epoch = None;
    let mut exit_a_blocked = false;
    let mut evacuated_via_exit_a = 0_usize;
    let mut evacuated_via_exit_b = 0_usize;

    let bounds_min = Point::new(0, 0);
    let bounds_max = Point::new(
        (GRID_WIDTH * CELL_SCALE - 1) as i32,
        (GRID_HEIGHT * CELL_SCALE - 1) as i32,
    );

    let mut cell_buf = Vec::with_capacity(total_civilians);
    let mut sample_buf = Vec::with_capacity(total_civilians);
    let mut avoid_input = Vec::with_capacity(total_civilians);
    let mut avoid_output = Vec::with_capacity(total_civilians);
    let mut digest = Fnv1a64::new();
    let mut ticks_elapsed = 0_u64;

    for tick in 0..MAX_TICKS {
        if tick == INCIDENT_TICK {
            assert!(
                active.iter().all(|c| !exit_a_fp.contains(world_to_cell(c.pos))),
                "evacuated civilians must already have exited Exit A before collapse"
            );
            let deltas = [
                ObstacleDelta { footprint: exit_a_fp, op: ObstacleOp::AddBlocker },
                ObstacleDelta { footprint: smoke_fp, op: ObstacleOp::AddCostPenalty(6) },
            ];
            let stale_status = {
                let before_field = cache.get_or_build(&grid, &evac_spec)?;
                assert_eq!(before_field.status(&grid), FlowStatus::Fresh);
                let receipt = grid.apply_deltas(&deltas)?;
                assert!(receipt.changed_cells > 0);
                before_field.status(&grid)
            };
            assert!(
                matches!(stale_status, FlowStatus::StaleRevision { .. }),
                "tick-25 fire/collapse must mark prior flow field as StaleRevision, got {stale_status:?}"
            );
            let pruned = cache.prune_stale(&grid);
            assert_eq!(pruned, 1, "stale revision flow field must be pruned from cache");
            exit_a_blocked = true;
        }

        if active.is_empty() {
            break;
        }

        cell_buf.clear();
        for civilian in &active {
            cell_buf.push(world_to_cell(civilian.pos));
        }

        {
            let field = cache.get_or_build(&grid, &evac_spec)?;
            assert_eq!(field.status(&grid), FlowStatus::Fresh);
            if last_epoch != Some(field.epoch()) {
                last_epoch = Some(field.epoch());
                flow_rebuilds += 1;
            }
            field.sample_batch(&cell_buf, &mut sample_buf)?;
        }

        avoid_input.clear();
        for (idx, civilian) in active.iter().enumerate() {
            let desired_velocity = match sample_buf[idx] {
                FlowSample::Move { next, .. } => steer_toward(civilian.pos, cell_center(next), CIVILIAN_SPEED),
                FlowSample::AtGoal => Point::new(0, 0),
                FlowSample::Unreachable => {
                    panic!("civilian {} at {:?} became unreachable on tick {tick}", civilian.id, cell_buf[idx]);
                }
            };
            avoid_input.push(AvoidanceAgent {
                id: civilian.id,
                pos: civilian.pos,
                desired_velocity,
                radius: CIVILIAN_RADIUS,
                max_speed: CIVILIAN_SPEED,
                priority: 1,
            });
        }

        let avoid_cfg = AvoidanceConfig {
            bounds_min,
            bounds_max,
            cell_size: CELL_SCALE,
            neighbor_radius: 10,
            max_neighbors: 8,
            separation_weight: 60,
            coincident_salt: tick ^ 0xE7AC_2027,
        };
        LocalAvoidance::solve_on_grid(&avoid_cfg, &grid, CELL_SCALE, &avoid_input, &mut avoid_output)?;

        let mut results_by_id: BTreeMap<u64, AvoidanceResult> = BTreeMap::new();
        for &res in &avoid_output {
            let prev = results_by_id.insert(res.id, res);
            assert!(prev.is_none(), "duplicate avoidance result for civilian {}", res.id);
        }

        let mut remaining = Vec::with_capacity(active.len());
        digest.write_u64(tick);
        digest.write_u64(grid.revision().0);

        for mut civilian in active {
            let res = results_by_id[&civilian.id];
            let next_pos = res.next_pos;
            assert!(
                (bounds_min.x..=bounds_max.x).contains(&next_pos.x)
                    && (bounds_min.y..=bounds_max.y).contains(&next_pos.y),
                "civilian {} stepped out of bounds at tick {tick}: {next_pos:?}",
                civilian.id
            );
            let next_cell = world_to_cell(next_pos);
            assert!(
                grid.cell_cost(next_cell)?.is_passable(),
                "civilian {} penetrated blocked cell {next_cell:?} at tick {tick}",
                civilian.id
            );

            civilian.pos = next_pos;
            digest.write_u64(civilian.id);
            digest.write_i32(next_pos.x);
            digest.write_i32(next_pos.y);

            if !exit_a_blocked && exit_a_fp.contains(next_cell) {
                evacuated_via_exit_a += 1;
            } else if exit_b_fp.contains(next_cell) {
                evacuated_via_exit_b += 1;
            } else {
                remaining.push(civilian);
            }
        }

        active = remaining;
        ticks_elapsed = tick + 1;
        if active.is_empty() && tick >= INCIDENT_TICK {
            break;
        }
    }

    assert!(active.is_empty(), "all 80 civilians must evacuate within {MAX_TICKS} ticks ({} left)", active.len());
    assert!(exit_a_blocked, "tick-25 incident must have triggered");
    assert!(evacuated_via_exit_a > 0, "early west concourse civilians should exit via Exit A before tick 25");
    assert!(evacuated_via_exit_b > 0, "rerouted civilians must evacuate via Exit B");
    assert_eq!(evacuated_via_exit_a + evacuated_via_exit_b, total_civilians);
    assert_eq!(flow_rebuilds, 2, "expected initial build plus tick-25 rebuild");

    // Post-evacuation world generation reset: verify stale generation status and cache eviction.
    let gen_status = {
        let cached = cache.get_or_build(&grid, &evac_spec)?;
        assert_eq!(cached.status(&grid), FlowStatus::Fresh);
        grid.reset_for_generation(2);
        cached.status(&grid)
    };
    assert_eq!(gen_status, FlowStatus::StaleGeneration { field_generation: 1, grid_generation: 2 });
    assert_eq!(cache.prune_stale(&grid), 1);
    assert!(cache.is_empty());

    digest.write_u64(grid.world_generation());
    digest.write_u64(evacuated_via_exit_a as u64);
    digest.write_u64(evacuated_via_exit_b as u64);

    Ok(EvacuationSummary {
        total_civilians,
        evacuated_via_exit_a,
        evacuated_via_exit_b,
        ticks_elapsed,
        flow_rebuilds,
        state_digest: digest.finish(),
    })
}

fn main() -> Result<(), NavError> {
    let summary = run_evacuation()?;
    println!(
        "Simivo Navigation — Multi-Exit Building Evacuation ({GRID_WIDTH}x{GRID_HEIGHT}, cell_scale={CELL_SCALE})"
    );
    println!(
        "Evacuated: {}/{} (Exit A pre-incident: {}, Exit B: {})",
        summary.evacuated_via_exit_a + summary.evacuated_via_exit_b,
        summary.total_civilians,
        summary.evacuated_via_exit_a,
        summary.evacuated_via_exit_b
    );
    println!("Elapsed ticks: {}, flow rebuilds: {}", summary.ticks_elapsed, summary.flow_rebuilds);
    println!("Generation reset check: FlowStatus::StaleGeneration verified & pruned");
    println!("Deterministic FNV-1a digest: 0x{:016x}", summary.state_digest);
    Ok(())
}
