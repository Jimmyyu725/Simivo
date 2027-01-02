use std::fmt;

pub use simivo_spatial::Point;
use simivo_spatial::{MAX_BUCKETS, SpatialError};

/// Monotonic public API contract version for `simivo-navigation`.
pub const NAVIGATION_API_VERSION: u32 = 1;

/// Maximum cells in a [`crate::NavGrid`]. Reserves one node ID for the virtual
/// multi-goal sink inside [`simivo_spatial::RoadNetwork`].
pub const MAX_NAV_CELLS: u32 = MAX_BUCKETS - 1;

/// Maximum finite traversal cost for entering a single passable cell.
/// Bounded so path cost totals cannot overflow `u64` even with diagonal scaling.
pub const MAX_CELL_COST: u32 = 1_000_000;

/// Cardinal step multiplier under [`Topology::EightWayNoCornerCut`].
pub const OCTILE_CARDINAL_SCALE: u64 = 10;

/// Diagonal step multiplier under [`Topology::EightWayNoCornerCut`].
pub const OCTILE_DIAGONAL_SCALE: u64 = 14;

/// Integer grid cell coordinate. Origin `(0, 0)` is the minimum corner;
/// `+x` points east/right and `+y` points south/down.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Cell {
    pub x: i32,
    pub y: i32,
}

impl Cell {
    pub const fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }

    pub const fn to_point(self) -> Point {
        Point::new(self.x, self.y)
    }

    pub const fn from_point(point: Point) -> Self {
        Self { x: point.x, y: point.y }
    }

    /// Canonical row-major ordering key `(y, x)`.
    pub const fn row_major_key(self) -> (i32, i32) {
        (self.y, self.x)
    }

    /// Exact squared Euclidean distance in cell units without signed overflow.
    pub fn dist_sq(self, other: Self) -> u64 {
        let dx = u64::from(self.x.abs_diff(other.x));
        let dy = u64::from(self.y.abs_diff(other.y));
        dx.saturating_mul(dx).saturating_add(dy.saturating_mul(dy))
    }

    /// Exact Manhattan distance in cell units without signed overflow.
    pub fn manhattan(self, other: Self) -> u64 {
        u64::from(self.x.abs_diff(other.x)) + u64::from(self.y.abs_diff(other.y))
    }

    /// Exact Chebyshev distance in cell units without signed overflow.
    pub fn chebyshev(self, other: Self) -> u32 {
        self.x.abs_diff(other.x).max(self.y.abs_diff(other.y))
    }
}

impl From<Point> for Cell {
    fn from(point: Point) -> Self {
        Self::from_point(point)
    }
}

impl From<Cell> for Point {
    fn from(cell: Cell) -> Self {
        cell.to_point()
    }
}

/// Validated non-empty navigation grid dimensions.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct GridSize {
    pub width: u32,
    pub height: u32,
}

impl GridSize {
    /// Rejects zero dimensions or grids exceeding [`MAX_NAV_CELLS`].
    pub fn new(width: u32, height: u32) -> Result<Self, NavError> {
        if width == 0 || height == 0 {
            return Err(NavError::InvalidGridSize { width, height });
        }
        let count =
            u64::from(width).checked_mul(u64::from(height)).ok_or(NavError::InvalidGridSize { width, height })?;
        if count > u64::from(MAX_NAV_CELLS) {
            return Err(NavError::InvalidGridSize { width, height });
        }
        Ok(Self { width, height })
    }

    pub const fn cell_count(self) -> usize {
        (self.width as usize) * (self.height as usize)
    }

    pub fn contains(self, cell: Cell) -> bool {
        cell.x >= 0 && cell.y >= 0 && (cell.x as u32) < self.width && (cell.y as u32) < self.height
    }

    pub fn index_of(self, cell: Cell) -> Option<usize> {
        if !self.contains(cell) {
            return None;
        }
        Some((cell.y as usize) * (self.width as usize) + (cell.x as usize))
    }

    pub fn cell_of(self, index: usize) -> Option<Cell> {
        if index >= self.cell_count() {
            return None;
        }
        let w = self.width as usize;
        Some(Cell::new((index % w) as i32, (index / w) as i32))
    }

    /// True if every cell covered by `footprint` lies inside `[0..width, 0..height)`.
    pub fn contains_footprint(self, footprint: Footprint) -> bool {
        if footprint.width == 0 || footprint.height == 0 {
            return false;
        }
        let x0 = i64::from(footprint.origin.x);
        let y0 = i64::from(footprint.origin.y);
        let x1 = x0 + i64::from(footprint.width);
        let y1 = y0 + i64::from(footprint.height);
        x0 >= 0 && y0 >= 0 && x1 <= i64::from(self.width) && y1 <= i64::from(self.height)
    }
}

/// Traversal cost to enter a cell. Zero represents an impassable cell;
/// positive values in `1..=MAX_CELL_COST` represent passable terrain weights.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct CellCost(u32);

impl CellCost {
    /// Impassable cell.
    pub const BLOCKED: Self = Self(0);
    /// Standard open-terrain traversal cost.
    pub const UNIT: Self = Self(1);
    /// Maximum finite traversal cost.
    pub const MAX: Self = Self(MAX_CELL_COST);

    /// Construct a blocked (`0`) or passable (`1..=MAX_CELL_COST`) cost.
    pub const fn new(cost: u32) -> Result<Self, NavError> {
        if cost > MAX_CELL_COST {
            return Err(NavError::CostOutOfRange { cost });
        }
        Ok(Self(cost))
    }

    /// Construct a strictly passable cost in `1..=MAX_CELL_COST`.
    pub const fn passable(cost: u32) -> Result<Self, NavError> {
        if cost == 0 || cost > MAX_CELL_COST {
            return Err(NavError::CostOutOfRange { cost });
        }
        Ok(Self(cost))
    }

    pub const fn raw(self) -> u32 {
        self.0
    }

    pub const fn is_blocked(self) -> bool {
        self.0 == 0
    }

    pub const fn is_passable(self) -> bool {
        self.0 != 0
    }

    pub const fn weight(self) -> Option<u32> {
        if self.0 == 0 { None } else { Some(self.0) }
    }
}

/// Grid neighbor connectivity and step-cost scaling.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Topology {
    /// Four orthogonal neighbors (N, E, S, W). Step cost equals the entered cell/footprint cost.
    #[default]
    FourWay,
    /// Eight neighbors with corner cutting forbidden whenever either orthogonal intermediate
    /// anchor is blocked. Cardinal steps cost `10 * cost`; diagonal steps cost `14 * cost`.
    EightWayNoCornerCut,
}

impl Topology {
    /// Minimum possible cost per single grid step under this topology.
    pub const fn cardinal_scale(self) -> u64 {
        match self {
            Self::FourWay => 1,
            Self::EightWayNoCornerCut => OCTILE_CARDINAL_SCALE,
        }
    }

    /// Step cost for moving by `(dx, dy)` into an anchor with effective cost `enter_cost`.
    pub const fn step_cost(self, dx: i32, dy: i32, enter_cost: u32) -> u64 {
        let c = enter_cost as u64;
        match self {
            Self::FourWay => c,
            Self::EightWayNoCornerCut => {
                if dx != 0 && dy != 0 {
                    c * OCTILE_DIAGONAL_SCALE
                } else {
                    c * OCTILE_CARDINAL_SCALE
                }
            }
        }
    }
}

/// Explicit, cross-platform deterministic tie-breaking among equal `(cost, hops)` routes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum TieBreak {
    /// Prefer the smallest row-major neighbor index `y * width + x`
    /// (4-way: N, W, E, S; 8-way: NW, N, NE, W, E, SW, S, SE).
    /// Matches [`simivo_spatial::RoadNetwork::routes_to`] bit-for-bit.
    #[default]
    RowMajor,
    /// Prefer clockwise cardinal directions first: N, E, S, W
    /// (and then NE, SE, SW, NW under 8-way topology).
    CardinalClockwise,
}

impl TieBreak {
    /// Canonical neighbor offset list `(dx, dy)` in tie-break priority order.
    pub const fn directions(self, topology: Topology) -> &'static [(i32, i32)] {
        const FOUR_ROW_MAJOR: [(i32, i32); 4] = [(0, -1), (-1, 0), (1, 0), (0, 1)];
        const FOUR_CLOCKWISE: [(i32, i32); 4] = [(0, -1), (1, 0), (0, 1), (-1, 0)];
        const EIGHT_ROW_MAJOR: [(i32, i32); 8] = [(-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)];
        const EIGHT_CLOCKWISE: [(i32, i32); 8] = [(0, -1), (1, 0), (0, 1), (-1, 0), (1, -1), (1, 1), (-1, 1), (-1, -1)];
        match (self, topology) {
            (Self::RowMajor, Topology::FourWay) => &FOUR_ROW_MAJOR,
            (Self::CardinalClockwise, Topology::FourWay) => &FOUR_CLOCKWISE,
            (Self::RowMajor, Topology::EightWayNoCornerCut) => &EIGHT_ROW_MAJOR,
            (Self::CardinalClockwise, Topology::EightWayNoCornerCut) => &EIGHT_CLOCKWISE,
        }
    }

    /// Lower rank wins ties for an outgoing step `(dx, dy)`.
    pub fn direction_rank(self, topology: Topology, dx: i32, dy: i32) -> u8 {
        self.directions(topology).iter().position(|&dir| dir == (dx, dy)).map_or(u8::MAX, |idx| idx as u8)
    }
}

/// Axis-aligned rectangular footprint in grid cells anchored at its minimum corner `origin`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Footprint {
    pub origin: Cell,
    pub width: u16,
    pub height: u16,
}

impl Footprint {
    pub fn new(origin: Cell, width: u16, height: u16) -> Result<Self, NavError> {
        if width == 0 || height == 0 {
            return Err(NavError::InvalidFootprint { width, height });
        }
        Ok(Self { origin, width, height })
    }

    pub const fn single(cell: Cell) -> Self {
        Self { origin: cell, width: 1, height: 1 }
    }

    pub fn square(origin: Cell, size: u16) -> Result<Self, NavError> {
        Self::new(origin, size, size)
    }

    /// Nearest cell belonging to this footprint from `to`.
    pub fn nearest_cell(self, to: Cell) -> Cell {
        let max_x = i64::from(self.origin.x) + i64::from(self.width.saturating_sub(1));
        let max_y = i64::from(self.origin.y) + i64::from(self.height.saturating_sub(1));
        let x = i64::from(to.x).clamp(i64::from(self.origin.x), max_x) as i32;
        let y = i64::from(to.y).clamp(i64::from(self.origin.y), max_y) as i32;
        Cell::new(x, y)
    }

    pub fn contains(self, cell: Cell) -> bool {
        let x = i64::from(cell.x);
        let y = i64::from(cell.y);
        let x0 = i64::from(self.origin.x);
        let y0 = i64::from(self.origin.y);
        x >= x0 && y >= y0 && x < x0 + i64::from(self.width) && y < y0 + i64::from(self.height)
    }

    /// Iterate over every cell in row-major order.
    pub fn cells(self) -> impl Iterator<Item = Cell> {
        let ox = self.origin.x;
        let oy = self.origin.y;
        let w = i32::from(self.width);
        let h = i32::from(self.height);
        (0..h).flat_map(move |dy| (0..w).map(move |dx| Cell::new(ox.wrapping_add(dx), oy.wrapping_add(dy))))
    }
}

/// Rectangular agent clearance anchored at the agent's top-left cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AgentFootprint {
    pub width: u16,
    pub height: u16,
}

impl Default for AgentFootprint {
    fn default() -> Self {
        Self::UNIT
    }
}

impl AgentFootprint {
    pub const UNIT: Self = Self { width: 1, height: 1 };

    pub fn new(width: u16, height: u16) -> Result<Self, NavError> {
        if width == 0 || height == 0 {
            return Err(NavError::InvalidAgentFootprint { width, height });
        }
        Ok(Self { width, height })
    }

    pub fn square(size: u16) -> Result<Self, NavError> {
        Self::new(size, size)
    }

    pub const fn at(self, anchor: Cell) -> Footprint {
        Footprint { origin: anchor, width: self.width, height: self.height }
    }
}

/// Distance criterion used to determine whether an agent anchor has reached a [`GoalRegion`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ReachMetric {
    /// Agent anchor must equal `goal.footprint.origin` exactly.
    Exact,
    /// Agent anchor must lie anywhere inside `goal.footprint`.
    InsideFootprint,
    /// Axis-aligned distance between agent footprint and target footprint satisfies `dx^2 + dy^2 <= radius^2`.
    Euclidean { radius: u32 },
    /// Axis-aligned distance between agent footprint and target footprint satisfies `dx + dy <= radius`.
    Manhattan { radius: u32 },
    /// Axis-aligned distance between agent footprint and target footprint satisfies `max(dx, dy) <= radius`.
    Chebyshev { radius: u32 },
}

/// Target footprint and arrival metric.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct GoalRegion {
    pub footprint: Footprint,
    pub reach: ReachMetric,
}

impl GoalRegion {
    /// Exact single-cell destination.
    pub const fn cell(cell: Cell) -> Self {
        Self { footprint: Footprint::single(cell), reach: ReachMetric::Exact }
    }

    /// Multi-cell target zone (arrived when anchor enters any cell of `footprint`).
    pub const fn zone(footprint: Footprint) -> Self {
        Self { footprint, reach: ReachMetric::InsideFootprint }
    }

    /// Arrived when Euclidean distance between agent footprint and `footprint` is `<= radius`.
    pub const fn euclidean(footprint: Footprint, radius: u32) -> Self {
        Self { footprint, reach: ReachMetric::Euclidean { radius } }
    }

    /// Arrived when Manhattan distance between agent footprint and `footprint` is `<= radius`.
    pub const fn manhattan(footprint: Footprint, radius: u32) -> Self {
        Self { footprint, reach: ReachMetric::Manhattan { radius } }
    }

    /// Arrived when Chebyshev distance between agent footprint and `footprint` is `<= radius`.
    pub const fn chebyshev(footprint: Footprint, radius: u32) -> Self {
        Self { footprint, reach: ReachMetric::Chebyshev { radius } }
    }

    /// Exact axis-aligned gap `(dx, dy)` between `agent.at(anchor)` and `self.footprint`.
    pub fn axis_gap(&self, anchor: Cell, agent: AgentFootprint) -> (u64, u64) {
        let ax0 = i64::from(anchor.x);
        let ay0 = i64::from(anchor.y);
        let ax1 = ax0 + i64::from(agent.width.saturating_sub(1));
        let ay1 = ay0 + i64::from(agent.height.saturating_sub(1));

        let gx0 = i64::from(self.footprint.origin.x);
        let gy0 = i64::from(self.footprint.origin.y);
        let gx1 = gx0 + i64::from(self.footprint.width.saturating_sub(1));
        let gy1 = gy0 + i64::from(self.footprint.height.saturating_sub(1));

        let dx = if ax1 < gx0 {
            (gx0 - ax1) as u64
        } else if gx1 < ax0 {
            (ax0 - gx1) as u64
        } else {
            0
        };
        let dy = if ay1 < gy0 {
            (gy0 - ay1) as u64
        } else if gy1 < ay0 {
            (ay0 - gy1) as u64
        } else {
            0
        };
        (dx, dy)
    }

    /// Whether an agent anchored at `anchor` satisfies this goal region.
    pub fn satisfied_by(&self, anchor: Cell, agent: AgentFootprint) -> bool {
        match self.reach {
            ReachMetric::Exact => anchor == self.footprint.origin,
            ReachMetric::InsideFootprint => self.footprint.contains(anchor),
            ReachMetric::Euclidean { radius } => {
                let (dx, dy) = self.axis_gap(anchor, agent);
                let limit = u64::from(radius).saturating_mul(u64::from(radius));
                let dx2 = dx.saturating_mul(dx);
                let dy2 = dy.saturating_mul(dy);
                dx2 <= limit && dy2 <= limit - dx2
            }
            ReachMetric::Manhattan { radius } => {
                let (dx, dy) = self.axis_gap(anchor, agent);
                dx.saturating_add(dy) <= u64::from(radius)
            }
            ReachMetric::Chebyshev { radius } => {
                let (dx, dy) = self.axis_gap(anchor, agent);
                dx.max(dy) <= u64::from(radius)
            }
        }
    }
}

/// Policy when an agent's starting footprint is currently blocked.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum StartPolicy {
    /// Reject blocked starts with [`PathFailure::StartBlocked`].
    #[default]
    RequirePassable,
    /// Permit stepping out of a blocked starting footprint onto an adjacent passable anchor
    /// (without cutting corners), or returning [`PathOutcome::AlreadyAtGoal`] if already arrived.
    AllowBlockedStart,
}

/// Monotonic grid content revision incremented whenever effective passability or cost changes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct NavRevision(pub u64);

/// Combined world generation and grid revision stamp for stale-plan rejection.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct NavEpoch {
    pub world_generation: u64,
    pub grid_revision: NavRevision,
}

/// Dynamic obstacle or cost mutation operation applied to a footprint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ObstacleOp {
    /// Increment the reference-counted dynamic blocker counter on each cell.
    AddBlocker,
    /// Decrement the reference-counted dynamic blocker counter on each cell (saturating at 0).
    RemoveBlocker,
    /// Set or clear an explicit dynamic cost override (`None` restores base terrain cost).
    SetCostOverride(Option<CellCost>),
    /// Add a non-negative dynamic traversal cost penalty on top of base/override passable cost.
    AddCostPenalty(u32),
    /// Subtract a previously added dynamic cost penalty (saturating at 0).
    RemoveCostPenalty(u32),
}

/// One atomic obstacle/cost change over a rectangular footprint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ObstacleDelta {
    pub footprint: Footprint,
    pub op: ObstacleOp,
}

/// Summary of an applied delta batch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeltaReceipt {
    pub epoch_before: NavEpoch,
    pub epoch_after: NavEpoch,
    pub changed_cells: usize,
    pub dirty_bounds: Option<Footprint>,
}

/// Input validation or configuration error. Never indicates an ordinary unreachable route.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NavError {
    InvalidGridSize { width: u32, height: u32 },
    CostSliceLengthMismatch { expected: usize, actual: usize },
    CostOutOfRange { cost: u32 },
    CellOutOfBounds { cell: Cell, size: GridSize },
    FootprintOutOfBounds { footprint: Footprint, size: GridSize },
    InvalidFootprint { width: u16, height: u16 },
    InvalidAgentFootprint { width: u16, height: u16 },
    EmptyGoals,
    ZeroExpansionBudget,
    StaleWorldGeneration { expected: u64, found: u64 },
    InvalidAvoidanceConfig(&'static str),
    Spatial(SpatialError),
}

impl From<SpatialError> for NavError {
    fn from(err: SpatialError) -> Self {
        Self::Spatial(err)
    }
}

impl fmt::Display for NavError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidGridSize { width, height } => {
                write!(f, "invalid navigation grid size {width}x{height} (max cells {MAX_NAV_CELLS})")
            }
            Self::CostSliceLengthMismatch { expected, actual } => {
                write!(f, "cost slice length {actual} does not match grid cell count {expected}")
            }
            Self::CostOutOfRange { cost } => {
                write!(f, "cell cost {cost} is outside valid range 0..={MAX_CELL_COST}")
            }
            Self::CellOutOfBounds { cell, size } => {
                write!(f, "cell ({}, {}) is outside {}x{} grid", cell.x, cell.y, size.width, size.height)
            }
            Self::FootprintOutOfBounds { footprint, size } => write!(
                f,
                "footprint ({}, {}) {}x{} is outside {}x{} grid",
                footprint.origin.x, footprint.origin.y, footprint.width, footprint.height, size.width, size.height
            ),
            Self::InvalidFootprint { width, height } => {
                write!(f, "footprint dimensions {width}x{height} must be positive")
            }
            Self::InvalidAgentFootprint { width, height } => {
                write!(f, "agent footprint dimensions {width}x{height} must be positive")
            }
            Self::EmptyGoals => f.write_str("navigation request requires at least one goal region"),
            Self::ZeroExpansionBudget => f.write_str("max_expansions must be positive when specified"),
            Self::StaleWorldGeneration { expected, found } => {
                write!(f, "stale world generation {found}; expected {expected}")
            }
            Self::InvalidAvoidanceConfig(msg) => write!(f, "invalid avoidance configuration: {msg}"),
            Self::Spatial(err) => write!(f, "spatial backend error: {err}"),
        }
    }
}

impl std::error::Error for NavError {}

/// Explicit reason why a valid navigation query produced no path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PathFailure {
    /// Start footprint is blocked under [`StartPolicy::RequirePassable`].
    StartBlocked,
    /// No valid passable anchor inside the grid satisfies any goal region.
    GoalBlocked,
    /// Start and goal regions are both passable but lie in disconnected components.
    Disconnected,
    /// Search reached `max_expansions` before discovering a route.
    BudgetExceeded { expanded: u32 },
}

/// A validated shortest path excluding the start cell and ending at an arrived anchor.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct NavPath {
    pub epoch: NavEpoch,
    pub topology: Topology,
    pub agent_footprint: AgentFootprint,
    pub steps: Vec<Cell>,
    pub total_cost: u64,
}

/// Outcome of a single-agent pathfinding query.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PathOutcome {
    /// Start already satisfies one of the requested goal regions.
    AlreadyAtGoal { epoch: NavEpoch },
    /// Shortest valid route found.
    Found(NavPath),
    /// Valid query with no route under the current grid and constraints.
    Unreachable { reason: PathFailure, epoch: NavEpoch },
}

/// Input parameters for a single-agent pathfinding query.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PathRequest {
    pub start: Cell,
    pub goals: Vec<GoalRegion>,
    pub topology: Topology,
    pub agent_footprint: AgentFootprint,
    pub tie_break: TieBreak,
    pub start_policy: StartPolicy,
    pub max_expansions: Option<u32>,
}

impl PathRequest {
    pub fn single(start: Cell, goal: GoalRegion) -> Self {
        Self {
            start,
            goals: vec![goal],
            topology: Topology::FourWay,
            agent_footprint: AgentFootprint::UNIT,
            tie_break: TieBreak::RowMajor,
            start_policy: StartPolicy::RequirePassable,
            max_expansions: None,
        }
    }

    pub fn multi(start: Cell, goals: Vec<GoalRegion>) -> Self {
        Self {
            start,
            goals,
            topology: Topology::FourWay,
            agent_footprint: AgentFootprint::UNIT,
            tie_break: TieBreak::RowMajor,
            start_policy: StartPolicy::RequirePassable,
            max_expansions: None,
        }
    }

    pub fn with_topology(mut self, topology: Topology) -> Self {
        self.topology = topology;
        self
    }

    pub fn with_agent(mut self, agent_footprint: AgentFootprint) -> Self {
        self.agent_footprint = agent_footprint;
        self
    }

    pub fn with_tie_break(mut self, tie_break: TieBreak) -> Self {
        self.tie_break = tie_break;
        self
    }

    pub fn with_start_policy(mut self, start_policy: StartPolicy) -> Self {
        self.start_policy = start_policy;
        self
    }

    pub fn with_max_expansions(mut self, max_expansions: Option<u32>) -> Self {
        self.max_expansions = max_expansions;
        self
    }
}

/// Policy governing when an existing [`NavPath`] must be invalidated and replanned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InvalidationPolicy {
    /// Replan whenever `grid.revision()` differs from `path.epoch.grid_revision`.
    AnyGridChange,
    /// Replan if any of the next `lookahead` remaining path steps became blocked or more
    /// expensive (0 means inspect the entire remaining path).
    PathAffected { lookahead: usize },
    /// Replan only if any of the next `lookahead` remaining steps became impassable
    /// (0 means inspect the entire remaining path).
    BlockedOnly { lookahead: usize },
}

/// Explicit cause triggering path invalidation or replanning.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReplanReason {
    WorldGenerationMismatch { expected: u64, found: u64 },
    NoPath,
    GoalChanged,
    OffPath { current: Cell, expected: Option<Cell> },
    GridRevisionChanged { plan_revision: NavRevision, grid_revision: NavRevision },
    StepBlocked { at: Cell },
    CostIncreased { at: Cell },
    StuckWaitExceeded { waited: u32 },
}

/// Result of checking a cached path against the current grid and agent state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanStatus {
    Valid,
    Arrived,
    NeedsReplan(ReplanReason),
}

/// Specification for constructing a shared-destination or multi-goal [`crate::FlowField`].
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FlowSpec {
    pub goals: Vec<GoalRegion>,
    pub topology: Topology,
    pub agent_footprint: AgentFootprint,
    pub tie_break: TieBreak,
}

impl FlowSpec {
    pub fn single(goal: GoalRegion) -> Self {
        Self {
            goals: vec![goal],
            topology: Topology::FourWay,
            agent_footprint: AgentFootprint::UNIT,
            tie_break: TieBreak::RowMajor,
        }
    }

    pub fn multi(goals: Vec<GoalRegion>) -> Self {
        Self {
            goals,
            topology: Topology::FourWay,
            agent_footprint: AgentFootprint::UNIT,
            tie_break: TieBreak::RowMajor,
        }
    }

    pub fn with_topology(mut self, topology: Topology) -> Self {
        self.topology = topology;
        self
    }

    pub fn with_agent(mut self, agent_footprint: AgentFootprint) -> Self {
        self.agent_footprint = agent_footprint;
        self
    }

    pub fn with_tie_break(mut self, tie_break: TieBreak) -> Self {
        self.tie_break = tie_break;
        self
    }
}

/// Flow-field guidance sampled at a single cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlowSample {
    AtGoal,
    Move { next: Cell, remaining_cost: u64 },
    Unreachable,
}

/// Freshness state of a [`crate::FlowField`] relative to a [`crate::NavGrid`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlowStatus {
    Fresh,
    StaleRevision { field_revision: NavRevision, grid_revision: NavRevision },
    StaleGeneration { field_generation: u64, grid_generation: u64 },
}

/// Configuration for integer-coordinate spatial crowd avoidance backed by [`simivo_spatial::PointGrid`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AvoidanceConfig {
    pub bounds_min: Point,
    pub bounds_max: Point,
    pub cell_size: u32,
    pub neighbor_radius: u32,
    pub max_neighbors: u16,
    /// Fixed-point separation gain scaled by 100 (`100` = 1.0x).
    pub separation_weight: u32,
    /// Deterministic salt (such as `tick ^ seed`) for breaking exact coincident positions.
    pub coincident_salt: u64,
}

/// Snapshot input for one agent participating in spatial local crowd avoidance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AvoidanceAgent {
    pub id: u64,
    pub pos: Point,
    pub desired_velocity: Point,
    pub radius: u32,
    pub max_speed: u32,
    pub priority: u8,
}

/// Deterministic local avoidance output for one agent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AvoidanceResult {
    pub id: u64,
    pub velocity: Point,
    pub next_pos: Point,
    pub neighbors_considered: u16,
    pub crowded: bool,
}

/// Configuration for discrete grid step conflict, choke-passing, and occupied-goal resolution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GridCrowdConfig {
    pub topology: Topology,
    pub tie_break: TieBreak,
    /// Wait ticks before sidestepping or settling near an occupied target.
    pub max_wait_ticks: u16,
    /// Search radius around an occupied exact goal for a nearby open settle cell.
    pub occupied_goal_search_radius: u16,
    /// Deterministic per-tick salt combined with agent IDs for equal-priority ties.
    pub step_salt: u64,
}

impl Default for GridCrowdConfig {
    fn default() -> Self {
        Self {
            topology: Topology::FourWay,
            tie_break: TieBreak::RowMajor,
            max_wait_ticks: 3,
            occupied_goal_search_radius: 2,
            step_salt: 0,
        }
    }
}

/// Snapshot input for one discrete grid agent during crowd step resolution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GridStepAgent {
    pub id: u64,
    pub pos: Cell,
    pub prev_pos: Option<Cell>,
    pub desired_next: Option<Cell>,
    pub goal: Option<Cell>,
    pub wait_ticks: u16,
    pub priority: u8,
    pub can_move: bool,
}

/// Resolved discrete grid movement action for one agent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GridStepAction {
    /// Step into this reserved unoccupied cell.
    Step(Cell),
    /// Swap cells atomically with a consenting opposing neighbor in a corridor.
    Swap { to: Cell, with_agent: u64 },
    /// Hold position this tick while dynamic traffic clears.
    Wait,
    /// Exact goal is occupied by a settled blocker; settle at or retarget to this nearby cell.
    SettleNearby(Cell),
    /// Route is persistently blocked; caller should replan.
    Replan,
}

/// Crowd resolution output aligned with the caller's input agent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GridStepDecision {
    pub id: u64,
    pub action: GridStepAction,
}

/// One member requesting a distinct reachable slot in a group target assignment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GroupAgentOrigin {
    pub id: u64,
    pub origin: Cell,
}

/// Assigned distinct destination slot for one group member.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GroupSlotAssignment {
    pub id: u64,
    pub slot: Cell,
    pub reachable: bool,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn goal_region_axis_gap_and_reach_metrics_match_exact_geometry() {
        let building = Footprint::square(Cell::new(4, 4), 3).unwrap();
        let goal = GoalRegion::euclidean(building, 2);
        assert!(goal.satisfied_by(Cell::new(8, 6), AgentFootprint::UNIT));
        assert!(!goal.satisfied_by(Cell::new(8, 8), AgentFootprint::UNIT));
        assert!(GoalRegion::euclidean(building, 3).satisfied_by(Cell::new(8, 8), AgentFootprint::UNIT));

        let big_agent = AgentFootprint::square(2).unwrap();
        // Agent occupies [2..=3, 4..=5], touching building [4..=6, 4..=6] with dx = 1, dy = 0.
        assert_eq!(goal.axis_gap(Cell::new(2, 4), big_agent), (1, 0));
        assert!(GoalRegion::manhattan(building, 1).satisfied_by(Cell::new(2, 4), big_agent));
        assert!(!GoalRegion::exact_matches_origin_only(building, Cell::new(5, 5)));
    }

    impl GoalRegion {
        fn exact_matches_origin_only(fp: Footprint, anchor: Cell) -> bool {
            let exact = GoalRegion { footprint: fp, reach: ReachMetric::Exact };
            exact.satisfied_by(anchor, AgentFootprint::UNIT)
        }
    }

    #[test]
    fn grid_size_and_cost_validation_rejects_invalid_inputs() {
        assert!(GridSize::new(0, 10).is_err());
        assert!(GridSize::new(10, 0).is_err());
        assert!(GridSize::new(MAX_NAV_CELLS, 2).is_err());
        let size = GridSize::new(64, 40).unwrap();
        assert_eq!(size.cell_count(), 2560);
        assert_eq!(size.index_of(Cell::new(0, 0)), Some(0));
        assert_eq!(size.index_of(Cell::new(63, 39)), Some(2559));
        assert_eq!(size.index_of(Cell::new(64, 0)), None);
        assert_eq!(size.cell_of(2559), Some(Cell::new(63, 39)));
        assert!(CellCost::new(0).unwrap().is_blocked());
        assert!(CellCost::passable(0).is_err());
        assert!(CellCost::new(MAX_CELL_COST + 1).is_err());
    }
}
