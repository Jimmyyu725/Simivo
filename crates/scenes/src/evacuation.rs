//! Non-combat disaster evacuation and rescue scenario exercising
//! `simivo-navigation`, `simivo-physics`, and `simivo-ai` together.
//!
//! All evacuation rules, map geometry, collision layer constants, and actor
//! state machines live exclusively in this scenario module.

use serde::{Deserialize, Serialize};
use simivo_ai::bt::{AbortReason, BehaviorTree, BtBuilder, BtHandler, BtState, BtStatus};
use simivo_ai::decision::{ClockAction, DecisionClock, ScoredOption, select_with_hysteresis};
use simivo_ai::events::{EventBus, EventCursor};
use simivo_ai::fsm::{StateHandler, StateMachine, StuckMonitor, Transition};
use simivo_ai::memory::{Blackboard, MemoryFact, MemoryStore};
use simivo_ai::perception::{PerceptionSnapshot, SenseChannel, Stimulus};
use simivo_ai::{AgentId, Coord2, Epoch, Hasher64, SimTick, SubjectId};
use simivo_core::Tick;
use simivo_navigation::{
    AgentFootprint, AvoidanceAgent, AvoidanceConfig, AvoidanceResult, Cell, CellCost, FlowFieldCache, FlowSample,
    FlowSpec, Footprint, GoalRegion, GridSize, GroupAgentOrigin, InvalidationPolicy, LocalAvoidance, NavGrid, NavPath,
    NavRevision, ObstacleDelta, ObstacleOp, PathOutcome, PathRequest, PathScratch, PlanStatus, Point, StartPolicy,
    TieBreak, Topology, assign_group_slots, find_path, replan_if_needed,
};
use simivo_physics::{
    Aabb, Collider, ColliderHandle, ColliderId, ColliderKind, CollisionFilter, CollisionWorld, InitialOverlapPolicy,
    LayerMask, OverlapHit, Pose2, QueryFilter, Ray, Shape, SlideConfig, Vec2, slide_move,
};
use simivo_save::SaveError;

/// World width and height in world units (`128 * 16 = 2048`).
pub const WORLD_EXTENT: f64 = 2048.0;
/// Navigation and field grid width/height in cells.
pub const GRID_DIM: u32 = 128;
/// Number of cells in the `128 x 128` navigation and field grid.
pub const GRID_CELLS: usize = (GRID_DIM as usize) * (GRID_DIM as usize);
/// World units spanned by one navigation cell.
pub const CELL_SCALE: u32 = 16;
const CELL_SCALE_F: f64 = 16.0;

// Local collision layer definitions (never placed in generic `simivo-physics`).
/// Static perimeter and interior structural walls.
pub const LAYER_WALL: LayerMask = LayerMask::from_bits(1 << 0);
/// Dynamic collapsing debris barricades.
pub const LAYER_DEBRIS: LayerMask = LayerMask::from_bits(1 << 1);
/// Dynamic smoke and heat hazard sensor volumes.
pub const LAYER_HAZARD: LayerMask = LayerMask::from_bits(1 << 2);
/// Safe-haven perimeter exit sensor volumes.
pub const LAYER_EXIT: LayerMask = LayerMask::from_bits(1 << 3);
/// Active sheltering civilian distress sensors.
pub const LAYER_CIVILIAN: LayerMask = LayerMask::from_bits(1 << 4);
/// Active rescuer sensors for civilian perception and escorting.
pub const LAYER_RESCUER: LayerMask = LayerMask::from_bits(1 << 5);

const SOLID_OBSTACLES: LayerMask = LAYER_WALL.union(LAYER_DEBRIS);
const ACTOR_LAYERS: LayerMask = LAYER_CIVILIAN.union(LAYER_RESCUER);
const EXIT_AND_HAZARD: LayerMask = LAYER_EXIT.union(LAYER_HAZARD);
const RESCUER_AND_EXIT: LayerMask = LAYER_RESCUER.union(LAYER_EXIT);

// Live `128 x 128` field grid bit masks.
/// Bit 0: static structural wall cell.
pub const FIELD_WALL: u8 = 0x01;
/// Bit 1: active dynamic debris barricade cell.
pub const FIELD_DEBRIS: u8 = 0x02;
/// Bit 2: active smoke or heat hazard cell.
pub const FIELD_HAZARD: u8 = 0x04;
/// Bit 3: safe-haven exit zone cell.
pub const FIELD_EXIT: u8 = 0x08;

// Collider `user_data` tag prefixes.
const TAG_SHIFT: u32 = 56;
const TAG_MASK: u64 = (1_u64 << TAG_SHIFT) - 1;
const TAG_WALL: u64 = 1;
const TAG_DEBRIS: u64 = 2;
const TAG_HAZARD: u64 = 3;
const TAG_EXIT: u64 = 4;
const TAG_CIVILIAN: u64 = 5;
const TAG_RESCUER: u64 = 6;

const CIVILIAN_RADIUS: f64 = 4.5;
const RESCUER_RADIUS: f64 = 5.5;
const CIVILIAN_SENSE_RADIUS: f64 = 128.0;
const RESCUER_SENSE_RADIUS: f64 = 160.0;
const ESCORT_ARRIVE_DIST_SQ: f64 = 64.0 * 64.0;
const RESCUER_SPEED: f64 = 4.0;
const DEBRIS_CLEAR_TICKS: u32 = 20;
const CIVILIAN_CADENCE: u64 = 6;
const RESCUER_CADENCE: u64 = 4;
const STALL_LIMIT_TICKS: u64 = 24;
const DISTRESS_TTL_TICKS: u64 = 60;
const MEMORY_TTL_TICKS: u64 = 80;
const HAZARD_PULSE_INTERVAL: u64 = 40;
const BASELINE_HAZARD_PENALTY: u32 = 18;
const AFTERSHOCK_HAZARD_PENALTY: u32 = 45;
const MIN_WORLD_COORD: f64 = 8.0;
const MAX_WORLD_COORD: f64 = WORLD_EXTENT - 8.0;
const ACTOR_PUSH_MARGIN: f64 = 6.5;

const REASON_REACHED_EXIT: u16 = 1;
const REASON_TRAPPED_OR_HAZARD: u16 = 2;
const REASON_HAZARD_OR_STALL: u16 = 3;
const REASON_ESCORT_JOINED: u16 = 4;
const REASON_ROUTE_CLEAR: u16 = 5;
const REASON_RESCUED: u16 = 6;
const REASON_CORRIDOR_REOPENED: u16 = 7;
const REASON_ESCORT_COMPLETE: u16 = 8;

const SLIDE_CONFIG: SlideConfig = SlideConfig { max_iterations: 4, skin_width: 1e-3, min_step_epsilon: 1e-6 };
const MAX_RESTORE_EPOCH: u64 = 10_000;

/// Four safe-haven perimeter exit zones (North, South, West, East gates).
const EXIT_SPECS: [(i32, i32, u16, u16); 4] = [
    (58, 0, 12, 4),   // North gate
    (58, 124, 12, 4), // South gate
    (0, 58, 4, 12),   // West gate
    (124, 58, 4, 12), // East gate
];

/// Non-overlapping static perimeter, inner concourse, wing divider, atrium pillar,
/// and refuge chamber structural wall rectangles `(origin_x, origin_y, width, height)`.
const STATIC_WALL_SPECS: [(i32, i32, u16, u16); 46] = [
    // Outer perimeter walls leaving 12-cell gates on all 4 sides.
    (0, 0, 58, 2),
    (70, 0, 58, 2),
    (0, 126, 58, 2),
    (70, 126, 58, 2),
    (0, 2, 2, 56),
    (0, 70, 2, 56),
    (126, 2, 2, 56),
    (126, 70, 2, 56),
    // Inner concourse ring: top wall (doorways at 44..50, 58..70, 78..84).
    (38, 38, 6, 2),
    (50, 38, 8, 2),
    (70, 38, 8, 2),
    (84, 38, 6, 2),
    // Inner concourse ring: bottom wall.
    (38, 88, 6, 2),
    (50, 88, 8, 2),
    (70, 88, 8, 2),
    (84, 88, 6, 2),
    // Inner concourse ring: left wall (doorways at 44..50, 58..70, 78..84).
    (38, 40, 2, 4),
    (38, 50, 2, 8),
    (38, 70, 2, 8),
    (38, 84, 2, 4),
    // Inner concourse ring: right wall.
    (88, 40, 2, 4),
    (88, 50, 2, 8),
    (88, 70, 2, 8),
    (88, 84, 2, 4),
    // Outer wing partition walls.
    (20, 14, 2, 24),
    (20, 90, 2, 24),
    (106, 14, 2, 24),
    (106, 90, 2, 24),
    (22, 20, 26, 2),
    (80, 20, 26, 2),
    (22, 106, 26, 2),
    (80, 106, 26, 2),
    // Central concourse atrium pillars.
    (52, 52, 4, 4),
    (72, 52, 4, 4),
    (52, 72, 4, 4),
    (72, 72, 4, 4),
    // North-West refuge chamber (single south doorway at 10..14, 52..54).
    (6, 40, 12, 2),
    (6, 42, 2, 12),
    (16, 42, 2, 12),
    (8, 52, 2, 2),
    (14, 52, 2, 2),
    // South-East refuge chamber (single north doorway at 114..118, 74..76).
    (110, 86, 12, 2),
    (110, 74, 2, 12),
    (120, 74, 2, 12),
    (112, 74, 2, 2),
    (118, 74, 2, 2),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct BarricadeSpec {
    origin: Cell,
    width: u16,
    height: u16,
    aftershock_only: bool,
    seals_refuge: bool,
}

/// Ten dynamic debris barricades: 4 initial + 6 aftershock-triggered collapses.
const BARRICADE_SPECS: [BarricadeSpec; 10] = [
    // Initial barricades.
    BarricadeSpec { origin: Cell::new(58, 38), width: 12, height: 2, aftershock_only: false, seals_refuge: false },
    BarricadeSpec { origin: Cell::new(88, 58), width: 2, height: 12, aftershock_only: false, seals_refuge: false },
    BarricadeSpec { origin: Cell::new(10, 52), width: 4, height: 2, aftershock_only: false, seals_refuge: true },
    BarricadeSpec { origin: Cell::new(114, 74), width: 4, height: 2, aftershock_only: false, seals_refuge: true },
    // Aftershock-triggered barricades.
    BarricadeSpec { origin: Cell::new(58, 88), width: 12, height: 2, aftershock_only: true, seals_refuge: false },
    BarricadeSpec { origin: Cell::new(38, 58), width: 2, height: 12, aftershock_only: true, seals_refuge: false },
    BarricadeSpec { origin: Cell::new(44, 38), width: 6, height: 2, aftershock_only: true, seals_refuge: false },
    BarricadeSpec { origin: Cell::new(78, 88), width: 6, height: 2, aftershock_only: true, seals_refuge: false },
    BarricadeSpec { origin: Cell::new(78, 38), width: 6, height: 2, aftershock_only: true, seals_refuge: false },
    BarricadeSpec { origin: Cell::new(44, 88), width: 6, height: 2, aftershock_only: true, seals_refuge: false },
];

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct HazardSpec {
    center: Cell,
    base_radius_cells: u16,
    aftershock_radius_cells: u16,
    aftershock_only: bool,
}

/// Six dynamic smoke/heat hazard zones: 2 baseline + 4 aftershock plumes.
const HAZARD_SPECS: [HazardSpec; 6] = [
    HazardSpec { center: Cell::new(64, 28), base_radius_cells: 4, aftershock_radius_cells: 6, aftershock_only: false },
    HazardSpec { center: Cell::new(64, 100), base_radius_cells: 4, aftershock_radius_cells: 6, aftershock_only: false },
    HazardSpec { center: Cell::new(28, 64), base_radius_cells: 0, aftershock_radius_cells: 5, aftershock_only: true },
    HazardSpec { center: Cell::new(100, 64), base_radius_cells: 0, aftershock_radius_cells: 5, aftershock_only: true },
    HazardSpec { center: Cell::new(64, 64), base_radius_cells: 0, aftershock_radius_cells: 7, aftershock_only: true },
    HazardSpec { center: Cell::new(48, 64), base_radius_cells: 0, aftershock_radius_cells: 5, aftershock_only: true },
];

/// Strategic staging anchors for rescuers outside barricades and central corridors.
const RESCUER_ANCHORS: [Cell; 8] = [
    Cell::new(12, 56),  // Outside NW refuge barricade
    Cell::new(116, 72), // Outside SE refuge barricade
    Cell::new(64, 42),  // South of North main barricade
    Cell::new(85, 64),  // West of East main barricade
    Cell::new(64, 64),  // Central concourse hub
    Cell::new(43, 64),  // West inner concourse
    Cell::new(64, 84),  // South inner concourse
    Cell::new(30, 64),  // West outer avenue
];

/// Deterministic patrol circuit for idle rescuers across concourse corridors.
const PATROL_WAYPOINTS: [Cell; 8] = [
    Cell::new(64, 44),
    Cell::new(84, 64),
    Cell::new(64, 84),
    Cell::new(44, 64),
    Cell::new(14, 58),
    Cell::new(64, 24),
    Cell::new(114, 70),
    Cell::new(64, 104),
];

/// Civilian behavioral state driven by [`simivo_ai::fsm::StateMachine`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum CivilianState {
    CalmEvacuating,
    Detouring,
    Sheltering,
    Escorted,
    Evacuated,
}

impl CivilianState {
    /// Health-bar encoding exposed through `Actor::hp` in `simivo-scenes`.
    pub const fn hp_encoding(self) -> u8 {
        match self {
            Self::CalmEvacuating => 100,
            Self::Escorted => 75,
            Self::Detouring => 50,
            Self::Sheltering => 25,
            Self::Evacuated => 0,
        }
    }

    const fn code(self) -> u8 {
        match self {
            Self::CalmEvacuating => 0,
            Self::Detouring => 1,
            Self::Sheltering => 2,
            Self::Escorted => 3,
            Self::Evacuated => 4,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
enum EvacuationStimulus {
    ExitZone { exit_id: u8 },
    SmokeHazard { hazard_id: u8, severe: bool },
    RescuerNearby { line_of_sight: bool },
    DistressSignal { in_hazard: bool, trapped: bool },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct DistressEvent {
    civilian_id: u32,
    cell: Cell,
    in_hazard: bool,
    trapped: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(clippy::enum_variant_names)]
enum RescuerCond {
    HasPlayerOrder,
    HasDebrisTarget,
    HasDistressOrCivilianTarget,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RescuerAction {
    FollowPlayerOrder,
    ClearDebris,
    RespondToDistress,
    PatrolCorridors,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Barricade {
    spec: BarricadeSpec,
    footprint: Footprint,
    handle: Option<ColliderHandle>,
    work_remaining: u32,
    cleared: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct HazardZone {
    spec: HazardSpec,
    handle: Option<ColliderHandle>,
    radius_world: f64,
    applied_nav: Option<(Footprint, u32)>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct CivilianData {
    pos: Vec2,
    last_flow_rev: NavRevision,
    fsm_last_tick: Option<SimTick>,
    in_hazard: bool,
    trapped: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Civilian {
    data: CivilianData,
    fsm: StateMachine<CivilianState>,
    clock: DecisionClock,
    stuck: StuckMonitor,
    distress_collider: Option<ColliderHandle>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct RescuerData {
    pos: Vec2,
    path: Option<NavPath>,
    path_cursor: usize,
    wait_ticks: u32,
    player_order: Option<Cell>,
    target_barricade: Option<usize>,
    target_distress: Option<Cell>,
    escort_exit: Option<Cell>,
    patrol_index: usize,
    order_urgent: bool,
    clearing_barricade: Option<usize>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Rescuer {
    data: RescuerData,
    bt_state: BtState,
    clock: DecisionClock,
    event_cursor: EventCursor,
    memory: MemoryStore<Coord2, EvacuationStimulus>,
    collider: ColliderHandle,
}

struct CivilianFsmCtx {
    in_exit_zone: bool,
    trapped: bool,
    in_hazard: bool,
    severe_hazard: bool,
    stalled: bool,
    near_rescuer: bool,
    has_rescuer_los: bool,
}

#[derive(Default)]
struct CivilianFsmOut {
    emit_distress: bool,
    newly_evacuated: bool,
}

struct CivilianFsmHandler;

impl StateHandler<CivilianState, CivilianFsmCtx, CivilianFsmOut> for CivilianFsmHandler {
    fn can_transition(&self, from: CivilianState, to: CivilianState) -> bool {
        from != CivilianState::Evacuated && from != to
    }

    fn interrupt(
        &mut self,
        state: CivilianState,
        ctx: &CivilianFsmCtx,
        _tick: SimTick,
        _dwell: u64,
    ) -> Option<Transition<CivilianState>> {
        if state == CivilianState::Evacuated {
            return None;
        }
        if ctx.in_exit_zone {
            return Some(Transition::new(CivilianState::Evacuated, REASON_REACHED_EXIT));
        }
        if state != CivilianState::Sheltering && (ctx.trapped || ctx.severe_hazard || (ctx.in_hazard && ctx.stalled)) {
            return Some(Transition::new(CivilianState::Sheltering, REASON_TRAPPED_OR_HAZARD));
        }
        None
    }

    fn on_enter(
        &mut self,
        state: CivilianState,
        _prev: Option<CivilianState>,
        _ctx: &mut CivilianFsmCtx,
        _tick: SimTick,
        out: &mut CivilianFsmOut,
    ) {
        match state {
            CivilianState::Sheltering => out.emit_distress = true,
            CivilianState::Evacuated => out.newly_evacuated = true,
            CivilianState::CalmEvacuating | CivilianState::Detouring | CivilianState::Escorted => {}
        }
    }

    fn on_step(
        &mut self,
        state: CivilianState,
        ctx: &mut CivilianFsmCtx,
        _tick: SimTick,
        dwell: u64,
        out: &mut CivilianFsmOut,
    ) -> Option<Transition<CivilianState>> {
        match state {
            CivilianState::Evacuated => None,
            CivilianState::CalmEvacuating => {
                if ctx.near_rescuer && ctx.has_rescuer_los && ctx.in_hazard {
                    Some(Transition::new(CivilianState::Escorted, REASON_ESCORT_JOINED))
                } else if ctx.in_hazard || ctx.stalled {
                    Some(Transition::new(CivilianState::Detouring, REASON_HAZARD_OR_STALL))
                } else {
                    None
                }
            }
            CivilianState::Detouring => {
                if dwell >= 1 && ctx.near_rescuer && ctx.has_rescuer_los {
                    Some(Transition::new(CivilianState::Escorted, REASON_ESCORT_JOINED))
                } else if !ctx.in_hazard && !ctx.stalled && dwell >= 12 {
                    Some(Transition::new(CivilianState::CalmEvacuating, REASON_ROUTE_CLEAR))
                } else {
                    None
                }
            }
            CivilianState::Sheltering => {
                if dwell.is_multiple_of(12) {
                    out.emit_distress = true;
                }
                if dwell >= 1 && !ctx.trapped && !ctx.severe_hazard && ctx.near_rescuer && ctx.has_rescuer_los {
                    Some(Transition::new(CivilianState::Escorted, REASON_RESCUED))
                } else if dwell >= 8 && !ctx.trapped && !ctx.in_hazard {
                    Some(Transition::new(CivilianState::CalmEvacuating, REASON_CORRIDOR_REOPENED))
                } else {
                    None
                }
            }
            CivilianState::Escorted => {
                if dwell >= 12 && !ctx.near_rescuer && !ctx.in_hazard {
                    Some(Transition::new(CivilianState::CalmEvacuating, REASON_ESCORT_COMPLETE))
                } else {
                    None
                }
            }
        }
    }
}

struct RescuerBtCtx<'a> {
    rescuer: &'a mut RescuerData,
    nav: &'a NavGrid,
    path_scratch: &'a mut PathScratch,
    barricades: &'a [Barricade],
    exit_centers: &'a [Cell; 4],
}

struct RescuerBtHandler;

enum PathProgress {
    Arrived,
    Following,
    Unreachable,
}

impl RescuerBtHandler {
    fn sync_path(ctx: &mut RescuerBtCtx<'_>, goal: GoalRegion) -> PathProgress {
        let current = world_to_cell(ctx.rescuer.pos);
        if goal.satisfied_by(current, AgentFootprint::UNIT) {
            ctx.rescuer.path = None;
            ctx.rescuer.path_cursor = 0;
            ctx.rescuer.wait_ticks = 0;
            return PathProgress::Arrived;
        }
        if let Some(path) = &ctx.rescuer.path {
            while ctx.rescuer.path_cursor < path.steps.len() && path.steps[ctx.rescuer.path_cursor] == current {
                ctx.rescuer.path_cursor += 1;
            }
        }
        let req = PathRequest::single(current, goal)
            .with_topology(Topology::EightWayNoCornerCut)
            .with_tie_break(TieBreak::RowMajor)
            .with_start_policy(StartPolicy::AllowBlockedStart);
        let result = replan_if_needed(
            ctx.nav,
            current,
            &req,
            ctx.rescuer.path.as_ref(),
            ctx.rescuer.path_cursor,
            ctx.rescuer.wait_ticks,
            Some(12),
            InvalidationPolicy::PathAffected { lookahead: 10 },
            ctx.path_scratch,
        );
        match result {
            Ok((PlanStatus::Arrived, _)) => {
                ctx.rescuer.path = None;
                ctx.rescuer.path_cursor = 0;
                ctx.rescuer.wait_ticks = 0;
                PathProgress::Arrived
            }
            Ok((PlanStatus::Valid, _)) => PathProgress::Following,
            Ok((PlanStatus::NeedsReplan(_), Some(PathOutcome::Found(new_path)))) => {
                ctx.rescuer.path = Some(new_path);
                ctx.rescuer.path_cursor = 0;
                ctx.rescuer.wait_ticks = 0;
                PathProgress::Following
            }
            Ok((PlanStatus::NeedsReplan(_), Some(PathOutcome::AlreadyAtGoal { .. }))) => {
                ctx.rescuer.path = None;
                ctx.rescuer.path_cursor = 0;
                ctx.rescuer.wait_ticks = 0;
                PathProgress::Arrived
            }
            Ok((PlanStatus::NeedsReplan(_), Some(PathOutcome::Unreachable { .. }) | None)) | Err(_) => {
                ctx.rescuer.path = None;
                ctx.rescuer.path_cursor = 0;
                PathProgress::Unreachable
            }
        }
    }
}

impl BtHandler<RescuerCond, RescuerAction, RescuerBtCtx<'_>> for RescuerBtHandler {
    fn eval_condition(&mut self, cond: &RescuerCond, ctx: &RescuerBtCtx<'_>, _tick: SimTick) -> bool {
        match cond {
            RescuerCond::HasPlayerOrder => ctx.rescuer.player_order.is_some(),
            RescuerCond::HasDebrisTarget => {
                ctx.rescuer.target_barricade.is_some_and(|idx| ctx.barricades[idx].handle.is_some())
            }
            RescuerCond::HasDistressOrCivilianTarget => {
                ctx.rescuer.target_distress.is_some() || ctx.rescuer.escort_exit.is_some()
            }
        }
    }

    fn tick_action(&mut self, action: &RescuerAction, ctx: &mut RescuerBtCtx<'_>, _tick: SimTick) -> BtStatus {
        match action {
            RescuerAction::FollowPlayerOrder => {
                ctx.rescuer.clearing_barricade = None;
                let Some(dest) = ctx.rescuer.player_order else {
                    return BtStatus::Failure;
                };
                if ctx.rescuer.pos.distance_squared(cell_center(dest)) <= 36.0 {
                    ctx.rescuer.player_order = None;
                    ctx.rescuer.path = None;
                    ctx.rescuer.path_cursor = 0;
                    return BtStatus::Success;
                }
                let goal = if ctx.nav.can_stand(dest, AgentFootprint::UNIT) {
                    GoalRegion::cell(dest)
                } else {
                    GoalRegion::chebyshev(Footprint::single(dest), 2)
                };
                match Self::sync_path(ctx, goal) {
                    PathProgress::Arrived => {
                        ctx.rescuer.player_order = None;
                        BtStatus::Success
                    }
                    PathProgress::Following => BtStatus::Running,
                    PathProgress::Unreachable => {
                        ctx.rescuer.player_order = None;
                        BtStatus::Failure
                    }
                }
            }
            RescuerAction::ClearDebris => {
                let Some(b_idx) = ctx.rescuer.target_barricade else {
                    ctx.rescuer.clearing_barricade = None;
                    return BtStatus::Failure;
                };
                let barricade = &ctx.barricades[b_idx];
                if barricade.handle.is_none() {
                    ctx.rescuer.target_barricade = None;
                    ctx.rescuer.clearing_barricade = None;
                    return BtStatus::Success;
                }
                let goal = GoalRegion::chebyshev(barricade.footprint, 1);
                let current = world_to_cell(ctx.rescuer.pos);
                if goal.satisfied_by(current, AgentFootprint::UNIT) {
                    ctx.rescuer.path = None;
                    ctx.rescuer.path_cursor = 0;
                    ctx.rescuer.clearing_barricade = Some(b_idx);
                    return BtStatus::Running;
                }
                ctx.rescuer.clearing_barricade = None;
                match Self::sync_path(ctx, goal) {
                    PathProgress::Arrived => {
                        ctx.rescuer.clearing_barricade = Some(b_idx);
                        BtStatus::Running
                    }
                    PathProgress::Following => BtStatus::Running,
                    PathProgress::Unreachable => {
                        ctx.rescuer.target_barricade = None;
                        BtStatus::Failure
                    }
                }
            }
            RescuerAction::RespondToDistress => {
                ctx.rescuer.clearing_barricade = None;
                if let Some(exit_cell) = ctx.rescuer.escort_exit {
                    let goal = GoalRegion::chebyshev(Footprint::single(exit_cell), 3);
                    return match Self::sync_path(ctx, goal) {
                        PathProgress::Arrived => {
                            ctx.rescuer.escort_exit = None;
                            BtStatus::Success
                        }
                        PathProgress::Following => BtStatus::Running,
                        PathProgress::Unreachable => {
                            ctx.rescuer.escort_exit = None;
                            BtStatus::Failure
                        }
                    };
                }
                let Some(distress_cell) = ctx.rescuer.target_distress else {
                    return BtStatus::Failure;
                };
                let dist_sq = ctx.rescuer.pos.distance_squared(cell_center(distress_cell));
                if dist_sq <= ESCORT_ARRIVE_DIST_SQ {
                    ctx.rescuer.target_distress = None;
                    let current = world_to_cell(ctx.rescuer.pos);
                    let nearest_exit = ctx
                        .exit_centers
                        .iter()
                        .copied()
                        .min_by_key(|&ec| (current.manhattan(ec), ec.row_major_key()))
                        .unwrap_or(ctx.exit_centers[0]);
                    ctx.rescuer.escort_exit = Some(nearest_exit);
                    let _ = Self::sync_path(ctx, GoalRegion::chebyshev(Footprint::single(nearest_exit), 3));
                    return BtStatus::Running;
                }
                let goal = GoalRegion::euclidean(Footprint::single(distress_cell), 2);
                match Self::sync_path(ctx, goal) {
                    PathProgress::Arrived => {
                        ctx.rescuer.target_distress = None;
                        BtStatus::Success
                    }
                    PathProgress::Following => BtStatus::Running,
                    PathProgress::Unreachable => {
                        ctx.rescuer.target_distress = None;
                        BtStatus::Failure
                    }
                }
            }
            RescuerAction::PatrolCorridors => {
                ctx.rescuer.clearing_barricade = None;
                let waypoint = PATROL_WAYPOINTS[ctx.rescuer.patrol_index % PATROL_WAYPOINTS.len()];
                let goal = GoalRegion::chebyshev(Footprint::single(waypoint), 2);
                match Self::sync_path(ctx, goal) {
                    PathProgress::Arrived => {
                        ctx.rescuer.patrol_index = (ctx.rescuer.patrol_index + 1) % PATROL_WAYPOINTS.len();
                        BtStatus::Success
                    }
                    PathProgress::Following => BtStatus::Running,
                    PathProgress::Unreachable => {
                        ctx.rescuer.patrol_index = (ctx.rescuer.patrol_index + 1) % PATROL_WAYPOINTS.len();
                        BtStatus::Failure
                    }
                }
            }
        }
    }

    fn abort_action(
        &mut self,
        action: &RescuerAction,
        ctx: &mut RescuerBtCtx<'_>,
        reason: AbortReason,
        _tick: SimTick,
    ) {
        match action {
            RescuerAction::ClearDebris => {
                ctx.rescuer.clearing_barricade = None;
                ctx.rescuer.target_barricade = None;
            }
            RescuerAction::RespondToDistress => {
                ctx.rescuer.target_distress = None;
                ctx.rescuer.escort_exit = None;
            }
            RescuerAction::FollowPlayerOrder | RescuerAction::PatrolCorridors => {}
        }
        if reason != AbortReason::Preempted {
            ctx.rescuer.path = None;
            ctx.rescuer.path_cursor = 0;
        }
    }
}

/// Complete serializable snapshot of an [`EvacuationWorld`].
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EvacuationSnapshot {
    epoch: Epoch,
    tick: SimTick,
    aftershock: bool,
    hazard_pulse_phase: u8,
    next_collider_index: u32,
    nav: NavGrid,
    colliders: Vec<Collider>,
    collision_cell_size: f64,
    distress_bus: EventBus<DistressEvent>,
    distress_board: Blackboard<u32, DistressEvent>,
    barricades: Vec<Barricade>,
    cleared_debris_handles: Vec<ColliderHandle>,
    hazards: Vec<HazardZone>,
    rescuers: Vec<Rescuer>,
    civilians: Vec<Civilian>,
    field: Vec<u8>,
    evacuated_count: usize,
    cleared_debris_count: usize,
    moved_count: usize,
}

impl EvacuationSnapshot {
    pub(crate) const fn epoch(&self) -> u64 {
        self.epoch
    }

    pub(crate) const fn tick(&self) -> u64 {
        self.tick
    }

    pub(crate) fn civilian_count(&self) -> usize {
        self.civilians.len()
    }

    pub(crate) fn rescuer_count(&self) -> usize {
        self.rescuers.len()
    }
}

struct StaticLayout {
    static_field: Vec<u8>,
    exit_footprints: [Footprint; 4],
    exit_centers: [Cell; 4],
    exit_flow_spec: FlowSpec,
}

fn build_static_layout(size: GridSize) -> Result<StaticLayout, String> {
    let mut static_field = vec![0_u8; GRID_CELLS];

    for &(ox, oy, w, h) in &STATIC_WALL_SPECS {
        let fp = Footprint::new(Cell::new(ox, oy), w, h).map_err(|e| e.to_string())?;
        for cell in fp.cells() {
            if let Some(idx) = size.index_of(cell) {
                static_field[idx] |= FIELD_WALL;
            }
        }
    }

    let mut exit_footprints = [Footprint::single(Cell::new(0, 0)); 4];
    let mut exit_centers = [Cell::new(0, 0); 4];
    for (i, &(ox, oy, w, h)) in EXIT_SPECS.iter().enumerate() {
        let fp = Footprint::new(Cell::new(ox, oy), w, h).map_err(|e| e.to_string())?;
        exit_footprints[i] = fp;
        exit_centers[i] = Cell::new(ox + i32::from(w) / 2, oy + i32::from(h) / 2);
        for cell in fp.cells() {
            if let Some(idx) = size.index_of(cell) {
                static_field[idx] |= FIELD_EXIT;
            }
        }
    }

    let exit_goals: Vec<GoalRegion> = exit_footprints.iter().copied().map(GoalRegion::zone).collect();
    let exit_flow_spec = FlowSpec::multi(exit_goals)
        .with_topology(Topology::EightWayNoCornerCut)
        .with_agent(AgentFootprint::UNIT)
        .with_tie_break(TieBreak::RowMajor);

    Ok(StaticLayout { static_field, exit_footprints, exit_centers, exit_flow_spec })
}

#[allow(clippy::too_many_arguments)]
fn spawn_collider_in(
    collision: &mut CollisionWorld,
    next_collider_index: &mut u32,
    epoch: Epoch,
    shape: Shape,
    pose: Pose2,
    filter: CollisionFilter,
    kind: ColliderKind,
    user_data: u64,
) -> Result<ColliderHandle, String> {
    let idx = *next_collider_index;
    let next_idx = idx.checked_add(1).ok_or_else(|| "collider slots exhausted".to_string())?;
    let id = ColliderId::from_parts((epoch as u32).max(1), idx);
    let collider = Collider { id, shape, pose, filter, kind, enabled: true, user_data };
    collision.insert(collider).map_err(|e| e.to_string())?;
    *next_collider_index = next_idx;
    Ok(ColliderHandle::new(collision.world_generation(), id))
}

fn despawn_collider_in(collision: &mut CollisionWorld, handle: ColliderHandle) -> bool {
    if !collision.is_handle_valid(handle) {
        return false;
    }
    collision.remove(handle.id).is_some()
}

/// Deterministic non-combat disaster evacuation and rescue simulation world.
pub struct EvacuationWorld {
    epoch: Epoch,
    tick: SimTick,
    aftershock: bool,
    hazard_pulse_phase: u8,
    next_collider_index: u32,
    nav: NavGrid,
    flow_cache: FlowFieldCache,
    exit_flow_spec: FlowSpec,
    exit_footprints: [Footprint; 4],
    exit_centers: [Cell; 4],
    path_scratch: PathScratch,
    collision: CollisionWorld,
    rescuer_tree: BehaviorTree<RescuerCond, RescuerAction>,
    distress_bus: EventBus<DistressEvent>,
    distress_board: Blackboard<u32, DistressEvent>,
    barricades: Vec<Barricade>,
    cleared_debris_handles: Vec<ColliderHandle>,
    hazards: Vec<HazardZone>,
    rescuers: Vec<Rescuer>,
    civilians: Vec<Civilian>,
    static_field: Vec<u8>,
    field: Vec<u8>,
    evacuated_count: usize,
    cleared_debris_count: usize,
    moved_count: usize,
    // Reusable scratch buffers to keep per-tick allocations minimal.
    civ_active_indices: Vec<usize>,
    civ_cells_buf: Vec<Cell>,
    civ_samples_buf: Vec<FlowSample>,
    avoid_in: Vec<AvoidanceAgent>,
    avoid_out: Vec<AvoidanceResult>,
    overlap_buf: Vec<OverlapHit>,
    sense_buf: Vec<OverlapHit>,
    stimuli_buf: Vec<Stimulus<Coord2, EvacuationStimulus>>,
    option_buf: Vec<ScoredOption<usize>>,
}

impl EvacuationWorld {
    /// Construct a deterministic evacuation world for the given population and world generation.
    pub fn new(civilians: usize, rescuers: usize, generation: u64) -> Result<Self, String> {
        if !(4..=10_000).contains(&civilians) || !(2..=2_000).contains(&rescuers) {
            return Err("invalid evacuation population".into());
        }
        if generation == 0 {
            return Err("world generation must be positive".into());
        }

        let size = GridSize::new(GRID_DIM, GRID_DIM).map_err(|e| e.to_string())?;
        let StaticLayout { static_field, exit_footprints, exit_centers, exit_flow_spec } = build_static_layout(size)?;
        let base_costs = static_field
            .iter()
            .map(|&cell| if (cell & FIELD_WALL) != 0 { CellCost::BLOCKED } else { CellCost::UNIT })
            .collect();

        let nav = NavGrid::from_base_costs(size, base_costs, generation).map_err(|e| e.to_string())?;

        let mut collision = CollisionWorld::new(32.0).map_err(|e| e.to_string())?;
        while collision.world_generation() < generation {
            collision.reset().map_err(|e| e.to_string())?;
        }

        let rescuer_tree = build_rescuer_tree();
        let mut distress_bus = EventBus::new(256).map_err(|e| e.to_string())?;
        distress_bus.reset(generation);
        let mut distress_board = Blackboard::new();
        distress_board.sync(generation, 0).map_err(|e| e.to_string())?;

        let mut world = Self {
            epoch: generation,
            tick: 0,
            aftershock: false,
            hazard_pulse_phase: 0,
            next_collider_index: 0,
            nav,
            flow_cache: FlowFieldCache::new(4),
            exit_flow_spec,
            exit_footprints,
            exit_centers,
            path_scratch: PathScratch::with_capacity(GRID_CELLS),
            collision,
            rescuer_tree,
            distress_bus,
            distress_board,
            barricades: Vec::with_capacity(BARRICADE_SPECS.len()),
            cleared_debris_handles: Vec::new(),
            hazards: Vec::with_capacity(HAZARD_SPECS.len()),
            rescuers: Vec::with_capacity(rescuers),
            civilians: Vec::with_capacity(civilians),
            static_field,
            field: vec![0_u8; GRID_CELLS],
            evacuated_count: 0,
            cleared_debris_count: 0,
            moved_count: 0,
            civ_active_indices: Vec::with_capacity(civilians),
            civ_cells_buf: Vec::with_capacity(civilians),
            civ_samples_buf: Vec::with_capacity(civilians),
            avoid_in: Vec::with_capacity(civilians),
            avoid_out: Vec::with_capacity(civilians),
            overlap_buf: Vec::with_capacity(16),
            sense_buf: Vec::with_capacity(32),
            stimuli_buf: Vec::with_capacity(32),
            option_buf: Vec::with_capacity(BARRICADE_SPECS.len()),
        };

        world.populate_dynamic_world(civilians, rescuers)?;
        Ok(world)
    }

    /// Capture a complete, deterministic snapshot of all live evacuation state.
    pub fn snapshot(&self) -> EvacuationSnapshot {
        EvacuationSnapshot {
            epoch: self.epoch,
            tick: self.tick,
            aftershock: self.aftershock,
            hazard_pulse_phase: self.hazard_pulse_phase,
            next_collider_index: self.next_collider_index,
            nav: self.nav.clone(),
            colliders: self.collision.iter().copied().collect(),
            collision_cell_size: self.collision.cell_size(),
            distress_bus: self.distress_bus.clone(),
            distress_board: self.distress_board.clone(),
            barricades: self.barricades.clone(),
            cleared_debris_handles: self.cleared_debris_handles.clone(),
            hazards: self.hazards.clone(),
            rescuers: self.rescuers.clone(),
            civilians: self.civilians.clone(),
            field: self.field.clone(),
            evacuated_count: self.evacuated_count,
            cleared_debris_count: self.cleared_debris_count,
            moved_count: self.moved_count,
        }
    }

    /// Reconstruct a live [`EvacuationWorld`] from a validated [`EvacuationSnapshot`].
    pub fn from_snapshot(snapshot: EvacuationSnapshot) -> Result<Self, SaveError> {
        if snapshot.epoch == 0 {
            return Err(SaveError::InvalidMeta("evacuation epoch must be >= 1"));
        }
        if snapshot.epoch > MAX_RESTORE_EPOCH {
            return Err(SaveError::InvalidMeta("evacuation epoch exceeds supported restore limit"));
        }
        let civilian_count = snapshot.civilians.len();
        let rescuer_count = snapshot.rescuers.len();
        if !(4..=10_000).contains(&civilian_count) || !(2..=2_000).contains(&rescuer_count) {
            return Err(SaveError::InvalidMeta("evacuation population out of bounds"));
        }
        if snapshot.barricades.len() != BARRICADE_SPECS.len() {
            return Err(SaveError::InvalidQueueState("evacuation barricade count mismatch"));
        }
        if snapshot.hazards.len() != HAZARD_SPECS.len() {
            return Err(SaveError::InvalidQueueState("evacuation hazard count mismatch"));
        }
        if snapshot.field.len() != GRID_CELLS {
            return Err(SaveError::InvalidQueueState("evacuation field length mismatch"));
        }
        if snapshot.hazard_pulse_phase >= 3 {
            return Err(SaveError::InvalidQueueState("evacuation hazard pulse phase out of range"));
        }

        let expected_size =
            GridSize::new(GRID_DIM, GRID_DIM).map_err(|_| SaveError::InvalidMeta("invalid evacuation grid size"))?;
        if snapshot.nav.size() != expected_size {
            return Err(SaveError::InvalidQueueState("evacuation nav grid size mismatch"));
        }
        if snapshot.nav.world_generation() != snapshot.epoch {
            return Err(SaveError::StaleGeneration {
                expected: snapshot.epoch,
                found: snapshot.nav.world_generation(),
            });
        }
        if snapshot.nav.effective_costs().len() != GRID_CELLS || snapshot.nav.revision().0 == 0 {
            return Err(SaveError::InvalidQueueState("invalid evacuation nav grid state"));
        }

        if !snapshot.collision_cell_size.is_finite() || snapshot.collision_cell_size <= 0.0 {
            return Err(SaveError::InvalidMeta("invalid collision cell size"));
        }
        let mut collision = CollisionWorld::new(snapshot.collision_cell_size)
            .map_err(|_| SaveError::InvalidMeta("invalid collision cell size"))?;
        while collision.world_generation() < snapshot.epoch {
            collision.reset().map_err(|_| SaveError::InvalidMeta("collision world generation exhausted"))?;
        }
        let id_gen = (snapshot.epoch as u32).max(1);
        for collider in snapshot.colliders {
            if collider.id.generation() == id_gen && collider.id.index() >= snapshot.next_collider_index {
                return Err(SaveError::InvalidQueueState("collider index exceeds next_collider_index"));
            }
            collision.insert(collider).map_err(|_| SaveError::InvalidQueueState("invalid or duplicate collider"))?;
        }

        for (i, b) in snapshot.barricades.iter().enumerate() {
            if b.spec != BARRICADE_SPECS[i] {
                return Err(SaveError::InvalidQueueState("evacuation barricade spec mismatch"));
            }
            snapshot
                .nav
                .validate_footprint(b.footprint)
                .map_err(|_| SaveError::InvalidQueueState("invalid barricade footprint"))?;
            if let Some(handle) = b.handle
                && !collision.is_handle_valid(handle)
            {
                return Err(SaveError::InvalidQueueState("barricade collider handle is not live"));
            }
        }
        for &handle in &snapshot.cleared_debris_handles {
            if collision.is_handle_valid(handle) {
                return Err(SaveError::InvalidQueueState("cleared debris handle is still live"));
            }
        }

        for (i, hz) in snapshot.hazards.iter().enumerate() {
            if hz.spec != HAZARD_SPECS[i] {
                return Err(SaveError::InvalidQueueState("evacuation hazard spec mismatch"));
            }
            if !hz.radius_world.is_finite() || hz.radius_world < 0.0 {
                return Err(SaveError::InvalidQueueState("invalid evacuation hazard radius"));
            }
            if let Some(handle) = hz.handle
                && !collision.is_handle_valid(handle)
            {
                return Err(SaveError::InvalidQueueState("hazard collider handle is not live"));
            }
            if let Some((fp, _)) = hz.applied_nav {
                snapshot
                    .nav
                    .validate_footprint(fp)
                    .map_err(|_| SaveError::InvalidQueueState("invalid hazard nav footprint"))?;
            }
        }

        if snapshot.distress_bus.capacity() == 0 {
            return Err(SaveError::InvalidQueueState("distress bus capacity must be positive"));
        }
        if let Some(bus_epoch) = snapshot.distress_bus.epoch()
            && bus_epoch > snapshot.epoch
        {
            return Err(SaveError::StaleGeneration { expected: snapshot.epoch, found: bus_epoch });
        }
        if let Some(board_epoch) = snapshot.distress_board.epoch()
            && board_epoch > snapshot.epoch
        {
            return Err(SaveError::StaleGeneration { expected: snapshot.epoch, found: board_epoch });
        }

        for r in &snapshot.rescuers {
            if !r.data.pos.is_finite() {
                return Err(SaveError::InvalidQueueState("non-finite rescuer position"));
            }
            if !collision.is_handle_valid(r.collider) {
                return Err(SaveError::InvalidQueueState("rescuer collider handle is not live"));
            }
            if r.data.target_barricade.is_some_and(|b| b >= snapshot.barricades.len())
                || r.data.clearing_barricade.is_some_and(|b| b >= snapshot.barricades.len())
            {
                return Err(SaveError::InvalidQueueState("rescuer barricade index out of bounds"));
            }
            if r.clock.interval() == 0 || r.memory.capacity() == 0 {
                return Err(SaveError::InvalidQueueState("invalid rescuer AI state"));
            }
            if let Some(ep) = r.bt_state.epoch()
                && ep > snapshot.epoch
            {
                return Err(SaveError::StaleGeneration { expected: snapshot.epoch, found: ep });
            }
        }

        let mut evacuated_actual = 0_usize;
        for c in &snapshot.civilians {
            if !c.data.pos.is_finite() {
                return Err(SaveError::InvalidQueueState("non-finite civilian position"));
            }
            if let Some(handle) = c.distress_collider
                && !collision.is_handle_valid(handle)
            {
                return Err(SaveError::InvalidQueueState("civilian distress collider handle is not live"));
            }
            if c.clock.interval() == 0 {
                return Err(SaveError::InvalidQueueState("invalid civilian decision clock"));
            }
            if let Some(ep) = c.fsm.epoch()
                && ep > snapshot.epoch
            {
                return Err(SaveError::StaleGeneration { expected: snapshot.epoch, found: ep });
            }
            if c.fsm.state() == CivilianState::Evacuated {
                evacuated_actual += 1;
            }
        }
        if evacuated_actual != snapshot.evacuated_count {
            return Err(SaveError::InvalidQueueState("evacuated count mismatch"));
        }
        if snapshot.moved_count > civilian_count + rescuer_count {
            return Err(SaveError::InvalidQueueState("moved count exceeds population"));
        }

        let StaticLayout { static_field, exit_footprints, exit_centers, exit_flow_spec } =
            build_static_layout(expected_size).map_err(|_| SaveError::InvalidMeta("invalid evacuation layout"))?;
        let rescuer_tree = build_rescuer_tree();

        Ok(Self {
            epoch: snapshot.epoch,
            tick: snapshot.tick,
            aftershock: snapshot.aftershock,
            hazard_pulse_phase: snapshot.hazard_pulse_phase,
            next_collider_index: snapshot.next_collider_index,
            nav: snapshot.nav,
            flow_cache: FlowFieldCache::new(4),
            exit_flow_spec,
            exit_footprints,
            exit_centers,
            path_scratch: PathScratch::with_capacity(GRID_CELLS),
            collision,
            rescuer_tree,
            distress_bus: snapshot.distress_bus,
            distress_board: snapshot.distress_board,
            barricades: snapshot.barricades,
            cleared_debris_handles: snapshot.cleared_debris_handles,
            hazards: snapshot.hazards,
            rescuers: snapshot.rescuers,
            civilians: snapshot.civilians,
            static_field,
            field: snapshot.field,
            evacuated_count: snapshot.evacuated_count,
            cleared_debris_count: snapshot.cleared_debris_count,
            moved_count: snapshot.moved_count,
            civ_active_indices: Vec::with_capacity(civilian_count),
            civ_cells_buf: Vec::with_capacity(civilian_count),
            civ_samples_buf: Vec::with_capacity(civilian_count),
            avoid_in: Vec::with_capacity(civilian_count),
            avoid_out: Vec::with_capacity(civilian_count),
            overlap_buf: Vec::with_capacity(16),
            sense_buf: Vec::with_capacity(32),
            stimuli_buf: Vec::with_capacity(32),
            option_buf: Vec::with_capacity(BARRICADE_SPECS.len()),
        })
    }

    /// Reset this world in place to a higher generation, advancing `NavGrid`,
    /// `CollisionWorld`, and all `simivo-ai` epochs cleanly.
    pub fn reset_for_generation(&mut self, generation: u64) -> Result<(), String> {
        if generation <= self.epoch {
            return Err("generation must advance strictly on reset".into());
        }
        let civ_count = self.civilians.len();
        let res_count = self.rescuers.len();

        self.epoch = generation;
        self.tick = 0;
        self.aftershock = false;
        self.hazard_pulse_phase = 0;
        self.next_collider_index = 0;
        self.evacuated_count = 0;
        self.cleared_debris_count = 0;
        self.moved_count = 0;
        self.cleared_debris_handles.clear();

        self.nav.reset_for_generation(generation);
        self.flow_cache.prune_stale(&self.nav);

        while self.collision.world_generation() < generation {
            self.collision.reset().map_err(|e| e.to_string())?;
        }
        self.distress_bus.reset(generation);
        self.distress_board.sync(generation, 0).map_err(|e| e.to_string())?;

        self.barricades.clear();
        self.hazards.clear();
        self.rescuers.clear();
        self.civilians.clear();

        self.populate_dynamic_world(civ_count, res_count)
    }

    fn populate_dynamic_world(&mut self, civilian_count: usize, rescuer_count: usize) -> Result<(), String> {
        // 1. Spawn static walls and safe-haven exit sensors in CollisionWorld.
        for (i, &(ox, oy, w, h)) in STATIC_WALL_SPECS.iter().enumerate() {
            let fp = Footprint::new(Cell::new(ox, oy), w, h).map_err(|e| e.to_string())?;
            let aabb = footprint_to_aabb(fp);
            let shape = Shape::box_half_extents(aabb.half_extents()).map_err(|e| e.to_string())?;
            spawn_collider_in(
                &mut self.collision,
                &mut self.next_collider_index,
                self.epoch,
                shape,
                Pose2::from_translation(aabb.center()),
                CollisionFilter::new(LAYER_WALL, ACTOR_LAYERS),
                ColliderKind::Solid,
                encode_tag(TAG_WALL, i),
            )?;
        }

        let exit_footprints = self.exit_footprints;
        for (i, &fp) in exit_footprints.iter().enumerate() {
            let aabb = footprint_to_aabb(fp);
            let shape = Shape::box_half_extents(aabb.half_extents()).map_err(|e| e.to_string())?;
            spawn_collider_in(
                &mut self.collision,
                &mut self.next_collider_index,
                self.epoch,
                shape,
                Pose2::from_translation(aabb.center()),
                CollisionFilter::new(LAYER_EXIT, ACTOR_LAYERS),
                ColliderKind::Sensor,
                encode_tag(TAG_EXIT, i),
            )?;
        }

        // 2. Initialize barricades (activating the initial non-aftershock ones atomically).
        let mut init_deltas = Vec::with_capacity(BARRICADE_SPECS.len() + HAZARD_SPECS.len());
        for (i, &spec) in BARRICADE_SPECS.iter().enumerate() {
            let footprint = Footprint::new(spec.origin, spec.width, spec.height).map_err(|e| e.to_string())?;
            let handle = if spec.aftershock_only {
                None
            } else {
                init_deltas.push(ObstacleDelta { footprint, op: ObstacleOp::AddBlocker });
                let aabb = footprint_to_aabb(footprint);
                let shape = Shape::box_half_extents(aabb.half_extents()).map_err(|e| e.to_string())?;
                Some(spawn_collider_in(
                    &mut self.collision,
                    &mut self.next_collider_index,
                    self.epoch,
                    shape,
                    Pose2::from_translation(aabb.center()),
                    CollisionFilter::new(LAYER_DEBRIS, ACTOR_LAYERS),
                    ColliderKind::Solid,
                    encode_tag(TAG_DEBRIS, i),
                )?)
            };
            self.barricades.push(Barricade {
                spec,
                footprint,
                handle,
                work_remaining: DEBRIS_CLEAR_TICKS,
                cleared: false,
            });
        }

        // 3. Initialize baseline smoke/heat hazard zones.
        for (i, &spec) in HAZARD_SPECS.iter().enumerate() {
            if spec.aftershock_only {
                self.hazards.push(HazardZone { spec, handle: None, radius_world: 0.0, applied_nav: None });
                continue;
            }
            let fp = hazard_footprint(spec.center, spec.base_radius_cells);
            let radius_world = f64::from(spec.base_radius_cells) * CELL_SCALE_F;
            init_deltas.push(ObstacleDelta { footprint: fp, op: ObstacleOp::AddCostPenalty(BASELINE_HAZARD_PENALTY) });
            let handle = spawn_collider_in(
                &mut self.collision,
                &mut self.next_collider_index,
                self.epoch,
                Shape::circle(radius_world).map_err(|e| e.to_string())?,
                Pose2::from_translation(cell_center(spec.center)),
                CollisionFilter::new(LAYER_HAZARD, ACTOR_LAYERS),
                ColliderKind::Sensor,
                encode_tag(TAG_HAZARD, i),
            )?;
            self.hazards.push(HazardZone {
                spec,
                handle: Some(handle),
                radius_world,
                applied_nav: Some((fp, BASELINE_HAZARD_PENALTY)),
            });
        }

        if !init_deltas.is_empty() {
            self.nav.apply_deltas(&init_deltas).map_err(|e| e.to_string())?;
        }

        // 4. Spawn rescuers at passable staging corridors outside initial barricades.
        let rescuer_shape = Self::rescuer_shape();
        let rescuer_pools: Vec<Vec<Cell>> =
            RESCUER_ANCHORS.iter().map(|&anchor| self.collect_spawn_cells(anchor, 10, None, rescuer_shape)).collect();
        for i in 0..rescuer_count {
            let pool = &rescuer_pools[i % rescuer_pools.len()];
            let rank = i / rescuer_pools.len();
            let pos = pick_spawn_pos(pool, RESCUER_ANCHORS[i % RESCUER_ANCHORS.len()], rank, 1.8);
            let collider = spawn_collider_in(
                &mut self.collision,
                &mut self.next_collider_index,
                self.epoch,
                rescuer_shape,
                Pose2::from_translation(pos),
                CollisionFilter::new(LAYER_RESCUER, ACTOR_LAYERS),
                ColliderKind::Sensor,
                encode_tag(TAG_RESCUER, i),
            )?;
            self.rescuers.push(Rescuer {
                data: RescuerData {
                    pos,
                    path: None,
                    path_cursor: 0,
                    wait_ticks: 0,
                    player_order: None,
                    target_barricade: None,
                    target_distress: None,
                    escort_exit: None,
                    patrol_index: i % PATROL_WAYPOINTS.len(),
                    order_urgent: false,
                    clearing_barricade: None,
                },
                bt_state: BtState::new(&self.rescuer_tree, 16),
                clock: DecisionClock::new(RESCUER_CADENCE).map_err(|e| e.to_string())?,
                event_cursor: EventCursor::new(),
                memory: MemoryStore::new(8).map_err(|e| e.to_string())?,
                collider,
            });
        }

        // 5. Spawn civilians across outer corridors, central concourse, and sealed refuge chambers.
        let civilian_shape = Self::civilian_shape();
        let outer_pools: Vec<Vec<Cell>> = CIVILIAN_OUTER_ANCHORS
            .iter()
            .map(|&anchor| self.collect_spawn_cells(anchor, 8, None, civilian_shape))
            .collect();
        let central_pools: Vec<Vec<Cell>> = CIVILIAN_CENTRAL_ANCHORS
            .iter()
            .map(|&anchor| self.collect_spawn_cells(anchor, 7, None, civilian_shape))
            .collect();
        let refuge_pools: Vec<Vec<Cell>> = CIVILIAN_REFUGE_BOUNDS
            .iter()
            .map(|&(anchor, ox, oy, w, h)| {
                let bounds = Footprint::new(Cell::new(ox, oy), w, h).expect("valid refuge interior");
                self.collect_spawn_cells(anchor, 6, Some(bounds), civilian_shape)
            })
            .collect();

        let initial_rev = self.nav.revision();
        for i in 0..civilian_count {
            let pos = match i % 8 {
                0 | 4 | 6 => {
                    let group = (i / 8) * 3 + usize::from(i % 8 >= 4) + usize::from(i % 8 >= 6);
                    let p_idx = group % outer_pools.len();
                    pick_spawn_pos(&outer_pools[p_idx], CIVILIAN_OUTER_ANCHORS[p_idx], group / outer_pools.len(), 2.4)
                }
                1 | 3 => {
                    let group = (i / 8) * 2 + usize::from(i % 8 == 3);
                    let p_idx = group % refuge_pools.len();
                    let rank = group / refuge_pools.len();
                    pick_spawn_pos(&refuge_pools[p_idx], CIVILIAN_REFUGE_BOUNDS[p_idx].0, rank, 2.4)
                }
                _ => {
                    let slot = match i % 8 {
                        2 => 0,
                        5 => 1,
                        _ => 2,
                    };
                    let group = (i / 8) * 3 + slot;
                    let p_idx = group % central_pools.len();
                    let rank = group / central_pools.len();
                    pick_spawn_pos(&central_pools[p_idx], CIVILIAN_CENTRAL_ANCHORS[p_idx], rank, 2.4)
                }
            };
            let fsm = StateMachine::new(CivilianState::CalmEvacuating, 3, 8).map_err(|e| e.to_string())?;
            let clock = DecisionClock::new(CIVILIAN_CADENCE).map_err(|e| e.to_string())?;
            self.civilians.push(Civilian {
                data: CivilianData {
                    pos,
                    last_flow_rev: initial_rev,
                    fsm_last_tick: None,
                    in_hazard: false,
                    trapped: false,
                },
                fsm,
                clock,
                stuck: StuckMonitor::new(),
                distress_collider: None,
            });
        }

        // Warm the multi-exit flow field and initial 128x128 field grid.
        let _ = self.flow_cache.get_or_build(&self.nav, &self.exit_flow_spec).map_err(|e| e.to_string())?;
        self.rebuild_field();
        Ok(())
    }

    /// Civilian collision circle shape (`radius = 4.5`).
    pub fn civilian_shape() -> Shape {
        Shape::Circle { radius: CIVILIAN_RADIUS }
    }

    /// Rescuer collision circle shape (`radius = 5.5`).
    pub fn rescuer_shape() -> Shape {
        Shape::Circle { radius: RESCUER_RADIUS }
    }

    /// Current live `128 x 128` row-major evacuation field grid.
    pub fn field(&self) -> &[u8] {
        &self.field
    }

    /// Whether aftershock disruption (`Command::Jam(true)`) is currently active.
    pub fn aftershock(&self) -> bool {
        self.aftershock
    }

    /// Number of civilians that have reached a safe-haven exit zone.
    pub fn evacuated_count(&self) -> usize {
        self.evacuated_count
    }

    /// Number of civilians currently in [`CivilianState::Sheltering`].
    pub fn sheltering_count(&self) -> usize {
        self.civilians.iter().filter(|c| c.fsm.state() == CivilianState::Sheltering).count()
    }

    /// Number of civilians currently in [`CivilianState::Detouring`].
    pub fn detouring_count(&self) -> usize {
        self.civilians.iter().filter(|c| c.fsm.state() == CivilianState::Detouring).count()
    }

    /// Number of civilians currently in [`CivilianState::Escorted`].
    pub fn escorted_count(&self) -> usize {
        self.civilians.iter().filter(|c| c.fsm.state() == CivilianState::Escorted).count()
    }

    /// Total rescuers + civilians that changed position on the most recent step.
    pub fn moved_count(&self) -> usize {
        self.moved_count
    }

    /// Number of currently active (uncleared) debris barricades.
    pub fn active_debris_count(&self) -> usize {
        self.barricades.iter().filter(|b| b.handle.is_some()).count()
    }

    /// Cumulative number of debris barricades cleared by rescuers.
    pub fn cleared_debris_count(&self) -> usize {
        self.cleared_debris_count
    }

    /// Read-only access to the underlying [`NavGrid`].
    pub fn nav_grid(&self) -> &NavGrid {
        &self.nav
    }

    /// Read-only access to the underlying [`CollisionWorld`].
    pub fn collision_world(&self) -> &CollisionWorld {
        &self.collision
    }

    /// Historical [`ColliderHandle`]s of cleared debris barricades (all stale).
    pub fn cleared_debris_handles(&self) -> &[ColliderHandle] {
        &self.cleared_debris_handles
    }

    /// Number of rescuers (`team = 0`).
    pub fn rescuer_count(&self) -> usize {
        self.rescuers.len()
    }

    /// Number of civilians (`team = 1`).
    pub fn civilian_count(&self) -> usize {
        self.civilians.len()
    }

    /// Rescuer world positions in ascending slot order `0..rescuer_count()`.
    pub fn rescuer_positions(&self) -> impl Iterator<Item = Vec2> + '_ {
        self.rescuers.iter().map(|r| r.data.pos)
    }

    /// Civilian world positions and FSM states in ascending civilian index order.
    pub fn civilian_views(&self) -> impl Iterator<Item = (Vec2, CivilianState)> + '_ {
        self.civilians.iter().map(|c| (c.data.pos, c.fsm.state()))
    }

    /// Toggle aftershock disruption: spawns aftershock debris barricades and
    /// expands smoke/heat hazard plumes when enabled; recedes smoke hazards when disabled.
    pub fn set_aftershock(&mut self, active: bool) {
        if self.aftershock == active {
            return;
        }
        self.aftershock = active;
        if active {
            self.activate_aftershock_barricades();
        }
        self.sync_hazards();
        self.flow_cache.prune_stale(&self.nav);
        self.rebuild_field();
    }

    /// Dispatch a player move/rally order to the selected rescuer slot IDs using
    /// [`assign_group_slots`] and [`find_path`].
    pub fn order_rescuers(&mut self, ids: &[usize], to: [f32; 2]) {
        let target_world = Vec2::from_f32_array(to);
        let center = world_to_cell(target_world);
        let mut origins = Vec::with_capacity(ids.len());
        for &id in ids {
            if let Some(rescuer) = self.rescuers.get(id) {
                origins.push(GroupAgentOrigin { id: id as u64, origin: world_to_cell(rescuer.data.pos) });
            }
        }
        if origins.is_empty() {
            return;
        }

        let assignments = match assign_group_slots(
            &self.nav,
            center,
            &origins,
            Topology::EightWayNoCornerCut,
            AgentFootprint::UNIT,
            TieBreak::RowMajor,
        ) {
            Ok(list) => list,
            Err(_) => return,
        };

        for assign in assignments {
            let id = assign.id as usize;
            let Some(rescuer) = self.rescuers.get_mut(id) else {
                continue;
            };
            let start = world_to_cell(rescuer.data.pos);
            let goal = if assign.reachable && self.nav.can_stand(assign.slot, AgentFootprint::UNIT) {
                GoalRegion::cell(assign.slot)
            } else {
                GoalRegion::chebyshev(Footprint::single(assign.slot), 2)
            };
            let req = PathRequest::single(start, goal)
                .with_topology(Topology::EightWayNoCornerCut)
                .with_tie_break(TieBreak::RowMajor)
                .with_start_policy(StartPolicy::AllowBlockedStart);
            rescuer.data.player_order = Some(assign.slot);
            rescuer.data.target_barricade = None;
            rescuer.data.target_distress = None;
            rescuer.data.escort_exit = None;
            rescuer.data.clearing_barricade = None;
            rescuer.data.order_urgent = true;
            rescuer.data.path_cursor = 0;
            rescuer.data.wait_ticks = 0;
            rescuer.data.path = match find_path(&self.nav, &req, &mut self.path_scratch) {
                Ok(PathOutcome::Found(path)) => Some(path),
                _ => None,
            };
        }
    }

    /// Advance the evacuation simulation by one fixed step.
    pub fn step(&mut self, tick: Tick) {
        self.tick = tick.index;
        self.moved_count = 0;

        // 1. Deterministic aftershock smoke pulsation and event expiration.
        if self.aftershock && self.tick.is_multiple_of(HAZARD_PULSE_INTERVAL) {
            self.hazard_pulse_phase = (self.hazard_pulse_phase + 1) % 3;
            self.sync_hazards();
            self.flow_cache.prune_stale(&self.nav);
        }
        let _ = self.distress_board.sync(self.epoch, self.tick);
        self.distress_board.purge_expired(self.tick);
        self.distress_bus.expire(self.tick, DISTRESS_TTL_TICKS);

        // 2. Step civilian perception, FSM, distress publishing, crowd avoidance, and anti-tunneling motion.
        self.step_civilians();

        // 3. Step rescuer perception, hysteresis target assignment, behavior tree, clearing, and path motion.
        self.step_rescuers();

        // 4. Rebuild live 128 x 128 field grid.
        self.rebuild_field();
    }

    /// Deterministic FNV-1a digest combining simulation state, `NavGrid` epoch/revision,
    /// `CollisionWorld::digest()`, distress bus, barricades, and all actor FSM/BT digests.
    pub fn state_hash(&self) -> u64 {
        let mut h = Hasher64::new();
        h.mix_u64(self.tick);
        h.mix_bool(self.aftershock);
        h.mix_u8(self.hazard_pulse_phase);
        h.mix_u64(self.evacuated_count as u64);
        h.mix_u64(self.cleared_debris_count as u64);

        let nav_epoch = self.nav.epoch();
        h.mix_u64(nav_epoch.world_generation);
        h.mix_u64(nav_epoch.grid_revision.0);
        h.mix_u64(self.collision.digest());
        h.mix_u64(self.distress_bus.digest_with(|bh, ev| {
            bh.mix_u32(ev.civilian_id);
            bh.mix_i32(ev.cell.x);
            bh.mix_i32(ev.cell.y);
            bh.mix_bool(ev.in_hazard);
            bh.mix_bool(ev.trapped);
        }));

        for b in &self.barricades {
            h.mix_bool(b.handle.is_some());
            h.mix_u32(b.work_remaining);
            h.mix_bool(b.cleared);
        }
        for r in &self.rescuers {
            h.mix_u64(canonical_bits(r.data.pos.x));
            h.mix_u64(canonical_bits(r.data.pos.y));
            h.mix_u64(r.bt_state.digest());
            h.mix_u64(r.clock.digest());
            h.mix_u64(r.data.target_barricade.map_or(u64::MAX, |v| v as u64));
            h.mix_u64(r.memory.digest_with(
                |mh, p| {
                    mh.mix_i32(p.x);
                    mh.mix_i32(p.y);
                },
                mix_stimulus,
            ));
        }
        for c in &self.civilians {
            h.mix_u64(canonical_bits(c.data.pos.x));
            h.mix_u64(canonical_bits(c.data.pos.y));
            h.mix_u64(c.fsm.digest_with(|fh, st| fh.mix_u8(st.code())));
            h.mix_u64(c.clock.digest());
            h.mix_i64(c.stuck.best_metric());
        }
        h.finish()
    }

    fn step_civilians(&mut self) {
        self.civ_active_indices.clear();
        self.civ_cells_buf.clear();
        for (idx, civ) in self.civilians.iter().enumerate() {
            if civ.fsm.state() != CivilianState::Evacuated {
                self.civ_active_indices.push(idx);
                self.civ_cells_buf.push(world_to_cell(civ.data.pos));
            }
        }
        if self.civ_active_indices.is_empty() {
            return;
        }

        let nav_rev = self.nav.revision();
        let flow = self.flow_cache.get_or_build(&self.nav, &self.exit_flow_spec).expect("valid multi-exit flow field");
        flow.sample_batch(&self.civ_cells_buf, &mut self.civ_samples_buf).expect("in-bounds civilian cells");

        let civ_shape = Self::civilian_shape();
        let sense_shape = Shape::Circle { radius: CIVILIAN_SENSE_RADIUS };
        let exit_hazard_filter = QueryFilter::sensors(EXIT_AND_HAZARD);
        let sense_filter = QueryFilter::sensors(RESCUER_AND_EXIT);
        let solid_filter = QueryFilter::solids(SOLID_OBSTACLES);

        let active_indices = std::mem::take(&mut self.civ_active_indices);
        let samples = std::mem::take(&mut self.civ_samples_buf);

        // Pass A: Staggered perception + FSM evaluation + distress signaling.
        for (&civ_idx, &sample) in active_indices.iter().zip(&samples) {
            let trapped_now = matches!(sample, FlowSample::Unreachable);
            let at_goal_cell = matches!(sample, FlowSample::AtGoal);

            let civ_pos = self.civilians[civ_idx].data.pos;
            let near_perimeter = civ_pos.x < 80.0
                || civ_pos.x > WORLD_EXTENT - 80.0
                || civ_pos.y < 80.0
                || civ_pos.y > WORLD_EXTENT - 80.0;
            let check_exit_fast = at_goal_cell || near_perimeter;

            let should_run_cadence = self.civilians[civ_idx].clock.last_run().is_some()
                || (self.tick.saturating_sub(1) % CIVILIAN_CADENCE) == (civ_idx as u64 % CIVILIAN_CADENCE);
            let clock_due = should_run_cadence
                && matches!(
                    self.civilians[civ_idx].clock.poll(self.epoch, self.tick),
                    ClockAction::ResetAndRun | ClockAction::Run
                );
            let state_trigger = trapped_now != self.civilians[civ_idx].data.trapped;

            if !clock_due && !check_exit_fast && !state_trigger {
                continue;
            }

            let pose = Pose2::from_translation(civ_pos);
            self.overlap_buf.clear();
            let _ = self.collision.query_shape_into(civ_shape, pose, exit_hazard_filter, &mut self.overlap_buf);

            let mut in_exit_zone = at_goal_cell;
            let mut severe_hazard = false;
            self.stimuli_buf.clear();

            for &hit in &self.overlap_buf {
                let (tag, id) = decode_tag(hit.user_data);
                if tag == TAG_EXIT {
                    in_exit_zone = true;
                    let ec = self.exit_centers[id.min(self.exit_centers.len() - 1)];
                    self.stimuli_buf.push(Stimulus {
                        subject: SubjectId(hit.collider.raw()),
                        channel: SenseChannel::Sight,
                        position: Coord2::new(ec.x, ec.y),
                        payload: EvacuationStimulus::ExitZone { exit_id: id as u8 },
                        intensity: 100,
                    });
                } else if tag == TAG_HAZARD
                    && let Some(hz) = self.hazards.get(id)
                {
                    let dist = civ_pos.distance(cell_center(hz.spec.center));
                    let is_severe = self.aftershock && hz.radius_world > 0.0 && dist <= hz.radius_world * 0.65;
                    if is_severe {
                        severe_hazard = true;
                    }
                    self.stimuli_buf.push(Stimulus {
                        subject: SubjectId(hit.collider.raw()),
                        channel: SenseChannel::Damage,
                        position: Coord2::new(hz.spec.center.x, hz.spec.center.y),
                        payload: EvacuationStimulus::SmokeHazard { hazard_id: id as u8, severe: is_severe },
                        intensity: if is_severe { 100 } else { 60 },
                    });
                }
            }

            // Skip full perception if we only woke up for a perimeter exit check and are not at an exit.
            if !clock_due && !state_trigger && !in_exit_zone {
                continue;
            }

            // Sense nearby rescuers and verify unobstructed line-of-sight via raycast_first.
            let mut near_rescuer = false;
            let mut has_rescuer_los = false;
            if !in_exit_zone {
                self.sense_buf.clear();
                let _ = self.collision.query_shape_into(sense_shape, pose, sense_filter, &mut self.sense_buf);
                let mut best_rescuer: Option<(f64, usize, u64)> = None;
                for &hit in &self.sense_buf {
                    let (tag, id) = decode_tag(hit.user_data);
                    if tag == TAG_RESCUER
                        && let Some(r) = self.rescuers.get(id)
                    {
                        let d2 = civ_pos.distance_squared(r.data.pos);
                        let better = best_rescuer
                            .is_none_or(|(best_d2, best_id, _)| d2 < best_d2 || (d2 == best_d2 && id < best_id));
                        if better {
                            best_rescuer = Some((d2, id, hit.collider.raw()));
                        }
                    }
                }
                if let Some((_, r_idx, raw_id)) = best_rescuer {
                    near_rescuer = true;
                    let r_pos = self.rescuers[r_idx].data.pos;
                    let los = has_line_of_sight(&self.collision, civ_pos, r_pos, solid_filter);
                    has_rescuer_los = los;
                    let r_cell = world_to_cell(r_pos);
                    self.stimuli_buf.push(Stimulus {
                        subject: SubjectId(raw_id),
                        channel: if los { SenseChannel::Sight } else { SenseChannel::Sound },
                        position: Coord2::new(r_cell.x, r_cell.y),
                        payload: EvacuationStimulus::RescuerNearby { line_of_sight: los },
                        intensity: if los { 90 } else { 40 },
                    });
                }
            }

            let snapshot =
                PerceptionSnapshot::collect(self.epoch, self.tick, self.stimuli_buf.drain(..), &|s: &Stimulus<
                    Coord2,
                    EvacuationStimulus,
                >| {
                    s.intensity > 0
                });
            let perceived_hazard =
                snapshot.stimuli().iter().any(|s| matches!(s.payload, EvacuationStimulus::SmokeHazard { .. }));
            let perceived_exit =
                snapshot.stimuli().iter().any(|s| matches!(s.payload, EvacuationStimulus::ExitZone { .. }))
                    || in_exit_zone;

            let civ = &mut self.civilians[civ_idx];
            if civ.data.last_flow_rev != nav_rev {
                civ.stuck.reset(self.tick);
                civ.data.last_flow_rev = nav_rev;
            }
            civ.data.in_hazard = perceived_hazard;
            civ.data.trapped = trapped_now;

            let progress_metric = match sample {
                FlowSample::AtGoal => 0_i64,
                FlowSample::Move { remaining_cost, .. } => remaining_cost.min(i64::MAX as u64) as i64,
                FlowSample::Unreachable => i64::MAX / 2,
            };
            let engaged = civ.fsm.state() == CivilianState::Escorted || perceived_exit;
            let stalled = civ.stuck.observe(self.tick, progress_metric, engaged, STALL_LIMIT_TICKS);

            if civ.data.fsm_last_tick == Some(self.tick) {
                continue;
            }
            civ.data.fsm_last_tick = Some(self.tick);

            let mut ctx = CivilianFsmCtx {
                in_exit_zone: perceived_exit,
                trapped: trapped_now,
                in_hazard: perceived_hazard,
                severe_hazard,
                stalled,
                near_rescuer,
                has_rescuer_los,
            };
            let mut out = CivilianFsmOut::default();
            let mut handler = CivilianFsmHandler;
            let _ = civ.fsm.step(self.epoch, self.tick, &mut ctx, &mut handler, &mut out);
            let new_state = civ.fsm.state();

            if new_state == CivilianState::Sheltering {
                if civ.distress_collider.is_none()
                    && let Ok(handle) = spawn_collider_in(
                        &mut self.collision,
                        &mut self.next_collider_index,
                        self.epoch,
                        civ_shape,
                        Pose2::from_translation(civ.data.pos),
                        CollisionFilter::new(LAYER_CIVILIAN, ACTOR_LAYERS),
                        ColliderKind::Sensor,
                        encode_tag(TAG_CIVILIAN, civ_idx),
                    )
                {
                    civ.distress_collider = Some(handle);
                }
            } else if let Some(handle) = civ.distress_collider.take() {
                let _ = despawn_collider_in(&mut self.collision, handle);
            }

            if out.emit_distress && new_state == CivilianState::Sheltering {
                let cell = world_to_cell(civ.data.pos);
                let priority = match (trapped_now, perceived_hazard) {
                    (true, true) => 200,
                    (true, false) => 150,
                    (false, true) => 110,
                    (false, false) => 80,
                };
                let event = DistressEvent {
                    civilian_id: civ_idx as u32,
                    cell,
                    in_hazard: perceived_hazard,
                    trapped: trapped_now,
                };
                let _ = self.distress_bus.publish(
                    self.epoch,
                    self.tick,
                    priority,
                    Some(AgentId((self.rescuers.len() + civ_idx) as u64)),
                    event,
                );
                self.distress_board.set(civ_idx as u32, event, self.tick, Some(DISTRESS_TTL_TICKS));
            }

            if out.newly_evacuated {
                self.evacuated_count += 1;
                self.distress_board.remove(&(civ_idx as u32));
            }
        }

        // Pass B: Crowd avoidance via `LocalAvoidance::solve_on_grid`.
        self.avoid_in.clear();
        for (&civ_idx, &sample) in active_indices.iter().zip(&samples) {
            let civ = &self.civilians[civ_idx];
            let state = civ.fsm.state();
            if state == CivilianState::Evacuated {
                continue;
            }
            let (speed, priority): (i32, u8) = match state {
                CivilianState::Sheltering => (0, 3),
                CivilianState::Detouring => (2, 1),
                CivilianState::CalmEvacuating => (3, 1),
                CivilianState::Escorted => (3, 2),
                CivilianState::Evacuated => (0, 0),
            };
            let desired_velocity = match sample {
                FlowSample::Move { next, .. } if speed > 0 => {
                    desired_velocity_toward(civ.data.pos, cell_center(next), speed)
                }
                _ => Point::new(0, 0),
            };
            self.avoid_in.push(AvoidanceAgent {
                id: civ_idx as u64,
                pos: quantize_point(civ.data.pos),
                desired_velocity,
                radius: 5,
                max_speed: speed as u32,
                priority,
            });
        }
        self.civ_active_indices = active_indices;
        self.civ_samples_buf = samples;

        if self.avoid_in.is_empty() {
            return;
        }

        let avoid_cfg = AvoidanceConfig {
            bounds_min: Point::new(MIN_WORLD_COORD as i32, MIN_WORLD_COORD as i32),
            bounds_max: Point::new(MAX_WORLD_COORD as i32, MAX_WORLD_COORD as i32),
            cell_size: 32,
            neighbor_radius: 18,
            max_neighbors: 12,
            separation_weight: 85,
            coincident_salt: self.tick ^ self.epoch.wrapping_mul(0x9e37_79b9_7f4a_7c15),
        };
        LocalAvoidance::solve_on_grid(&avoid_cfg, &self.nav, CELL_SCALE, &self.avoid_in, &mut self.avoid_out)
            .expect("valid civilian avoidance input");

        // Pass C: Physics-safe anti-tunneling sweep/slide against walls and active debris.
        let avoid_out = std::mem::take(&mut self.avoid_out);
        for &res in &avoid_out {
            let civ_idx = res.id as usize;
            let old_pos = self.civilians[civ_idx].data.pos;
            let start_pt = quantize_point(old_pos);
            let raw_motion = Vec2::new(f64::from(res.next_pos.x - start_pt.x), f64::from(res.next_pos.y - start_pt.y));
            if raw_motion.length_squared() <= 1e-9 {
                continue;
            }
            let clamped_motion = clamp_vec_length(raw_motion, 3.5);
            let next_pos = safe_slide_step(
                &self.collision,
                civ_shape,
                old_pos,
                clamped_motion,
                solid_filter,
                &mut self.overlap_buf,
            );
            if next_pos != old_pos {
                self.civilians[civ_idx].data.pos = next_pos;
                self.moved_count += 1;
                if let Some(handle) = self.civilians[civ_idx].distress_collider {
                    let _ = self.collision.set_pose_handle(handle, Pose2::from_translation(next_pos));
                }
            }
        }
        self.avoid_out = avoid_out;
    }

    fn step_rescuers(&mut self) {
        let rescuer_shape = Self::rescuer_shape();
        let sense_shape = Shape::Circle { radius: RESCUER_SENSE_RADIUS };
        let solid_filter = QueryFilter::solids(SOLID_OBSTACLES);
        let civ_sensor_filter = QueryFilter::sensors(LAYER_CIVILIAN);

        let mut assigned_counts = [0_u32; BARRICADE_SPECS.len()];
        for r in &self.rescuers {
            if let Some(b_idx) = r.data.target_barricade
                && self.barricades[b_idx].handle.is_some()
            {
                assigned_counts[b_idx] += 1;
            }
        }

        let mut barricades_to_clear: Vec<usize> = Vec::new();

        for idx in 0..self.rescuers.len() {
            let should_run_cadence = self.rescuers[idx].clock.last_run().is_some()
                || (self.tick.saturating_sub(1) % RESCUER_CADENCE) == (idx as u64 % RESCUER_CADENCE);
            let clock_due = should_run_cadence
                && matches!(
                    self.rescuers[idx].clock.poll(self.epoch, self.tick),
                    ClockAction::ResetAndRun | ClockAction::Run
                );
            let urgent = self.rescuers[idx].data.order_urgent;

            if clock_due || urgent {
                self.rescuers[idx].data.order_urgent = false;
                self.update_rescuer_perception_and_targets(
                    idx,
                    sense_shape,
                    civ_sensor_filter,
                    solid_filter,
                    &mut assigned_counts,
                );

                if self.rescuers[idx].bt_state.last_tick() != Some(self.tick) {
                    let r = &mut self.rescuers[idx];
                    let mut ctx = RescuerBtCtx {
                        rescuer: &mut r.data,
                        nav: &self.nav,
                        path_scratch: &mut self.path_scratch,
                        barricades: &self.barricades,
                        exit_centers: &self.exit_centers,
                    };
                    let mut handler = RescuerBtHandler;
                    let _ = r.bt_state.tick(&self.rescuer_tree, &mut ctx, &mut handler, self.epoch, self.tick);
                }
            }

            // Progress active debris clearing every tick while adjacent.
            if let Some(b_idx) = self.rescuers[idx].data.clearing_barricade {
                let active_and_adjacent = self.barricades[b_idx].handle.is_some()
                    && GoalRegion::chebyshev(self.barricades[b_idx].footprint, 1)
                        .satisfied_by(world_to_cell(self.rescuers[idx].data.pos), AgentFootprint::UNIT);
                if active_and_adjacent {
                    let b = &mut self.barricades[b_idx];
                    b.work_remaining = b.work_remaining.saturating_sub(1);
                    if b.work_remaining == 0 && !barricades_to_clear.contains(&b_idx) {
                        barricades_to_clear.push(b_idx);
                    }
                } else {
                    self.rescuers[idx].data.clearing_barricade = None;
                }
                continue;
            }

            // Advance along cached NavPath using physics anti-tunneling sweep + slide.
            let old_pos = self.rescuers[idx].data.pos;
            let step_target = {
                let r = &mut self.rescuers[idx].data;
                if let Some(path) = &r.path {
                    let cur_cell = world_to_cell(r.pos);
                    while r.path_cursor < path.steps.len() && path.steps[r.path_cursor] == cur_cell {
                        r.path_cursor += 1;
                    }
                    path.steps.get(r.path_cursor).copied().map(cell_center)
                } else {
                    None
                }
            };

            if let Some(target_pos) = step_target {
                let delta = target_pos - old_pos;
                let dist = delta.length();
                if dist > 1e-6 {
                    let motion = delta * (dist.min(RESCUER_SPEED) / dist);
                    let next_pos = safe_slide_step(
                        &self.collision,
                        rescuer_shape,
                        old_pos,
                        motion,
                        solid_filter,
                        &mut self.overlap_buf,
                    );
                    if next_pos.distance_squared(old_pos) > 0.04 {
                        self.rescuers[idx].data.pos = next_pos;
                        self.rescuers[idx].data.wait_ticks = 0;
                        self.moved_count += 1;
                        let handle = self.rescuers[idx].collider;
                        let _ = self.collision.set_pose_handle(handle, Pose2::from_translation(next_pos));
                    } else {
                        self.rescuers[idx].data.wait_ticks = self.rescuers[idx].data.wait_ticks.saturating_add(1);
                    }
                }
            }
        }

        // Atomically clear completed barricades from both NavGrid and CollisionWorld.
        if !barricades_to_clear.is_empty() {
            barricades_to_clear.sort_unstable();
            let mut deltas = Vec::with_capacity(barricades_to_clear.len());
            for &b_idx in &barricades_to_clear {
                let b = &mut self.barricades[b_idx];
                if let Some(handle) = b.handle.take() {
                    let _ = despawn_collider_in(&mut self.collision, handle);
                    self.cleared_debris_handles.push(handle);
                    deltas.push(ObstacleDelta { footprint: b.footprint, op: ObstacleOp::RemoveBlocker });
                    b.cleared = true;
                    self.cleared_debris_count += 1;
                }
            }
            if !deltas.is_empty() {
                self.nav.apply_deltas(&deltas).expect("valid barricade clear deltas");
                self.flow_cache.prune_stale(&self.nav);
            }
            for r in &mut self.rescuers {
                if r.data.target_barricade.is_some_and(|b| barricades_to_clear.contains(&b)) {
                    r.data.target_barricade = None;
                }
                if r.data.clearing_barricade.is_some_and(|b| barricades_to_clear.contains(&b)) {
                    r.data.clearing_barricade = None;
                }
            }
        }
    }

    fn update_rescuer_perception_and_targets(
        &mut self,
        idx: usize,
        sense_shape: Shape,
        civ_sensor_filter: QueryFilter,
        solid_filter: QueryFilter,
        assigned_counts: &mut [u32; BARRICADE_SPECS.len()],
    ) {
        let r_pos = self.rescuers[idx].data.pos;
        let r_cell = world_to_cell(r_pos);

        // 1. Perceive sheltering civilians in CollisionWorld + check line-of-sight around corners.
        self.sense_buf.clear();
        let _ = self.collision.query_shape_into(
            sense_shape,
            Pose2::from_translation(r_pos),
            civ_sensor_filter,
            &mut self.sense_buf,
        );
        self.stimuli_buf.clear();

        for &hit in self.sense_buf.iter().take(8) {
            let (tag, civ_idx) = decode_tag(hit.user_data);
            if tag != TAG_CIVILIAN {
                continue;
            }
            let Some(civ) = self.civilians.get(civ_idx) else {
                continue;
            };
            if civ.fsm.state() != CivilianState::Sheltering {
                continue;
            }
            let los = has_line_of_sight(&self.collision, r_pos, civ.data.pos, solid_filter);
            let c_cell = world_to_cell(civ.data.pos);
            let dist = r_pos.distance(civ.data.pos);
            if los || dist <= 112.0 {
                self.stimuli_buf.push(Stimulus {
                    subject: SubjectId(hit.collider.raw()),
                    channel: if los { SenseChannel::Sight } else { SenseChannel::Sound },
                    position: Coord2::new(c_cell.x, c_cell.y),
                    payload: EvacuationStimulus::DistressSignal {
                        in_hazard: civ.data.in_hazard,
                        trapped: civ.data.trapped,
                    },
                    intensity: if los { 100 } else { 65 },
                });
            }
        }

        // 2. Read unread distress beacons from EventBus via per-rescuer EventCursor.
        let unread = self.distress_bus.read_by_priority(&mut self.rescuers[idx].event_cursor);
        for ev in unread.into_iter().take(8) {
            self.stimuli_buf.push(Stimulus {
                subject: SubjectId(u64::from(ev.payload.civilian_id) | (1_u64 << 48)),
                channel: SenseChannel::Signal,
                position: Coord2::new(ev.payload.cell.x, ev.payload.cell.y),
                payload: EvacuationStimulus::DistressSignal {
                    in_hazard: ev.payload.in_hazard,
                    trapped: ev.payload.trapped,
                },
                intensity: u32::from(ev.priority),
            });
        }

        let snapshot =
            PerceptionSnapshot::collect(self.epoch, self.tick, self.stimuli_buf.drain(..), &|s: &Stimulus<
                Coord2,
                EvacuationStimulus,
            >| {
                s.intensity > 0
            });

        let nav_ref = &self.nav;
        let civilians_ref = &self.civilians;
        let _ = self.rescuers[idx].memory.ingest(
            &snapshot,
            |_| MEMORY_TTL_TICKS,
            |fact: &MemoryFact<Coord2, EvacuationStimulus>| {
                let fcell = Cell::new(fact.position.x, fact.position.y);
                let near_me = r_cell.chebyshev(fcell) <= 4;
                if !near_me {
                    return false;
                }
                !civilians_ref.iter().any(|c| {
                    c.fsm.state() == CivilianState::Sheltering && world_to_cell(c.data.pos).chebyshev(fcell) <= 3
                })
            },
        );

        // 3. Pick nearest non-trapped distress location from rescuer memory or shared Blackboard.
        let mut best_distress: Option<(u64, Cell)> = None;
        for fact in self.rescuers[idx].memory.facts() {
            if let EvacuationStimulus::DistressSignal { trapped: false, .. } = fact.payload {
                let c = Cell::new(fact.position.x, fact.position.y);
                if nav_ref.can_stand(c, AgentFootprint::UNIT) {
                    let d = r_cell.manhattan(c);
                    let better = best_distress
                        .is_none_or(|(bd, bc)| d < bd || (d == bd && c.row_major_key() < bc.row_major_key()));
                    if better {
                        best_distress = Some((d, c));
                    }
                }
            }
        }
        if best_distress.is_none() {
            for (_, ev) in self.distress_board.iter(self.tick) {
                if !ev.trapped && nav_ref.can_stand(ev.cell, AgentFootprint::UNIT) {
                    let d = r_cell.manhattan(ev.cell);
                    let better = best_distress
                        .is_none_or(|(bd, bc)| d < bd || (d == bd && ev.cell.row_major_key() < bc.row_major_key()));
                    if better {
                        best_distress = Some((d, ev.cell));
                    }
                }
            }
        }
        self.rescuers[idx].data.target_distress = best_distress.map(|(_, c)| c);

        // 4. Select debris barricade target using `select_with_hysteresis`.
        let prev_target = self.rescuers[idx].data.target_barricade.filter(|&b| self.barricades[b].handle.is_some());
        if let Some(prev) = prev_target {
            assigned_counts[prev] = assigned_counts[prev].saturating_sub(1);
        }

        let has_reachable_distress = self.rescuers[idx].data.target_distress.is_some();
        self.option_buf.clear();
        for (b_idx, b) in self.barricades.iter().enumerate() {
            if b.handle.is_none() {
                continue;
            }
            if has_reachable_distress && assigned_counts[b_idx] >= 2 {
                continue;
            }
            let center = Cell::new(
                b.footprint.origin.x + i32::from(b.footprint.width) / 2,
                b.footprint.origin.y + i32::from(b.footprint.height) / 2,
            );
            let dist = r_cell.manhattan(center) as i64;
            let band = i32::from(b.spec.seals_refuge);
            let score = 10_000_i64
                .saturating_sub(dist.saturating_mul(32))
                .saturating_sub(i64::from(assigned_counts[b_idx]).saturating_mul(240));
            self.option_buf.push(ScoredOption::with_band(b_idx, band, score));
        }

        let chosen = select_with_hysteresis(prev_target, 180, &self.option_buf);
        self.rescuers[idx].data.target_barricade = chosen;
        if let Some(b_idx) = chosen {
            assigned_counts[b_idx] += 1;
        }
    }

    fn activate_aftershock_barricades(&mut self) {
        let mut to_activate = Vec::new();
        let mut deltas = Vec::new();
        for (i, b) in self.barricades.iter().enumerate() {
            if b.spec.aftershock_only && b.handle.is_none() {
                to_activate.push(i);
                deltas.push(ObstacleDelta { footprint: b.footprint, op: ObstacleOp::AddBlocker });
            }
        }
        if to_activate.is_empty() {
            return;
        }
        self.nav.apply_deltas(&deltas).expect("valid aftershock barricade deltas");

        // Relocate any actor inside a collapsing doorway to the nearest clear cell before spawning solids.
        let rescuer_shape = Self::rescuer_shape();
        let civ_shape = Self::civilian_shape();
        for &b_idx in &to_activate {
            let expanded = footprint_to_aabb(self.barricades[b_idx].footprint)
                .expand(ACTOR_PUSH_MARGIN)
                .expect("valid expanded barricade AABB");
            for r_idx in 0..self.rescuers.len() {
                if expanded.contains_point(self.rescuers[r_idx].data.pos) {
                    let safe = self.find_safe_relocation(self.rescuers[r_idx].data.pos, rescuer_shape);
                    self.rescuers[r_idx].data.pos = safe;
                    self.rescuers[r_idx].data.path = None;
                    self.rescuers[r_idx].data.path_cursor = 0;
                    let handle = self.rescuers[r_idx].collider;
                    let _ = self.collision.set_pose_handle(handle, Pose2::from_translation(safe));
                }
            }
            for c_idx in 0..self.civilians.len() {
                if self.civilians[c_idx].fsm.state() != CivilianState::Evacuated
                    && expanded.contains_point(self.civilians[c_idx].data.pos)
                {
                    let safe = self.find_safe_relocation(self.civilians[c_idx].data.pos, civ_shape);
                    self.civilians[c_idx].data.pos = safe;
                    if let Some(handle) = self.civilians[c_idx].distress_collider {
                        let _ = self.collision.set_pose_handle(handle, Pose2::from_translation(safe));
                    }
                }
            }
        }

        for &b_idx in &to_activate {
            let b = &mut self.barricades[b_idx];
            let aabb = footprint_to_aabb(b.footprint);
            let shape = Shape::box_half_extents(aabb.half_extents()).expect("valid barricade box");
            let handle = spawn_collider_in(
                &mut self.collision,
                &mut self.next_collider_index,
                self.epoch,
                shape,
                Pose2::from_translation(aabb.center()),
                CollisionFilter::new(LAYER_DEBRIS, ACTOR_LAYERS),
                ColliderKind::Solid,
                encode_tag(TAG_DEBRIS, b_idx),
            )
            .expect("spawn aftershock barricade");
            b.handle = Some(handle);
            b.work_remaining = DEBRIS_CLEAR_TICKS;
            b.cleared = false;
        }
    }

    fn sync_hazards(&mut self) {
        let mut deltas = Vec::new();
        for (i, hz) in self.hazards.iter_mut().enumerate() {
            if let Some((old_fp, old_pen)) = hz.applied_nav.take() {
                deltas.push(ObstacleDelta { footprint: old_fp, op: ObstacleOp::RemoveCostPenalty(old_pen) });
            }

            let target_cells = if self.aftershock {
                hz.spec.aftershock_radius_cells + u16::from(self.hazard_pulse_phase)
            } else {
                hz.spec.base_radius_cells
            };

            if target_cells == 0 {
                if let Some(handle) = hz.handle.take() {
                    let _ = despawn_collider_in(&mut self.collision, handle);
                }
                hz.radius_world = 0.0;
                continue;
            }

            let radius_world = f64::from(target_cells) * CELL_SCALE_F;
            let shape = Shape::circle(radius_world).expect("positive hazard radius");
            if let Some(handle) = hz.handle {
                let _ = self.collision.set_shape_handle(handle, shape);
            } else {
                let handle = spawn_collider_in(
                    &mut self.collision,
                    &mut self.next_collider_index,
                    self.epoch,
                    shape,
                    Pose2::from_translation(cell_center(hz.spec.center)),
                    CollisionFilter::new(LAYER_HAZARD, ACTOR_LAYERS),
                    ColliderKind::Sensor,
                    encode_tag(TAG_HAZARD, i),
                )
                .expect("spawn hazard sensor");
                hz.handle = Some(handle);
            }
            hz.radius_world = radius_world;

            let fp = hazard_footprint(hz.spec.center, target_cells);
            let penalty = if self.aftershock { AFTERSHOCK_HAZARD_PENALTY } else { BASELINE_HAZARD_PENALTY };
            deltas.push(ObstacleDelta { footprint: fp, op: ObstacleOp::AddCostPenalty(penalty) });
            hz.applied_nav = Some((fp, penalty));
        }
        if !deltas.is_empty() {
            self.nav.apply_deltas(&deltas).expect("valid hazard penalty deltas");
        }
    }

    fn rebuild_field(&mut self) {
        self.field.copy_from_slice(&self.static_field);
        let size = self.nav.size();

        for b in &self.barricades {
            if b.handle.is_some() {
                for cell in b.footprint.cells() {
                    if let Some(idx) = size.index_of(cell) {
                        self.field[idx] |= FIELD_DEBRIS;
                    }
                }
            }
        }

        for hz in &self.hazards {
            if let Some((fp, _)) = hz.applied_nav {
                let r2 = hz.radius_world * hz.radius_world;
                let center = cell_center(hz.spec.center);
                for cell in fp.cells() {
                    if cell_center(cell).distance_squared(center) <= r2
                        && let Some(idx) = size.index_of(cell)
                    {
                        self.field[idx] |= FIELD_HAZARD;
                    }
                }
            }
        }

        for civ in &self.civilians {
            let state = civ.fsm.state();
            if state == CivilianState::Evacuated {
                continue;
            }
            let cell = world_to_cell(civ.data.pos);
            if let Some(idx) = size.index_of(cell) {
                let weight: u8 = if state == CivilianState::Sheltering { 2 } else { 1 };
                let cur = self.field[idx] >> 4;
                let next = cur.saturating_add(weight).min(15);
                self.field[idx] = (self.field[idx] & 0x0F) | (next << 4);
            }
        }
    }

    fn is_exit_cell(&self, cell: Cell) -> bool {
        self.exit_footprints.iter().any(|fp| fp.contains(cell))
    }

    fn collect_spawn_cells(
        &mut self,
        anchor: Cell,
        max_radius: i32,
        bounds: Option<Footprint>,
        shape: Shape,
    ) -> Vec<Cell> {
        let solid_filter = QueryFilter::solids(SOLID_OBSTACLES);
        let mut cells = Vec::new();
        for radius in 0_i32..=max_radius {
            for dy in -radius..=radius {
                for dx in -radius..=radius {
                    if dx.abs().max(dy.abs()) != radius {
                        continue;
                    }
                    let cell = Cell::new(anchor.x + dx, anchor.y + dy);
                    if let Some(fp) = bounds
                        && !fp.contains(cell)
                    {
                        continue;
                    }
                    if !self.nav.can_stand(cell, AgentFootprint::UNIT) || self.is_exit_cell(cell) {
                        continue;
                    }
                    let center = cell_center(cell);
                    self.overlap_buf.clear();
                    let ok = self
                        .collision
                        .query_shape_into(shape, Pose2::from_translation(center), solid_filter, &mut self.overlap_buf)
                        .is_ok()
                        && self.overlap_buf.is_empty();
                    if ok {
                        cells.push(cell);
                    }
                }
            }
        }
        cells
    }

    fn find_safe_relocation(&mut self, from: Vec2, shape: Shape) -> Vec2 {
        let anchor = world_to_cell(from);
        let solid_filter = QueryFilter::solids(SOLID_OBSTACLES);
        for radius in 1_i32..=12 {
            for dy in -radius..=radius {
                for dx in -radius..=radius {
                    if dx.abs().max(dy.abs()) != radius {
                        continue;
                    }
                    let cell = Cell::new(anchor.x + dx, anchor.y + dy);
                    if !self.nav.can_stand(cell, AgentFootprint::UNIT) || self.is_exit_cell(cell) {
                        continue;
                    }
                    let candidate = cell_center(cell);
                    self.overlap_buf.clear();
                    let ok = self
                        .collision
                        .query_shape_into(
                            shape,
                            Pose2::from_translation(candidate),
                            solid_filter,
                            &mut self.overlap_buf,
                        )
                        .is_ok()
                        && self.overlap_buf.is_empty();
                    if ok {
                        return candidate;
                    }
                }
            }
        }
        from
    }
}

/// Deterministic civilian spawn anchors near outer corridors, central concourse, and sealed refuges.
const CIVILIAN_OUTER_ANCHORS: [Cell; 4] = [
    Cell::new(64, 12),  // North corridor near North exit
    Cell::new(64, 116), // South corridor near South exit
    Cell::new(14, 64),  // West corridor near West exit
    Cell::new(114, 64), // East corridor near East exit
];

const CIVILIAN_CENTRAL_ANCHORS: [Cell; 6] = [
    Cell::new(64, 64), // Central atrium (hit by aftershock smoke)
    Cell::new(64, 58), // North atrium
    Cell::new(64, 70), // South atrium
    Cell::new(48, 64), // West inner concourse
    Cell::new(80, 64), // East inner concourse
    Cell::new(30, 30), // NW wing hall
];

const CIVILIAN_REFUGE_BOUNDS: [(Cell, i32, i32, u16, u16); 2] = [
    (Cell::new(12, 46), 8, 42, 8, 10),    // Sealed NW refuge chamber interior
    (Cell::new(116, 80), 112, 76, 8, 10), // Sealed SE refuge chamber interior
];

fn pick_spawn_pos(pool: &[Cell], fallback: Cell, rank: usize, max_offset: f64) -> Vec2 {
    const SUB_OFFSETS: [(f64, f64); 9] = [
        (0.0, 0.0),
        (-1.0, -1.0),
        (1.0, -1.0),
        (-1.0, 1.0),
        (1.0, 1.0),
        (0.0, -1.0),
        (0.0, 1.0),
        (-1.0, 0.0),
        (1.0, 0.0),
    ];
    let cell = if pool.is_empty() { fallback } else { pool[rank % pool.len()] };
    let (ox, oy) = SUB_OFFSETS[(rank / pool.len().max(1)) % SUB_OFFSETS.len()];
    clamp_world_pos(cell_center(cell) + Vec2::new(ox * max_offset, oy * max_offset))
}

fn build_rescuer_tree() -> BehaviorTree<RescuerCond, RescuerAction> {
    let mut b = BtBuilder::new();
    let order_action = b.action(RescuerAction::FollowPlayerOrder);
    let order_branch = b.guard(RescuerCond::HasPlayerOrder, order_action);

    let debris_action = b.action(RescuerAction::ClearDebris);
    let debris_branch = b.guard(RescuerCond::HasDebrisTarget, debris_action);

    let distress_action = b.action(RescuerAction::RespondToDistress);
    let distress_branch = b.guard(RescuerCond::HasDistressOrCivilianTarget, distress_action);

    let patrol_action = b.action(RescuerAction::PatrolCorridors);

    let root = b.reactive_selector([order_branch, debris_branch, distress_branch, patrol_action]);
    b.build(root).expect("static rescuer behavior tree is valid")
}

fn safe_slide_step(
    collision: &CollisionWorld,
    shape: Shape,
    origin: Vec2,
    motion: Vec2,
    filter: QueryFilter,
    overlap_buf: &mut Vec<OverlapHit>,
) -> Vec2 {
    let start_pose = Pose2::from_translation(origin);
    // First check fast unobstructed sweep; slide along blocking walls/debris on hit.
    let candidate = match collision.sweep_first(shape, start_pose, motion, filter, InitialOverlapPolicy::ReportAtZero) {
        Ok(None) => clamp_world_pos(origin + motion),
        Ok(Some(_)) => match slide_move(collision, shape, start_pose, motion, filter, SLIDE_CONFIG) {
            Ok(res) => clamp_world_pos(res.pose.translation),
            Err(_) => return origin,
        },
        Err(_) => return origin,
    };

    overlap_buf.clear();
    let clear = collision.query_shape_into(shape, Pose2::from_translation(candidate), filter, overlap_buf).is_ok()
        && overlap_buf.is_empty();
    if clear { candidate } else { origin }
}

fn has_line_of_sight(collision: &CollisionWorld, from: Vec2, to: Vec2, solid_filter: QueryFilter) -> bool {
    match Ray::from_segment(from, to) {
        Ok((ray, dist)) => collision
            .raycast_first(ray, dist, solid_filter, InitialOverlapPolicy::ReportAtZero)
            .ok()
            .flatten()
            .is_none(),
        Err(_) => true,
    }
}

fn desired_velocity_toward(from: Vec2, to: Vec2, max_speed: i32) -> Point {
    if max_speed <= 0 {
        return Point::new(0, 0);
    }
    let delta = to - from;
    let dist = delta.length();
    if dist < 1e-6 {
        return Point::new(0, 0);
    }
    let step = dist.min(f64::from(max_speed));
    let scale = step / dist;
    let mut vx = (delta.x * scale).round() as i32;
    let mut vy = (delta.y * scale).round() as i32;
    if vx == 0 && vy == 0 {
        if delta.x.abs() >= delta.y.abs() {
            vx = if delta.x > 0.0 { 1 } else { -1 };
        } else {
            vy = if delta.y > 0.0 { 1 } else { -1 };
        }
    }
    let limit = max_speed * max_speed;
    while vx * vx + vy * vy > limit {
        if vx.abs() >= vy.abs() {
            vx -= vx.signum();
        } else {
            vy -= vy.signum();
        }
    }
    Point::new(vx, vy)
}

fn clamp_vec_length(v: Vec2, max_len: f64) -> Vec2 {
    let len_sq = v.length_squared();
    if len_sq <= max_len * max_len { v } else { v * (max_len / len_sq.sqrt()) }
}

fn clamp_world_pos(pos: Vec2) -> Vec2 {
    Vec2::new(pos.x.clamp(MIN_WORLD_COORD, MAX_WORLD_COORD), pos.y.clamp(MIN_WORLD_COORD, MAX_WORLD_COORD))
}

fn quantize_point(pos: Vec2) -> Point {
    let x = (pos.x.round() as i32).clamp(MIN_WORLD_COORD as i32, MAX_WORLD_COORD as i32);
    let y = (pos.y.round() as i32).clamp(MIN_WORLD_COORD as i32, MAX_WORLD_COORD as i32);
    Point::new(x, y)
}

fn world_to_cell(pos: Vec2) -> Cell {
    let cx = (pos.x / CELL_SCALE_F).floor() as i32;
    let cy = (pos.y / CELL_SCALE_F).floor() as i32;
    Cell::new(cx.clamp(0, GRID_DIM as i32 - 1), cy.clamp(0, GRID_DIM as i32 - 1))
}

fn cell_center(cell: Cell) -> Vec2 {
    Vec2::new(
        f64::from(cell.x) * CELL_SCALE_F + CELL_SCALE_F * 0.5,
        f64::from(cell.y) * CELL_SCALE_F + CELL_SCALE_F * 0.5,
    )
}

fn footprint_to_aabb(fp: Footprint) -> Aabb {
    let min = Vec2::new(f64::from(fp.origin.x) * CELL_SCALE_F, f64::from(fp.origin.y) * CELL_SCALE_F);
    let max = Vec2::new(
        f64::from(fp.origin.x + i32::from(fp.width)) * CELL_SCALE_F,
        f64::from(fp.origin.y + i32::from(fp.height)) * CELL_SCALE_F,
    );
    Aabb::new(min, max).expect("non-empty grid footprint AABB")
}

fn hazard_footprint(center: Cell, radius_cells: u16) -> Footprint {
    let r = i32::from(radius_cells);
    let x0 = (center.x - r).clamp(2, GRID_DIM as i32 - 3);
    let y0 = (center.y - r).clamp(2, GRID_DIM as i32 - 3);
    let x1 = (center.x + r + 1).clamp(x0 + 1, GRID_DIM as i32 - 2);
    let y1 = (center.y + r + 1).clamp(y0 + 1, GRID_DIM as i32 - 2);
    Footprint::new(Cell::new(x0, y0), (x1 - x0) as u16, (y1 - y0) as u16).expect("clamped hazard footprint")
}

const fn encode_tag(tag: u64, index: usize) -> u64 {
    (tag << TAG_SHIFT) | ((index as u64) & TAG_MASK)
}

const fn decode_tag(user_data: u64) -> (u64, usize) {
    (user_data >> TAG_SHIFT, (user_data & TAG_MASK) as usize)
}

fn canonical_bits(v: f64) -> u64 {
    (if v == 0.0 { 0.0 } else { v }).to_bits()
}

fn mix_stimulus(h: &mut Hasher64, s: &EvacuationStimulus) {
    match *s {
        EvacuationStimulus::ExitZone { exit_id } => {
            h.mix_u8(1);
            h.mix_u8(exit_id);
        }
        EvacuationStimulus::SmokeHazard { hazard_id, severe } => {
            h.mix_u8(2);
            h.mix_u8(hazard_id);
            h.mix_bool(severe);
        }
        EvacuationStimulus::RescuerNearby { line_of_sight } => {
            h.mix_u8(3);
            h.mix_bool(line_of_sight);
        }
        EvacuationStimulus::DistressSignal { in_hazard, trapped } => {
            h.mix_u8(4);
            h.mix_bool(in_hazard);
            h.mix_bool(trapped);
        }
    }
}
