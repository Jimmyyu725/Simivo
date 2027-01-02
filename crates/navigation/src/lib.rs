//! Deterministic grid navigation, dynamic obstacle deltas, batched flow fields,
//! and crowd avoidance for Simivo.
//!
//! This crate depends only on `simivo-spatial` and the Rust standard library.
//! It contains no game-specific entity kinds, factions, fog-of-war rules, or
//! wall-clock reads; callers supply whatever obstacle view applies to their world.

#![forbid(unsafe_code)]

mod avoidance;
mod flow;
mod formation;
mod grid;
mod path;
mod types;

pub use avoidance::{LocalAvoidance, resolve_grid_crowd};
pub use flow::{FlowField, FlowFieldCache};
pub use formation::assign_group_slots;
pub use grid::NavGrid;
pub use path::{PathScratch, find_path, replan_if_needed, validate_path};
pub use types::{
    AgentFootprint, AvoidanceAgent, AvoidanceConfig, AvoidanceResult, Cell, CellCost, DeltaReceipt, FlowSample,
    FlowSpec, FlowStatus, Footprint, GoalRegion, GridCrowdConfig, GridSize, GridStepAction, GridStepAgent,
    GridStepDecision, GroupAgentOrigin, GroupSlotAssignment, InvalidationPolicy, MAX_CELL_COST, MAX_NAV_CELLS,
    NAVIGATION_API_VERSION, NavEpoch, NavError, NavPath, NavRevision, OCTILE_CARDINAL_SCALE, OCTILE_DIAGONAL_SCALE,
    ObstacleDelta, ObstacleOp, PathFailure, PathOutcome, PathRequest, PlanStatus, Point, ReachMetric, ReplanReason,
    StartPolicy, TieBreak, Topology,
};
