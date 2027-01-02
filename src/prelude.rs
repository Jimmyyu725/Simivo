//! Unified Simivo prelude for single-dependency application code.
//!
//! Importing `simivo::prelude::*` exposes stable math types, high-level orbital and camera APIs,
//! foundational terrain traits, and the optional headless runtime without requiring callers to
//! depend directly on `glam` or Bevy crates.
//!
//! With another engine's prelude in scope, import `simivo::core::Schedule` explicitly
//! or alias it to distinguish the fixed-step scheduler from a backend schedule.

pub use crate::core::{AdvanceReport, Module, Schedule, ScheduleError, Tick};

// Keep weighted edges distinct from the traffic model's single-lane roads.
pub use crate::navigation::{
    AgentFootprint, AvoidanceAgent, AvoidanceConfig, AvoidanceResult, Cell, CellCost, DeltaReceipt, FlowField,
    FlowFieldCache, FlowSample, FlowSpec, FlowStatus, Footprint, GoalRegion, GridCrowdConfig, GridSize, GridStepAction,
    GridStepAgent, GridStepDecision, GroupAgentOrigin, GroupSlotAssignment, InvalidationPolicy, LocalAvoidance,
    NAVIGATION_API_VERSION, NavEpoch, NavError, NavGrid, NavPath, NavRevision, ObstacleDelta, ObstacleOp, PathFailure,
    PathOutcome, PathRequest, PathScratch, PlanStatus, ReachMetric, ReplanReason, StartPolicy, TieBreak, Topology,
    assign_group_slots, find_path, replan_if_needed, resolve_grid_crowd, validate_path,
};
pub use crate::save::{
    CommandQueueState, DEFAULT_MAX_SAVE_BYTES, DelayedEvent, DelayedEventQueue, DeterministicRng, EntityRemapTable,
    LoadedSave, MigrationRegistry, QueuedCommand, RawSave, RemapEntities, RngState, SAVE_API_VERSION,
    SAVE_ENVELOPE_VERSION, SAVE_MAGIC, SaveError, SaveHeader, SaveMeta, SaveReceipt, SimClockState, decode_save,
    decode_save_raw, encode_save, load_from_file, read_save_file, remap_checked, save_to_file, sha256_bytes,
    sha256_hex, write_save_atomic,
};
pub use crate::scene::{
    EntityGen, EntitySlot, HandleTable, MAX_SCENE_ID_LEN, SCENE_API_VERSION, SceneDescriptor, SceneError, SceneEvent,
    SceneEventKind, SceneGeneration, SceneHandle, SceneId, SceneInstance, SceneLifecycleState, SceneManager,
    SceneQueue, SceneRegistry, SceneTransitionKind, ScopedHandle,
};
pub use crate::spatial::{Point, PointGrid, Road as RoadEdge, RoadNetwork, Route, RouteTree, SpatialError};
pub use crate::traffic::{Mode as TrafficMode, Traffic, TrafficError, Vehicle};

// Stable math types and floating-origin rebasing.
pub use crate::math::{
    DMat3, DMat4, DQuat, DVec2, DVec3, DVec4, FloatingOrigin, IVec2, IVec3, Mat3, Mat4, Quat, UVec2, UVec3, Vec2, Vec3,
    Vec4, dvec2, dvec3, dvec4, ivec2, ivec3, uvec2, uvec3, vec2, vec3, vec4,
};

// Orbital mechanics: high-level native API and core value types.
pub use crate::orbit::{
    BurnAxes, Conic, Elements, Encounter, Entry, EscapeTrajectory, Maneuver, Orbit, OrbitError, OrbitState, Transfer,
};

// Large-world cameras: high-level native API and core viewing primitives.
// Note: low-level `simivo::camera::Camera` stays under `simivo::camera` to avoid colliding with
// Bevy's `Camera` component.
pub use crate::camera::{CameraError, CameraFrame, CameraRig, Lens, ProjectedPoint, View, WorldRay};

// Planetary terrain core descriptors.
pub use crate::planet::{Relief, Skin, Stone, tree::Globe};

// Low-level ECS and plugin types stay under simivo::bevy.
#[cfg(feature = "bevy")]
pub use crate::runtime::{
    PlanetConfig, PlanetError, PlanetFrame, PlanetRuntime, PlanetSea, PlanetStats, PlanetWorkers, TerrainTile,
};
