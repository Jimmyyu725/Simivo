//! Deterministic 2D collision shapes, layer filtering, overlap, raycast, sweep, kinematic queries,
//! and 2D rigid-body dynamics with contact response, events, and versioned snapshots.
//!
//! This crate is independent of any game genre, renderer, windowing system, audio device,
//! or wall-clock time.
//!
//! ## Coordinate, Interval, and Tolerance Conventions
//!
//! - **Coordinates**: Host-defined 2D Euclidean `f64` plane `(x, y)` (losslessly represents all `i32`
//!   grid coordinates). No Y-up or Y-down bias is assumed; gravity is an explicit [`Vec2`].
//! - **Closed intervals**: Point containment (`dist^2 <= r^2`, `min <= p <= max`), pairwise overlap
//!   (grazing boundary contact yields `depth == 0.0`), raycast `[0.0, max_toi]`, and sweep `[0.0, 1.0]`
//!   are all **closed** intervals. Exact tangent rays and vertex-grazing hits within the closed range
//!   are deterministic hits.
//! - **Canonical normals**:
//!   - Surface normals are unit length (`|n| == 1.0` within `f64` precision).
//!   - For `Contact` / [`ContactManifold`] under exact concentric/degenerate overlap where direction
//!     is undefined, the canonical outward normal is [`Vec2::X`] `(1.0, 0.0)` so `normal * depth`
//!     always separates cleanly.
//!   - For [`RayHit`] with `started_overlapping == true` under [`InitialOverlapPolicy::ReportAtZero`],
//!     `toi == 0.0`, `point == ray.origin()`, and `normal == Vec2::ZERO`.
//! - **Canonical ordering**:
//!   - Overlap & contact queries: strictly ascending [`ColliderId`].
//!   - Raycast & sweep queries: ascending canonical `toi` (`-0.0` normalized to `+0.0`), tie-broken
//!     by ascending [`ColliderId`]. `*_first` is guaranteed to equal the first element of `*_all`.
//!   - Pairwise overlaps & [`CollisionEvent`]s: strictly ascending `(a, b)` with `a < b`.
//!   - [`SensorEvent`]s: strictly ascending `(sensor, other)`.
//! - **Generational handles**: [`ColliderHandle`] and [`BodyHandle`] pair `world_generation` with
//!   generational identifiers; despawned or cross-reset handles are always rejected with
//!   [`PhysicsError::StaleHandle`] / [`PhysicsError::StaleBodyHandle`].
//! - **Cross-platform determinism**: Pure IEEE-754 `f64` arithmetic and pure-Rust polynomial
//!   trigonometry (zero platform `libm` calls, zero `HashMap`/`HashSet`, zero `unsafe`).

#![forbid(unsafe_code)]

pub mod body;
mod broadphase;
pub mod cast;
mod error;
mod filter;
pub mod kinematic;
pub mod manifold;
mod math;
pub mod narrowphase;
pub mod physics_world;
mod query;
mod shape;
pub mod snapshot;
pub mod solver;
mod world;

/// Public ABI version for `simivo-physics` collision query primitives (R7 compatible).
pub const API_VERSION: u32 = 1;

/// Public ABI version for `simivo-physics` 2D rigid-body simulation and snapshots (R8).
pub const RIGID_BODY_API_VERSION: u32 = 1;

/// Threshold below which cross-product denominators are treated as parallel (`1e-12`).
pub const PARALLEL_EPSILON: f64 = 1e-12;

/// Tolerance for quadratic/discriminant grazing snap and tangent consistency (`1e-12`).
pub const GEOMETRY_EPSILON: f64 = 1e-12;

/// Convergence tolerance for iterative conservative-advancement sweeps (`1e-9`).
pub const SWEEP_TOI_EPSILON: f64 = 1e-9;

pub use body::{BodyHandle, BodyId, BodyType, CombineRule, MassProperties, Material, RigidBody, RigidBodyDesc};
pub use cast::{raycast_shape, sweep_shape};
pub use error::{PhysicsError, SnapshotErrorKind};
pub use filter::{ColliderKind, CollisionFilter, LayerMask, QueryFilter};
pub use kinematic::slide_move;
pub use manifold::{ContactManifold, ManifoldPoint, contact_manifold};
pub use math::{Pose2, Rot2, Vec2};
pub use narrowphase::{closest_point, contact, contains_point, overlaps, shape_aabb};
pub use physics_world::{DEFAULT_FIXED_DT, PhysicsWorld};
pub use query::{
    Contact, ContactHit, ContactPair, InitialOverlapPolicy, OverlapHit, Ray, RayHit, ShapeRayHit, ShapeSweepHit,
    SlideConfig, SlideResult, SweepHit, cmp_ray_hits, cmp_sweep_hits,
};
pub use shape::{Aabb, Collider, ColliderHandle, ColliderId, Shape};
pub use snapshot::{PHYSICS_SNAPSHOT_VERSION, PhysicsSnapshot};
pub use solver::{CollisionEvent, CollisionEventKind, SensorEvent, SensorEventKind, SolverConfig, StepReport};
pub use world::{CollisionWorld, DEFAULT_CELL_SIZE};
