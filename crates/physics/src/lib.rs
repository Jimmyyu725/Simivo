//! Deterministic 2D collision shapes, layer filtering, overlap, raycast, sweep and kinematic queries.
//!
//! This crate is independent of any game genre, renderer, windowing system, or wall-clock time.
//!
//! ## Coordinate, Interval, and Tolerance Conventions (ABI v1)
//!
//! - **Coordinates**: Host-defined 2D Euclidean `f64` plane `(x, y)` (losslessly represents all `i32`
//!   grid coordinates). No Y-up or Y-down bias is assumed.
//! - **Closed intervals**: Point containment (`dist^2 <= r^2`, `min <= p <= max`), pairwise overlap
//!   (grazing boundary contact yields `depth == 0.0`), raycast `[0.0, max_toi]`, and sweep `[0.0, 1.0]`
//!   are all **closed** intervals. Exact tangent rays and vertex-grazing hits within the closed range
//!   are deterministic hits.
//! - **Canonical normals**:
//!   - Surface normals are unit length (`|n| == 1.0` within `f64` precision).
//!   - For `Contact` under exact concentric/degenerate overlap where direction is undefined, the
//!     canonical outward normal is [`Vec2::X`] `(1.0, 0.0)` so `normal * depth` always separates cleanly.
//!   - For [`RayHit`] with `started_overlapping == true` under [`InitialOverlapPolicy::ReportAtZero`],
//!     `toi == 0.0`, `point == ray.origin()`, and `normal == Vec2::ZERO`.
//! - **Canonical hit ordering**:
//!   - Overlap & contact queries: strictly ascending [`ColliderId`].
//!   - Raycast & sweep queries: ascending canonical `toi` (`-0.0` normalized to `+0.0`), tie-broken
//!     by ascending [`ColliderId`]. `*_first` is guaranteed to equal the first element of `*_all`.
//!   - Pairwise overlaps: strictly ascending `(a, b)` with `a < b`.
//! - **Generational handles**: [`ColliderHandle`] pairs `world_generation` with a generational
//!   [`ColliderId`]; despawned or cross-reset handles are always rejected with [`PhysicsError::StaleHandle`].

#![forbid(unsafe_code)]

mod broadphase;
pub mod cast;
mod error;
mod filter;
pub mod kinematic;
mod math;
pub mod narrowphase;
mod query;
mod shape;
mod world;

/// Public ABI version for `simivo-physics`.
pub const API_VERSION: u32 = 1;

/// Threshold below which cross-product denominators are treated as parallel (`1e-12`).
pub const PARALLEL_EPSILON: f64 = 1e-12;

/// Tolerance for quadratic/discriminant grazing snap and tangent consistency (`1e-12`).
pub const GEOMETRY_EPSILON: f64 = 1e-12;

/// Convergence tolerance for iterative conservative-advancement sweeps (`1e-9`).
pub const SWEEP_TOI_EPSILON: f64 = 1e-9;

pub use cast::{raycast_shape, sweep_shape};
pub use error::PhysicsError;
pub use filter::{ColliderKind, CollisionFilter, LayerMask, QueryFilter};
pub use kinematic::slide_move;
pub use math::{Pose2, Rot2, Vec2};
pub use narrowphase::{closest_point, contact, contains_point, overlaps, shape_aabb};
pub use query::{
    Contact, ContactHit, ContactPair, InitialOverlapPolicy, OverlapHit, Ray, RayHit, ShapeRayHit, ShapeSweepHit,
    SlideConfig, SlideResult, SweepHit, cmp_ray_hits, cmp_sweep_hits,
};
pub use shape::{Aabb, Collider, ColliderHandle, ColliderId, Shape};
pub use world::{CollisionWorld, DEFAULT_CELL_SIZE};
