//! Deterministic 2D collision world managing colliders and spatial queries.
//!
//! Implemented by P03 against the frozen `simivo-physics` v1 public signatures.

use crate::broadphase::Broadphase;
use crate::{
    Aabb, Collider, ColliderHandle, ColliderId, ColliderKind, CollisionFilter, ContactHit, ContactPair,
    InitialOverlapPolicy, OverlapHit, PhysicsError, Pose2, QueryFilter, Ray, RayHit, Shape, SweepHit, Vec2,
};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

/// Default spatial broadphase cell size in world units.
pub const DEFAULT_CELL_SIZE: f64 = 16.0;

/// Deterministic 2D collision query world.
///
/// All query methods borrow `&self` immutably (`Send + Sync`) and return results
/// strictly identical to an `O(N)` brute-force scan in canonical order:
/// - Overlap and contact queries: ascending [`ColliderId`].
/// - Raycast and sweep queries: ascending canonical `toi`, tie-broken by ascending [`ColliderId`].
/// - Pairwise overlaps: ascending `(a, b)` with `a < b`.
#[derive(Clone, Debug)]
pub struct CollisionWorld {
    world_generation: u64,
    colliders: BTreeMap<ColliderId, (Collider, Aabb)>,
    slot_generations: Vec<u32>,
    free_slots: BinaryHeap<Reverse<u32>>,
    broadphase: Broadphase,
}

impl Default for CollisionWorld {
    fn default() -> Self {
        Self::with_default_cell_size()
    }
}

impl CollisionWorld {
    pub fn new(cell_size: f64) -> Result<Self, PhysicsError> {
        Ok(Self {
            world_generation: 1,
            colliders: BTreeMap::new(),
            slot_generations: Vec::new(),
            free_slots: BinaryHeap::new(),
            broadphase: Broadphase::new(cell_size)?,
        })
    }

    pub fn with_default_cell_size() -> Self {
        Self::new(DEFAULT_CELL_SIZE).expect("default cell size is valid")
    }

    pub fn cell_size(&self) -> f64 {
        self.broadphase.cell_size()
    }

    /// Monotonic world generation (starts at `1`, incremented by [`Self::reset`]).
    pub fn world_generation(&self) -> u64 {
        self.world_generation
    }

    pub fn len(&self) -> usize {
        self.colliders.len()
    }

    pub fn is_empty(&self) -> bool {
        self.colliders.is_empty()
    }

    /// Remove all colliders without advancing [`Self::world_generation`].
    pub fn clear(&mut self) {
        self.colliders.clear();
        self.slot_generations.clear();
        self.free_slots.clear();
        self.broadphase.clear();
    }

    /// Remove all colliders and increment [`Self::world_generation`], invalidating every
    /// previously issued [`ColliderHandle`].
    pub fn reset(&mut self) -> Result<u64, PhysicsError> {
        let next = self.world_generation.checked_add(1).ok_or(PhysicsError::SlotExhausted)?;
        self.world_generation = next;
        self.clear();
        Ok(next)
    }

    pub fn contains(&self, id: ColliderId) -> bool {
        self.colliders.contains_key(&id)
    }

    pub fn get(&self, id: ColliderId) -> Option<&Collider> {
        self.colliders.get(&id).map(|(c, _)| c)
    }

    /// Return the live [`ColliderHandle`] for `id`, or `None` if `id` is not present.
    pub fn handle_for(&self, id: ColliderId) -> Option<ColliderHandle> {
        self.colliders.contains_key(&id).then_some(ColliderHandle::new(self.world_generation, id))
    }

    /// Return `true` iff `handle` matches this world's current generation and a live collider.
    pub fn is_handle_valid(&self, handle: ColliderHandle) -> bool {
        handle.world_generation == self.world_generation && self.colliders.contains_key(&handle.id)
    }

    /// Iterate all colliders in ascending [`ColliderId`] order.
    pub fn iter(&self) -> impl Iterator<Item = &Collider> {
        self.colliders.values().map(|(c, _)| c)
    }

    /// Spawn a collider using the world's deterministic generational slot allocator.
    ///
    /// Reused slots receive a strictly incremented 32-bit generation so stale handles
    /// can never reference or mutate a newly spawned collider occupying the same slot.
    pub fn spawn(
        &mut self,
        shape: Shape,
        pose: Pose2,
        filter: CollisionFilter,
        kind: ColliderKind,
        user_data: u64,
    ) -> Result<ColliderHandle, PhysicsError> {
        let _ = (shape, pose, filter, kind, user_data);
        todo!("P03 world implementation")
    }

    /// Despawn a collider by generational [`ColliderHandle`], returning [`PhysicsError::StaleHandle`]
    /// if the handle was already despawned or belongs to a prior world generation.
    pub fn despawn(&mut self, handle: ColliderHandle) -> Result<Collider, PhysicsError> {
        let _ = handle;
        todo!("P03 world implementation")
    }

    pub fn get_handle(&self, handle: ColliderHandle) -> Result<&Collider, PhysicsError> {
        if handle.world_generation != self.world_generation {
            return Err(PhysicsError::StaleHandle { handle });
        }
        self.get(handle.id).ok_or(PhysicsError::StaleHandle { handle })
    }

    pub fn set_pose_handle(&mut self, handle: ColliderHandle, pose: Pose2) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleHandle { handle });
        }
        self.set_pose(handle.id, pose)
    }

    pub fn set_shape_handle(&mut self, handle: ColliderHandle, shape: Shape) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleHandle { handle });
        }
        self.set_shape(handle.id, shape)
    }

    pub fn set_filter_handle(&mut self, handle: ColliderHandle, filter: CollisionFilter) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleHandle { handle });
        }
        self.set_filter(handle.id, filter)
    }

    pub fn set_enabled_handle(&mut self, handle: ColliderHandle, enabled: bool) -> Result<(), PhysicsError> {
        if !self.is_handle_valid(handle) {
            return Err(PhysicsError::StaleHandle { handle });
        }
        self.set_enabled(handle.id, enabled)
    }

    pub fn insert(&mut self, collider: Collider) -> Result<(), PhysicsError> {
        let _ = collider;
        todo!("P03 world implementation")
    }

    pub fn upsert(&mut self, collider: Collider) -> Result<Option<Collider>, PhysicsError> {
        let _ = collider;
        todo!("P03 world implementation")
    }

    pub fn remove(&mut self, id: ColliderId) -> Option<Collider> {
        let _ = id;
        todo!("P03 world implementation")
    }

    pub fn set_pose(&mut self, id: ColliderId, pose: Pose2) -> Result<(), PhysicsError> {
        let _ = (id, pose);
        todo!("P03 world implementation")
    }

    pub fn set_shape(&mut self, id: ColliderId, shape: Shape) -> Result<(), PhysicsError> {
        let _ = (id, shape);
        todo!("P03 world implementation")
    }

    pub fn set_filter(&mut self, id: ColliderId, filter: CollisionFilter) -> Result<(), PhysicsError> {
        let _ = (id, filter);
        todo!("P03 world implementation")
    }

    pub fn set_enabled(&mut self, id: ColliderId, enabled: bool) -> Result<(), PhysicsError> {
        let _ = (id, enabled);
        todo!("P03 world implementation")
    }

    /// Deterministic FNV-1a digest over `world_generation` and all colliders in ascending [`ColliderId`] order.
    ///
    /// Independent of insertion/removal history and broadphase bucket layout.
    pub fn digest(&self) -> u64 {
        todo!("P03 world implementation")
    }

    pub fn query_point(&self, point: Vec2, filter: QueryFilter) -> Result<Vec<OverlapHit>, PhysicsError> {
        let mut out = Vec::new();
        self.query_point_into(point, filter, &mut out)?;
        Ok(out)
    }

    pub fn query_point_into(
        &self,
        point: Vec2,
        filter: QueryFilter,
        out: &mut Vec<OverlapHit>,
    ) -> Result<(), PhysicsError> {
        let _ = (point, filter, out);
        todo!("P03 world implementation")
    }

    pub fn query_aabb(&self, aabb: Aabb, filter: QueryFilter) -> Result<Vec<OverlapHit>, PhysicsError> {
        let mut out = Vec::new();
        self.query_aabb_into(aabb, filter, &mut out)?;
        Ok(out)
    }

    pub fn query_aabb_into(
        &self,
        aabb: Aabb,
        filter: QueryFilter,
        out: &mut Vec<OverlapHit>,
    ) -> Result<(), PhysicsError> {
        let _ = (aabb, filter, out);
        todo!("P03 world implementation")
    }

    pub fn query_shape(&self, shape: Shape, pose: Pose2, filter: QueryFilter) -> Result<Vec<OverlapHit>, PhysicsError> {
        let mut out = Vec::new();
        self.query_shape_into(shape, pose, filter, &mut out)?;
        Ok(out)
    }

    pub fn query_shape_into(
        &self,
        shape: Shape,
        pose: Pose2,
        filter: QueryFilter,
        out: &mut Vec<OverlapHit>,
    ) -> Result<(), PhysicsError> {
        let _ = (shape, pose, filter, out);
        todo!("P03 world implementation")
    }

    pub fn query_contacts(
        &self,
        shape: Shape,
        pose: Pose2,
        filter: QueryFilter,
    ) -> Result<Vec<ContactHit>, PhysicsError> {
        let mut out = Vec::new();
        self.query_contacts_into(shape, pose, filter, &mut out)?;
        Ok(out)
    }

    pub fn query_contacts_into(
        &self,
        shape: Shape,
        pose: Pose2,
        filter: QueryFilter,
        out: &mut Vec<ContactHit>,
    ) -> Result<(), PhysicsError> {
        let _ = (shape, pose, filter, out);
        todo!("P03 world implementation")
    }

    /// Return all overlapping enabled pairs `(a < b)` whose [`CollisionFilter`]s interact.
    ///
    /// When `include_sensors` is `false`, pairs containing a sensor collider are skipped.
    /// Sorted strictly by ascending `(a, b)`.
    pub fn overlapping_pairs(&self, include_sensors: bool) -> Vec<ContactPair> {
        let mut out = Vec::new();
        self.overlapping_pairs_into(include_sensors, &mut out);
        out
    }

    pub fn overlapping_pairs_into(&self, include_sensors: bool, out: &mut Vec<ContactPair>) {
        let _ = (include_sensors, out);
        todo!("P03 world implementation")
    }

    pub fn raycast_first(
        &self,
        ray: Ray,
        max_toi: f64,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
    ) -> Result<Option<RayHit>, PhysicsError> {
        let _ = (ray, max_toi, filter, overlap);
        todo!("P03 world implementation")
    }

    pub fn raycast_all(
        &self,
        ray: Ray,
        max_toi: f64,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
    ) -> Result<Vec<RayHit>, PhysicsError> {
        let mut out = Vec::new();
        self.raycast_all_into(ray, max_toi, filter, overlap, &mut out)?;
        Ok(out)
    }

    pub fn raycast_all_into(
        &self,
        ray: Ray,
        max_toi: f64,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
        out: &mut Vec<RayHit>,
    ) -> Result<(), PhysicsError> {
        let _ = (ray, max_toi, filter, overlap, out);
        todo!("P03 world implementation")
    }

    pub fn sweep_first(
        &self,
        shape: Shape,
        pose: Pose2,
        motion: Vec2,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
    ) -> Result<Option<SweepHit>, PhysicsError> {
        let _ = (shape, pose, motion, filter, overlap);
        todo!("P03 world implementation")
    }

    pub fn sweep_all(
        &self,
        shape: Shape,
        pose: Pose2,
        motion: Vec2,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
    ) -> Result<Vec<SweepHit>, PhysicsError> {
        let mut out = Vec::new();
        self.sweep_all_into(shape, pose, motion, filter, overlap, &mut out)?;
        Ok(out)
    }

    pub fn sweep_all_into(
        &self,
        shape: Shape,
        pose: Pose2,
        motion: Vec2,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
        out: &mut Vec<SweepHit>,
    ) -> Result<(), PhysicsError> {
        let _ = (shape, pose, motion, filter, overlap, out);
        todo!("P03 world implementation")
    }
}
