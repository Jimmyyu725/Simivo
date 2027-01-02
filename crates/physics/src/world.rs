//! Deterministic 2D collision world managing colliders and spatial queries.
//!
//! Implemented by P03 against the frozen `simivo-physics` v1 public signatures.

use crate::broadphase::Broadphase;
use crate::math::{FNV_OFFSET, canonical_f64, hash_f64, hash_u64};
use crate::{
    Aabb, Collider, ColliderHandle, ColliderId, ColliderKind, CollisionFilter, ContactHit, ContactPair,
    InitialOverlapPolicy, OverlapHit, PhysicsError, Pose2, QueryFilter, Ray, RayHit, Shape, SweepHit, Vec2, cast,
    cmp_ray_hits, cmp_sweep_hits, narrowphase,
};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

/// Default spatial broadphase cell size in world units.
pub const DEFAULT_CELL_SIZE: f64 = 16.0;

#[inline]
fn conservative_pad(scale: f64) -> f64 {
    let scaled = if scale.is_finite() { scale * 1e-11 } else { 0.0 };
    scaled.max(crate::SWEEP_TOI_EPSILON * 4.0)
}

#[inline]
fn aabbs_intersect_padded(a: Aabb, b: Aabb) -> bool {
    let scale_a = a.min.x.abs().max(a.max.x.abs()).max(a.min.y.abs()).max(a.max.y.abs());
    let scale_b = b.min.x.abs().max(b.max.x.abs()).max(b.min.y.abs()).max(b.max.y.abs());
    let pad = conservative_pad(scale_a.max(scale_b).max(1.0));
    let overlap_x = a.min.x <= b.max.x + pad && a.max.x + pad >= b.min.x;
    let overlap_y = a.min.y <= b.max.y + pad && a.max.y + pad >= b.min.y;
    overlap_x && overlap_y
}

#[inline]
fn aabb_contains_aabb(outer: Aabb, inner: Aabb) -> bool {
    let contains_x = outer.min.x <= inner.min.x && inner.max.x <= outer.max.x;
    let contains_y = outer.min.y <= inner.min.y && inner.max.y <= outer.max.y;
    contains_x && contains_y
}

#[inline]
fn aabb_center_and_half_extents(aabb: Aabb) -> (Vec2, Vec2) {
    let diff = aabb.max - aabb.min;
    let sum = aabb.min + aabb.max;
    let half = Vec2::new(
        if diff.x.is_finite() { diff.x * 0.5 } else { aabb.max.x * 0.5 - aabb.min.x * 0.5 },
        if diff.y.is_finite() { diff.y * 0.5 } else { aabb.max.y * 0.5 - aabb.min.y * 0.5 },
    );
    let center = Vec2::new(
        if sum.x.is_finite() { sum.x * 0.5 } else { aabb.min.x * 0.5 + aabb.max.x * 0.5 },
        if sum.y.is_finite() { sum.y * 0.5 } else { aabb.min.y * 0.5 + aabb.max.y * 0.5 },
    );
    (center, half)
}

#[derive(Clone, Copy, Debug)]
enum AabbQuery {
    Point(Vec2),
    Segment { a: Vec2, b: Vec2 },
    Box { shape: Shape, pose: Pose2 },
}

impl AabbQuery {
    fn from_aabb(aabb: Aabb) -> Self {
        let (center, half) = aabb_center_and_half_extents(aabb);
        if half.x > 0.0 && half.y > 0.0 && half.is_finite() && center.is_finite() {
            Self::Box { shape: Shape::Box { half_extents: half }, pose: Pose2::from_translation(center) }
        } else if aabb.min == aabb.max {
            Self::Point(aabb.min)
        } else if aabb.min.x == aabb.max.x || aabb.min.y == aabb.max.y {
            Self::Segment { a: aabb.min, b: aabb.max }
        } else {
            Self::Point(aabb.min)
        }
    }

    #[inline]
    fn overlaps_collider(self, collider: &Collider) -> bool {
        match self {
            Self::Point(point) => narrowphase::contains_point(collider.shape, collider.pose, point),
            Self::Segment { a, b } => {
                narrowphase::overlaps(Shape::Segment { a, b }, Pose2::IDENTITY, collider.shape, collider.pose)
            }
            Self::Box { shape, pose } => narrowphase::overlaps(shape, pose, collider.shape, collider.pose),
        }
    }
}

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

    pub(crate) fn set_world_generation(&mut self, world_generation: u64) {
        self.world_generation = world_generation;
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
        shape.validate()?;
        pose.validate()?;
        let id = self.allocate_spawn_id()?;
        let collider = Collider { id, shape, pose, filter, kind, enabled: true, user_data };
        let aabb = narrowphase::shape_aabb(shape, pose);
        self.colliders.insert(id, (collider, aabb));
        self.broadphase.insert(id, aabb);
        Ok(ColliderHandle::new(self.world_generation, id))
    }

    /// Despawn a collider by generational [`ColliderHandle`], returning [`PhysicsError::StaleHandle`]
    /// if the handle was already despawned or belongs to a prior world generation.
    pub fn despawn(&mut self, handle: ColliderHandle) -> Result<Collider, PhysicsError> {
        if handle.world_generation != self.world_generation {
            return Err(PhysicsError::StaleHandle { handle });
        }
        let Some((collider, aabb)) = self.colliders.remove(&handle.id) else {
            return Err(PhysicsError::StaleHandle { handle });
        };
        self.broadphase.remove(handle.id, aabb);
        self.retire_slot(handle.id);
        Ok(collider)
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
        collider.validate()?;
        if self.colliders.contains_key(&collider.id) {
            return Err(PhysicsError::DuplicateCollider { id: collider.id });
        }
        let aabb = narrowphase::shape_aabb(collider.shape, collider.pose);
        self.reserve_host_id_against_free_slot(collider.id);
        self.colliders.insert(collider.id, (collider, aabb));
        self.broadphase.insert(collider.id, aabb);
        Ok(())
    }

    pub fn upsert(&mut self, collider: Collider) -> Result<Option<Collider>, PhysicsError> {
        collider.validate()?;
        let new_aabb = narrowphase::shape_aabb(collider.shape, collider.pose);
        if let Some((existing, old_aabb)) = self.colliders.get_mut(&collider.id) {
            let prev_collider = *existing;
            let prev_aabb = *old_aabb;
            *existing = collider;
            *old_aabb = new_aabb;
            self.broadphase.update(collider.id, prev_aabb, new_aabb);
            Ok(Some(prev_collider))
        } else {
            self.reserve_host_id_against_free_slot(collider.id);
            self.colliders.insert(collider.id, (collider, new_aabb));
            self.broadphase.insert(collider.id, new_aabb);
            Ok(None)
        }
    }

    pub fn remove(&mut self, id: ColliderId) -> Option<Collider> {
        let (collider, aabb) = self.colliders.remove(&id)?;
        self.broadphase.remove(id, aabb);
        self.retire_slot(id);
        Some(collider)
    }

    pub fn set_pose(&mut self, id: ColliderId, pose: Pose2) -> Result<(), PhysicsError> {
        pose.validate()?;
        let Some((collider, aabb)) = self.colliders.get_mut(&id) else {
            return Err(PhysicsError::UnknownCollider { id });
        };
        let old_aabb = *aabb;
        let new_aabb = narrowphase::shape_aabb(collider.shape, pose);
        collider.pose = pose;
        *aabb = new_aabb;
        self.broadphase.update(id, old_aabb, new_aabb);
        Ok(())
    }

    pub fn set_shape(&mut self, id: ColliderId, shape: Shape) -> Result<(), PhysicsError> {
        shape.validate()?;
        let Some((collider, aabb)) = self.colliders.get_mut(&id) else {
            return Err(PhysicsError::UnknownCollider { id });
        };
        let old_aabb = *aabb;
        let new_aabb = narrowphase::shape_aabb(shape, collider.pose);
        collider.shape = shape;
        *aabb = new_aabb;
        self.broadphase.update(id, old_aabb, new_aabb);
        Ok(())
    }

    pub fn set_filter(&mut self, id: ColliderId, filter: CollisionFilter) -> Result<(), PhysicsError> {
        let Some((collider, _)) = self.colliders.get_mut(&id) else {
            return Err(PhysicsError::UnknownCollider { id });
        };
        collider.filter = filter;
        Ok(())
    }

    pub fn set_enabled(&mut self, id: ColliderId, enabled: bool) -> Result<(), PhysicsError> {
        let Some((collider, _)) = self.colliders.get_mut(&id) else {
            return Err(PhysicsError::UnknownCollider { id });
        };
        collider.enabled = enabled;
        Ok(())
    }

    /// Deterministic FNV-1a digest over `world_generation` and all colliders in ascending [`ColliderId`] order.
    ///
    /// Independent of insertion/removal history and broadphase bucket layout.
    pub fn digest(&self) -> u64 {
        let mut hash = hash_u64(FNV_OFFSET, self.world_generation);
        hash = hash_u64(hash, self.colliders.len() as u64);
        for (collider, _) in self.colliders.values() {
            hash = hash_u64(hash, collider.id.raw());
            let kind_tag = match collider.kind {
                ColliderKind::Solid => 0_u64,
                ColliderKind::Sensor => 1_u64,
            };
            hash = hash_u64(hash, kind_tag);
            hash = hash_u64(hash, u64::from(collider.enabled));
            hash = hash_u64(hash, collider.user_data);
            hash = hash_u64(hash, collider.filter.membership.bits());
            hash = hash_u64(hash, collider.filter.mask.bits());
            hash = hash_f64(hash, collider.pose.translation.x);
            hash = hash_f64(hash, collider.pose.translation.y);
            hash = hash_f64(hash, collider.pose.rotation.cos());
            hash = hash_f64(hash, collider.pose.rotation.sin());
            match collider.shape {
                Shape::Circle { radius } => {
                    hash = hash_u64(hash, 0);
                    hash = hash_f64(hash, radius);
                }
                Shape::Box { half_extents } => {
                    hash = hash_u64(hash, 1);
                    hash = hash_f64(hash, half_extents.x);
                    hash = hash_f64(hash, half_extents.y);
                }
                Shape::Capsule { a, b, radius } => {
                    hash = hash_u64(hash, 2);
                    hash = hash_f64(hash, a.x);
                    hash = hash_f64(hash, a.y);
                    hash = hash_f64(hash, b.x);
                    hash = hash_f64(hash, b.y);
                    hash = hash_f64(hash, radius);
                }
                Shape::Segment { a, b } => {
                    hash = hash_u64(hash, 3);
                    hash = hash_f64(hash, a.x);
                    hash = hash_f64(hash, a.y);
                    hash = hash_f64(hash, b.x);
                    hash = hash_f64(hash, b.y);
                }
            }
        }
        hash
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
        if !point.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        out.clear();
        let mut candidates = Vec::new();
        self.broadphase.query_point(point, &mut candidates);
        let pad = conservative_pad(point.x.abs().max(point.y.abs()).max(1.0));
        for id in candidates {
            let Some((collider, aabb)) = self.colliders.get(&id) else {
                continue;
            };
            if !filter.matches_in_world(self.world_generation, collider) {
                continue;
            }
            if !(aabb.min.x - pad..=aabb.max.x + pad).contains(&point.x)
                || !(aabb.min.y - pad..=aabb.max.y + pad).contains(&point.y)
            {
                continue;
            }
            if narrowphase::contains_point(collider.shape, collider.pose, point) {
                out.push(OverlapHit { collider: collider.id, user_data: collider.user_data });
            }
        }
        Ok(())
    }

    pub fn query_aabb(&self, aabb: Aabb, filter: QueryFilter) -> Result<Vec<OverlapHit>, PhysicsError> {
        let mut out = Vec::new();
        self.query_aabb_into(aabb, filter, &mut out)?;
        Ok(out)
    }

    /// Test exact closed overlap between `aabb` and matching colliders, writing hits in ascending [`ColliderId`] order.
    pub fn query_aabb_into(
        &self,
        aabb: Aabb,
        filter: QueryFilter,
        out: &mut Vec<OverlapHit>,
    ) -> Result<(), PhysicsError> {
        aabb.validate()?;
        out.clear();
        let mut candidates = Vec::new();
        self.broadphase.query_aabb(aabb, &mut candidates);
        let query = AabbQuery::from_aabb(aabb);
        for id in candidates {
            let Some((collider, collider_aabb)) = self.colliders.get(&id) else {
                continue;
            };
            if !filter.matches_in_world(self.world_generation, collider) {
                continue;
            }
            if !aabbs_intersect_padded(aabb, *collider_aabb) {
                continue;
            }
            if aabb_contains_aabb(aabb, *collider_aabb) || query.overlaps_collider(collider) {
                out.push(OverlapHit { collider: collider.id, user_data: collider.user_data });
            }
        }
        Ok(())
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
        shape.validate()?;
        pose.validate()?;
        out.clear();
        let query_aabb = narrowphase::shape_aabb(shape, pose);
        let mut candidates = Vec::new();
        self.broadphase.query_aabb(query_aabb, &mut candidates);
        for id in candidates {
            let Some((collider, collider_aabb)) = self.colliders.get(&id) else {
                continue;
            };
            if !filter.matches_in_world(self.world_generation, collider) {
                continue;
            }
            if !aabbs_intersect_padded(query_aabb, *collider_aabb) {
                continue;
            }
            if narrowphase::overlaps(shape, pose, collider.shape, collider.pose) {
                out.push(OverlapHit { collider: collider.id, user_data: collider.user_data });
            }
        }
        Ok(())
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
        shape.validate()?;
        pose.validate()?;
        out.clear();
        let query_aabb = narrowphase::shape_aabb(shape, pose);
        let mut candidates = Vec::new();
        self.broadphase.query_aabb(query_aabb, &mut candidates);
        for id in candidates {
            let Some((collider, collider_aabb)) = self.colliders.get(&id) else {
                continue;
            };
            if !filter.matches_in_world(self.world_generation, collider) {
                continue;
            }
            if !aabbs_intersect_padded(query_aabb, *collider_aabb) {
                continue;
            }
            if let Some(contact) = narrowphase::contact(shape, pose, collider.shape, collider.pose) {
                out.push(ContactHit { collider: collider.id, user_data: collider.user_data, contact });
            }
        }
        Ok(())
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
        out.clear();
        let mut candidates = Vec::new();
        for (&id_a, (collider_a, aabb_a)) in &self.colliders {
            if !collider_a.enabled {
                continue;
            }
            if !include_sensors && collider_a.kind == ColliderKind::Sensor {
                continue;
            }
            self.broadphase.query_aabb(*aabb_a, &mut candidates);
            let start = candidates.partition_point(|&id| id <= id_a);
            for &id_b in &candidates[start..] {
                let Some((collider_b, aabb_b)) = self.colliders.get(&id_b) else {
                    continue;
                };
                if !collider_b.enabled {
                    continue;
                }
                if !include_sensors && collider_b.kind == ColliderKind::Sensor {
                    continue;
                }
                if !collider_a.filter.interacts_with(collider_b.filter) {
                    continue;
                }
                if !aabbs_intersect_padded(*aabb_a, *aabb_b) {
                    continue;
                }
                if let Some(contact) =
                    narrowphase::contact(collider_a.shape, collider_a.pose, collider_b.shape, collider_b.pose)
                {
                    out.push(ContactPair { a: id_a, b: id_b, contact });
                }
            }
        }
    }

    pub fn raycast_first(
        &self,
        ray: Ray,
        max_toi: f64,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
    ) -> Result<Option<RayHit>, PhysicsError> {
        ray.validate()?;
        if !max_toi.is_finite() || max_toi < 0.0 {
            return Err(PhysicsError::InvalidMaxToi);
        }
        let mut candidates = Vec::new();
        self.broadphase.query_ray(ray, max_toi, &mut candidates);
        let mut best: Option<RayHit> = None;
        for id in candidates {
            let Some((collider, _)) = self.colliders.get(&id) else {
                continue;
            };
            if !filter.matches_in_world(self.world_generation, collider) {
                continue;
            }
            if let Some(hit) = cast::raycast_shape(ray, max_toi, collider.shape, collider.pose, overlap) {
                let candidate = RayHit {
                    collider: collider.id,
                    user_data: collider.user_data,
                    toi: canonical_f64(hit.toi),
                    point: hit.point,
                    normal: hit.normal,
                    started_overlapping: hit.started_overlapping,
                };
                if best.as_ref().is_none_or(|current| cmp_ray_hits(&candidate, current).is_lt()) {
                    best = Some(candidate);
                }
            }
        }
        Ok(best)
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
        ray.validate()?;
        if !max_toi.is_finite() || max_toi < 0.0 {
            return Err(PhysicsError::InvalidMaxToi);
        }
        out.clear();
        let mut candidates = Vec::new();
        self.broadphase.query_ray(ray, max_toi, &mut candidates);
        for id in candidates {
            let Some((collider, _)) = self.colliders.get(&id) else {
                continue;
            };
            if !filter.matches_in_world(self.world_generation, collider) {
                continue;
            }
            if let Some(hit) = cast::raycast_shape(ray, max_toi, collider.shape, collider.pose, overlap) {
                out.push(RayHit {
                    collider: collider.id,
                    user_data: collider.user_data,
                    toi: canonical_f64(hit.toi),
                    point: hit.point,
                    normal: hit.normal,
                    started_overlapping: hit.started_overlapping,
                });
            }
        }
        out.sort_by(cmp_ray_hits);
        Ok(())
    }

    pub fn sweep_first(
        &self,
        shape: Shape,
        pose: Pose2,
        motion: Vec2,
        filter: QueryFilter,
        overlap: InitialOverlapPolicy,
    ) -> Result<Option<SweepHit>, PhysicsError> {
        shape.validate()?;
        pose.validate()?;
        let end_translation = pose.translation + motion;
        if !motion.is_finite() || !end_translation.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        let start_aabb = narrowphase::shape_aabb(shape, pose);
        let end_aabb = narrowphase::shape_aabb(shape, Pose2::new(end_translation, pose.rotation));
        let swept_aabb = start_aabb.union(end_aabb);
        let mut candidates = Vec::new();
        self.broadphase.query_aabb(swept_aabb, &mut candidates);
        let mut best: Option<SweepHit> = None;
        for id in candidates {
            let Some((collider, collider_aabb)) = self.colliders.get(&id) else {
                continue;
            };
            if !filter.matches_in_world(self.world_generation, collider) {
                continue;
            }
            if !aabbs_intersect_padded(swept_aabb, *collider_aabb) {
                continue;
            }
            if let Some(hit) = cast::sweep_shape(shape, pose, motion, collider.shape, collider.pose, overlap) {
                let candidate = SweepHit {
                    collider: collider.id,
                    user_data: collider.user_data,
                    toi: canonical_f64(hit.toi),
                    distance: hit.distance,
                    point: hit.point,
                    normal: hit.normal,
                    started_overlapping: hit.started_overlapping,
                };
                if best.as_ref().is_none_or(|current| cmp_sweep_hits(&candidate, current).is_lt()) {
                    best = Some(candidate);
                }
            }
        }
        Ok(best)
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
        shape.validate()?;
        pose.validate()?;
        let end_translation = pose.translation + motion;
        if !motion.is_finite() || !end_translation.is_finite() {
            return Err(PhysicsError::NonFiniteValue);
        }
        out.clear();
        let start_aabb = narrowphase::shape_aabb(shape, pose);
        let end_aabb = narrowphase::shape_aabb(shape, Pose2::new(end_translation, pose.rotation));
        let swept_aabb = start_aabb.union(end_aabb);
        let mut candidates = Vec::new();
        self.broadphase.query_aabb(swept_aabb, &mut candidates);
        for id in candidates {
            let Some((collider, collider_aabb)) = self.colliders.get(&id) else {
                continue;
            };
            if !filter.matches_in_world(self.world_generation, collider) {
                continue;
            }
            if !aabbs_intersect_padded(swept_aabb, *collider_aabb) {
                continue;
            }
            if let Some(hit) = cast::sweep_shape(shape, pose, motion, collider.shape, collider.pose, overlap) {
                out.push(SweepHit {
                    collider: collider.id,
                    user_data: collider.user_data,
                    toi: canonical_f64(hit.toi),
                    distance: hit.distance,
                    point: hit.point,
                    normal: hit.normal,
                    started_overlapping: hit.started_overlapping,
                });
            }
        }
        out.sort_by(cmp_sweep_hits);
        Ok(())
    }

    fn allocate_spawn_id(&mut self) -> Result<ColliderId, PhysicsError> {
        while let Some(Reverse(index)) = self.free_slots.pop() {
            let Some(slot_gen) = self.slot_generations.get_mut(index as usize) else {
                continue;
            };
            let mut generation = *slot_gen;
            loop {
                let id = ColliderId::from_parts(generation, index);
                if !self.colliders.contains_key(&id) {
                    *slot_gen = generation;
                    return Ok(id);
                }
                let Some(next) = generation.checked_add(1) else {
                    *slot_gen = u32::MAX;
                    break;
                };
                generation = next;
            }
        }

        let index = u32::try_from(self.slot_generations.len()).map_err(|_| PhysicsError::SlotExhausted)?;
        let mut generation = 1_u32;
        loop {
            let id = ColliderId::from_parts(generation, index);
            if !self.colliders.contains_key(&id) {
                self.slot_generations.push(generation);
                return Ok(id);
            }
            let Some(next) = generation.checked_add(1) else {
                return Err(PhysicsError::SlotExhausted);
            };
            generation = next;
        }
    }

    fn retire_slot(&mut self, id: ColliderId) {
        let index = id.index();
        let generation = id.generation();
        if let Some(slot_gen) = self.slot_generations.get_mut(index as usize)
            && *slot_gen == generation
        {
            let mut next = generation;
            while let Some(candidate) = next.checked_add(1) {
                next = candidate;
                if !self.colliders.contains_key(&ColliderId::from_parts(next, index)) {
                    *slot_gen = next;
                    self.free_slots.push(Reverse(index));
                    return;
                }
            }
            *slot_gen = u32::MAX;
        }
    }

    fn reserve_host_id_against_free_slot(&mut self, id: ColliderId) {
        let index = id.index();
        let generation = id.generation();
        if let Some(slot_gen) = self.slot_generations.get_mut(index as usize)
            && *slot_gen == generation
        {
            let mut next = generation;
            while let Some(candidate) = next.checked_add(1) {
                next = candidate;
                if !self.colliders.contains_key(&ColliderId::from_parts(next, index)) {
                    *slot_gen = next;
                    return;
                }
            }
            *slot_gen = u32::MAX;
        }
    }
}
