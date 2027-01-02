//! Deterministic 2D spatial-grid broadphase with large-collider overflow bucket.
//!
//! Implemented by P03 against the frozen `simivo-physics` v1 public signatures.

use crate::{Aabb, ColliderId, PhysicsError, Ray, Vec2};

/// Read-only-queryable spatial broadphase mapping world-space AABBs to dense collider indices.
#[derive(Clone, Debug)]
pub(crate) struct Broadphase {
    cell_size: f64,
}

impl Broadphase {
    pub(crate) fn new(cell_size: f64) -> Result<Self, PhysicsError> {
        if !cell_size.is_finite() || cell_size <= 0.0 {
            return Err(PhysicsError::InvalidCellSize);
        }
        Ok(Self { cell_size })
    }

    pub(crate) fn cell_size(&self) -> f64 {
        self.cell_size
    }

    pub(crate) fn clear(&mut self) {
        todo!("P03 broadphase implementation")
    }

    pub(crate) fn insert(&mut self, id: ColliderId, aabb: Aabb) {
        let _ = (id, aabb);
        todo!("P03 broadphase implementation")
    }

    pub(crate) fn remove(&mut self, id: ColliderId, aabb: Aabb) {
        let _ = (id, aabb);
        todo!("P03 broadphase implementation")
    }

    pub(crate) fn update(&mut self, id: ColliderId, old_aabb: Aabb, new_aabb: Aabb) {
        let _ = (id, old_aabb, new_aabb);
        todo!("P03 broadphase implementation")
    }

    pub(crate) fn query_aabb(&self, aabb: Aabb, out: &mut Vec<ColliderId>) {
        let _ = (aabb, out);
        todo!("P03 broadphase implementation")
    }

    pub(crate) fn query_ray(&self, ray: Ray, max_toi: f64, out: &mut Vec<ColliderId>) {
        let _ = (ray, max_toi, out);
        todo!("P03 broadphase implementation")
    }

    pub(crate) fn query_point(&self, point: Vec2, out: &mut Vec<ColliderId>) {
        let _ = (point, out);
        todo!("P03 broadphase implementation")
    }
}
