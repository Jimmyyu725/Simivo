//! Deterministic 2D spatial-grid broadphase with large-collider overflow bucket.
//!
//! Implemented by P03 against the frozen `simivo-physics` v1 public signatures.

use crate::{Aabb, ColliderId, PhysicsError, Ray, Vec2};
use std::collections::{BTreeMap, btree_map::Entry};

/// Maximum number of grid cells a single collider may occupy before moving to `overflow`.
const MAX_COLLIDER_CELLS: u64 = 64;

/// Maximum number of grid cells an AABB query visits before falling back to scanning occupied cells.
const MAX_QUERY_CELLS: u64 = 4096;

/// Maximum number of DDA traversal steps before falling back to testing occupied cell AABBs.
const MAX_RAY_STEPS: usize = 4096;

/// Ray segment AABBs covering at most this many cells are queried directly without DDA setup.
const SMALL_RAY_CELLS: u64 = 16;

/// Lower safe `i32` cell bound with a 2-cell margin to prevent `cx - 1` overflow.
const MIN_SAFE_CELL: f64 = i32::MIN as f64 + 2.0;

/// Upper safe `i32` cell bound with a 2-cell margin to prevent `cx + 1` overflow.
const MAX_SAFE_CELL: f64 = i32::MAX as f64 - 2.0;

/// Map a world coordinate onto a safe `i32` spatial-grid index, or `None` if out of range.
#[inline]
fn cell_coord(v: f64, cell_size: f64) -> Option<i32> {
    let q = (v / cell_size).floor();
    if !(MIN_SAFE_CELL..=MAX_SAFE_CELL).contains(&q) {
        return None;
    }
    Some(q as i32)
}

/// Conservative boundary padding so grazing queries never miss colliders within narrowphase tolerance.
#[inline]
fn boundary_pad_scale(scale: f64) -> f64 {
    let scaled = if scale.is_finite() { scale * 1e-11 } else { 0.0 };
    scaled.max(crate::SWEEP_TOI_EPSILON * 4.0)
}

/// Remove the first occurrence of `id` from `bucket` in O(K) without preserving bucket order.
#[inline]
fn remove_id(bucket: &mut Vec<ColliderId>, id: ColliderId) {
    if let Some(pos) = bucket.iter().position(|&entry| entry == id) {
        bucket.swap_remove(pos);
    }
}

/// Closed ray-segment vs AABB slab intersection test (`t in [0.0, max_toi]`).
fn ray_intersects_aabb(ray: Ray, max_toi: f64, min: Vec2, max: Vec2) -> bool {
    if !(min.is_finite() && max.is_finite()) {
        return true;
    }
    let origin = ray.origin();
    let dir = ray.dir();
    let mut t_min = 0.0_f64;
    let mut t_max = max_toi;

    for (o, d, b_min, b_max) in [(origin.x, dir.x, min.x, max.x), (origin.y, dir.y, min.y, max.y)] {
        if d == 0.0 {
            if !(b_min..=b_max).contains(&o) {
                return false;
            }
            continue;
        }
        let t0 = (b_min - o) / d;
        let t1 = (b_max - o) / d;
        if !(t0.is_finite() && t1.is_finite()) {
            if (o < b_min && d < 0.0) || (o > b_max && d > 0.0) {
                return false;
            }
            continue;
        }
        let (slab_min, slab_max) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
        t_min = t_min.max(slab_min);
        t_max = t_max.min(slab_max);
        if t_min > t_max {
            return false;
        }
    }
    true
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct CellRect {
    min_x: i32,
    max_x: i32,
    min_y: i32,
    max_y: i32,
}

impl CellRect {
    #[inline]
    fn cell_count(self) -> u64 {
        let dx = (i64::from(self.max_x) - i64::from(self.min_x) + 1) as u64;
        let dy = (i64::from(self.max_y) - i64::from(self.min_y) + 1) as u64;
        dx.saturating_mul(dy)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ColliderPlacement {
    Cells(CellRect),
    Overflow,
}

/// Read-only-queryable spatial broadphase mapping world-space AABBs to dense collider indices.
#[derive(Clone, Debug)]
pub(crate) struct Broadphase {
    cell_size: f64,
    cells: BTreeMap<(i32, i32), Vec<ColliderId>>,
    overflow: Vec<ColliderId>,
}

impl Broadphase {
    pub(crate) fn new(cell_size: f64) -> Result<Self, PhysicsError> {
        if !cell_size.is_finite() || cell_size <= 0.0 {
            return Err(PhysicsError::InvalidCellSize);
        }
        Ok(Self { cell_size, cells: BTreeMap::new(), overflow: Vec::new() })
    }

    pub(crate) fn cell_size(&self) -> f64 {
        self.cell_size
    }

    pub(crate) fn clear(&mut self) {
        self.cells.clear();
        self.overflow.clear();
    }

    pub(crate) fn insert(&mut self, id: ColliderId, aabb: Aabb) {
        let placement = self.placement(aabb);
        self.insert_with_placement(id, placement);
    }

    pub(crate) fn remove(&mut self, id: ColliderId, aabb: Aabb) {
        let placement = self.placement(aabb);
        self.remove_with_placement(id, placement);
    }

    pub(crate) fn update(&mut self, id: ColliderId, old_aabb: Aabb, new_aabb: Aabb) {
        let old_placement = self.placement(old_aabb);
        let new_placement = self.placement(new_aabb);
        if old_placement == new_placement {
            return;
        }
        self.remove_with_placement(id, old_placement);
        self.insert_with_placement(id, new_placement);
    }

    pub(crate) fn query_aabb(&self, aabb: Aabb, out: &mut Vec<ColliderId>) {
        out.clear();
        out.extend_from_slice(&self.overflow);
        if self.cells.is_empty() {
            out.sort_unstable();
            out.dedup();
            return;
        }

        let scale = aabb.min.x.abs().max(aabb.max.x.abs()).max(aabb.min.y.abs()).max(aabb.max.y.abs()).max(1.0);
        let pad = boundary_pad_scale(scale);
        let min = Vec2::new(aabb.min.x - pad, aabb.min.y - pad);
        let max = Vec2::new(aabb.max.x + pad, aabb.max.y + pad);

        if let Some(rect) = self.cell_rect_bounds(min, max)
            && rect.cell_count() <= MAX_QUERY_CELLS
        {
            self.collect_rect(rect, out);
        } else {
            self.collect_aabb_fallback(min, max, out);
        }

        out.sort_unstable();
        out.dedup();
    }

    pub(crate) fn query_ray(&self, ray: Ray, max_toi: f64, out: &mut Vec<ColliderId>) {
        out.clear();
        out.extend_from_slice(&self.overflow);
        if self.cells.is_empty() {
            out.sort_unstable();
            out.dedup();
            return;
        }

        let origin = ray.origin();
        let dir = ray.dir();
        let end = ray.point_at(max_toi);
        if !end.is_finite() {
            self.query_ray_fallback(ray, max_toi, out);
            return;
        }

        let scale = origin.x.abs().max(origin.y.abs()).max(end.x.abs()).max(end.y.abs()).max(1.0);
        let pad = boundary_pad_scale(scale);
        if pad >= self.cell_size * 0.25 {
            self.query_ray_fallback(ray, max_toi, out);
            return;
        }

        let seg_min = Vec2::new(origin.x.min(end.x) - pad, origin.y.min(end.y) - pad);
        let seg_max = Vec2::new(origin.x.max(end.x) + pad, origin.y.max(end.y) + pad);
        let Some(bounds_rect) = self.cell_rect_bounds(seg_min, seg_max) else {
            self.query_ray_fallback(ray, max_toi, out);
            return;
        };

        if bounds_rect.cell_count() <= SMALL_RAY_CELLS {
            self.collect_rect(bounds_rect, out);
            out.sort_unstable();
            out.dedup();
            return;
        }

        let Some(mut cx) = cell_coord(origin.x, self.cell_size) else {
            self.query_ray_fallback(ray, max_toi, out);
            return;
        };
        let Some(mut cy) = cell_coord(origin.y, self.cell_size) else {
            self.query_ray_fallback(ray, max_toi, out);
            return;
        };

        let s = self.cell_size;
        let (step_x, mut t_max_x) = if dir.x > 0.0 {
            (1_i32, ((f64::from(cx + 1) * s - origin.x) / dir.x).max(0.0))
        } else if dir.x < 0.0 {
            (-1_i32, ((f64::from(cx) * s - origin.x) / dir.x).max(0.0))
        } else {
            (0_i32, f64::INFINITY)
        };
        let (step_y, mut t_max_y) = if dir.y > 0.0 {
            (1_i32, ((f64::from(cy + 1) * s - origin.y) / dir.y).max(0.0))
        } else if dir.y < 0.0 {
            (-1_i32, ((f64::from(cy) * s - origin.y) / dir.y).max(0.0))
        } else {
            (0_i32, f64::INFINITY)
        };

        let mut p_curr = origin;
        for _ in 0..MAX_RAY_STEPS {
            if t_max_x.is_nan() || t_max_y.is_nan() {
                self.query_ray_fallback(ray, max_toi, out);
                return;
            }
            let t_next = t_max_x.min(t_max_y).min(max_toi);
            if !t_next.is_finite() {
                self.query_ray_fallback(ray, max_toi, out);
                return;
            }

            let p_next = if t_next >= max_toi { end } else { ray.point_at(t_next) };
            let sub_min = Vec2::new(p_curr.x.min(p_next.x) - pad, p_curr.y.min(p_next.y) - pad);
            let sub_max = Vec2::new(p_curr.x.max(p_next.x) + pad, p_curr.y.max(p_next.y) + pad);
            let Some(sub_rect) = self.cell_rect_bounds(sub_min, sub_max) else {
                self.query_ray_fallback(ray, max_toi, out);
                return;
            };
            self.collect_rect(sub_rect, out);

            if t_next >= max_toi {
                out.sort_unstable();
                out.dedup();
                return;
            }

            let step_on_x = t_max_x <= t_max_y;
            let step_on_y = t_max_y <= t_max_x;
            p_curr = p_next;

            if step_on_x {
                let Some(next_cx) = cx.checked_add(step_x) else {
                    self.query_ray_fallback(ray, max_toi, out);
                    return;
                };
                cx = next_cx;
                let boundary_cell = if step_x > 0 {
                    let Some(next_edge) = cx.checked_add(1) else {
                        self.query_ray_fallback(ray, max_toi, out);
                        return;
                    };
                    next_edge
                } else {
                    cx
                };
                t_max_x = ((f64::from(boundary_cell) * s - origin.x) / dir.x).max(t_next);
            }

            if step_on_y {
                let Some(next_cy) = cy.checked_add(step_y) else {
                    self.query_ray_fallback(ray, max_toi, out);
                    return;
                };
                cy = next_cy;
                let boundary_cell = if step_y > 0 {
                    let Some(next_edge) = cy.checked_add(1) else {
                        self.query_ray_fallback(ray, max_toi, out);
                        return;
                    };
                    next_edge
                } else {
                    cy
                };
                t_max_y = ((f64::from(boundary_cell) * s - origin.y) / dir.y).max(t_next);
            }
        }

        self.query_ray_fallback(ray, max_toi, out);
    }

    pub(crate) fn query_point(&self, point: Vec2, out: &mut Vec<ColliderId>) {
        out.clear();
        out.extend_from_slice(&self.overflow);
        if self.cells.is_empty() {
            out.sort_unstable();
            out.dedup();
            return;
        }

        let scale = point.x.abs().max(point.y.abs()).max(1.0);
        let pad = boundary_pad_scale(scale);
        let min = Vec2::new(point.x - pad, point.y - pad);
        let max = Vec2::new(point.x + pad, point.y + pad);

        if let Some(rect) = self.cell_rect_bounds(min, max)
            && rect.cell_count() <= MAX_QUERY_CELLS
        {
            self.collect_rect(rect, out);
        } else {
            self.collect_aabb_fallback(min, max, out);
        }

        out.sort_unstable();
        out.dedup();
    }

    fn cell_rect_bounds(&self, min: Vec2, max: Vec2) -> Option<CellRect> {
        let min_x = cell_coord(min.x, self.cell_size)?;
        let max_x = cell_coord(max.x, self.cell_size)?;
        let min_y = cell_coord(min.y, self.cell_size)?;
        let max_y = cell_coord(max.y, self.cell_size)?;
        if min_x > max_x || min_y > max_y {
            return None;
        }
        Some(CellRect { min_x, max_x, min_y, max_y })
    }

    fn placement(&self, aabb: Aabb) -> ColliderPlacement {
        match self.cell_rect_bounds(aabb.min, aabb.max) {
            Some(rect) if rect.cell_count() <= MAX_COLLIDER_CELLS => ColliderPlacement::Cells(rect),
            _ => ColliderPlacement::Overflow,
        }
    }

    fn insert_with_placement(&mut self, id: ColliderId, placement: ColliderPlacement) {
        match placement {
            ColliderPlacement::Cells(rect) => {
                for cy in rect.min_y..=rect.max_y {
                    for cx in rect.min_x..=rect.max_x {
                        self.cells.entry((cx, cy)).or_default().push(id);
                    }
                }
            }
            ColliderPlacement::Overflow => {
                self.overflow.push(id);
            }
        }
    }

    fn remove_with_placement(&mut self, id: ColliderId, placement: ColliderPlacement) {
        match placement {
            ColliderPlacement::Cells(rect) => {
                for cy in rect.min_y..=rect.max_y {
                    for cx in rect.min_x..=rect.max_x {
                        if let Entry::Occupied(mut entry) = self.cells.entry((cx, cy)) {
                            remove_id(entry.get_mut(), id);
                            if entry.get().is_empty() {
                                entry.remove();
                            }
                        }
                    }
                }
            }
            ColliderPlacement::Overflow => {
                remove_id(&mut self.overflow, id);
            }
        }
    }

    fn collect_rect(&self, rect: CellRect, out: &mut Vec<ColliderId>) {
        for cy in rect.min_y..=rect.max_y {
            for cx in rect.min_x..=rect.max_x {
                if let Some(bucket) = self.cells.get(&(cx, cy)) {
                    out.extend_from_slice(bucket);
                }
            }
        }
    }

    fn collect_aabb_fallback(&self, min: Vec2, max: Vec2, out: &mut Vec<ColliderId>) {
        let q_min_x = (min.x / self.cell_size).floor();
        let q_max_x = (max.x / self.cell_size).floor();
        let q_min_y = (min.y / self.cell_size).floor();
        let q_max_y = (max.y / self.cell_size).floor();
        for (&(cx, cy), bucket) in &self.cells {
            if (q_min_x..=q_max_x).contains(&f64::from(cx)) && (q_min_y..=q_max_y).contains(&f64::from(cy)) {
                out.extend_from_slice(bucket);
            }
        }
    }

    fn query_ray_fallback(&self, ray: Ray, max_toi: f64, out: &mut Vec<ColliderId>) {
        out.clear();
        out.extend_from_slice(&self.overflow);

        let origin = ray.origin();
        let end = ray.point_at(max_toi);
        let mut base_scale = origin.x.abs().max(origin.y.abs()).max(self.cell_size).max(1.0);
        if end.is_finite() {
            base_scale = base_scale.max(end.x.abs()).max(end.y.abs());
        }
        let base_pad = boundary_pad_scale(base_scale);

        for (&(cx, cy), bucket) in &self.cells {
            let min_x = f64::from(cx) * self.cell_size;
            let max_x = f64::from(cx + 1) * self.cell_size;
            let min_y = f64::from(cy) * self.cell_size;
            let max_y = f64::from(cy + 1) * self.cell_size;
            let cell_scale = min_x.abs().max(max_x.abs()).max(min_y.abs()).max(max_y.abs());
            let pad = base_pad.max(boundary_pad_scale(cell_scale));
            let cell_min = Vec2::new(min_x - pad, min_y - pad);
            let cell_max = Vec2::new(max_x + pad, max_y + pad);
            if ray_intersects_aabb(ray, max_toi, cell_min, cell_max) {
                out.extend_from_slice(bucket);
            }
        }

        out.sort_unstable();
        out.dedup();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cell_coord_handles_negative_and_safe_bounds() {
        assert_eq!(cell_coord(0.0, 16.0), Some(0));
        assert_eq!(cell_coord(-0.001, 16.0), Some(-1));
        assert_eq!(cell_coord(-16.0, 16.0), Some(-1));
        assert_eq!(cell_coord(-16.001, 16.0), Some(-2));
        assert_eq!(cell_coord(MAX_SAFE_CELL, 1.0), Some(i32::MAX - 2));
        assert_eq!(cell_coord(MIN_SAFE_CELL, 1.0), Some(i32::MIN + 2));
        assert_eq!(cell_coord(f64::from(i32::MAX), 1.0), None);
        assert_eq!(cell_coord(f64::from(i32::MIN), 1.0), None);
        assert_eq!(cell_coord(1e20, 1.0), None);
        assert_eq!(cell_coord(-1e20, 1.0), None);
    }

    #[test]
    fn insert_update_remove_keeps_buckets_and_overflow_compact() {
        let mut bp = Broadphase::new(4.0).expect("valid cell size");
        let small = Aabb::new(Vec2::new(0.5, 0.5), Vec2::new(3.5, 3.5)).expect("valid aabb");
        let moved = Aabb::new(Vec2::new(20.5, -10.5), Vec2::new(23.5, -7.5)).expect("valid aabb");
        let huge = Aabb::new(Vec2::new(-100.0, -100.0), Vec2::new(100.0, 100.0)).expect("valid aabb");

        let id_small = ColliderId::new(1);
        let id_huge = ColliderId::new(2);
        bp.insert(id_small, small);
        bp.insert(id_huge, huge);

        assert_eq!(bp.cells.len(), 1);
        assert_eq!(bp.overflow, [id_huge]);

        bp.update(id_small, small, moved);
        assert!(!bp.cells.contains_key(&(0, 0)));
        assert!(!bp.cells.is_empty());

        let mut out = Vec::new();
        bp.query_point(Vec2::new(21.0, -9.0), &mut out);
        assert_eq!(out, [id_small, id_huge]);

        bp.remove(id_small, moved);
        bp.remove(id_huge, huge);
        assert!(bp.cells.is_empty());
        assert!(bp.overflow.is_empty());
    }

    #[test]
    fn large_aabb_and_long_ray_fallbacks_never_drop_candidates() {
        let mut bp = Broadphase::new(1.0).expect("valid cell size");
        let far_id = ColliderId::new(10);
        let far_aabb = Aabb::new(Vec2::new(6000.0, -0.5), Vec2::new(6001.0, 0.5)).expect("valid aabb");
        bp.insert(far_id, far_aabb);

        let huge_query = Aabb::new(Vec2::new(-1000.0, -1000.0), Vec2::new(7000.0, 1000.0)).expect("valid aabb");
        let mut out = Vec::new();
        bp.query_aabb(huge_query, &mut out);
        assert_eq!(out, [far_id]);

        let ray = Ray::new(Vec2::ZERO, Vec2::X).expect("valid ray");
        bp.query_ray(ray, 6500.0, &mut out);
        assert_eq!(out, [far_id]);
    }
}
