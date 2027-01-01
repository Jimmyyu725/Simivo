use crate::{Buckets, MAX_BUCKETS, SpatialError};

/// Coordinates and radii use the same host-defined integer unit.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Point {
    pub x: i32,
    pub y: i32,
}

impl Point {
    pub const fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Entry {
    point: Point,
    index: u32,
}

#[derive(Debug)]
struct Layout {
    min: Point,
    max: Point,
    cell_size: u32,
    columns: usize,
}

impl Layout {
    // Only called for coordinates inside the inclusive rectangle.
    fn cell(&self, point: Point) -> usize {
        let column = point.x.abs_diff(self.min.x) / self.cell_size;
        let row = point.y.abs_diff(self.min.y) / self.cell_size;
        row as usize * self.columns + column as usize
    }
}

/// Bounded square cells in row-major order. Each point is stored once alongside
/// its original slice index. Empty cells cost a single 32-bit offset each.
#[derive(Debug)]
pub struct PointGrid {
    layout: Layout,
    cells: Buckets<Entry>,
}

impl PointGrid {
    /// Both corners are inclusive. Partial cells at the maximum are valid.
    /// Rejects inverted bounds, zero cell size, more than [`MAX_BUCKETS`] cells,
    /// more than `u32::MAX` points or a point outside the rectangle.
    pub fn new(min: Point, max: Point, cell_size: u32, points: &[Point]) -> Result<Self, SpatialError> {
        if min.x > max.x || min.y > max.y {
            return Err(SpatialError::InvalidBounds);
        }
        if cell_size == 0 {
            return Err(SpatialError::ZeroCellSize);
        }
        // Either dimension may contain 2^32 unit cells, before multiplication.
        let columns = u64::from(max.x.abs_diff(min.x) / cell_size) + 1;
        let rows = u64::from(max.y.abs_diff(min.y) / cell_size) + 1;
        let count = columns.checked_mul(rows).ok_or(SpatialError::TooManyCells)?;
        if count > u64::from(MAX_BUCKETS) {
            return Err(SpatialError::TooManyCells);
        }
        for (index, point) in points.iter().enumerate() {
            if point.x < min.x || point.x > max.x || point.y < min.y || point.y > max.y {
                return Err(SpatialError::PointOutOfBounds { index });
            }
        }
        let layout = Layout { min, max, cell_size, columns: columns as usize };
        let key = |point: &Point| layout.cell(*point);
        let cells = Buckets::build(count as usize, points, key, |index, &point| Entry { point, index })?;
        Ok(Self { layout, cells })
    }

    /// Replace `hits` with all input indices in the closed Euclidean disk, in
    /// ascending order. Coincident points retain distinct indices. Centers may
    /// lie outside the grid. Reuse the same buffer across queries.
    pub fn query_radius(&self, center: Point, radius: u32, hits: &mut Vec<u32>) {
        hits.clear();
        let layout = &self.layout;
        let lo = Point::new(
            center.x.saturating_sub_unsigned(radius).max(layout.min.x),
            center.y.saturating_sub_unsigned(radius).max(layout.min.y),
        );
        let hi = Point::new(
            center.x.saturating_add_unsigned(radius).min(layout.max.x),
            center.y.saturating_add_unsigned(radius).min(layout.max.y),
        );
        if lo.x > hi.x || lo.y > hi.y {
            return;
        }

        let first = layout.cell(lo);
        let last = layout.cell(hi);
        let width = last % layout.columns + 1 - first % layout.columns;
        let limit = u64::from(radius).pow(2);
        // Consecutive cells share one slice, even across empty columns.
        for start in (first..=last).step_by(layout.columns) {
            for entry in self.cells.rows(start..start + width) {
                let dx2 = u64::from(center.x.abs_diff(entry.point.x)).pow(2);
                let dy2 = u64::from(center.y.abs_diff(entry.point.y)).pow(2);
                // Each square fits in u64; their sum need not.
                if dx2 <= limit && dy2 <= limit - dx2 {
                    hits.push(entry.index);
                }
            }
        }
        hits.sort_unstable();
    }

    /// Includes empty cells.
    pub fn cell_count(&self) -> usize {
        self.cells.offsets.len() - 1
    }

    /// Retained heap payload; excludes allocator overhead and caller buffers.
    pub fn storage_bytes(&self) -> usize {
        self.cells.storage_bytes()
    }
}
