//! Immutable integer spatial snapshots. Rebuild when positions or road costs change.
//!
//! ```
//! use simivo_spatial::{Point, PointGrid, Road, RoadNetwork};
//!
//! let points = [Point::new(3, 4), Point::new(4, 4)];
//! let grid = PointGrid::new(Point::new(-8, -8), Point::new(8, 8), 4, &points)?;
//! let mut hits = Vec::new();
//! grid.query_radius(Point::new(0, 0), 5, &mut hits);
//! assert_eq!(hits, [0]);
//!
//! let roads = [Road::new(0, 1, 2), Road::new(1, 2, 3), Road::new(0, 2, 9)];
//! let network = RoadNetwork::new(4, &roads)?;
//! let tree = network.routes_to(2)?;
//! let batch = tree.routes_from(&[0, 1, 2, 3])?;
//! assert_eq!(batch[0].unwrap().distance, 5);
//! assert_eq!(batch[0].unwrap().next_hop, Some(1));
//! assert_eq!(batch[2].unwrap().next_hop, None);
//! assert_eq!(batch[3], None);
//! # Ok::<(), simivo_spatial::SpatialError>(())
//! ```

#![forbid(unsafe_code)]

mod grid;
mod routing;

pub use grid::{Point, PointGrid};
pub use routing::{Road, RoadNetwork, Route, RouteTree};

use std::fmt;
use std::mem::size_of_val;
use std::ops::Range;

/// Limit on cells per grid or nodes per network, independent of the input slice
/// length. This bounds the dense offset table to 64 MiB plus one sentinel.
pub const MAX_BUCKETS: u32 = 1 << 24;

/// Invalid snapshot configuration, input data, or route endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpatialError {
    InvalidBounds,
    ZeroCellSize,
    TooManyCells,
    PointOutOfBounds { index: usize },
    TooManyNodes,
    InvalidNode { node: u32, node_count: u32 },
    TooManyEntries,
    CapacityExceeded,
}

impl fmt::Display for SpatialError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidBounds => f.write_str("the grid minimum exceeds its maximum"),
            Self::ZeroCellSize => f.write_str("the grid cell size must be positive"),
            Self::TooManyCells => write!(f, "the grid exceeds {MAX_BUCKETS} cells"),
            Self::PointOutOfBounds { index } => write!(f, "point {index} is outside the grid"),
            Self::TooManyNodes => write!(f, "the network exceeds {MAX_BUCKETS} nodes"),
            Self::InvalidNode { node, node_count } => write!(f, "node {node} is outside 0..{node_count}"),
            Self::CapacityExceeded => f.write_str("the requested buffer cannot be represented on this platform"),
            Self::TooManyEntries => f.write_str("the point or road count exceeds u32::MAX"),
        }
    }
}

impl std::error::Error for SpatialError {}

/// Compressed rows for both point cells and incoming road lists.
#[derive(Debug)]
struct Buckets<T> {
    offsets: Box<[u32]>,
    entries: Box<[T]>,
}

impl<T: Copy + Default> Buckets<T> {
    fn build<S>(
        count: usize,
        source: &[S],
        key: impl Fn(&S) -> usize,
        encode: impl Fn(u32, &S) -> T,
    ) -> Result<Self, SpatialError> {
        u32::try_from(source.len()).map_err(|_| SpatialError::TooManyEntries)?;
        std::alloc::Layout::array::<T>(source.len()).map_err(|_| SpatialError::CapacityExceeded)?;
        let mut offsets = vec![0_u32; count + 1];
        for item in source {
            offsets[key(item)] += 1;
        }
        let mut end = 0;
        for offset in &mut offsets {
            end += *offset;
            *offset = end;
        }

        // Scatter backwards, turning inclusive prefix sums into start offsets
        // without a second cursor table. The last offset stays at source.len().
        let mut entries = vec![T::default(); source.len()];
        for (index, item) in source.iter().enumerate().rev() {
            let cursor = &mut offsets[key(item)];
            *cursor -= 1;
            entries[*cursor as usize] = encode(index as u32, item);
        }
        Ok(Self { offsets: offsets.into_boxed_slice(), entries: entries.into_boxed_slice() })
    }

    fn rows(&self, range: Range<usize>) -> &[T] {
        &self.entries[self.offsets[range.start] as usize..self.offsets[range.end] as usize]
    }

    fn storage_bytes(&self) -> usize {
        size_of_val(&self.offsets[..]) + size_of_val(&self.entries[..])
    }
}
