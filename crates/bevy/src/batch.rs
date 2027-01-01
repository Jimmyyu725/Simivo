//! Contiguous updates for independent pairs of ECS components.
//!
//! A single writer and an immutable companion are common in movement, decay and
//! animation. Cache the query, visit one table at a time, and borrow its columns
//! directly. The host can share an existing Rayon pool; there is no global pool
//! initialization and no change to the order of simulation modules.

use bevy_ecs::{
    component::Mutable,
    prelude::{Component, QueryState, World},
};
use rayon::{ThreadPool, prelude::*};
use std::{num::NonZeroUsize, sync::Arc};

/// Row counts for one invocation, not a count of worker threads.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub struct BatchStats {
    /// Rows in contiguous tables processed on the calling thread.
    pub serial: usize,
    /// Rows dispatched to the supplied pool.
    pub parallel: usize,
    /// Rows visited individually because the query is not dense.
    pub fallback: usize,
}

/// A reusable query over entities with both `A` (written) and `B` (read).
/// It respects Bevy's default query filters, including exclusion of disabled entities.
///
/// Each invocation marks **all** matched `A`s as changed, including when the
/// callback does nothing. Use a normal Bevy query for conditional writes.
/// Neither row order nor the mapping of work to threads is a contract: the
/// result must depend only on the current row and immutable inputs.
///
/// ```
/// use simivo_bevy::{batch::BatchUpdate, ecs::prelude::*};
/// #[derive(Component)]
/// struct Value(i32);
/// #[derive(Component)]
/// struct Delta(i32);
/// let mut world = World::new();
/// let id = world.spawn((Value(3), Delta(2))).id();
/// let mut update = BatchUpdate::<Value, Delta>::new(&mut world);
/// let stats = update.for_each(&mut world, |value, delta| value.0 += delta.0);
/// assert_eq!(stats.serial, 1);
/// assert_eq!(world.get::<Value>(id).unwrap().0, 5);
/// ```
pub struct BatchUpdate<A: Component<Mutability = Mutable>, B: Component> {
    query: QueryState<(&'static mut A, &'static B)>,
    parallel: Option<(Arc<ThreadPool>, NonZeroUsize)>,
}

impl<A: Component<Mutability = Mutable>, B: Component> BatchUpdate<A, B> {
    /// Start with single-threaded table traversal.
    ///
    /// # Panics
    /// As with a Bevy query, the two components must be distinct types.
    pub fn new(world: &mut World) -> Self {
        Self { query: world.query(), parallel: None }
    }

    /// Split large tables into disjoint chunks. A final chunk may be shorter.
    /// Tables smaller than two chunks and pools with only one worker stay serial.
    pub fn with_pool(mut self, pool: Arc<ThreadPool>, chunk_rows: NonZeroUsize) -> Self {
        self.parallel = Some((pool, chunk_rows));
        self
    }

    /// Update each matching row once. All work joins before this returns.
    ///
    /// # Panics
    /// The world must be the same one passed to [`Self::new`].
    pub fn for_each(&mut self, world: &mut World, update: impl Fn(&mut A, &B) + Sync) -> BatchStats {
        let mut stats = BatchStats::default();
        let Ok(tables) = self.query.contiguous_iter_mut(world) else {
            for (mut output, input) in self.query.iter_mut(world) {
                update(&mut output, input);
                stats.fallback += 1;
            }
            return stats;
        };
        let apply = |(output, input): (&mut [A], &[B])| {
            for (a, b) in output.iter_mut().zip(input) {
                update(a, b);
            }
        };
        for (mut output, input) in tables {
            // DerefMut marks the whole column changed once. No per-row Bevy
            // metadata crosses the thread boundary and neither column is copied.
            let output: &mut [A] = &mut output;
            if let Some((pool, rows)) = &self.parallel
                && output.len() / rows.get() >= 2
                && pool.current_num_threads() > 1
            {
                stats.parallel += output.len();
                pool.install(|| {
                    output.par_chunks_mut(rows.get()).zip_eq(input.par_chunks(rows.get())).for_each(apply);
                });
            } else {
                stats.serial += output.len();
                apply((output, input));
            }
        }
        stats
    }
}
