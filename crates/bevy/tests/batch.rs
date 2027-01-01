use simivo_bevy::{
    batch::{BatchStats, BatchUpdate},
    ecs::prelude::*,
};
use std::{num::NonZeroUsize, sync::Arc};

#[derive(Component, Debug, PartialEq)]
struct Counter(i64);
#[derive(Component)]
struct Increment(i64);
#[derive(Component)]
struct Marker;
#[derive(Component)]
#[component(storage = "SparseSet")]
struct Sparse(i64);

fn increment(a: &mut Counter, b: &Increment) {
    a.0 += b.0;
}

#[test]
fn cached_query_tracks_new_tables_and_marks_only_matching_outputs() {
    let mut world = World::new();
    let mut update = BatchUpdate::<Counter, Increment>::new(&mut world);
    assert_eq!(update.for_each(&mut world, increment), BatchStats::default());
    let first = world.spawn((Counter(0), Increment(3))).id();
    let single = world.spawn(Counter(99)).id();
    assert_eq!(update.for_each(&mut world, increment).serial, 1);
    let second = world.spawn((Counter(4), Increment(-3), Marker)).id();
    world.clear_trackers();
    assert_eq!(update.for_each(&mut world, increment).serial, 2);
    assert_eq!(world.get::<Counter>(first).unwrap().0, 6);
    assert_eq!(world.get::<Counter>(second).unwrap().0, 1);
    assert_eq!(world.get::<Counter>(single).unwrap().0, 99);
    assert_eq!(world.query_filtered::<Entity, Changed<Counter>>().iter(&world).count(), 2);
    assert_eq!(world.query_filtered::<Entity, Changed<Increment>>().iter(&world).count(), 0);
    world.entity_mut(first).remove::<Increment>();
    assert_eq!(update.for_each(&mut world, increment).serial, 1);
}

#[test]
fn uneven_parallel_chunks_and_tiny_tables_respect_module_boundaries() {
    let mut world = World::new();
    let ids: Vec<_> = world.spawn_batch((0..103).map(|i| (Counter(i), Increment(2 * i)))).collect();
    world.spawn((Counter(7), Increment(11), Marker));
    let pool = Arc::new(rayon::ThreadPoolBuilder::new().num_threads(3).build().unwrap());
    let mut update = BatchUpdate::<Counter, Increment>::new(&mut world).with_pool(pool, NonZeroUsize::new(8).unwrap());
    world.clear_trackers();
    for _ in 0..10 {
        assert_eq!(update.for_each(&mut world, increment), BatchStats { serial: 1, parallel: 103, fallback: 0 });
    }
    for (i, id) in ids.into_iter().enumerate() {
        assert_eq!(world.get::<Counter>(id).unwrap().0, i as i64 * 21);
    }
    assert_eq!(world.query_filtered::<Entity, Changed<Counter>>().iter(&world).count(), 104);
}

#[test]
fn sparse_storage_falls_back_without_skipping_or_double_visiting() {
    let mut world = World::new();
    let mut update = BatchUpdate::<Counter, Sparse>::new(&mut world);
    let id = world.spawn((Counter(3), Sparse(11))).id();
    world.spawn(Counter(-1));
    let stats = update.for_each(&mut world, |c, s| c.0 += s.0);
    assert_eq!(stats, BatchStats { fallback: 1, ..Default::default() });
    assert_eq!(world.get::<Counter>(id).unwrap().0, 14);
}

#[test]
fn disabled_rows_are_excluded_until_reenabled() {
    use simivo_bevy::ecs::entity_disabling::Disabled;
    let mut world = World::new();
    let id = world.spawn((Counter(0), Increment(3), Disabled)).id();
    let mut update = BatchUpdate::<Counter, Increment>::new(&mut world);
    assert_eq!(update.for_each(&mut world, increment), BatchStats::default());
    world.entity_mut(id).remove::<Disabled>();
    update.for_each(&mut world, increment);
    assert_eq!(world.get::<Counter>(id).unwrap().0, 3);
}

#[test]
fn chunk_cutoff_and_pool_membership() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    let rows = NonZeroUsize::new(16_384).unwrap();
    let mut world = World::new();
    assert_eq!(world.spawn_batch((0..32_767).map(|i| (Counter(i), Increment(1)))).count(), 32_767);
    let pool = Arc::new(rayon::ThreadPoolBuilder::new().num_threads(4).build().unwrap());
    let mut update = BatchUpdate::<Counter, Increment>::new(&mut world).with_pool(pool.clone(), rows);
    assert_eq!(update.for_each(&mut world, increment).serial, 32_767);
    world.spawn((Counter(0), Increment(1)));
    let mask = AtomicUsize::new(0);
    let stats = update.for_each(&mut world, |a, b| {
        let index = pool.current_thread_index().expect("not running on the supplied pool");
        mask.fetch_or(1 << index, Ordering::Relaxed);
        increment(a, b);
    });
    assert_eq!(stats.parallel, 32_768);
    assert_ne!(mask.into_inner(), 0);
    let single = Arc::new(rayon::ThreadPoolBuilder::new().num_threads(1).build().unwrap());
    let mut update = BatchUpdate::<Counter, Increment>::new(&mut world).with_pool(single, rows);
    assert_eq!(update.for_each(&mut world, increment).serial, 32_768);
}
