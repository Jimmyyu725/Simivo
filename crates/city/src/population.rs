//! A fixed population. Nothing spawns, despawns or changes archetype after setup.
use bevy_ecs::prelude::{Component, QueryState, World};
use simivo::bevy::batch::BatchUpdate;
use simivo::spatial::Point;
use std::{num::NonZeroUsize, sync::Arc};

const MAP: i32 = 3200;
const NO_ORDER: [i16; 2] = [-1, -1];

#[derive(Component)]
struct Position(Point);

#[derive(Component)]
struct Resident {
    id: usize,
    home: Point,
    offset: [i8; 2],
    order: [i16; 2],
}

fn scramble(mut v: u32) -> u32 {
    v ^= v >> 16;
    v = v.wrapping_mul(0x7feb352d);
    v ^= v >> 15;
    v = v.wrapping_mul(0x846ca68b);
    v ^ (v >> 16)
}

fn vehicle_point(id: usize, node: u32) -> Point {
    Point::new((node % 100) as i32 * 32 + (id % 32) as i32, (node / 100) as i32 * 32 + (id / 32 % 32) as i32)
}

fn order_mix(id: usize, order: [i16; 2]) -> u64 {
    let word = ((id as u64) << 32) | (u64::from(order[0] as u16) << 16) | u64::from(order[1] as u16);
    let mut x = word.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

fn spawn(id: usize, seed: u32, nodes: &[u32]) -> (Position, Resident) {
    let x = scramble(seed ^ id as u32);
    let y = scramble(x ^ 0xa076_1d65);
    let home = Point::new(24 + (x % 3152) as i32, 24 + (y % 3152) as i32);
    let offset = [(((x >> 16) % 95) as i32 - 47) as i8, (((y >> 16) % 95) as i32 - 47) as i8];
    let pos = nodes.get(id).map_or(home, |&node| vehicle_point(id, node));
    (Position(pos), Resident { id, home, offset, order: NO_ORDER })
}

fn place(p: &mut Position, actor: &Resident, cars: &[u32], tick: u64, hub: Option<i32>) {
    if let Some(&node) = cars.get(actor.id) {
        // Sub-cell offsets separate markers without changing their road node.
        p.0 = vehicle_point(actor.id, node);
        return;
    }
    if actor.order[0] >= 0 {
        let goal_x = i32::from(actor.order[0]);
        let goal_y = i32::from(actor.order[1]);
        p.0.x += (goal_x - p.0.x).clamp(-64, 64);
        p.0.y += (goal_y - p.0.y).clamp(-64, 64);
        return;
    }
    // The same quarter of pedestrians converges on two consecutive hubs, then
    // disperses. Approach the target from the previous position, never teleport.
    let target = match hub {
        Some(center) if actor.id.is_multiple_of(4) => {
            Point::new(center + i32::from(actor.offset[0]), center + i32::from(actor.offset[1]))
        }
        _ => actor.home,
    };
    let approach = |current: i32, goal: i32, phase: u64| {
        let wave = ((tick.wrapping_add(phase) & 63) as i32 - 32).abs() - 16;
        current + (goal + wave - current).clamp(-64, 64)
    };
    p.0.x = approach(p.0.x, target.x, actor.id as u64);
    p.0.y = approach(p.0.y, target.y, (actor.id as u64).wrapping_mul(17));
}

type ReadActors = QueryState<(&'static Position, &'static Resident)>;
type WriteResidents = QueryState<&'static mut Resident>;

fn single_table<'w>(read: &mut ReadActors, world: &'w World, size: usize) -> Option<(&'w [Position], &'w [Resident])> {
    let mut tables = read.contiguous_iter(world).ok()?;
    let table = tables.next()?;
    (table.0.len() == size && tables.next().is_none()).then_some(table)
}

fn ids_match_rows(actors: &[Resident]) -> bool {
    actors.iter().enumerate().all(|(row, actor)| actor.id == row)
}

pub struct Population {
    world: World,
    batch: BatchUpdate<Position, Resident>,
    read: ReadActors,
    write_residents: WriteResidents,
    row_matches_id: bool,
    export_by_row: bool,
    ordered: usize,
    orders_digest: u64,
    pub points: Vec<Point>,
}

impl Population {
    pub fn new(size: usize, seed: u32, nodes: &[u32], pool: Option<Arc<rayon::ThreadPool>>) -> Self {
        let mut world = World::new();
        assert_eq!(world.spawn_batch((0..size).map(|id| spawn(id, seed, nodes))).count(), size);
        let mut batch = BatchUpdate::new(&mut world);
        let parallel = pool.is_some();
        if let Some(pool) = pool {
            batch = batch.with_pool(pool, NonZeroUsize::new(16_384).unwrap());
        }
        let mut read = world.query();
        let write_residents: WriteResidents = world.query();
        // Check actual table rows, not spawn or worker order. The private world
        // never changes structure after setup and place writes only Position.
        let row_matches_id = single_table(&mut read, &world, size).is_some_and(|(_, a)| ids_match_rows(a));
        let export_by_row = parallel && row_matches_id;
        let mut points = vec![Point::default(); size];
        if export_by_row && let Some((positions, actors)) = single_table(&mut read, &world, size) {
            debug_assert!(ids_match_rows(actors));
            for (point, pos) in points.iter_mut().zip(positions) {
                *point = pos.0;
            }
        } else {
            for (pos, actor) in read.iter(&world) {
                points[actor.id] = pos.0;
            }
        }
        Self {
            world,
            batch,
            read,
            write_residents,
            row_matches_id,
            export_by_row,
            ordered: 0,
            orders_digest: 0,
            points,
        }
    }

    pub fn ordered(&self) -> usize {
        self.ordered
    }

    pub fn orders_digest(&self) -> u64 {
        self.orders_digest
    }

    pub fn order_move(&mut self, id: usize, to: Point) {
        self.order_moves(std::iter::once((id, to)));
    }

    // Change the actual ECS components, acquiring the mutable query once per batch.
    // Process repeated IDs in submission order so that "last wins" also applies
    // to the incremental digest. Never infer entity identity from table order.
    pub fn order_moves(&mut self, orders: impl Iterator<Item = (usize, Point)>) {
        let ordered = &mut self.ordered;
        let digest = &mut self.orders_digest;
        let mut assign = |actor: &mut Resident, to: Point| {
            let goal = [to.x.clamp(0, MAP - 1) as i16, to.y.clamp(0, MAP - 1) as i16];
            let old = std::mem::replace(&mut actor.order, goal);
            if old[0] >= 0 {
                *digest ^= order_mix(actor.id, old);
            } else {
                *ordered += 1;
            }
            *digest ^= order_mix(actor.id, goal);
        };
        if self.row_matches_id
            && let Ok(mut tables) = self.write_residents.contiguous_iter_mut(&mut self.world)
            && let Some(mut table) = tables.next()
            && table.len() == self.points.len()
            && tables.next().is_none()
        {
            for (id, to) in orders {
                if let Some(actor) = table.get_mut(id) {
                    debug_assert_eq!(actor.id, id);
                    assign(actor, to);
                }
            }
            return;
        }
        for (id, to) in orders {
            if let Some(mut actor) = self.write_residents.iter_mut(&mut self.world).find(|a| a.id == id) {
                assign(&mut actor, to);
            }
        }
    }

    pub fn step(&mut self, tick: u64, nodes: &[u32]) {
        let hub = match (tick - 1) % 300 {
            120..180 => Some(25 * 32 + 16),
            180..240 => Some(75 * 32 + 16),
            _ => None,
        };
        self.world.clear_trackers();
        let counts = self.batch.for_each(&mut self.world, |pos, actor| place(pos, actor, nodes, tick, hub));
        assert_eq!(counts.serial + counts.parallel, self.points.len());
        if self.export_by_row
            && let Some((positions, actors)) = single_table(&mut self.read, &self.world, self.points.len())
        {
            debug_assert!(ids_match_rows(actors));
            for (point, pos) in self.points.iter_mut().zip(positions) {
                *point = pos.0;
            }
        } else {
            for (pos, actor) in self.read.iter(&self.world) {
                self.points[actor.id] = pos.0;
            }
        }
    }

    pub fn verify(&mut self, nodes: &[u32]) {
        let mut seen = vec![false; self.points.len()];
        let mut ordered = 0;
        let mut orders_digest = 0_u64;
        for (p, actor) in self.read.iter(&self.world) {
            assert!(!std::mem::replace(&mut seen[actor.id], true));
            assert_eq!(p.0, self.points[actor.id]);
            assert!((0..MAP).contains(&p.0.x) && (0..MAP).contains(&p.0.y));
            if let Some(&node) = nodes.get(actor.id) {
                assert_eq!(node, (p.0.y / 32 * 100 + p.0.x / 32) as u32);
                assert_eq!(actor.order, NO_ORDER);
            } else if actor.order[0] >= 0 {
                assert!((0..MAP).contains(&i32::from(actor.order[0])));
                assert!((0..MAP).contains(&i32::from(actor.order[1])));
                ordered += 1;
                orders_digest ^= order_mix(actor.id, actor.order);
            }
        }
        assert!(seen.iter().all(|s| *s));
        assert_eq!((ordered, orders_digest), (self.ordered, self.orders_digest));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn row_export_matches_id_scatter_across_chunks_and_hub_changes() {
        for (size, cars) in [(4096, 410), (32_771, 16_385)] {
            let mut nodes: Vec<_> = (0_u32..cars).map(|id| id % 10_000).collect();
            let mut baseline = Population::new(size, 100, &nodes, None);
            let pool = rayon::ThreadPoolBuilder::new().num_threads(4).build().unwrap();
            let mut parallel = Population::new(size, 100, &nodes, Some(Arc::new(pool)));
            assert!(!baseline.export_by_row);
            assert!(parallel.export_by_row);
            assert_eq!(parallel.points, baseline.points);
            baseline.verify(&nodes);
            parallel.verify(&nodes);
            for tick in [1, 120, 121, 180, 181, 240, 241, 300, 301] {
                nodes.rotate_left(1);
                baseline.step(tick, &nodes);
                parallel.step(tick, &nodes);
                assert_eq!(parallel.points, baseline.points, "size={size}, tick={tick}");
                parallel.verify(&nodes);
            }
        }
    }

    #[test]
    fn row_export_rejects_permuted_ids() {
        let actors = [0, 2, 1, 3].map(|id| spawn(id, 100, &[]).1);
        assert!(!ids_match_rows(&actors));
    }

    #[test]
    fn crowd_migrates_and_returns_to_the_original_neighborhood() {
        let mut pop = Population::new(4096, 100, &[9001], None);
        pop.verify(&[9001]);
        let mut start = None;
        for tick in 1..=300 {
            pop.step(tick, &[9001]);
            pop.verify(&[9001]);
            let p = pop.points[4];
            match tick {
                60 => start = Some(p),
                180 | 240 => {
                    let hub = if tick == 180 { 816 } else { 2416 };
                    assert!((p.x - hub).abs() <= 63 && (p.y - hub).abs() <= 63);
                }
                300 => {
                    let first = start.unwrap();
                    assert!((p.x - first.x).abs() <= 32 && (p.y - first.y).abs() <= 32);
                }
                _ => {}
            }
        }
    }

    #[test]
    fn repeated_bulk_assignments_match_scattered_row_updates() {
        let nodes = [42];
        let mut bulk = Population::new(128, 100, &nodes, None);
        let mut scalar = Population::new(128, 100, &nodes, None);
        scalar.row_matches_id = false;
        let orders = [
            (1, Point::new(42, 919)),
            (127, Point::new(-100, 5500)),
            (129, Point::new(800, 250)),
            (1, Point::new(2048, 35)),
        ];
        bulk.order_moves(orders.into_iter());
        for (id, goal) in orders {
            scalar.order_move(id, goal);
        }
        assert_eq!(bulk.ordered(), 2);
        assert_eq!(bulk.orders_digest(), scalar.orders_digest());
        for tick in 1..=60 {
            bulk.step(tick, &nodes);
            scalar.step(tick, &nodes);
            assert_eq!(bulk.points, scalar.points);
        }
        assert_eq!(bulk.points[1], Point::new(2048, 35));
        assert_eq!(bulk.points[127], Point::new(0, 3199));
        bulk.verify(&nodes);
    }

    #[test]
    fn order_move_persists_in_ecs_clamps_bounds_and_matches_parallel() {
        let nodes: Vec<u32> = (0_u32..32).map(|id| id * 13 % 10_000).collect();
        let mut baseline = Population::new(512, 100, &nodes, None);
        let pool = rayon::ThreadPoolBuilder::new().num_threads(4).build().unwrap();
        let mut parallel = Population::new(512, 100, &nodes, Some(Arc::new(pool)));

        // Pedestrian 32 is divisible by four and would otherwise migrate to hubs.
        for pop in [&mut baseline, &mut parallel] {
            pop.order_move(32, Point::new(-50, 9999));
            pop.order_move(33, Point::new(1000, 1200));
            assert_eq!(pop.ordered(), 2);
        }
        let mut prev = baseline.points[32];
        for tick in 1..=250 {
            baseline.step(tick, &nodes);
            parallel.step(tick, &nodes);
            assert_eq!(parallel.points, baseline.points, "tick={tick}");
            let cur = baseline.points[32];
            assert!((cur.x - prev.x).abs() <= 64 && (cur.y - prev.y).abs() <= 64);
            prev = cur;
            if tick >= 60 {
                assert_eq!(cur, Point::new(0, 3199));
                assert_eq!(baseline.points[33], Point::new(1000, 1200));
            }
            if tick == 1 || tick.is_multiple_of(50) {
                baseline.verify(&nodes);
                parallel.verify(&nodes);
            }
        }

        // Updating an existing order redirects smoothly without double-counting.
        for pop in [&mut baseline, &mut parallel] {
            pop.order_move(32, Point::new(500, 500));
            assert_eq!(pop.ordered(), 2);
        }
        baseline.step(251, &nodes);
        parallel.step(251, &nodes);
        assert_eq!(baseline.points[32], Point::new(64, 3135));
        assert_eq!(parallel.points, baseline.points);
        for tick in 252..=300 {
            baseline.step(tick, &nodes);
            parallel.step(tick, &nodes);
        }
        assert_eq!(baseline.points[32], Point::new(500, 500));
        assert_eq!(parallel.points, baseline.points);
        baseline.verify(&nodes);
        parallel.verify(&nodes);
    }
}
