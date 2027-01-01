//! Reusable fixed-step city simulation core: traffic, ECS population and spatial feedback.

mod population;
mod space;
mod traffic;

use population::Population;
use simivo::core::Tick;
use simivo::spatial::Point;
use space::Space;
use std::sync::Arc;
use std::time::{Duration, Instant};
use traffic::Traffic;

pub use space::Stats as SpaceStats;
pub use traffic::Stats as TrafficStats;

pub const SEED: u32 = 0x1357_9bdf;
pub const STEP: Duration = Duration::from_millis(20);
pub const EXTENT: i32 = 3200;
pub const NODES: usize = 10_000;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Sample {
    pub traffic: TrafficStats,
    pub space: SpaceStats,
    pub hash: u64,
    pub traffic_ns: u128,
    pub ecs_ns: u128,
    pub space_ns: u128,
    pub hash_ns: u128,
}

pub struct City {
    population: Population,
    traffic: Traffic,
    space: Space,
    vehicles: usize,
    sample: Sample,
}

impl City {
    pub fn new(entities: usize, vehicles: usize, mode: &str, queries: usize) -> Result<Self, String> {
        if !matches!(mode, "baseline" | "parallel" | "indexed" | "packed" | "optimized" | "hot" | "hold") {
            return Err(format!("invalid city mode: {mode}"));
        }
        if vehicles > entities {
            return Err("vehicle count exceeds entity count".into());
        }
        if entities == 0 || entities > 1_000_000 {
            return Err("expected 1..=1000000 entities".into());
        }
        if !(space::QUERIES..=32_000).contains(&queries) {
            return Err(format!("invalid query count: {queries}"));
        }
        if queries != space::QUERIES && mode != "hot" {
            return Err("only hot mode supports more than 32 queries".into());
        }
        let mut traffic = Traffic::new(vehicles, SEED);
        let pool = if matches!(mode, "parallel" | "indexed" | "optimized" | "hot" | "hold") {
            let pool = rayon::ThreadPoolBuilder::new().num_threads(4).build().map_err(|e| e.to_string())?;
            Some(Arc::new(pool))
        } else {
            None
        };
        traffic.hold_recovery(mode == "hold");
        let space = if matches!(mode, "hot" | "hold") {
            let workers = pool.as_ref().unwrap().clone();
            traffic.set_pool(workers.clone());
            Space::hot(entities, vehicles, queries, workers)
        } else if mode == "optimized" {
            traffic.set_pool(pool.as_ref().unwrap().clone());
            Space::adaptive(entities, vehicles)
        } else {
            Space::new(entities, vehicles, mode == "indexed")
        };
        let population = Population::new(entities, SEED, traffic.nodes(), pool);
        Ok(Self { population, traffic, space, vehicles, sample: Sample::default() })
    }

    pub fn step(&mut self, tick: Tick) {
        assert_eq!(tick.step, STEP);
        let start = Instant::now();
        // Use the previous committed pedestrian snapshot; the first tick has no history.
        let traffic = self.traffic.tick(tick.index, self.space.density());
        let nodes = self.traffic.nodes();
        assert_eq!(nodes.len(), self.vehicles);
        assert_eq!(traffic.queued + traffic.moving + traffic.arrived, self.vehicles);
        let after_traffic = Instant::now();
        self.population.step(tick.index, nodes);
        let after_ecs = Instant::now();
        let points = &self.population.points;
        let space = self.space.update(points, tick.index);
        let after_space = Instant::now();
        // Ordered over permanent IDs, independent of worker scheduling and GPU atomics.
        let mut hash = self.traffic.digest() ^ space.digest.rotate_left(17);
        if self.population.ordered() > 0 {
            hash ^= self.population.orders_digest().rotate_left(7);
        }
        for point in points {
            let xy = (point.x as u64) << 32 | point.y as u64;
            hash = (hash ^ xy).wrapping_mul(0x0100_0000_01b3);
        }
        self.sample = Sample {
            traffic,
            space,
            hash,
            traffic_ns: (after_traffic - start).as_nanos(),
            ecs_ns: (after_ecs - after_traffic).as_nanos(),
            space_ns: (after_space - after_ecs).as_nanos(),
            hash_ns: after_space.elapsed().as_nanos(),
        };
    }

    /// Permanent-ID positions with vehicles first, populated at tick 0 as well.
    pub fn points(&self) -> &[Point] {
        &self.population.points
    }

    /// Current FIFO occupancy for all 10,000 junctions in row-major order.
    pub fn queues(&self) -> impl Iterator<Item = u32> {
        self.traffic.queues()
    }

    pub fn sample(&self) -> &Sample {
        &self.sample
    }

    pub fn set_jam(&mut self, on: bool) {
        self.traffic.set_jam(on);
    }

    pub fn jam(&self) -> bool {
        self.traffic.jam()
    }

    /// Issue a persistent move order to a single pedestrian in the ECS world.
    pub fn order_move(&mut self, id: usize, to: Point) {
        if id < self.vehicles || id >= self.population.points.len() {
            return;
        }
        self.population.order_move(id, to);
    }

    /// Assign pedestrian destinations in stable input order. Ignore vehicle and invalid IDs.
    pub fn order_moves(&mut self, orders: impl IntoIterator<Item = (usize, Point)>) {
        let pedestrians = self.vehicles..self.population.points.len();
        self.population.order_moves(orders.into_iter().filter(|(id, _)| pedestrians.contains(id)));
    }

    pub fn audit(&mut self, tick: u64) {
        self.traffic.verify();
        self.population.verify(self.traffic.nodes());
        self.space.verify(&self.population.points, tick);
    }

    pub fn density(&self) -> &[u32] {
        self.space.density()
    }

    pub fn space_timings(&self) -> [u64; 3] {
        self.space.timings()
    }

    pub fn traffic_timings(&self) -> [u64; 3] {
        self.traffic.timings()
    }

    pub fn row_frames(&self) -> u64 {
        self.space.row_frames
    }

    pub fn entities(&self) -> usize {
        self.population.points.len()
    }

    pub fn vehicles(&self) -> usize {
        self.vehicles
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tick(index: u64) -> Tick {
        Tick { index, step: STEP }
    }

    #[test]
    fn tick_zero_exposes_real_positions_and_queues_before_stepping() {
        let city = City::new(10_000, 1_000, "hot", 32).unwrap();
        assert_eq!((city.entities(), city.vehicles()), (10_000, 1_000));
        assert!(!city.jam());
        let points = city.points();
        assert_eq!(points.len(), 10_000);
        for &p in points {
            assert!((0..EXTENT).contains(&p.x) && (0..EXTENT).contains(&p.y));
        }
        for &p in &points[1_000..] {
            assert!((24..3176).contains(&p.x) && (24..3176).contains(&p.y));
        }
        let queues: Vec<u32> = city.queues().collect();
        assert_eq!(queues.len(), NODES);
        assert_eq!(queues.iter().sum::<u32>(), 1_000);
        let mut counts = vec![0_u32; NODES];
        for &p in &points[..1_000] {
            counts[(p.y as usize / 32) * 100 + p.x as usize / 32] += 1;
        }
        assert_eq!(counts, queues);
    }

    #[test]
    fn validates_arguments_and_matches_across_all_modes() {
        assert!(City::new(100, 10, "unknown", 32).is_err());
        assert!(City::new(100, 101, "hot", 32).is_err());
        assert!(City::new(100, 10, "hot", 16).is_err());
        assert!(City::new(100, 10, "baseline", 64).is_err());
        assert!(City::new(100, 10, "hold", 64).is_err());

        let modes = ["baseline", "parallel", "indexed", "packed", "optimized", "hot", "hold"];
        let mut cities: Vec<City> = modes.iter().map(|m| City::new(4096, 410, m, 32).unwrap()).collect();
        for c in &cities[1..] {
            assert_eq!(c.points(), cities[0].points());
            assert!(c.queues().eq(cities[0].queues()));
        }
        for t in 1..=35 {
            for c in &mut cities {
                c.step(tick(t));
            }
            let expected_hash = cities[0].sample().hash;
            let expected_traffic = cities[0].sample().traffic;
            let expected_space = cities[0].sample().space;
            for (mode, c) in modes.iter().zip(&mut cities) {
                assert_eq!(c.sample().hash, expected_hash, "mode={mode}, tick={t}");
                assert_eq!(c.sample().traffic, expected_traffic, "mode={mode}, tick={t}");
                assert_eq!(c.sample().space, expected_space, "mode={mode}, tick={t}");
                if t == 1 || t == 31 || t == 35 {
                    c.audit(t);
                }
            }
        }

        let mut base = City::new(10_000, 1_000, "baseline", 32).unwrap();
        let mut hot = City::new(10_000, 1_000, "hot", 32).unwrap();
        assert_eq!(hot.points(), base.points());
        for t in 1..=35 {
            base.step(tick(t));
            hot.step(tick(t));
            assert_eq!(hot.sample().hash, base.sample().hash, "tick={t}");
            assert_eq!(hot.sample().traffic, base.sample().traffic, "tick={t}");
            assert_eq!(hot.sample().space, base.sample().space, "tick={t}");
            assert_eq!(hot.points(), base.points(), "tick={t}");
            assert!(hot.queues().eq(base.queues()), "tick={t}");
        }
        hot.audit(35);
    }

    #[test]
    fn jam_adds_congestion_and_restores_quotas_when_disabled() {
        let mut normal = City::new(10_000, 1_000, "hot", 32).unwrap();
        let mut jammed = City::new(10_000, 1_000, "hot", 32).unwrap();
        for t in 1..=5 {
            normal.step(tick(t));
            jammed.step(tick(t));
            assert_eq!(jammed.sample().hash, normal.sample().hash);
        }
        jammed.set_jam(true);
        assert!(jammed.jam());
        let mut normal_queued = 0;
        let mut jammed_queued = 0;
        for t in 6..=35 {
            normal.step(tick(t));
            jammed.step(tick(t));
            normal_queued += normal.sample().traffic.queued;
            jammed_queued += jammed.sample().traffic.queued;
            assert_eq!(jammed.queues().sum::<u32>(), 1_000);
            assert_eq!(jammed.queues().max().unwrap_or(0) as usize, jammed.sample().traffic.max_queue);
        }
        jammed.audit(35);
        assert!(jammed_queued > normal_queued);
        assert_ne!(jammed.sample().hash, normal.sample().hash);

        let jammed_peak = jammed.sample().traffic.queued;
        jammed.set_jam(false);
        assert!(!jammed.jam());
        for t in 36..=60 {
            jammed.step(tick(t));
        }
        jammed.audit(60);
        assert!(jammed.sample().traffic.queued < jammed_peak);
    }

    #[test]
    fn order_move_drives_ecs_spatial_density_and_traffic_feedback() {
        // Vehicle and out-of-range IDs are ignored and keep exact baseline equivalence.
        let mut untouched = City::new(10_000, 1_000, "hot", 32).unwrap();
        let mut ignored = City::new(10_000, 1_000, "hot", 32).unwrap();
        ignored.order_move(0, Point::new(100, 100));
        ignored.order_move(999, Point::new(200, 200));
        ignored.order_move(10_000, Point::new(300, 300));
        untouched.step(tick(1));
        ignored.step(tick(1));
        assert_eq!(ignored.sample().hash, untouched.sample().hash);
        assert_eq!(ignored.points(), untouched.points());
        ignored.audit(1);

        // Ordering a single pedestrian updates ECS, spatial density and traffic cost feedback.
        let mut single_base = City::new(10_000, 1_000, "hot", 32).unwrap();
        let mut single_ordered = City::new(10_000, 1_000, "hot", 32).unwrap();
        let single_goal =
            if single_ordered.points()[1_000].x < 1600 { Point::new(2416, 2416) } else { Point::new(816, 816) };
        single_ordered.order_move(1_000, single_goal);
        for t in 1..=61 {
            single_base.step(tick(t));
            single_ordered.step(tick(t));
        }
        single_ordered.audit(61);
        assert_eq!(single_ordered.points()[1_000], single_goal);
        assert_ne!(single_ordered.points()[1_000], single_base.points()[1_000]);
        assert_ne!(single_ordered.density(), single_base.density());
        assert_ne!(single_ordered.sample().space.digest, single_base.sample().space.digest);
        assert_ne!(single_ordered.traffic.digest(), single_base.traffic.digest());
        assert_ne!(single_ordered.sample().hash, single_base.sample().hash);

        // Ordering pedestrians onto a hub cell updates ECS, spatial density and traffic routing.
        let mut base = City::new(10_000, 1_000, "hot", 32).unwrap();
        let mut ordered = City::new(10_000, 1_000, "hot", 32).unwrap();
        let goal = Point::new(25 * 32 + 16, 25 * 32 + 16);
        for id in 1_000..1_500 {
            ordered.order_move(id, goal);
        }
        for t in 1..=61 {
            base.step(tick(t));
            ordered.step(tick(t));
            if t == 1 || t == 31 || t == 61 {
                ordered.audit(t);
            }
        }
        assert!(ordered.points()[1_000..1_500].iter().all(|&p| p == goal));
        assert!(ordered.density()[2525] >= 500);
        assert!(ordered.density()[2525] > base.density()[2525]);
        assert_ne!(ordered.sample().space.digest, base.sample().space.digest);
        assert_ne!(ordered.traffic.digest(), base.traffic.digest());
        assert_ne!(ordered.sample().hash, base.sample().hash);
    }
}
