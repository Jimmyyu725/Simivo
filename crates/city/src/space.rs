//! Frame-local city index. Slice positions are permanent entity IDs.

use rayon::prelude::*;
use simivo::spatial::Point;
use std::{sync::Arc, time::Instant};

const SIDE: usize = 100;
const CELLS: usize = SIDE * SIDE;
const WIDTH: i32 = 32;
const EXTENT: i32 = SIDE as i32 * WIDTH;
pub(crate) const QUERIES: usize = 32;
const END: u32 = u32::MAX;
const PIXELS: usize = (WIDTH * WIDTH) as usize;
const REACH: [i32; WIDTH as usize + 1] = {
    let mut reach = [0; WIDTH as usize + 1];
    let mut y = 0;
    while y <= WIDTH {
        reach[y as usize] = (WIDTH * WIDTH - y * y).isqrt();
        y += 1;
    }
    reach
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    pub queries: usize,
    pub candidates: usize,
    pub p95: usize,
    pub max_candidates: usize,
    pub hottest: usize,
    pub hits: usize,
    pub digest: u64,
}

enum Index {
    Rows(Vec<Vec<u32>>),
    // One sequential link write per ID. No per-cell allocations or migration backlog.
    Chains { heads: Vec<u32>, next: Vec<u32>, cars: Vec<u32> },
    Hot(Hot),
}

pub struct Space {
    entities: usize,
    vehicles: usize,
    density: Vec<u32>,
    index: Index,
    spare: Option<Index>,
    previous_work: usize,
    centers: Vec<Point>,
    batch: Batch,
    timings: [u64; 3],
    pub row_frames: u64,
}

fn cell(p: Point) -> usize {
    assert!((0..EXTENT).contains(&p.x) && (0..EXTENT).contains(&p.y));
    (p.y / WIDTH) as usize * SIDE + (p.x / WIDTH) as usize
}

fn neighborhood(center: Point) -> impl Iterator<Item = usize> {
    let axis = |v: i32| {
        let n = (v / WIDTH) as usize;
        n.saturating_sub(1)..=(n + 1).min(SIDE - 1)
    };
    let columns = axis(center.x);
    axis(center.y).flat_map(move |y| columns.clone().map(move |x| y * SIDE + x))
}

// Mix the query and ID together before summing, independent of bucket traversal order.
fn contribution(query: usize, id: u32) -> u64 {
    let pair = ((query as u64) << 32) | u64::from(id);
    let mut x = pair.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

// Reuse a single probe's IDs, not an entities-by-queries result matrix. Keeping
// filtering separate also lets the digest loop stream a contiguous slice.
struct Batch {
    ids: Vec<u32>,
    counts: Vec<usize>,
    hits: usize,
    digest: u64,
    filter_ns: u64,
    digest_ns: u64,
}

impl Batch {
    fn new(entities: usize, queries: usize) -> Self {
        Self {
            ids: Vec::with_capacity(entities),
            counts: vec![0; queries],
            hits: 0,
            digest: 0,
            filter_ns: 0,
            digest_ns: 0,
        }
    }

    fn run(&mut self, centers: &[Point], mut visit: impl FnMut(Point, &mut Vec<u32>) -> usize) {
        let start = Instant::now();
        self.hits = 0;
        self.digest = 0;
        self.digest_ns = 0;
        for (query, &center) in centers.iter().enumerate() {
            self.ids.clear();
            self.counts[query] = visit(center, &mut self.ids);
            let filtered = Instant::now();
            self.hits += self.ids.len();
            let mut digest = 0_u64;
            for &id in &self.ids {
                digest = digest.wrapping_add(contribution(query, id));
            }
            self.digest = self.digest.wrapping_add(digest);
            self.digest_ns += filtered.elapsed().as_nanos() as u64;
        }
        self.filter_ns = (start.elapsed().as_nanos() as u64).saturating_sub(self.digest_ns);
    }
}

#[derive(Clone, Copy, Default)]
struct Entry {
    id: u32,
    x: u16,
    y: u16,
}

impl Entry {
    fn pixel(self) -> usize {
        (self.y as usize % WIDTH as usize) * WIDTH as usize + self.x as usize % WIDTH as usize
    }
}

// A disjoint ID range owns its histogram and scatter destinations. Count every
// cell for feedback and hottest, but materialize only this batch's neighborhoods.
struct Grid {
    counts: Vec<u32>,
    cars: Vec<u32>,
    starts: Vec<u32>,
    entries: Vec<Entry>,
    fine: Vec<usize>,
    rows: Vec<[u32; PIXELS + 1]>,
    ids: Vec<u32>,
}

impl Grid {
    fn new(len: usize) -> Self {
        Self {
            counts: vec![0; CELLS],
            cars: vec![0; CELLS],
            starts: vec![0; CELLS],
            entries: vec![Entry::default(); len],
            fine: vec![usize::MAX; CELLS],
            rows: vec![[0; PIXELS + 1]; len / PIXELS],
            ids: vec![0; len],
        }
    }

    fn build(&mut self, points: &[Point], base: usize, vehicles: usize, wanted: &[bool]) {
        let cars = vehicles.saturating_sub(base).min(points.len());
        self.counts.fill(0);
        for &p in &points[..cars] {
            self.counts[cell(p)] += 1;
        }
        self.cars.copy_from_slice(&self.counts);
        for &p in &points[cars..] {
            self.counts[cell(p)] += 1;
        }

        let mut end = 0;
        for (node, &count) in self.counts.iter().enumerate() {
            if wanted[node] {
                end += count;
            }
            self.starts[node] = end;
        }
        for (i, &p) in points.iter().enumerate() {
            let node = cell(p);
            if wanted[node] {
                self.starts[node] -= 1;
                let entry = Entry { id: (base + i) as u32, x: p.x as u16, y: p.y as u16 };
                self.entries[self.starts[node] as usize] = entry;
            }
        }

        // Subdivide at one entry per pixel on average, so all prefix tables
        // together fit in linear space, even after a crowd changes cells.
        self.fine.fill(usize::MAX);
        let mut used = 0;
        for (node, &count) in self.counts.iter().enumerate() {
            if (count as usize) < PIXELS || !wanted[node] {
                continue;
            }
            self.fine[node] = used;
            let offsets = &mut self.rows[used];
            used += 1;
            let mut end = self.starts[node];
            let entries = &self.entries[end as usize..(end + count) as usize];
            offsets.fill(0);
            for entry in entries {
                offsets[entry.pixel()] += 1;
            }
            for offset in &mut *offsets {
                end += *offset;
                *offset = end;
            }
            for entry in entries {
                let cursor = &mut offsets[entry.pixel()];
                *cursor -= 1;
                self.ids[*cursor as usize] = entry.id;
            }
        }
    }

    fn visit(&self, center: Point, hits: &mut Vec<u32>) -> usize {
        let mut candidates = 0;
        for node in neighborhood(center) {
            let count = self.counts[node] as usize;
            candidates += count;
            if let Some(offsets) = self.rows.get(self.fine[node]) {
                let x = center.x - (node % SIDE) as i32 * WIDTH;
                let y = center.y - (node / SIDE) as i32 * WIDTH;
                // Each clipped scanline of the closed disk is a single ID span.
                for row in (y - WIDTH).max(0)..(y + WIDTH + 1).min(WIDTH) {
                    let reach = REACH[row.abs_diff(y) as usize];
                    let lo = (x - reach).max(0);
                    let hi = (x + reach + 1).min(WIDTH);
                    if lo < hi {
                        let first = offsets[(row * WIDTH + lo) as usize];
                        let end = offsets[(row * WIDTH + hi) as usize];
                        hits.extend_from_slice(&self.ids[first as usize..end as usize]);
                    }
                }
            } else {
                let start = self.starts[node] as usize;
                for entry in &self.entries[start..start + count] {
                    let dx = i32::from(entry.x) - center.x;
                    let dy = i32::from(entry.y) - center.y;
                    if dx * dx + dy * dy <= WIDTH * WIDTH {
                        hits.push(entry.id);
                    }
                }
            }
        }
        candidates
    }
}

struct Hot {
    pool: Arc<rayon::ThreadPool>,
    wanted: Vec<bool>,
    chunk: usize,
    shards: Vec<(Grid, Batch)>,
}

impl Hot {
    fn build(&mut self, points: &[Point], vehicles: usize, centers: &[Point], density: &mut [u32]) -> usize {
        self.wanted.fill(false);
        for &center in centers {
            for node in neighborhood(center) {
                self.wanted[node] = true;
            }
        }
        let chunk = self.chunk;
        let wanted = &self.wanted;
        self.pool.install(|| {
            self.shards.par_iter_mut().enumerate().for_each(|(i, (grid, _))| {
                let base = i * chunk;
                grid.build(&points[base..(base + chunk).min(points.len())], base, vehicles, wanted);
            });
        });
        let mut hottest = 0;
        for (node, people) in density.iter_mut().enumerate() {
            let mut total = 0;
            for (grid, _) in &self.shards {
                total += grid.counts[node];
                *people += grid.counts[node] - grid.cars[node];
            }
            hottest = hottest.max(total);
        }
        hottest as usize
    }

    fn run(&mut self, centers: &[Point], out: &mut Batch) {
        self.pool.install(|| {
            self.shards.par_iter_mut().for_each(|(grid, batch)| {
                batch.run(centers, |center, hits| grid.visit(center, hits));
            });
        });
        // Merge each query before computing percentiles, in permanent ID-range order.
        let merge = Instant::now();
        out.counts.fill(0);
        out.hits = 0;
        out.digest = 0;
        out.filter_ns = 0;
        out.digest_ns = 0;
        for (_, part) in &self.shards {
            for (count, n) in out.counts.iter_mut().zip(&part.counts) {
                *count += n;
            }
            out.hits += part.hits;
            out.digest = out.digest.wrapping_add(part.digest);
            out.filter_ns += part.filter_ns;
            out.digest_ns += part.digest_ns;
        }
        out.filter_ns += merge.elapsed().as_nanos() as u64;
    }
}

impl Space {
    pub fn new(entities: usize, vehicles: usize, optimized: bool) -> Self {
        assert!(vehicles <= entities && u32::try_from(entities).is_ok());
        let index = if optimized {
            Index::Chains { heads: vec![END; CELLS], next: vec![END; entities], cars: vec![0; CELLS] }
        } else {
            Index::Rows(vec![Vec::new(); CELLS])
        };
        Self::with_index(entities, vehicles, QUERIES, index)
    }

    fn with_index(entities: usize, vehicles: usize, queries: usize, index: Index) -> Self {
        let scratch = if matches!(index, Index::Hot(_)) { 0 } else { entities };
        Self {
            entities,
            vehicles,
            density: vec![0; CELLS],
            index,
            spare: None,
            previous_work: 0,
            centers: vec![Point::default(); queries],
            batch: Batch::new(scratch, queries),
            timings: [0; 3],
            row_frames: 0,
        }
    }

    /// Chains are cheap to build but expensive to follow through a dense
    /// crowd. Adapt from the previous observed work, never the phase name.
    pub fn adaptive(entities: usize, vehicles: usize) -> Self {
        let mut space = Self::new(entities, vehicles, true);
        space.spare = Some(Index::Rows(vec![Vec::new(); CELLS]));
        space
    }

    /// Parallel frame-local index. Every larger batch is a prefix extension of
    /// the original 32 probes, with one scratch slice per disjoint ID range.
    pub fn hot(entities: usize, vehicles: usize, queries: usize, pool: Arc<rayon::ThreadPool>) -> Self {
        assert!(vehicles <= entities && u32::try_from(entities).is_ok());
        assert!(queries >= QUERIES && u32::try_from(queries).is_ok());
        let workers = pool.current_num_threads().min(entities.div_ceil(4096).max(1));
        let chunk = entities.div_ceil(workers).max(1);
        let shards = (0..entities.div_ceil(chunk).max(1))
            .map(|i| {
                let len = chunk.min(entities - i * chunk);
                (Grid::new(len), Batch::new(len, queries))
            })
            .collect();
        let hot = Hot { pool, wanted: vec![false; CELLS], chunk, shards };
        Self::with_index(entities, vehicles, queries, Index::Hot(hot))
    }

    /// Last step in ns: index wall time (including probe planning), filter
    /// work and digest work. The last two sum worker durations, not wall time;
    /// filter includes merging and order statistics, not pool dispatch.
    pub fn timings(&self) -> [u64; 3] {
        self.timings
    }

    /// Non-vehicle population from the most recent update, initially all zero.
    pub fn density(&self) -> &[u32] {
        &self.density
    }

    fn rebuild(&mut self, points: &[Point]) -> usize {
        self.density.fill(0);
        match &mut self.index {
            Index::Rows(rows) => {
                for row in &mut *rows {
                    row.clear();
                }
                for (id, &p) in points.iter().enumerate() {
                    let node = cell(p);
                    rows[node].push(id as u32);
                    self.density[node] += u32::from(id >= self.vehicles);
                }
                let mut hottest = 0;
                for row in rows {
                    hottest = hottest.max(row.len());
                    // Retain ordinary slack, but release the tails of departed crowds.
                    if row.capacity() / 4 > row.len().max(16) {
                        row.shrink_to_fit();
                    }
                }
                hottest
            }
            Index::Chains { heads, next, cars } => {
                heads.fill(END);
                cars.fill(0);
                for (id, (&p, link)) in points.iter().zip(next).enumerate() {
                    let node = cell(p);
                    *link = std::mem::replace(&mut heads[node], id as u32);
                    if id < self.vehicles {
                        cars[node] += 1;
                    } else {
                        self.density[node] += 1;
                    }
                }
                cars.iter().zip(&self.density).map(|(a, b)| (a + b) as usize).max().unwrap()
            }
            Index::Hot(hot) => hot.build(points, self.vehicles, &self.centers, &mut self.density),
        }
    }

    fn center(&self, points: &[Point], tick: u64, query: usize) -> Point {
        if query < 2 {
            let coord = (25 + 50 * query as i32) * WIDTH + WIDTH / 2;
            return Point { x: coord, y: coord };
        }
        // Spread probes across the fleet and cycle through all IDs. Without cars,
        // sample pedestrians instead; an empty world still issues all 32 probes.
        let pool = if self.vehicles == 0 { points } else { &points[..self.vehicles] };
        let count = pool.len() as u64;
        if count == 0 {
            return Point { x: 0, y: 0 };
        }
        if query < QUERIES {
            let offset = (query - 2) as u64 * count / (QUERIES - 2) as u64;
            return pool[((tick % count + offset) % count) as usize];
        }

        // Interleave fleet, hub columns and the migrating pedestrian cohort
        // (permanent IDs divisible by four). Bit reversal spreads every prefix
        // across its population without depending on the requested batch size.
        let slot = (query - QUERIES) / 3;
        let sample = |n: usize| {
            let offset = (u64::from((slot as u32).reverse_bits()) * n as u64) >> 32;
            ((tick % n as u64 + offset) % n as u64) as usize
        };
        match (query - QUERIES) % 3 {
            0 => pool[sample(pool.len())],
            1 => {
                let x = (25 + 50 * (slot % 2) as i32) * WIDTH + WIDTH / 2;
                let y = ((tick % EXTENT as u64 + (slot / 2) as u64 * 1977) % EXTENT as u64) as i32;
                Point { x, y }
            }
            _ => {
                let first = self.vehicles.next_multiple_of(4);
                if first < points.len() {
                    points[first + 4 * sample((points.len() - first).div_ceil(4))]
                } else {
                    points[sample(points.len())]
                }
            }
        }
    }
}

impl Index {
    // One-cell radius: visit the clipped 3x3 neighborhood, then test the closed disk.
    fn visit(&self, points: &[Point], center: Point, hits: &mut Vec<u32>) -> usize {
        if let Self::Hot(hot) = self {
            assert!(neighborhood(center).all(|node| hot.wanted[node]));
            return hot.shards.iter().map(|(grid, _)| grid.visit(center, hits)).sum();
        }
        let mut count = 0;
        let mut consider = |id: u32| {
            count += 1;
            let p = points[id as usize];
            let dx = p.x - center.x;
            let dy = p.y - center.y;
            if dx * dx + dy * dy <= WIDTH * WIDTH {
                hits.push(id);
            }
        };
        for node in neighborhood(center) {
            match self {
                Self::Rows(rows) => rows[node].iter().copied().for_each(&mut consider),
                Self::Chains { heads, next, .. } => {
                    let mut id = heads[node];
                    while id != END {
                        consider(id);
                        id = next[id as usize];
                    }
                }
                Self::Hot(_) => unreachable!(),
            }
        }
        count
    }
}

impl Space {
    pub fn update(&mut self, points: &[Point], tick: u64) -> Stats {
        let start = Instant::now();
        assert_eq!(points.len(), self.entities);
        if let Some(spare) = &mut self.spare {
            // Hysteresis avoids toggling at a single noisy crossover.
            let switch = match self.index {
                Index::Chains { .. } => self.previous_work > self.entities / 5,
                Index::Rows(_) => self.previous_work < self.entities / 10,
                Index::Hot(_) => unreachable!(),
            };
            if switch {
                std::mem::swap(&mut self.index, spare);
            }
        }
        self.row_frames += u64::from(matches!(self.index, Index::Rows(_)));
        let queries = self.centers.len();
        for query in 0..queries {
            self.centers[query] = self.center(points, tick, query);
        }
        let hottest = self.rebuild(points);
        let build_ns = start.elapsed().as_nanos() as u64;
        match &mut self.index {
            Index::Hot(hot) => hot.run(&self.centers, &mut self.batch),
            index => self.batch.run(&self.centers, |center, hits| index.visit(points, center, hits)),
        }
        let finish = Instant::now();
        let counts = &mut self.batch.counts;
        let candidates = counts.iter().sum();
        let max_candidates = *counts.iter().max().unwrap();
        let p95 = *counts.select_nth_unstable((queries * 95).div_ceil(100) - 1).1;
        self.previous_work = candidates;
        self.timings = [build_ns, self.batch.filter_ns + finish.elapsed().as_nanos() as u64, self.batch.digest_ns];
        Stats { queries, candidates, p95, max_candidates, hottest, hits: self.batch.hits, digest: self.batch.digest }
    }

    /// Audit both hubs, a fleet probe, and rotating samples of any extra strata.
    pub fn verify(&self, points: &[Point], tick: u64) {
        assert_eq!(points.len(), self.entities);
        let mut expected = vec![0_u32; CELLS];
        for p in &points[self.vehicles..] {
            expected[(p.y as usize / 32) * 100 + p.x as usize / 32] += 1;
        }
        assert_eq!(self.density, expected);
        assert_eq!(self.density.iter().sum::<u32>() as usize, self.entities - self.vehicles);

        let mut ids = Vec::new();
        let sample = (tick / 30) as usize;
        let original = [0, 1, 2 + sample % (QUERIES - 2)];
        let extra = self.centers.len() - QUERIES;
        let start = QUERIES + 3 * (sample % extra.div_ceil(3).max(1));
        for query in original.into_iter().chain(start..(start + 3).min(self.centers.len())) {
            let center = self.center(points, tick, query);
            ids.clear();
            self.index.visit(points, center, &mut ids);
            ids.sort_unstable();
            let scan = points.iter().enumerate().filter_map(|(id, p)| {
                let d2 = p.x.abs_diff(center.x).pow(2) + p.y.abs_diff(center.y).pow(2);
                (d2 <= 1024).then_some(id as u32)
            });
            assert!(scan.eq(ids.iter().copied()), "disk mismatch at tick {tick}, query {query}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pool(threads: usize) -> Arc<rayon::ThreadPool> {
        Arc::new(rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap())
    }

    #[test]
    fn clipped_corner_closed_radius_and_no_row_wrap() {
        let points = [
            Point { x: 0, y: 0 },
            Point { x: 32, y: 0 },
            Point { x: 0, y: 32 },
            Point { x: 32, y: 1 },
            Point { x: 31, y: 31 },
            Point { x: 64, y: 0 },
            Point { x: 3199, y: 3199 },
            Point { x: 816, y: 816 },
            Point { x: 2416, y: 2416 },
        ];
        for optimized in [false, true] {
            let mut space = Space::new(points.len(), 1, optimized);
            assert_eq!(space.density(), &[0; CELLS]);
            let s = space.update(&points, u64::MAX);
            assert_eq!((s.queries, s.candidates, s.p95, s.hottest, s.hits), (32, 152, 5, 2, 92));
            assert_eq!(space.density()[0], 1);
            assert_eq!(space.density()[9999], 1);
            space.verify(&points, u64::MAX);
        }
    }

    #[test]
    fn moving_crowds_match_rebuild_and_full_scan() {
        let mut points = vec![Point { x: 0, y: 0 }; 4096];
        let mut rows = Space::new(points.len(), 91, false);
        let mut chains = Space::new(points.len(), 91, true);
        let mut adaptive = Space::adaptive(points.len(), 91);
        let mut hot = Space::hot(points.len(), 91, QUERIES, pool(2));
        for tick in 0..12 {
            for (id, p) in points.iter_mut().enumerate() {
                let t = tick as usize;
                *p = match tick % 3 {
                    0 => Point { x: 816, y: 816 },
                    1 => Point { x: 2416, y: 2416 },
                    _ => Point { x: ((id * 47 + t) % 3200) as i32, y: ((id * 113 + t) % 3200) as i32 },
                };
            }
            let expected = rows.update(&points, tick);
            assert_eq!(chains.update(&points, tick), expected);
            assert_eq!(adaptive.update(&points, tick), expected);
            assert_eq!(hot.update(&points, tick), expected);
            assert_eq!(hot.density(), rows.density());
            hot.verify(&points, tick);
            assert_eq!(adaptive.density(), rows.density());
            adaptive.verify(&points, tick);
            assert_eq!(rows.density(), chains.density());
            chains.verify(&points, tick);
            let mut counts = [0_usize; QUERIES];
            let mut hits = 0;
            let mut digest = 0_u64;
            for (q, count) in counts.iter_mut().enumerate() {
                let center = chains.center(&points, tick, q);
                for (id, p) in points.iter().enumerate() {
                    let dx = (p.x / 32).abs_diff(center.x / 32);
                    let dy = (p.y / 32).abs_diff(center.y / 32);
                    *count += usize::from(dx.max(dy) <= 1);
                    if (p.x - center.x).pow(2) + (p.y - center.y).pow(2) <= 1024 {
                        hits += 1;
                        digest = digest.wrapping_add(contribution(q, id as u32));
                    }
                }
            }
            counts.sort_unstable();
            assert_eq!(expected.candidates, counts.iter().sum::<usize>());
            assert_eq!(expected.p95, counts[30]);
            assert_eq!((expected.hits, expected.digest), (hits, digest));
        }
    }

    #[test]
    fn dense_scanlines_move_between_hubs_and_clipped_edges_across_shards() {
        let mut points = vec![Point::default(); 16_387];
        let mut control = Space::adaptive(points.len(), 101);
        let mut hot = Space::hot(points.len(), 101, 32, pool(3));
        assert_eq!(hot.timings(), [0; 3]);
        for (tick, c) in [(1, 816), (2, 2416), (3, 0), (4, 3199), (u64::MAX, 816)] {
            let sign = if c == 3199 { -1 } else { 1 };
            for (id, p) in points.iter_mut().enumerate() {
                // Two dense neighbor cells straddle both axes of the closed disk.
                let i = (id / 4) as i32;
                let (dx, dy) = match id % 4 {
                    _ if id < 101 => (0, 0),
                    0 => (32, i % 2),
                    1 => (i % 2, 32),
                    _ => (i % 32, i / 32 % 32),
                };
                *p = Point::new(c + sign * dx, c + sign * dy);
            }
            assert_eq!(hot.update(&points, tick), control.update(&points, tick));
            assert_eq!(hot.density(), control.density());
            hot.verify(&points, tick);
        }
    }

    #[test]
    fn unqueried_crowd_still_drives_density_and_hottest() {
        let mut points = vec![Point::new(1500, 1500); 9001];
        points[0] = Point::new(0, 0);
        let pool = pool(2);
        let mut hot = Space::hot(points.len(), 1, 32, pool.clone());
        let stats = hot.update(&points, 0);
        assert_eq!((stats.hottest, stats.candidates, stats.hits), (9000, 30, 30));
        hot.verify(&points, 0);
        let mut empty = Space::hot(0, 0, 320, pool);
        assert_eq!(empty.update(&[], u64::MAX), Stats { queries: 320, ..Stats::default() });
        empty.verify(&[], u64::MAX);
    }

    #[test]
    fn expanded_prefixes_match_every_candidate_and_hit_against_a_scan() {
        let points = [
            Point::new(0, 0),
            Point::new(816, 816),
            Point::new(3199, 3199),
            Point::new(0, 32),
            Point::new(2416, 2416),
            Point::new(848, 817),
            Point::new(848, 816),
            Point::new(817, 817),
            Point::new(816, 817),
            Point::new(3167, 3199),
        ];
        let pool = pool(2);
        let mut prefix = Vec::new();
        let tick = u64::MAX;
        for queries in [32, 320, 3200, 32_000] {
            let mut space = Space::hot(points.len(), 3, queries, pool.clone());
            let actual = space.update(&points, tick);
            assert!(space.centers.starts_with(&prefix));
            let mut expected = Stats { queries, hottest: 3, ..Stats::default() };
            let mut counts = vec![0; queries];
            for (q, &center) in space.centers.iter().enumerate() {
                for (id, p) in points.iter().enumerate() {
                    if (p.x / 32).abs_diff(center.x / 32) <= 1 && (p.y / 32).abs_diff(center.y / 32) <= 1 {
                        counts[q] += 1;
                    }
                    if (p.x - center.x).pow(2) + (p.y - center.y).pow(2) <= 1024 {
                        expected.hits += 1;
                        expected.digest = expected.digest.wrapping_add(contribution(q, id as u32));
                    }
                }
            }
            counts.sort_unstable();
            expected.candidates = counts.iter().sum();
            expected.p95 = counts[(queries * 95).div_ceil(100) - 1];
            expected.max_candidates = counts[queries - 1];
            assert_eq!(actual, expected);
            space.verify(&points, tick);
            prefix = space.centers;
        }
        assert_eq!(prefix[32], points[0]);
        assert_eq!(prefix[33], Point::new(816, (tick % 3200) as i32));
        assert_eq!(prefix[34], points[8]);
    }

    #[test]
    fn swapping_visible_ids_inside_one_cell_changes_only_the_digest() {
        let mut points = [Point { x: 816, y: 816 }; 12];
        points[0] = Point { x: 0, y: 0 };
        points[1] = Point { x: 31, y: 31 };
        points[2] = Point { x: 1, y: 1 };
        for optimized in [false, true] {
            let mut space = Space::new(points.len(), 1, optimized);
            let before = space.update(&points, 0);
            points.swap(1, 2);
            let after = space.update(&points, 1);
            assert_eq!((after.hottest, after.p95), (9, 3));
            assert_ne!(before.digest, after.digest);
            assert_eq!(Stats { digest: after.digest, ..before }, after);
        }
    }

    #[test]
    fn empty_and_single_population_frames() {
        for optimized in [false, true] {
            let mut empty = Space::new(0, 0, optimized);
            assert_eq!(empty.update(&[], 0), Stats { queries: 32, ..Stats::default() });
            empty.verify(&[], 0);
            let points = [Point { x: 3199, y: 3199 }; 8];
            for vehicles in [0, 8] {
                let mut space = Space::new(8, vehicles, optimized);
                let s = space.update(&points, 7);
                assert_eq!((s.hits, s.hottest, s.p95), (240, 8, 8));
                assert_eq!(space.density()[9999], (8 - vehicles) as u32);
                space.verify(&points, 7);
            }
        }
    }
}
