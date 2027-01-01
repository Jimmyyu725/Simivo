//! Frame-local city index. Slice positions are permanent entity IDs.

use simivo::spatial::Point;

const SIDE: usize = 100;
const CELLS: usize = SIDE * SIDE;
const WIDTH: i32 = 32;
const EXTENT: i32 = SIDE as i32 * WIDTH;
const QUERIES: usize = 32;
const END: u32 = u32::MAX;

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
}

pub struct Space {
    entities: usize,
    vehicles: usize,
    density: Vec<u32>,
    index: Index,
    spare: Option<Index>,
    previous_work: usize,
    pub row_frames: u64,
}

fn cell(p: Point) -> usize {
    assert!((0..EXTENT).contains(&p.x) && (0..EXTENT).contains(&p.y));
    (p.y / WIDTH) as usize * SIDE + (p.x / WIDTH) as usize
}

// Mix the query and ID together before summing, independent of bucket traversal order.
fn contribution(query: usize, id: u32) -> u64 {
    let pair = ((query as u64) << 32) | u64::from(id);
    let mut x = pair.wrapping_add(0x9e37_79b9_7f4a_7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    x ^ (x >> 31)
}

impl Space {
    pub fn new(entities: usize, vehicles: usize, optimized: bool) -> Self {
        assert!(vehicles <= entities && u32::try_from(entities).is_ok());
        let index = if optimized {
            Index::Chains { heads: vec![END; CELLS], next: vec![END; entities], cars: vec![0; CELLS] }
        } else {
            Index::Rows(vec![Vec::new(); CELLS])
        };
        Self { entities, vehicles, density: vec![0; CELLS], index, spare: None, previous_work: 0, row_frames: 0 }
    }

    /// Chains are cheap to build but expensive to follow through a dense
    /// crowd. Adapt from the previous observed work, never the phase name.
    pub fn adaptive(entities: usize, vehicles: usize) -> Self {
        let mut space = Self::new(entities, vehicles, true);
        space.spare = Some(Index::Rows(vec![Vec::new(); CELLS]));
        space
    }

    /// Non-vehicle population from the most recent update, initially all zero.
    pub fn density(&self) -> &[u32] {
        &self.density
    }

    fn rebuild(&mut self, points: &[Point]) -> usize {
        assert_eq!(points.len(), self.entities);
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
        let offset = (query - 2) as u64 * count / (QUERIES - 2) as u64;
        pool[((tick % count + offset) % count) as usize]
    }

    // One-cell radius: visit the clipped 3x3 neighborhood, then test the closed disk.
    fn visit(&self, points: &[Point], center: Point, mut hit: impl FnMut(u32)) -> usize {
        let mut count = 0;
        let mut consider = |id: u32| {
            count += 1;
            let p = points[id as usize];
            let dx = p.x - center.x;
            let dy = p.y - center.y;
            if dx * dx + dy * dy <= WIDTH * WIDTH {
                hit(id);
            }
        };
        let neighborhood = |v: i32| {
            let n = (v / WIDTH) as usize;
            n.saturating_sub(1)..=(n + 1).min(SIDE - 1)
        };
        for y in neighborhood(center.y) {
            for x in neighborhood(center.x) {
                let node = y * SIDE + x;
                match &self.index {
                    Index::Rows(rows) => rows[node].iter().copied().for_each(&mut consider),
                    Index::Chains { heads, next, .. } => {
                        let mut id = heads[node];
                        while id != END {
                            consider(id);
                            id = next[id as usize];
                        }
                    }
                }
            }
        }
        count
    }

    pub fn update(&mut self, points: &[Point], tick: u64) -> Stats {
        if let Some(spare) = &mut self.spare {
            // Hysteresis avoids toggling at a single noisy crossover.
            let switch = match self.index {
                Index::Chains { .. } => self.previous_work > self.entities / 5,
                Index::Rows(_) => self.previous_work < self.entities / 10,
            };
            if switch {
                std::mem::swap(&mut self.index, spare);
            }
        }
        self.row_frames += u64::from(matches!(self.index, Index::Rows(_)));
        let mut stats = Stats { queries: QUERIES, hottest: self.rebuild(points), ..Stats::default() };
        let mut counts = [0; QUERIES];
        for (query, count) in counts.iter_mut().enumerate() {
            let center = self.center(points, tick, query);
            *count = self.visit(points, center, |id| {
                stats.hits += 1;
                stats.digest = stats.digest.wrapping_add(contribution(query, id));
            });
            stats.candidates += *count;
        }
        counts.sort_unstable();
        self.previous_work = stats.candidates;
        stats.max_candidates = counts[QUERIES - 1];
        stats.p95 = counts[(QUERIES * 95).div_ceil(100) - 1];
        stats
    }

    /// Check exact per-cell population and exact IDs for both hubs and one mobile probe.
    pub fn verify(&self, points: &[Point], tick: u64) {
        assert_eq!(points.len(), self.entities);
        let mut expected = vec![0_u32; CELLS];
        for p in &points[self.vehicles..] {
            expected[(p.y as usize / 32) * 100 + p.x as usize / 32] += 1;
        }
        assert_eq!(self.density, expected);
        assert_eq!(self.density.iter().sum::<u32>() as usize, self.entities - self.vehicles);

        let mut ids = Vec::new();
        for query in [0, 1, 2 + (tick / 30) as usize % (QUERIES - 2)] {
            let center = self.center(points, tick, query);
            ids.clear();
            self.visit(points, center, |id| ids.push(id));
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
