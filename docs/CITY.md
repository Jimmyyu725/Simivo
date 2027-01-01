# City v1: end-to-end load and deterministic replay

For hot-bucket indexing, extended batch sizes and allocation telemetry see
[round three](ROUND3.md). For interactive selection, see the [sandbox](SANDBOX.md).

This workload runs a fixed population in a single world. It is **not** the sum of
the timings from the [isolated examples](SCALE.md). It requires a hardware GPU
with compute, vertex storage reads and indirect drawing. There is no window or
swapchain: **offscreen throughput is not display FPS**.

## Reproduce

Use the same Git revision and Cargo lockfile on each machine. Run sequentially,
from the workspace root, with Python 3.11+ and the same CPU budget. Paths must be
new: the executable will not truncate an earlier trace.

```sh
cargo build --locked --release -p simivo-city
cargo run --locked --release -p simivo-city -- small baseline 1 target/small-a.csv
cargo run --locked --release -p simivo-city -- small baseline 1 target/small-b.csv
python3 -B tools/check_city.py target/small-a.csv --compare target/small-b.csv
cargo run --locked --release -p simivo-city -- medium optimized 1 target/medium.csv
cargo run --locked --release -p simivo-city -- large baseline 1 target/reference.csv
cargo run --locked --release -p simivo-city -- large optimized 1 target/candidate.csv
python3 -B tools/check_city.py target/reference.csv --compare target/candidate.csv
cargo run --locked --release -p simivo-city -- large optimized 10 target/soak.csv 360
python3 -B tools/check_city.py target/soak.csv
```

Arguments: size, mode, minimum whole cycles, output CSV and optional minimum wall
seconds. Both minima must be met. The soak command therefore runs for at least six
minutes and stops only at a cycle boundary. For performance comparisons run at
least four matched pairs, alternating the first mode. Compare equal tick counts,
report the order, keep the individual traces and distinguish run medians from
percentiles pooled over all frames. The first frame is included, not discarded.

| Size | All ECS entities | Vehicles included | Pedestrians |
| --- | ---: | ---: | ---: |
| small | 4,096 | 410 | 3,686 |
| medium | 100,000 | 10,000 | 90,000 |
| large | 1,000,000 | 100,000 | 900,000 |

## State and timing contract

[The runner](../crates/city/src/main.rs) creates the world once with seed
`0x13579bdf`. Each iteration issues one 20 ms simulation tick and completes one
640 × 360 offscreen submission. It runs as fast as possible, without sleeping,
dropping ticks or scheduling catch-up batches. It is not an asynchronous
scheduler test. A zero `backlog` confirms lockstep, not a real-time guarantee.

1. [Traffic](../crates/city/src/traffic.rs) operates on a 100 × 100 orthogonal
   road network. Each direction pays the cost of entering its downstream node:
   32 + previous pedestrian count + 4 × current resident vehicle count. At tick
   1 (initially zero pedestrian history), then every 30 ticks, rebuild all four
   shared-destination trees. Between rebuilds the weights are fixed. These are
   not independent path searches for each vehicle.
2. Each junction selects a FIFO prefix before any transfers commit. Merge
   in ascending source order. A vehicle takes at most one edge per tick. A
   vehicle reaching a goal is eligible for reassignment next tick. Goal changes
   can also occur at phase boundaries. This measures queueing, not lane-level
   physics. `queued` counts departures denied **this step**, `moving` excludes
   arrivals, and `arrived` counts completed trips, not distinct vehicle IDs.
   `queue_max` is the largest post-transfer FIFO, including new arrivals.
3. [ECS](../crates/city/src/population.rs) advances all entities. Vehicle
   positions come from their current road node. One quarter of pedestrians
   approach successive hubs and disperse, with a per-axis travel bound. No
   structural changes are allowed. The parallel path validates the single
   table's ID order before using a contiguous export; otherwise it scatters
   by permanent ID.
4. [Spatial queries](../crates/city/src/space.rs) rebuild the index from
   **this** snapshot. The resulting pedestrian histogram feeds the next route
   refresh. Two hub probes and 30 rotating fleet probes test closed disks of
   radius 32. Record candidates, nearest-rank candidate P95, maximum candidates,
   exact hits, densest cell and the population of both hub cells. These are
   32 probes per frame, not a query per resident.
5. [Drawing](../crates/city/src/display.rs) uploads every entity in permanent ID
   order. A compute pass culls and compacts visible IDs for an indirect draw.
   The CPU waits for that submission to finish. The scene uses opaque white
   markers (vehicles 2 × 2, pedestrians 1 × 1). Overlap order is immaterial.
   There are no textured buildings, shadows or UI.

A 300-tick cycle has five consecutive 60-tick intervals:
normal, reduced service (staggered signals), crowd A, crowd B, recovery.
The first two crowd centers are (25,25) and (75,75) in junction units.
A vehicle needs at least 100 moves to cross between these centers; a crowd
moving across the map does **not** imply the same cars can do so in 60 ticks.
Tick 301 keeps the prior world, queues and positions. Only the workload phase
repeats.

## Comparison modes

| Mode | ECS | Spatial storage | Route rebuild | GPU input |
| --- | --- | --- | --- | --- |
| baseline | serial | row vectors | serial | 24-byte rectangles |
| parallel | shared worker pool | row vectors | serial | rectangles |
| indexed | shared worker pool | linked buckets | serial | rectangles |
| packed | serial | row vectors | serial | 4-byte markers |
| optimized | shared worker pool | adaptive | same pool | 4-byte markers |

The pool has four workers; small ECS tables stay serial. Parallel route
construction preserves destination order. Adaptive mode starts with fixed-size
links. When the last frame's candidate visits exceed 20% of the entity count,
it switches to row vectors to avoid chasing long chains. It returns below 10%.
These are workload-specific trial thresholds; both algorithms still rebuild and
test the same disks. No phase label decides the index. The marker path stores
14 bits per coordinate and four bits for side minus one. It reduces the instance
upload, not framebuffer size, and is only equivalent for the supported shapes.

## Reading the trace

- `sim_ns` includes traffic, ECS, space and a deterministic state digest.
  `gpu_ns` includes CPU packing, validation, upload, rendering and waiting,
  not just shader time. Their sum is `frame_ns`.
- `wall_ns` is cumulative elapsed time since the first tick, including
  checks, telemetry and prior CSV writes, excluding setup and final flushing.
  Simulation-only steps/s and completed offscreen steps/s use different clocks.
- At tick 1 and each multiple of 30, outside the frame timer, verify the FIFO
  and unique IDs, ECS-to-node positions, every histogram cell, three queries by
  full scan, all visible GPU IDs and every RGBA byte. Build the pixel reference
  from the original points, not the packed markers. Other rows set `visible=-1`.
- `trees` counts actual builds. `lookups` includes comparisons against an old
  tree for the same destination. `rerouted` counts changed next hops in those
  comparisons, not goal changes or independent searches.
- Linux reports process RSS and high-water RSS in KiB; zero means unavailable.
  The [checker](../tools/check_city.py) fits the cycle means after dropping
  cycle one, with at least three subsequent complete samples. Memory retained
  by a driver or allocator is not by itself proof of a leak. A short soak does
  not prove long-term stability.
- Replay compares every deterministic CSV column including the ordered state
  digest and sampled visibility. Timing, mode and memory are deliberately
  excluded. The digest is a divergence detector, not a saved world or a proof
  of bitwise equivalence on unsampled GPU frames.
