# Reproducible simulation workloads

Run the examples below **one at a time**, from the workspace root. They generate their inputs in
memory. No map files, game data, window or cloud service are required. The GPU example needs a
hardware adapter. Use the same revision, lockfile, Rust version, CPU budget and build profile for
comparisons. The workloads answer different questions: their timings do not add up to a frame rate.

For a single persistent ECS world with live routing, crowds, queries and
GPU submission, use the [City v1 integrated workload](CITY.md).

The [round-three protocol](ROUND3.md) adds an hour-long soak, a separate
[unit AI workload](BATTLE.md) and a [desktop sandbox](SANDBOX.md).

## ECS movement

```sh
python3 tools/bench_ecs.py --sizes 10000 100000 1000000 --ticks 128 --rounds 8
```

The [runner](../tools/bench_ecs.py) builds one release executable, rotates the order of four
modes in separate processes, checks the seed and checksum, and prints JSON lines. Each
[run](../crates/bevy/examples/ecs_scale.rs) spawns real ECS entities. Setup is timed separately.
Eight warm-up ticks precede the timed ticks. The benchmark includes tracker updates, scheduling
and integer movement on a wrapping plane. It excludes steering, pathfinding, rendering and the
final check. Each ID must occur exactly once, with its original velocity and both final coordinates
matching an independent closed-form solution.

- `serial`: ordinary mutable Bevy query.
- `dense`: call [BatchUpdate](../crates/bevy/src/batch.rs) over borrowed component columns.
- `parallel`: split large tables into 16,384-row chunks on a private four-worker pool.
- `compact`: same policy, with byte velocities. This is lossless for **this generator only**.

`workers` is a configuration, not measured CPU utilization. Tables smaller than two chunks run
serially. `payload_bytes` includes padding in the two components, not entity metadata, thread
stacks, temporary verification memory or total process RSS. Per-run p50 and p95 are nearest-rank
tick durations. Each summary reports the median of that field across runs. Use equal layouts
to isolate the effect of scheduling; compare `parallel` with `compact` to isolate storage choices.

The batch API is available through `simivo::bevy::batch`. It respects default query filters
and marks every matched output changed. Sparse queries fall back to individual rows.
Only independent rows may be processed in parallel. All updates join before the next module.

## Spatial queries and shared destinations

```sh
cargo run --locked --release -p simivo-spatial --example spatial_scale
```

[`simivo::spatial`](../crates/spatial/src/lib.rs) is standard-library-only. A `PointGrid`
is an immutable snapshot. Reuse the hit buffer; rebuild the snapshot after moving points.
`RoadNetwork::routes_to` constructs one reverse shortest-path tree for one destination. Call
`route_from` for individual lookups or `routes_into` to reuse a batch buffer. Rebuild the tree
when costs, connectivity or the destination change. Ties prefer fewer hops, then smaller
next-hop IDs. Unreachable origins yield `None`; invalid IDs are errors.

The [workload](../crates/spatial/examples/spatial_scale.rs) checks the first 64 of 10,000
radius queries on one million points against a linear scan, and the first 32 of 100,000
origin requests on 10,000 nodes against independent Bellman–Ford runs. It also compares
the entire reused batch with the allocating version. The totals include index construction
and the full query batch, not generation or validation. Do **not** compare prefix time with
full time as a speedup, or describe the 100,000 lookups as 100,000 independent searches.

## Traffic: two distinct models

```sh
cargo run --locked --release -p simivo-traffic --example traffic_scale
cargo run --locked --release --no-default-features --example commute
```

1. [Single-lane rings](../crates/traffic/examples/traffic_scale.rs): 400 closed roads with
   250 vehicles each; 128 calls of eight ticks. The reference reads the old state and writes a
   second snapshot. Compact storage uses one position and one speed array. The tiered mode jumps
   only after proving that the road will translate uniformly or repeat a rotating congestion
   pattern. It accounts for all elapsed ticks, travel and stops. These proofs require fixed road
   membership and speed limits. Three rounds rotate execution order; compare the median
   `elapsed_ns` per mode. All modes must agree on every vehicle, cumulative distance and
   stopped-vehicle ticks. Persistent heap bytes are **per simulation**, not peak process memory.
2. [Junction queues](../examples/commute.rs): 100,000 trips to one hub on a 100 × 100 grid.
   Each junction serves up to 32 departures per tick. Transfers commit after all departures.
   A sorted active list skips empty queues without changing FIFO merge order. Every arrival tick
   must equal the full-scan result and total hops must match the independent grid distance.
   The timer excludes network construction, initialization and validation. This is a queueing
   example, not a microscopic lane model with traffic lights or collision physics.

Both spatial and traffic modules work with `default-features = false`. See the
[native integration test](../tests/scale.rs) for a fixed-step clock feeding a spatial snapshot.

## GPU-driven offscreen drawing

```sh
cargo test --locked -p simivo-gpu --test indirect -- --ignored --nocapture
cargo run --locked --release -p simivo-gpu --example indirect_scale
```

[`simivo::gpu::IndirectRenderer`](../crates/gpu/src/indirect.rs) requires the `gpu` feature.
The [compute shader](../crates/gpu/src/indirect.wgsl) culls rectangles, reserves one output
range per nonempty workgroup and writes an indirect instance count. The GPU consumes the
compacted IDs in one draw without a CPU count readback. Overlap order is unspecified.

The [example](../crates/gpu/examples/indirect_scale.rs) compares sorted IDs and every pixel
to CPU results for eight views of 131,072 moving, non-overlapping rectangles, including an
empty view. Readbacks are for validation only. The CPU timer covers culling and producing
IDs; the GPU-path timer includes upload, command encoding, culling, rendering and waiting.
These are different workloads. Neither timer measures frame rate or isolated shader time.
