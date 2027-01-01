# City v1: spatial stress and stability

The [integrated city](CITY.md) still uses 1,000,000 entities **including**
100,000 vehicles, one 20 ms step per offscreen submission, and the original
traffic service quotas. Run release builds sequentially with a fixed CPU
budget and separate output paths.

```sh
cargo run --locked --release -p simivo-city -- large optimized 1 target/control.csv
cargo run --locked --release -p simivo-city -- large hot 1 target/hot.csv
python3 -B tools/city_soak.py target/control.csv --compare target/hot.csv
cargo run --locked --release -p simivo-city -- large hot 1 target/hour.csv 3600 32
python3 -B tools/city_soak.py target/hour.csv --soak
```

The `hot` path divides permanent IDs into disjoint ranges. Workers count all
entities and rebuild exact pedestrian density, but only materialize the points
in cells intersecting the batch of queries. Dense buckets get a scanline
subindex. Query candidates retain the original 3 × 3 broad-phase definition.
Closed-circle filtering and the ID digest must still agree at every step.
The checker can read both the original and extended CSV. The original 35 columns
stay first. A different query count changes the digest; do not compare those
digests as if the workload were unchanged.

## Separate experiments

- Run `large hot 1 target/q320.csv 0 320`, then 3200 and 32000 with new file
  names. The first 32 probes stay identical. Additional probes interleave
  vehicles, hotspot columns and the migrating pedestrian cohort. These are
  capacity tests, not substitutes for the default soak.
- Run `large hot 2 target/normal.csv` and `large hold 2 target/hold.csv`.
  The first 300 steps must be identical. Only in subsequent normal phases
  does `hold` retain the recovery quota (24 × lanes). Compare the first 16
  steps across a seam. This changes the rules and is not a speedup.
- Run `cargo run --release --locked -p simivo-core --example stagger` for
  budgeted multirate scheduling and `cargo run --release --locked -p simivo-bevy
  --example churn` for real entity replacement. These are targeted workloads,
  not extra background work mixed into the fixed-population soak.
- The [battle](BATTLE.md) and interactive sandbox are separate programs.

## Measurement boundaries

`space_ns` is elapsed wall time. `index_ns` includes batch planning and index
construction. `filter_ns` and `digest_ns` sum worker durations and can exceed
wall time. `road_ns`, `select_ns`, and `commit_ns` distinguish routing from
FIFO dispatch. The shared clock is synchronous; waiting vehicles are not
uncommitted ticks.

At the audit cadence the Linux runner reports anonymous RSS, private dirty pages
and cgroup usage. Rust's instrumented global allocator reports requested live
bytes and allocation count; it does not see driver or C allocations, allocator
slack, or device-local storage. Concurrent counters are diagnostic samples, not
an atomic heap snapshot. Zero in a sparse column outside an audit is a missing
sample. Use the same instrumented build on both sides of a timing comparison.
Look at the second-half slopes alongside first, middle and last windows. A
stable live count alone cannot rule out leaks outside the tracked heap.
