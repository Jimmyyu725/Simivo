# Battle v1: original two-faction AI workload

This is a synthetic load test built on Simivo's fixed-step schedule. It uses no
commercial game data, code, maps or timings. It is separate from [City](CITY.md).
An army slot is not necessarily a living, fighting unit. Always report the
measured pre-damage engagement counts alongside the requested size.

## Reproduce one pair

Use a hardware Vulkan or Metal adapter with indirect drawing for the second run.
The CSV paths must be new. Run sequentially on a quiet machine.

```sh
cargo run --locked --release -p simivo-battle -- dense 5000 sim target/sim.csv
cargo run --locked --release -p simivo-battle -- dense 5000 gpu target/gpu.csv
python3 -B tools/check_battle.py target/sim.csv --compare target/gpu.csv
```

Repeat with `dispersed` and `dense`, at 500, 1000, 2500, 5000, 10000 and
25000 slots **per side**. The fixed seed is `0x52545331`. Each process runs
700 ticks, including 100 warm-up ticks. All 700 rows are retained, and
101–700 are scored with no omitted tail, even if throughput deteriorates.
Each tick advances exactly 20 ms of simulated time; there is no rate limiter.

## What actually runs

- [Roster](../crates/battle/src/roster.rs): permanent slots, changing generations.
  Eight ticks after death a fresh unit replaces the casualty. Reinforcement is
  intentional: a mostly empty arena is not a capacity test.
- [Navigation](../crates/battle/src/path.rs): a 128 × 128 navigation grid with
  obstacles. Two sides use separate reverse BFS flow fields per sector,
  refreshed every 30 ticks. Dispersed battles have 16 sectors; dense battles
  have one front with both flanks open. Paths are **shared**, not thousands
  of independent searches.
- [Movement](../crates/battle/src/movement.rs): each live unit uses a formation
  goal and its local path waypoint. Separation examines up to three sampled
  neighbors in each of four cells. It is soft steering, not rigid collision
  resolution. Formation slots repeat above 4,112 or 15,616 per side (dense
  or dispersed respectively). Units can overlap.
- [Fog](../crates/battle/src/fog.rs) is recalculated separately for both
  teams. Occupied cells are deduplicated and expanded into sight disks.
  Sight is range-based; obstacles constrain movement, not vision.
- [Targeting](../crates/battle/src/target.rs) retains valid locks or searches
  occupied enemy cells, then slews the aim point. The engagement counter
  counts live shooters with an in-range visible target once each, before
  damage. It does not require firing this tick. It is not a nearest-enemy guarantee.
- [Weapons](../crates/battle/src/weapons.rs): cooldown, aim tolerance and actual
  in-flight homing projectiles. Expired projectiles and dead or replaced targets
  cannot take damage. Impacts accumulate before casualties are resolved. No
  ballistic terrain occlusion or splash damage is modeled.
- [Rendering](../crates/battle/src/view.rs) in GPU mode: a 640 × 640
  offscreen team-A overview of friendly units and visible opponents. The GPU
  compacts markers and executes an indirect draw. CPU submission waits for
  completion. At tick 1 and multiples of 100, the harness reads back IDs
  and pixels outside the frame timer. Where teams overlap, either actual
  color is valid. A visible slot is not a guarantee of a distinct screen pixel.

## Scoring

The per-step trace includes the seed, counts, state digest, stage times, wall
clock and mode. `alive_a/b` are post-damage counts. `engaged_a/b` are counted
after targeting, before firing and damage. `path` counts flow fields constructed,
not units. `avoidance` counts comparisons, not collision-free moves.
`projectile` counts in-flight objects entering the weapons phase. `damage`
counts unique units hurt. CPU and GPU modes must agree on all deterministic
columns. The digest detects replay differences, not floating-point equivalence
across unrelated programs.

The checker requires real activity on both sides at every scored tick, positive
execution counts for all AI stages over the window, and a non-frozen digest.
The strict 50 Hz gate also requires at least 50 measured steps/s by wall clock
and nearest-rank P99 at or below 20 ms. It reports P95, consecutive overruns,
the engagement floor and P10, plus the lowest rolling 50-step mean. This gate
does not imply every slot is engaged or every frame meets the deadline.
The GPU timing includes host packing and waiting, not just shader execution.
Neither mode measures interactive display FPS.
