# Shared scenes

`simivo-scenes` is the fixed-step integration layer used by the interactive
host and the headless player. The sources of truth are the City, Battle and
Sandbox libraries, not an approximation in a UI adapter. The benchmark entry
points keep their separate CSV and rendering responsibilities.

```toml
[dependencies]
simivo-scenes = { path = "../scenes" }
```

```rust
use simivo_scenes::{Command, Formation, Scenario, Simulation};

fn main() -> Result<(), String> {
    let mut world = Simulation::new(Scenario::Sandbox { units: 10_000 })?;
    let generation = world.metrics().generation;
    let selected = world.apply_at(generation, Command::Select {
        a: [0.0; 2], b: [2048.0; 2],
    })?;
    world.apply(Command::Formation(Formation::Line))?;
    let moved = world.apply(Command::Move { to: [512.0, 256.0] })?;
    assert_eq!((selected, moved), (10_000, 10_000));
    world.step();
    assert_eq!(world.metrics().tick, 1);
    Ok(())
}
```

## Clock, identity and commands

One `step()` commits exactly 20 ms. The host controls pause, single-step and
speed by deciding how many updates to issue. Never let a display callback
advance a world independently of the fixed clock. Commands execute in order
at the boundary before an update. Selection and the jam switch are observable
even when paused. Counts returned by `apply` describe accepted inputs, not
eventual hits, arrivals or distances traveled. An empty selection affects zero
units. Clear removes the selection, not orders already delivered.

`reset` constructs a fresh world and increments the world generation, including
for a same-mode reset. Failed resets preserve the current world. Tag buffered
input with the originating generation and use `apply_at`. For battle actors
the stable identity is (world generation, slot ID, unit generation). Resolve
a target against the latest snapshot before issuing an attack; a recycled
slot is not the same unit. Only living team-A actors can be selected in battle.

- City: 4,096 to 1,000,000 entities, including 1 to 100,000 vehicles and at
  least one pedestrian. The `hot` workload keeps all 32 probes. Coordinates
  span [0,3200) on each axis. Vehicles come first. A box may include vehicles,
  but movement commands assign destinations only to pedestrians. The jam
  switch is an extra intervention, independent of the scheduled congestion.
- Battle: 16 to 25,000 slots **per side**, dense or dispersed. The map spans
  [0,2048). The 128 × 128 fog grid belongs to team A. Dead slots remain in
  the actor list with zero health. Effects are simulation data for the most
  recent step. Consume transient hits after each step when accelerating.
- Sandbox: 1 to 1,000,000 slots on a [0,2048) map. Selection, orders and the
  plaza bottleneck work without opening a window.

Snapshots are borrowed slices. Do not treat their Rust layout as a wire format.
`queues()` contains the 10,000 post-transfer city FIFO lengths; their sum is the
vehicle count. `queued` instead counts denied departures in City, and actual
waiting vehicles in Sandbox. `moving` means non-arriving departures for City,
position changes for Sandbox or moved units for Battle. `arrived` is meaningful
only for City. `engaged` uses the pre-damage definition in [Battle](BATTLE.md).
The committed state digest starts at zero. Selection, commands and world
generation are checked separately from the simulation digest.

## Snapshot v1

`frame_stamp()` describes the last logical segment, not the duration of a
render call. Scene IDs are City = 1, Battle = 2, Sandbox = 3. Simulation time
starts at zero in each world and advances by 20,000,000 ns per tick. On a
reset both endpoints are zero. Never interpolate across a world generation.
A fast display may submit multiple draws between commits; count actual
position changes independently of presentation callbacks.

Zip `actors()` with `motion()` by slot, including dead slots. Treat the
world generation, slot and actor generation as one identity. On a continuous
segment use `previous + (pos - previous) * clamp(alpha, 0, 1)` for position
only. A cut sets both positions equal. First publication, hidden or dead
actors, visibility transitions, replacements, map wraps and discontinuities
do not interpolate. Visibility and health always come from the newest tick.
Do not match bullets or impacts by index: those arrays are compacted.
Paused or manually stepped views use the current endpoint. Commands can
change selection at the same tick without moving either endpoint.

`advance(steps)` accepts 0 through 8. For City and Sandbox it skips only
unobserved intermediate exports, not underlying steps. Battle collects hits
and casualties at **every** tick with the visibility at that tick. The return
value is the ordered list of events for this request only; use
`(world_generation, tick, ordinal)` as the event key. Different events may
share a location. A zero-step request emits no events and leaves history
intact. `impacts()` is still a snapshot of the last tick, not another stream.
The final slot pair is always t-1 and t, even after multiple updates.

Separate command execution, world updates, slot export and host packing in
measurements. The following release examples use real simulation steps but
no display. The clock example uses synthetic wall time, a delayed publication
and a deliberate stall at each speed. On retirement, charge pending and
in-flight time to the old generation exactly once.

```sh
cargo run --release --locked -p simivo-scenes --example command_cost
cargo run --release --locked -p simivo-scenes --example frame_probe
cargo run --release --locked -p simivo-scenes --example clock_trace
```

## Recording and playback

Use a fresh directory. Both processes below use CPU simulation only:

```sh
cargo build --locked --release -p simivo-scenes --bin simivo-replay
target/release/simivo-replay record sandbox.rec before.csv
target/release/simivo-replay replay sandbox.rec after.csv
cmp before.csv after.csv
python3 -B tools/check_replay.py target/release/simivo-replay target/playback-test
```

`record` is a 300-step 10,000-unit sandbox scenario. `record-mixed` switches
at global steps 101, 171 and 271. The recorder consumes actual commands;
the replay driver only reads the file, never the scenario generator. Each row
is taken immediately after a fixed step, not at the end of a displayed frame.
Input IDs, order and effects are preserved. Times and PIDs are outside the
deterministic CSV. The library's `replay::Recorder` also accepts arbitrary live
input rather than the demonstration's script.

New recordings use `SIMIVO-REPLAY/2` with the rules ID
`simivo-r5-regroup`. The per-frame check covers the header, rules ID and
CSV row separated by LF. The reader also accepts unmodified
`SIMIVO-REPLAY/1` recordings without a rules field and executes their
original battle behavior, including after scene switches. It never replaces
a stored result with a new one. For compatibility tests pass
`--legacy-root PATH` to the checker, with separate `sandbox/` and `mixed/`
directories containing old recordings and reference CSVs.

Each file uses a header, one JSON payload and a terminating checksum line.
It rejects truncated, trailing and unknown data, stale generations, clock or
length mismatches and divergent per-step results. The checksum is a corruption
check, not a signature or a guarantee of origin. Replays are intended for
trusted local files and the same engine version. They are not world saves.
