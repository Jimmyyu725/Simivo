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

Version 1 uses a header, one JSON payload and a terminating checksum line.
It rejects truncated, trailing and unknown data, stale generations, clock or
length mismatches and divergent per-step results. The checksum is a corruption
check, not a signature or a guarantee of origin. Replays are intended for
trusted local files and the same engine version. They are not world saves.
