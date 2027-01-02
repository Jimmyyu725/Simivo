# Simivo architecture

The host owns simulation state, input and the outer loop. It can drive the same
modules from a replay, a headless process or an interactive application.

| Boundary | Responsibility |
| --- | --- |
| [simivo-core](../crates/core/src/lib.rs) | Orders modules and converts host-supplied durations to fixed ticks. Uses only the Rust standard library. |
| [simivo-spatial](../crates/spatial/src/lib.rs), [simivo-traffic](../crates/traffic/src/lib.rs) | Immutable spatial and route snapshots, and deterministic single-lane traffic. Both use only the standard library. See [scale workloads](SCALE.md). |
| [simivo-navigation](NAVIGATION_API.md), [simivo-physics](../crates/physics/README.md) | Plan routes, avoid obstacles, query collisions or step a 2D rigid-body world. Navigation uses spatial primitives, not the physics solver. |
| [simivo-ai](../crates/ai/README.md) | Turn observations into memory, decisions and actions. The host supplies policies, time and world identity. |
| [simivo-scene](../crates/scene/src/lib.rs), [simivo-save](SCENE_SAVE_API.md) | Manage scene lifetimes and scoped handles; encode, migrate and load a host-defined snapshot. |
| [simivo-media](../crates/media/README.md) | Load assets, advance animation and mix audio without requiring a playback device. |
| [simivo-orbit](../crates/orbit/src/lib.rs), [simivo-camera](../crates/camera/src/lib.rs), [simivo-planet](../crates/planet/src/lib.rs) | Provide domain operations. A host module can call them without a window, a GPU or a Bevy schedule. |
| [simivo-bevy](../crates/bevy/src/lib.rs), [simivo-gpu](../crates/gpu/src/lib.rs) | Adapt data to the embedded ECS, assets and graphics devices. They do not own the simulation clock. |
| [simivo](../src/lib.rs) | Provides the application entry point and selects optional integrations. |

The core does not import any of the other packages. A project that only needs
scheduling can depend directly on `simivo-core`. The root package re-exports this
as `simivo::core` in every feature configuration. Existing code can also use the
domain packages without adopting the scheduler.

## Engine libraries and applications

The root [manifest](../Cargo.toml) enables `bevy` by default. With default
features off, the simulation modules above remain available without Bevy or
`wgpu`. The `gpu` feature adds offscreen GPU helpers; `render` enables both
adapters and the Bevy render graph. See [host integration](../BEVY.md#host-integration).

The similarly named packages serve different purposes:

- **`simivo-scene`** (singular) is the generic lifecycle API, exported as
  `simivo::scene`. It does not define a map, a tick length or game rules.
- **[`simivo-scenes`](SCENES.md)** (plural) is a separate consumer. It drives
  City, Battle, Sandbox and Evacuation in 20 ms steps and includes command replay
  and an evacuation save/load probe. The [Mac Playground](../crates/playground/README.md)
  consumes its snapshots; it does not set the simulation rate.

[City](CITY.md), [Battle](BATTLE.md) and [Sandbox](SANDBOX.md) also have
standalone workloads. Offscreen timings, simulation throughput and frames
presented by a window measure different work.

## Compose a simulation

The host passes a mutable reference to its own state on each call. Modules run
one at a time in registration order, **once per tick**, so a later module sees
the earlier module's writes immediately. A module can be a function, a closure
or a struct implementing `Module<S>`. The schedule owns its modules, not `S`.

```rust
use simivo::core::{Schedule, ScheduleError, Tick};
use std::time::Duration;

#[derive(Default)]
struct Motion {
    velocity: i64,
    position: i64,
}

fn main() -> Result<(), ScheduleError> {
    let mut state = Motion::default();
    let mut simulation = Schedule::new(Duration::from_millis(10), 2)?;
    simulation
        .add_module(|s: &mut Motion, _: Tick| s.velocity += 1)
        .add_module(|s: &mut Motion, _: Tick| s.position += s.velocity);

    let frame = simulation.advance(&mut state, Duration::from_millis(35))?;
    assert_eq!((frame.ticks, frame.dropped_ticks), (2, 1));
    assert_eq!(frame.remainder, Duration::from_millis(5));
    assert_eq!(state.position, 3); // 1 + 2

    simulation.pause();
    simulation.advance(&mut state, Duration::from_secs(1))?;
    simulation.run_ticks(&mut state, 1)?; // Inspect a single tick while paused.
    simulation.resume();
    simulation.advance(&mut state, Duration::from_millis(5))?;
    assert_eq!((simulation.completed_ticks(), state.position), (4, 10));
    Ok(())
}
```

## Clock contract

- Both the step duration and the catch-up limit must be positive. A tick carries
  the fixed `step` and a one-based `index`. The scheduler reads no system clock.
- `advance` adds the elapsed duration to the previous remainder in integer
  nanoseconds. It runs up to the configured number of whole steps, discards
  any excess whole steps and retains only the fraction. Dropped steps neither
  consume tick indices nor create work for the next frame.
- `pause` ignores incoming frame time but preserves the fraction. `run_ticks`
  executes an exact count regardless of pause or the frame limit, without
  touching the fraction. A tick counter overflow rejects the entire batch.
- Equal totals of active elapsed time produce the same tick sequence when no
  frame exceeds the cap. Once frames drop time, replay the executed tick counts
  and tick-indexed inputs instead. Reproduce the initial state, module order and
  any module-local state; the scheduler does not make arbitrary callbacks deterministic.

For presentation, read the state **after** the batch. The host can interpolate
between snapshots using `frame.remainder` divided by `simulation.step_duration()`.
When an outer runtime already issues fixed ticks, call `run_ticks` directly
rather than accumulating the same time twice. Keep loading and rendering outside
the tick loop so asynchronous completion order does not determine simulation input.

## From simulation to terrain

The [composition test](../tests/composition.rs) advances an orbit on fixed ticks, creates a
camera from the resulting state and then streams terrain through the [planet runtime](ADAPTER.md).
The runtime accepts a native `CameraFrame` without exposing a world, assets or ECS entities.
Disable default features to keep only the simulation and camera part of this path, without Bevy
or wgpu. An application with its own Bevy schedule can use the [plugin directly](../BEVY.md).
