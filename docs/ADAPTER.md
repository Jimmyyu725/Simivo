# Bevy adapter

The [simivo-bevy](../crates/bevy/src/lib.rs) package connects the terrain of `simivo-planet` to the embedded Bevy. Choose
the entry point by what the host already has:

| The host has | Entry point | The host supplies |
| --- | --- | --- |
| No Bevy app: a tool, a server, a test or its own engine | [`PlanetRuntime`](../crates/bevy/src/runtime.rs) | The surface, and a camera for each update |
| A Bevy app | [`PlanetLodPlugin`](../crates/bevy/src/lib.rs) | Bevy's asset and mesh plugins, a `PlanetView` resource, materials |
| A wgpu device and its own presentation | [`graph::RenderHost`](../crates/bevy/src/graph.rs), feature `render` | The render passes |

`PlanetRuntime` is a shell around `PlanetLodPlugin`, not a second implementation. It runs the plugin in a private app, and
a regression test compares every visible tile of the two. It opens no window and creates no graphics device.

Use [the native API](NATIVE.md) for the camera and `simivo::runtime` for streaming. With the default
`bevy` feature, `simivo::prelude` includes both. The lower-level plugin API remains at `simivo::bevy`.

## Run a planet without Bevy code

The surface implements `Relief`. Pass a planet-local `CameraFrame` directly to `update` or `settle`:

```rust
use simivo::prelude::*;
use std::{sync::Arc, time::Duration};

struct Moon;

impl Relief for Moon {
    fn height(&self, _world: usize, dir: DVec3, _step: f64) -> f64 {
        500.0 * (40.0 * dir.x).sin() * (40.0 * dir.z).cos()
    }
    fn skin(&self, _world: usize, _dir: DVec3, _height: f64, _slope: f32, _step: f64) -> Skin {
        Skin { colour: [0.3; 3], ..Default::default() }
    }
    fn highest(&self, _world: usize) -> f64 {
        500.0
    }
    fn litter(&self, _world: usize, _dir: DVec3, _reach: f64, _least: f64) -> Vec<Stone> {
        Vec::new()
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut planet = PlanetRuntime::new(PlanetConfig::new(200_000.0, -500.0), Arc::new(Moon))?;
    let camera = CameraRig::look_at(DVec3::X * 260_000.0, DVec3::ZERO, DVec3::Z)?
        .frame([1280, 720], 0.0)?;

    // In a frame loop, update once after simulation. Do not block on terrain workers.
    let stats = planet.update(camera)?;
    println!("{} tiles, complete: {}", stats.visible_tiles, stats.settled);

    // In a tool, wait for all requested tiles.
    let complete = planet.settle(camera, Duration::from_secs(30))?;
    assert!(complete.settled && complete.visible_tiles > 0);
    assert_eq!(planet.tiles().len(), complete.visible_tiles);
    for tile in planet.tiles() {
        println!("{:?}: {} points around {}", tile.node, tile.ground().positions.len(), tile.centre);
    }
    Ok(())
}
```

The [headless example](../crates/bevy/examples/headless.rs) goes on from here: it descends from orbit to 3 km, measures the
ground, pauses and releases everything.

## Public types

All are exported by `simivo::runtime` and `simivo::prelude` with the default features.

| Type | Contents |
| --- | --- |
| `PlanetRuntime` | `new`, `update`, `settle`, `stats`, `tiles`, `pause`, `resume`, `is_paused`, `clear` |
| `PlanetConfig` | `radius`, `lowest`, `sea`, `finest_level`, `landmarks`, `workers`. `PlanetConfig::new(radius, lowest)` fills in the rest |
| `PlanetSea` | `None`, `Water` or `Solid` |
| `PlanetWorkers` | `Threads(usize)` or `Shared(Arc<ThreadPool>)` |
| `PlanetFrame` | `view`, `origin`, `ahead`. Accepts a `CameraFrame` or `View`, owned or borrowed |
| `PlanetStats` | `settled`, `visible_tiles`, `finest_level`, `cached_tiles`, `loaded_tiles` |
| `TerrainTile<'_>` | `node`, `centre`, `offset`, `positions`, `normals`, `colours`, `indices`, and `ground()` without the skirt |
| `PlanetError` | See [Errors](#errors) |

The highest ground is not a setting, because `Relief::highest` already states it. The earlier exports are unchanged:
`PlanetLodPlugin`, `PlanetStreaming`, `PlanetView`, `PlanetTile`, `LodStats`, the terrain types, `ThreadPool`, the Bevy
packages, and `gpu` and `graph` with the feature `render`. There are no new features or dependencies.

## Life of a runtime

| Call | Visible tiles | Meshes in memory | Workers |
| --- | --- | --- | --- |
| `new` | None | None | Started, or shared with the host |
| `update` | Follow the camera | Grow up to a limit, then replace the longest unused | Receive new jobs |
| `pause` | Stay. Their offsets still follow `origin` | Stay | Finish what they have |
| `resume` | Follow the camera again from the next `update` | Stay | Receive new jobs again |
| `clear` | None | Released | Stay. Old jobs are cut short |
| Drop | None | Released | Own threads end, a shared pool stays. Old jobs are cut short |

- One `update` takes in 16 tiles at most, so a new view needs several. Until its ground is there, coarser ground stands in
  for it.
- A tile takes about 37 kB, and the plugin keeps 6,400 of them: a full cache is about 240 MB.
- `tiles` borrows from the runtime. To keep copies, for instance in graphics memory, use `node` as the key. The same node
  always has the same mesh, provided that the surface answers the same question in the same way.
- Measure, collide and export with `tile.ground()`. The full tile also has a skirt below its edges, which hides cracks.
- A different surface or configuration needs a new runtime. Share a pool if the threads should survive.

## Coordinates

The view belongs to the planet: metres from its centre, +Z towards its north pole. Bring the camera there first if the
planet moves or turns. With `world = centre + turn * local`:

```rust
use simivo::math::{DQuat, DVec3, Vec3};
use simivo::camera::{Camera, View};

fn on_planet(world: &Camera, centre: DVec3, turn: DQuat, size: [u32; 2], clock: f64) -> View {
    let back = turn.inverse();
    let axis = |v: Vec3| (back * v.as_dvec3()).as_vec3();
    let pos = back * (world.pos - centre);
    View::new(&Camera { pos, forward: axis(world.forward), up: axis(world.up), ..*world }, size, clock)
}
```

`origin` and `ahead` of a `PlanetFrame` use the same axes. `origin` is subtracted in double precision before anything
becomes an `f32`. A `CameraFrame` preserves the chosen floating origin; a plain `View` uses its eye as the origin. A tile stands at `tile.offset` and the camera
at `(view.eye - origin).as_vec3()`. `ahead` is the displacement that the camera is about to make, for example its velocity
multiplied by the time that loading takes. Ground there is loaded early.

Pause the runtime while a window is minimized. `View::new` turns an empty picture into a single pixel, and for that the
coarsest ground is enough.

## Errors

| Error | Returned by | Afterwards |
| --- | --- | --- |
| `Radius`, `Heights`, `FinestLevel`, `Landmark`, `Workers` | `new` | There is no runtime |
| `Frame` | `update`, `settle` | Nothing has changed. Loading goes on with the next usable camera |
| `Relief` | `new`, `update`, `settle` | A surface callback panicked or a worker received a non-finite height. Fix the surface and retry construction, or call `clear` on the existing runtime |
| `Paused` | `settle` | Nothing has changed |
| `Timeout` | `settle` | Loading goes on with the next update |

`PlanetError` may gain variants, so a `match` needs a wildcard arm.

The plugin itself treats an unusable camera as a pause. If the surface panics on a pool without a panic handler, the process
ends, and heights that are not finite can fill the whole cache without ever settling. The runtime validates frames and heights. Catching panics requires Rust’s default unwinding behavior.
A build with `panic = "abort"` still aborts on a panic.

## Threads

- A runtime can start on any thread but has to stay there: it is not `Send`.
- Update it after the simulation, as part of the presentation, and not inside a tick of `simivo-core`. Loading ends at
  unpredictable moments and must not influence the simulation.
- The surface is asked by several workers at once. By default these are the cores that the calling thread leaves free, up to
  four.
- Do not call `settle` from a worker of a shared pool. It would occupy a thread that it waits for.
- Bevy's own task pools belong to the process. The first app creates them, and the private app of a runtime counts. A host
  that also runs Bevy with custom pool sizes has to build that app first.
- Nothing is read from disk, and no asset directory is watched.

## Left to the host

Materials and drawing, the surface of water, the loose objects of `Relief::litter`, and collision. One runtime shows one
planet to one camera. Several runtimes can live side by side and share a pool.

## Check

```sh
cargo run --locked -p simivo-bevy --example headless
cargo test --locked -p simivo-bevy --test runtime
cargo test --locked -p simivo --doc
cargo test --locked -p simivo-bevy --doc
cargo clippy --locked -p simivo-bevy --all-targets --no-deps -- -D warnings
```

None of these needs a graphics adapter.
