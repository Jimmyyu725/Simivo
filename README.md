<div align="center">

# Simivo Engine

**A fixed-step simulation engine in Rust, from crowd navigation to planetary orbits.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](BEVY.md)

**English** · [简体中文](docs/i18n/README.zh-Hans.md) · [繁體中文](docs/i18n/README.zh-Hant.md) · [日本語](docs/i18n/README.ja.md) · [한국어](docs/i18n/README.ko.md) · [Español](docs/i18n/README.es.md) · [Français](docs/i18n/README.fr.md) · [Deutsch](docs/i18n/README.de.md) · [Português (Brasil)](docs/i18n/README.pt-BR.md) · [Русский](docs/i18n/README.ru.md) · [Italiano](docs/i18n/README.it.md) · [العربية](docs/i18n/README.ar.md)

</div>

[Architecture](docs/ARCHITECTURE.md) · [Native API](docs/NATIVE.md) · [Planet runtime](docs/ADAPTER.md) · [Scale benchmarks](docs/SCALE.md) · [Scene guide](docs/SCENES.md) · [Progress (中文)](simivo-progress.md)

Simivo provides navigation, 2D physics, AI, scene management and single-player saves. Your application owns the world and its rules. Pass the scheduler elapsed time or an exact tick count. The same simulation can run in a test, a replay or a live window without tying its clock to the display.

The [`simivo-scenes` examples](docs/SCENES.md) model city traffic, a battle, a command sandbox and an evacuation. Each advances in 20 ms ticks. The [Mac Playground](crates/playground/README.md) draws them at the display’s own pace. Neither package is required by `simivo`.

## Quick Start

With Rust 1.101 or later, try these windowless examples: route a crowd to safety, push obstacles with rigid bodies, or compute an orbital transfer.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](crates/media/examples/evacuation_feedback.rs) · [`headless`](crates/bevy/examples/headless.rs) · [`flyby`](crates/bevy/examples/flyby.rs)

## Engine modules

[`navigation`](docs/NAVIGATION_API.md) · [`physics`](crates/physics/README.md) · [`ai`](crates/ai/README.md) · [`scene + save`](docs/SCENE_SAVE_API.md) · [`media`](crates/media/README.md)

| Crate | Purpose |
| --- | --- |
| [simivo](src/lib.rs) | Unified entry crate re-exporting modules via feature flags |
| [simivo-core](crates/core/src/lib.rs) | Fixed ticks, ordered modules, bounded catch-up and manual stepping |
| [simivo-spatial](crates/spatial/src/lib.rs) | Integer radius queries and shared-destination road routing |
| [simivo-traffic](crates/traffic/src/lib.rs) | Fixed-step traffic on closed single-lane roads |
| [simivo-navigation](crates/navigation/src/lib.rs) | Grid paths, flow fields and crowd avoidance |
| [simivo-physics](crates/physics/src/lib.rs) | 2D collision queries, rigid bodies and snapshots |
| [simivo-ai](crates/ai/src/lib.rs) | Perception, memory, state machines and behavior trees |
| [simivo-scene](crates/scene/src/lib.rs) | Scene transitions and generation-scoped handles |
| [simivo-save](crates/save/src/lib.rs) | Versioned single-player saves, migrations and entity remapping |
| [simivo-media](crates/media/src/lib.rs) | Asset loading, animation blending and software audio mixing |
| [simivo-orbit](crates/orbit/src/lib.rs) | Two-body orbits, Lambert transfers, encounter & SOI entry solvers, burn axes |
| [simivo-camera](crates/camera/src/lib.rs) | Camera-relative coordinates, projection, frustum clipping, and picking |
| [simivo-planet](crates/planet/src/lib.rs) | Cubed-sphere quadtree LOD, async mesh streaming, and `Relief` surface sampling |
| [simivo-bevy](crates/bevy/src/lib.rs) | Bevy ECS, terrain, scene snapshots and media loaders |
| [simivo-gpu](crates/gpu/src/lib.rs) | Headless `wgpu` device, RGBA8 pixel readback, and pausable GPU pass timings |

## Installation

Add Simivo to `Cargo.toml` from Git, not crates.io. The default `bevy` feature uses the embedded sources in [vendor/bevy](BEVY.md). Disable it to keep all simulation modules without Bevy or `wgpu`. Choose one dependency line:

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Simulation only (no Bevy or wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Full rendering integration (Bevy render graph + headless GPU helpers):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Default | Enables |
| --- | --- | --- |
| `bevy` | Yes | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` + embedded Bevy runtime re-exports) |
| `gpu` | No | `simivo::gpu` (headless `wgpu` readback and GPU pass `Clock`) |
| `render` | No | `bevy` + `gpu` + [render graph adapter](crates/bevy/src/graph.rs) (`RenderHost`) and [shared-device helpers](crates/bevy/src/gpu.rs) |

> If your app also depends on `bevy` directly, point both `simivo` and `bevy` to this repository (with the same `rev`). See the [Embedded Bevy Guide](BEVY.md) for host setup, plugin integration, and third-party notices.

A 25 ms update runs two 10 ms ticks and carries 5 ms into the next update.

```rust
use simivo::prelude::{Schedule, Tick};
use std::time::Duration;

fn main() {
    let mut distance = 0;
    let mut sim = Schedule::new(Duration::from_millis(10), 4).unwrap();
    sim.add_module(|d: &mut i32, _: Tick| *d += 3);
    let frame = sim.advance(&mut distance, Duration::from_millis(25)).unwrap();
    assert_eq!((distance, frame.ticks, frame.remainder.as_millis()), (6, 2, 5));
}
```

## Verification

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

For the full test suite and release builds, prepare a GPU worker with Python 3.11+ and run `cargo fetch --locked` followed by `python3 tools/round.py final`.

GPU-backed tests (`readback`, `device`, `graph`) and embedded Bevy verification are documented in [BEVY.md](BEVY.md#updating-and-verification).

## License & Provenance

Simivo grew out of [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp). This independent workspace includes the libraries, example hosts, benchmarks and tests.

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE) at your option. Embedded Bevy and third-party components follow their [respective licenses](BEVY.md#licenses-and-attributions).
