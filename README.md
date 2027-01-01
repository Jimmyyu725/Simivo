<div align="center">

# Simivo Engine

**Fixed-step simulation, orbital mechanics and planetary terrain in Rust. Bevy is optional.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](BEVY.md)

**English** · [简体中文](docs/i18n/README.zh-Hans.md) · [繁體中文](docs/i18n/README.zh-Hant.md) · [日本語](docs/i18n/README.ja.md) · [한국어](docs/i18n/README.ko.md) · [Español](docs/i18n/README.es.md) · [Français](docs/i18n/README.fr.md) · [Deutsch](docs/i18n/README.de.md) · [Português (Brasil)](docs/i18n/README.pt-BR.md) · [Русский](docs/i18n/README.ru.md) · [Italiano](docs/i18n/README.it.md) · [العربية](docs/i18n/README.ar.md)

</div>

[Architecture](docs/ARCHITECTURE.md) · [Native API](docs/NATIVE.md) · [Planet runtime](docs/ADAPTER.md) · [Scale benchmarks](docs/SCALE.md)

---

## Overview

Simivo is a modular Rust library for double-precision (`f64`) orbital mechanics, camera-relative large-world projection, and cubed-sphere planetary terrain streaming, paired with an optional Bevy integration layer.

- **Precision at planetary scale** — orbits propagate in `f64` (SI units) and rebase against a local origin before converting to `f32` for rendering.
- **Standalone or Bevy-integrated** — run core simulation crates without a window or GPU, or plug directly into Bevy ECS and assets.
- **Self-contained repository** — Bevy 0.20.0-dev and `bevy_mikktspace` are embedded directly in `vendor/bevy` (no Git submodules or external Bevy forks). Examples use procedural math only.

| Crate | Purpose |
| --- | --- |
| [simivo](src/lib.rs) | Unified entry crate re-exporting modules via feature flags |
| [simivo-core](crates/core/src/lib.rs) | Fixed ticks, ordered modules, bounded catch-up and manual stepping |
| [simivo-spatial](crates/spatial/src/lib.rs) | Integer radius queries and shared-destination road routing |
| [simivo-traffic](crates/traffic/src/lib.rs) | Fixed-step traffic on closed single-lane roads |
| [simivo-orbit](crates/orbit/src/lib.rs) | Two-body orbits, Lambert transfers, encounter & SOI entry solvers, burn axes |
| [simivo-camera](crates/camera/src/lib.rs) | Camera-relative coordinates, projection, frustum clipping, and picking |
| [simivo-planet](crates/planet/src/lib.rs) | Cubed-sphere quadtree LOD, async mesh streaming, and `Relief` surface sampling |
| [simivo-bevy](crates/bevy/src/lib.rs) | Bevy ECS/asset integration (`PlanetLodPlugin`), render graph (`RenderHost`), and shared GPU helpers |
| [simivo-gpu](crates/gpu/src/lib.rs) | Headless `wgpu` device, RGBA8 pixel readback, and pausable GPU pass timings |

## Installation

Requires **Rust 1.101.0+** and [Bevy's platform dependencies](https://bevy.org/learn/quick-start/getting-started/setup/) when using the `bevy` or `render` features. Simivo crates set `publish = false` and are installed via Git.

### Add to `Cargo.toml`

```toml
[dependencies]
# Default: core, orbit, camera, planet + embedded Bevy integration (`bevy` feature)
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Simulation only (no Bevy or wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Full rendering integration (Bevy render graph + headless GPU helpers):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Default | Enables |
| --- | --- | --- |
| `bevy` | Yes | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin` + embedded Bevy runtime re-exports) |
| `gpu` | No | `simivo::gpu` (headless `wgpu` readback and GPU pass `Clock`) |
| `render` | No | `bevy` + `gpu` + [render graph adapter](crates/bevy/src/graph.rs) (`RenderHost`) and [shared-device helpers](crates/bevy/src/gpu.rs) |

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

> If your app also depends on `bevy` directly, point both `simivo` and `bevy` to this repository (with the same `rev`). See the [Embedded Bevy Guide](BEVY.md) for host setup, plugin integration, and third-party notices.

### Quick Start

Try three examples without a window: a native mission without Bevy, a terrain descent using `PlanetRuntime`, and a flyby using the plugin directly.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

Other examples: [`embedded`](examples/embedded.rs) (`cargo run --locked --example embedded`) and [`speed`](crates/orbit/examples/speed.rs) (`cargo run --locked --release -p simivo-orbit --example speed`).

To run workspace checks and tests:

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

GPU-backed tests (`readback`, `device`, `graph`) and embedded Bevy verification are documented in [BEVY.md](BEVY.md#updating-and-verification).

## License & Provenance

Originated from the open-source [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp) and maintained as a standalone engine workspace (engine, examples, and tests only—no game or game assets).

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE) at your option. Embedded Bevy and third-party components follow their [respective licenses](BEVY.md#licenses-and-attributions).
