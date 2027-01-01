<div align="center">

# Simivo Engine

**Simulation mit fester Schrittweite, Orbitalmechanik und planetare Landschaften in Rust. Bevy ist optional.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · **Deutsch** · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[Architektur](../../docs/ARCHITECTURE.md) · [Native API](../../docs/NATIVE.md) · [Planetenlaufzeit](../../docs/ADAPTER.md) · [Skalierungstests](../../docs/SCALE.md) (EN)

---

## Überblick

Simivo ist eine modulare Rust-Bibliothek für Orbitalmechanik in doppelter Genauigkeit (`f64`), kamerarelative Großwelt-Projektion und Cubed-Sphere-Terrain-Streaming mit einer optionalen Bevy-Integrationsschicht.

- **Präzision im Planetenmaßstab** — Bahnen werden in `f64` (SI-Einheiten) berechnet und vor der Konvertierung nach `f32` auf einen lokalen Ursprung bezogen, um Jitter im Rendering zu vermeiden.
- **Eigenständig oder mit Bevy** — Kernmodule laufen ohne Fenster und GPU oder lassen sich direkt in Bevy-ECS und Assets einbinden.
- **Eigenständiges Repository** — Bevy 0.20.0-dev und `bevy_mikktspace` sind direkt unter `vendor/bevy` eingebettet (keine Git-Submodule oder externe Bevy-Forks). Alle Beispiele nutzen rein prozedurale Mathematik.

| Crate | Zweck |
| --- | --- |
| [simivo](../../src/lib.rs) | Einheitlicher Einstiegspunkt, der die Module über Feature-Flags re-exportiert |
| [simivo-core](../../crates/core/src/lib.rs) | Feste Zeitschritte, geordnete Modulausführung, begrenztes Nachholen und manuelle Schritte |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Umkreissuche mit ganzzahligen Koordinaten und Routen zu einem gemeinsamen Ziel |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Verkehr auf einspurigen Rundkursen mit festen Zeitschritten |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Zweikörper-Bahnen, Lambert-Transfers, Encounter- & SOI-Eintrittslöser, Schubachsen |
| [simivo-camera](../../crates/camera/src/lib.rs) | Kamerarelative Koordinaten, Projektion, Frustum-Clipping und Picking |
| [simivo-planet](../../crates/planet/src/lib.rs) | Cubed-Sphere-Quadtree-LOD, asynchrones Mesh-Streaming und `Relief`-Oberflächensampling |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy-ECS/Asset-Integration (`PlanetLodPlugin`), Render-Graph (`RenderHost`) und gemeinsame GPU-Helfer |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Headless-`wgpu`-Gerät, RGBA8-Pixel-Readback und pausierbare GPU-Pass-Zeitmessungen |

## Installation

Erfordert **Rust 1.101.0+** sowie die [Bevy-Plattformabhängigkeiten](https://bevy.org/learn/quick-start/getting-started/setup/) bei Verwendung von `bevy` oder `render`. Alle Simivo-Crates setzen `publish = false` und werden über Git eingebunden.

### In `Cargo.toml` einbinden

```toml
[dependencies]
# Standard: core, orbit, camera, planet + eingebettete Bevy-Integration (`bevy`-Feature)
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Nur Simulation (ohne Bevy oder wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Vollständige Render-Integration (Bevy-Render-Graph + Headless-GPU-Helfer):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Standard | Aktiviert |
| --- | --- | --- |
| `bevy` | Ja | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin` + Re-Exports der eingebetteten Bevy-Runtime) |
| `gpu` | Nein | `simivo::gpu` (Headless-`wgpu`-Readback und GPU-Pass-`Clock`) |
| `render` | Nein | `bevy` + `gpu` + [Render-Graph-Adapter](../../crates/bevy/src/graph.rs) (`RenderHost`) und [Shared-Device-Helfer](../../crates/bevy/src/gpu.rs) |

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

> Wenn deine Anwendung zusätzlich direkt von `bevy` abhängt, verweise sowohl `simivo` als auch `bevy` auf dieses Repository (mit identischer `rev`). Details zu Host-Setup, Plugin-Integration und Drittanbieter-Hinweisen stehen im [Embedded Bevy Guide (Englisch)](../../BEVY.md).

### Schnellstart

Drei Beispiele ohne Fenster: ein Bahnwechsel ohne Bevy, ein Sinkflug mit `PlanetRuntime` und ein Vorbeiflug direkt mit dem Plugin.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

Weitere Beispiele: [`embedded`](../../examples/embedded.rs) (`cargo run --locked --example embedded`) und [`speed`](../../crates/orbit/examples/speed.rs) (`cargo run --locked --release -p simivo-orbit --example speed`).

Workspace-Prüfungen und Tests ausführen:

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

GPU-Tests (`readback`, `device`, `graph`) und die Verifizierung des eingebetteten Bevy sind in [BEVY.md (Englisch)](../../BEVY.md#updating-and-verification) dokumentiert.

## Lizenz & Herkunft

Entstanden aus der Open-Source-[Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp) und als eigenständiger Engine-Workspace gepflegt (nur Engine, Beispiele und Tests — keine Spiele oder Spiel-Assets).

Dual-lizenziert unter [MIT](../../LICENSE-MIT) oder [Apache-2.0](../../LICENSE-APACHE) nach deiner Wahl. Das eingebettete Bevy und Drittanbieter-Komponenten unterliegen ihren [jeweiligen Lizenzen (Englisch)](../../BEVY.md#licenses-and-attributions).
