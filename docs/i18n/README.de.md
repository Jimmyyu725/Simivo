<div align="center">

# Simivo Engine

**Rust-Engine mit festen Zeitschritten für Simulationen von Evakuierungen bis zu Planetenbahnen.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · **Deutsch** · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[Architektur](../../docs/ARCHITECTURE.md) · [Native API](../../docs/NATIVE.md) · [Planetenlaufzeit](../../docs/ADAPTER.md) · [Skalierungstests](../../docs/SCALE.md) · [Szenen und Wiedergabe](../../docs/SCENES.md) · [Projektstand (Chinesisch)](../../simivo-progress.md)

Deine Anwendung verwaltet die Welt und ihre Regeln. Übergib Simivo die verstrichene Zeit oder eine genaue Schrittzahl. Tests, Wiedergaben und interaktive Anwendungen nutzen dieselbe Logik, unabhängig von der Bildwiederholrate.

Die [Beispielszenen (`simivo-scenes`)](../../docs/SCENES.md) simulieren Stadtverkehr, Gefechte, eine Befehls-Sandbox und Evakuierungen in Schritten von 20 ms. [Playground für Mac](../../crates/playground/README.md) zeichnet sie im Takt des Bildschirms. `simivo` setzt keines der beiden Pakete voraus.

## Schnellstart

Ab Rust 1.101 kannst du ohne Fenster eine Menschenmenge evakuieren, mit starren Körpern Hindernisse verschieben oder einen Bahntransfer berechnen.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## Module der Engine

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| Crate | Zweck |
| --- | --- |
| [simivo](../../src/lib.rs) | Einheitlicher Einstiegspunkt, der die Module über Feature-Flags re-exportiert |
| [simivo-core](../../crates/core/src/lib.rs) | Feste Zeitschritte, geordnete Modulausführung, begrenztes Nachholen und manuelle Schritte |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Umkreissuche mit ganzzahligen Koordinaten und Routen zu einem gemeinsamen Ziel |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Verkehr auf einspurigen Rundkursen mit festen Zeitschritten |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | Wegsuche auf Rastern, Flussfelder und Ausweichverhalten in Gruppen |
| [simivo-physics](../../crates/physics/src/lib.rs) | 2D-Kollisionsabfragen, Starrkörper und Zustandsabbilder |
| [simivo-ai](../../crates/ai/src/lib.rs) | Wahrnehmung, Gedächtnis, Zustandsautomaten und Verhaltensbäume |
| [simivo-scene](../../crates/scene/src/lib.rs) | Szenenwechsel und generationsgebundene Handles |
| [simivo-save](../../crates/save/src/lib.rs) | Einzelspielerstände speichern, laden und migrieren; Entitäten neu zuordnen |
| [simivo-media](../../crates/media/src/lib.rs) | Ressourcen laden, Animationen überblenden und Audio in Software mischen |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Zweikörper-Bahnen, Lambert-Transfers, Encounter- & SOI-Eintrittslöser, Schubachsen |
| [simivo-camera](../../crates/camera/src/lib.rs) | Kamerarelative Koordinaten, Projektion, Frustum-Clipping und Picking |
| [simivo-planet](../../crates/planet/src/lib.rs) | Cubed-Sphere-Quadtree-LOD, asynchrones Mesh-Streaming und `Relief`-Oberflächensampling |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS, Planetengelände, Szenenabbilder und Medienlader |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Headless-`wgpu`-Gerät, RGBA8-Pixel-Readback und pausierbare GPU-Pass-Zeitmessungen |

## Installation

Binde Simivo über Git statt über crates.io ein. Das standardmäßig aktive Feature `bevy` nutzt [das mitgelieferte Bevy](../../BEVY.md). Ohne Standardfeatures bleiben alle Simulationsmodule verfügbar, ohne Bevy oder `wgpu` einzubinden. Wähle eine der folgenden Abhängigkeitszeilen:

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Nur Simulation (ohne Bevy oder wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Vollständige Render-Integration (Bevy-Render-Graph + Headless-GPU-Helfer):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Standard | Aktiviert |
| --- | --- | --- |
| `bevy` | Ja | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` + Re-Exports der eingebetteten Bevy-Runtime) |
| `gpu` | Nein | `simivo::gpu` (Headless-`wgpu`-Readback und GPU-Pass-`Clock`) |
| `render` | Nein | `bevy` + `gpu` + [Render-Graph-Adapter](../../crates/bevy/src/graph.rs) (`RenderHost`) und [Shared-Device-Helfer](../../crates/bevy/src/gpu.rs) |

> Wenn deine Anwendung zusätzlich direkt von `bevy` abhängt, verweise sowohl `simivo` als auch `bevy` auf dieses Repository (mit identischer `rev`). Details zu Host-Setup, Plugin-Integration und Drittanbieter-Hinweisen stehen im [Embedded Bevy Guide (Englisch)](../../BEVY.md).

Bei 25 ms führt der Planer zwei Schritte von je 10 ms aus. Die übrigen 5 ms fließen in die nächste Aktualisierung ein.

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

## Überprüfung

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

Für alle Tests und Release-Builds ist ein Rechner mit GPU und Python ab 3.11 erforderlich. Führe erst `cargo fetch --locked` und dann `python3 tools/round.py final` aus.

GPU-Tests (`readback`, `device`, `graph`) und die Verifizierung des eingebetteten Bevy sind in [BEVY.md (Englisch)](../../BEVY.md#updating-and-verification) dokumentiert.

## Lizenz & Herkunft

Simivo entstand aus der [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp). Der unabhängige Workspace umfasst Bibliotheken, Beispielanwendungen, Benchmarks und Tests.

Dual-lizenziert unter [MIT](../../LICENSE-MIT) oder [Apache-2.0](../../LICENSE-APACHE) nach deiner Wahl. Das eingebettete Bevy und Drittanbieter-Komponenten unterliegen ihren [jeweiligen Lizenzen (Englisch)](../../BEVY.md#licenses-and-attributions).
