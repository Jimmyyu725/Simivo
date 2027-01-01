<div align="center">

# Simivo Engine

**Simulazione a passo fisso, meccanica orbitale e terreni planetari in Rust. Bevy è facoltativo.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · **Italiano** · [العربية](README.ar.md)

</div>

[Architettura](../../docs/ARCHITECTURE.md) · [API nativa](../../docs/NATIVE.md) · [Simulazione planetaria](../../docs/ADAPTER.md) · [Test di scalabilità](../../docs/SCALE.md) (EN)

---

## Panoramica

Simivo è una libreria modulare in Rust per meccanica orbitale in doppia precisione (`f64`), proiezione relativa alla camera su grande scala e streaming di terreno planetario su sfera cubica, con un livello opzionale di integrazione per Bevy.

- **Precisione su scala planetaria** — le orbite vengono propagate in `f64` (unità SI) e ricentrate su un'origine locale prima della conversione in `f32`, evitando jitter nel rendering.
- **Autonomo o integrato con Bevy** — esegui i crate di simulazione senza finestra né GPU, oppure collegali direttamente all'ECS e agli asset di Bevy.
- **Repository autonomo** — Bevy 0.20.0-dev e `bevy_mikktspace` sono inclusi direttamente in `vendor/bevy` (senza sottomoduli Git o fork esterni). Gli esempi usano solo matematica procedurale.

| Crate | Scopo |
| --- | --- |
| [simivo](../../src/lib.rs) | Crate di ingresso unificato che riesporta i moduli tramite feature flag |
| [simivo-core](../../crates/core/src/lib.rs) | Passo fisso, esecuzione ordinata dei moduli, recupero limitato e avanzamento manuale |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Ricerche entro un raggio con coordinate intere e percorsi verso una destinazione comune |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Traffico a passo fisso su circuiti a corsia unica |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Orbite a due corpi, trasferimenti di Lambert, risolutori di incontro e ingresso SOI, assi di spinta |
| [simivo-camera](../../crates/camera/src/lib.rs) | Coordinate relative alla camera, proiezione, clipping del frustum e picking |
| [simivo-planet](../../crates/planet/src/lib.rs) | LOD quadtree su sfera cubica, streaming asincrono delle mesh e campionamento della superficie `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Integrazione ECS/asset Bevy (`PlanetLodPlugin`), render graph (`RenderHost`) e helper GPU condivisi |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Dispositivo `wgpu` headless, lettura pixel RGBA8 e misurazione pausabile dei pass GPU |

## Installazione

Richiede **Rust 1.101.0+** e le [dipendenze di piattaforma di Bevy](https://bevy.org/learn/quick-start/getting-started/setup/) quando si usano le feature `bevy` o `render`. I crate Simivo hanno `publish = false` e si installano via Git.

### Aggiunta a `Cargo.toml`

```toml
[dependencies]
# Predefinito: core, orbit, camera, planet + integrazione Bevy integrata (feature `bevy`)
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Solo simulazione (senza Bevy né wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Integrazione completa di rendering (render graph Bevy + helper GPU headless):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Predefinita | Abilita |
| --- | --- | --- |
| `bevy` | Sì | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin` + riesportazioni del runtime Bevy integrato) |
| `gpu` | No | `simivo::gpu` (lettura `wgpu` headless e `Clock` dei tempi GPU) |
| `render` | No | `bevy` + `gpu` + [adattatore render graph](../../crates/bevy/src/graph.rs) (`RenderHost`) e [helper per dispositivo condiviso](../../crates/bevy/src/gpu.rs) |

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

> Se la tua app dipende direttamente anche da `bevy`, fai puntare sia `simivo` sia `bevy` a questo stesso repository (con lo stesso `rev`). Consulta la [Guida a Bevy integrato (in inglese)](../../BEVY.md) per configurazione host, integrazione del plugin e avvisi di terze parti.

### Avvio rapido

Tre esempi senza finestra: un trasferimento orbitale senza Bevy, una discesa verso la superficie con `PlanetRuntime` e un sorvolo con il plugin.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

Altri esempi: [`embedded`](../../examples/embedded.rs) (`cargo run --locked --example embedded`) e [`speed`](../../crates/orbit/examples/speed.rs) (`cargo run --locked --release -p simivo-orbit --example speed`).

Per eseguire controlli e test del workspace:

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

I test con GPU (`readback`, `device`, `graph`) e la verifica di Bevy integrato sono documentati in [BEVY.md (in inglese)](../../BEVY.md#updating-and-verification).

## Licenza e origine

Nato dal progetto open source [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp) e mantenuto come workspace indipendente del motore (solo motore, esempi e test — nessun gioco o asset).

Doppia licenza [MIT](../../LICENSE-MIT) o [Apache-2.0](../../LICENSE-APACHE), a tua scelta. Bevy integrato e i componenti di terze parti seguono le [rispettive licenze (in inglese)](../../BEVY.md#licenses-and-attributions).
