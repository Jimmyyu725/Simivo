<div align="center">

# Simivo Engine

**Motore di simulazione in Rust a passo fisso, dalle evacuazioni alle orbite planetarie.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · **Italiano** · [العربية](README.ar.md)

</div>

[Architettura](../../docs/ARCHITECTURE.md) · [API nativa](../../docs/NATIVE.md) · [Simulazione planetaria](../../docs/ADAPTER.md) · [Test di scalabilità](../../docs/SCALE.md) · [Scene e replay](../../docs/SCENES.md) · [Avanzamento (cinese)](../../simivo-progress.md)

L’applicazione gestisce il mondo e le sue regole. Passa a Simivo il tempo trascorso o il numero esatto di passi. La stessa logica funziona nei test, nei replay e nelle applicazioni interattive, indipendentemente dalla frequenza dello schermo.

Le [scene di esempio (`simivo-scenes`)](../../docs/SCENES.md) simulano traffico urbano, battaglie, un ambiente di prova per i comandi ed evacuazioni a passi di 20 ms. [Playground per Mac](../../crates/playground/README.md) le disegna al ritmo dello schermo. Nessuno dei due pacchetti è necessario per usare `simivo`.

## Avvio rapido

Con Rust 1.101 o successivo puoi provare senza finestre l’evacuazione di una folla, la spinta di ostacoli con corpi rigidi o il calcolo di un trasferimento orbitale.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## Moduli del motore

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| Crate | Scopo |
| --- | --- |
| [simivo](../../src/lib.rs) | Crate di ingresso unificato che riesporta i moduli tramite feature flag |
| [simivo-core](../../crates/core/src/lib.rs) | Passo fisso, esecuzione ordinata dei moduli, recupero limitato e avanzamento manuale |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Ricerche entro un raggio con coordinate intere e percorsi verso una destinazione comune |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Traffico a passo fisso su circuiti a corsia unica |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | Ricerca di percorsi su griglia, campi di flusso ed evitamento degli ostacoli in gruppo |
| [simivo-physics](../../crates/physics/src/lib.rs) | Interrogazioni sulle collisioni 2D, corpi rigidi e istantanee |
| [simivo-ai](../../crates/ai/src/lib.rs) | Percezione, memoria, macchine a stati e alberi di comportamento |
| [simivo-scene](../../crates/scene/src/lib.rs) | Transizioni di scena e riferimenti associati a una generazione |
| [simivo-save](../../crates/save/src/lib.rs) | Salvataggio e caricamento in giocatore singolo, migrazioni e rimappatura delle entità |
| [simivo-media](../../crates/media/src/lib.rs) | Caricamento delle risorse, fusione di animazioni e missaggio audio via software |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Orbite a due corpi, trasferimenti di Lambert, risolutori di incontro e ingresso SOI, assi di spinta |
| [simivo-camera](../../crates/camera/src/lib.rs) | Coordinate relative alla camera, proiezione, clipping del frustum e picking |
| [simivo-planet](../../crates/planet/src/lib.rs) | LOD quadtree su sfera cubica, streaming asincrono delle mesh e campionamento della superficie `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS, terreno planetario, istantanee di scena e caricatori multimediali |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Dispositivo `wgpu` headless, lettura pixel RGBA8 e misurazione pausabile dei pass GPU |

## Installazione

Usa Git anziché crates.io. La funzionalità predefinita `bevy` usa [la copia integrata di Bevy](../../BEVY.md). Disattivando le funzionalità predefinite, tutti i moduli di simulazione restano disponibili senza Bevy o `wgpu`. Scegli una sola riga di dipendenza:

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Solo simulazione (senza Bevy né wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Integrazione completa di rendering (render graph Bevy + helper GPU headless):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Predefinita | Abilita |
| --- | --- | --- |
| `bevy` | Sì | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` + riesportazioni del runtime Bevy integrato) |
| `gpu` | No | `simivo::gpu` (lettura `wgpu` headless e `Clock` dei tempi GPU) |
| `render` | No | `bevy` + `gpu` + [adattatore render graph](../../crates/bevy/src/graph.rs) (`RenderHost`) e [helper per dispositivo condiviso](../../crates/bevy/src/gpu.rs) |

> Se la tua app dipende direttamente anche da `bevy`, fai puntare sia `simivo` sia `bevy` a questo stesso repository (con lo stesso `rev`). Consulta la [Guida a Bevy integrato (in inglese)](../../BEVY.md) per configurazione host, integrazione del plugin e avvisi di terze parti.

Con 25 ms a disposizione, il pianificatore esegue due passi da 10 ms e riserva 5 ms all’aggiornamento successivo.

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

## Verifica

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

Per tutti i test e la compilazione in modalità release, usa una macchina con GPU e Python 3.11 o successivo. Esegui `cargo fetch --locked` e poi `python3 tools/round.py final`.

I test con GPU (`readback`, `device`, `graph`) e la verifica di Bevy integrato sono documentati in [BEVY.md (in inglese)](../../BEVY.md#updating-and-verification).

## Licenza e origine

Simivo deriva da [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp). Questo spazio di lavoro indipendente comprende librerie, applicazioni di esempio, benchmark e test.

Doppia licenza [MIT](../../LICENSE-MIT) o [Apache-2.0](../../LICENSE-APACHE), a tua scelta. Bevy integrato e i componenti di terze parti seguono le [rispettive licenze (in inglese)](../../BEVY.md#licenses-and-attributions).
