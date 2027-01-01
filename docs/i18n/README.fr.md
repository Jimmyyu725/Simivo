<div align="center">

# Simivo Engine

**Simulation à pas fixe, mécanique orbitale et terrains planétaires en Rust. Bevy est facultatif.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · **Français** · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[Architecture](../../docs/ARCHITECTURE.md) · [API native](../../docs/NATIVE.md) · [Simulation planétaire](../../docs/ADAPTER.md) · [Tests de charge](../../docs/SCALE.md) (EN)

---

## Présentation

Simivo est une bibliothèque Rust modulaire dédiée à la mécanique orbitale en double précision (`f64`), à la projection caméra-relative pour les mondes à grande échelle et au streaming de terrain planétaire sur sphère cubique, accompagnée d'une couche d'intégration Bevy optionnelle.

- **Précision à l'échelle planétaire** — les orbites sont propagées en `f64` (unités SI) puis recentrées par rapport à une origine locale avant la conversion en `f32` pour un rendu sans tremblement.
- **Autonome ou intégré à Bevy** — utilisez les crates de simulation sans fenêtre ni GPU, ou branchez-les directement dans l'ECS et le système d'assets de Bevy.
- **Dépôt autonome** — Bevy 0.20.0-dev et `bevy_mikktspace` sont intégrés directement dans `vendor/bevy` (sans sous-modules Git ni forks externes). Les exemples reposent uniquement sur des mathématiques procédurales.

| Crate | Rôle |
| --- | --- |
| [simivo](../../src/lib.rs) | Crate d'entrée unifié réexportant les modules via des feature flags |
| [simivo-core](../../crates/core/src/lib.rs) | Pas fixe, exécution ordonnée des modules, rattrapage limité et avance manuelle |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Requêtes par rayon en coordonnées entières et itinéraires vers une destination commune |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Trafic à pas fixe sur des circuits à une voie |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Orbites à deux corps, transferts de Lambert, solveurs de rencontre et d'entrée dans la SOI, axes de poussée |
| [simivo-camera](../../crates/camera/src/lib.rs) | Coordonnées relatives à la caméra, projection, découpage de frustum et picking |
| [simivo-planet](../../crates/planet/src/lib.rs) | LOD quadtree sur sphère cubique, streaming asynchrone de maillages et échantillonnage de surface `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Intégration ECS/assets Bevy (`PlanetLodPlugin`), graphe de rendu (`RenderHost`) et utilitaires GPU partagés |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Périphérique `wgpu` headless, lecture de pixels RGBA8 et chronométrage GPU pausable par passe |

## Installation

Nécessite **Rust 1.101.0+** ainsi que les [dépendances système de Bevy](https://bevy.org/learn/quick-start/getting-started/setup/) lorsque les features `bevy` ou `render` sont activées. Les crates Simivo ont `publish = false` et s'installent via Git.

### Ajouter à `Cargo.toml`

```toml
[dependencies]
# Par défaut : core, orbit, camera, planet + intégration Bevy intégrée (feature `bevy`)
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Simulation uniquement (sans Bevy ni wgpu) :
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Intégration complète de rendu (graphe de rendu Bevy + utilitaires GPU headless) :
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Par défaut | Active |
| --- | --- | --- |
| `bevy` | Oui | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin` + réexportations du runtime Bevy intégré) |
| `gpu` | Non | `simivo::gpu` (lecture `wgpu` headless et `Clock` de mesures GPU) |
| `render` | Non | `bevy` + `gpu` + [adaptateur de graphe de rendu](../../crates/bevy/src/graph.rs) (`RenderHost`) et [utilitaires de périphérique partagé](../../crates/bevy/src/gpu.rs) |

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

> Si votre application dépend aussi directement de `bevy`, faites pointer `simivo` et `bevy` vers ce même dépôt (avec le même `rev`). Consultez le [Guide Bevy intégré (en anglais)](../../BEVY.md) pour la configuration hôte, l'intégration du plugin et les mentions tierces.

### Démarrage rapide

Essayez trois exemples sans fenêtre : un transfert orbital sans Bevy, une descente vers la surface avec `PlanetRuntime` et un survol avec le plugin.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

Autres exemples : [`embedded`](../../examples/embedded.rs) (`cargo run --locked --example embedded`) et [`speed`](../../crates/orbit/examples/speed.rs) (`cargo run --locked --release -p simivo-orbit --example speed`).

Pour exécuter les vérifications et tests du workspace :

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

Les tests nécessitant un GPU (`readback`, `device`, `graph`) et la vérification de Bevy intégré sont détaillés dans [BEVY.md (en anglais)](../../BEVY.md#updating-and-verification).

## Licence et origine

Issu du projet open source [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp) et maintenu en tant que workspace moteur autonome (moteur, exemples et tests uniquement — sans jeu ni assets).

Double licence au choix : [MIT](../../LICENSE-MIT) ou [Apache-2.0](../../LICENSE-APACHE). Bevy intégré et les composants tiers restent soumis à leurs [licences respectives (en anglais)](../../BEVY.md#licenses-and-attributions).
