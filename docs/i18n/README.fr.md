<div align="center">

# Simivo Engine

**Moteur de simulation à pas fixe en Rust, de l’évacuation d’une foule aux orbites planétaires.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · **Français** · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[Architecture](../../docs/ARCHITECTURE.md) · [API native](../../docs/NATIVE.md) · [Simulation planétaire](../../docs/ADAPTER.md) · [Tests de charge](../../docs/SCALE.md) · [Scènes et relecture](../../docs/SCENES.md) · [Avancement (chinois)](../../simivo-progress.md)

Votre application gère le monde et ses règles. Indiquez à Simivo une durée écoulée ou un nombre précis de pas. La même logique sert aux tests, aux relectures et aux applications interactives, indépendamment de la fréquence de l’écran.

Les [scènes d’exemple (`simivo-scenes`)](../../docs/SCENES.md) simulent la circulation urbaine, une bataille, un bac à sable de commandes et une évacuation par pas de 20 ms. [Playground pour Mac](../../crates/playground/README.md) les affiche au rythme de l’écran. Aucun de ces deux paquets n’est requis par `simivo`.

## Démarrage rapide

Avec Rust 1.101 ou ultérieur, essayez ces exemples sans fenêtre : évacuer une foule, déplacer des obstacles avec des corps rigides ou calculer un transfert orbital.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## Modules du moteur

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| Crate | Rôle |
| --- | --- |
| [simivo](../../src/lib.rs) | Crate d'entrée unifié réexportant les modules via des feature flags |
| [simivo-core](../../crates/core/src/lib.rs) | Pas fixe, exécution ordonnée des modules, rattrapage limité et avance manuelle |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Requêtes par rayon en coordonnées entières et itinéraires vers une destination commune |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Trafic à pas fixe sur des circuits à une voie |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | Recherche de chemin sur grille, champs de flux et évitement collectif |
| [simivo-physics](../../crates/physics/src/lib.rs) | Requêtes de collision 2D, corps rigides et instantanés |
| [simivo-ai](../../crates/ai/src/lib.rs) | Perception, mémoire, machines à états et arbres de comportement |
| [simivo-scene](../../crates/scene/src/lib.rs) | Transitions de scène et références liées à une génération |
| [simivo-save](../../crates/save/src/lib.rs) | Sauvegarde et chargement en solo, migrations et réaffectation des identifiants d’entités |
| [simivo-media](../../crates/media/src/lib.rs) | Chargement des ressources, mélange d’animations et mixage audio logiciel |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Orbites à deux corps, transferts de Lambert, solveurs de rencontre et d'entrée dans la SOI, axes de poussée |
| [simivo-camera](../../crates/camera/src/lib.rs) | Coordonnées relatives à la caméra, projection, découpage de frustum et picking |
| [simivo-planet](../../crates/planet/src/lib.rs) | LOD quadtree sur sphère cubique, streaming asynchrone de maillages et échantillonnage de surface `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | ECS de Bevy, terrain planétaire, instantanés de scène et chargeurs multimédias |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Périphérique `wgpu` headless, lecture de pixels RGBA8 et chronométrage GPU pausable par passe |

## Installation

Utilisez Git plutôt que crates.io. La fonctionnalité `bevy`, activée par défaut, utilise [la copie intégrée de Bevy](../../BEVY.md). En désactivant les fonctionnalités par défaut, vous conservez tous les modules de simulation sans Bevy ni `wgpu`. Choisissez une seule ligne de dépendance :

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Simulation uniquement (sans Bevy ni wgpu) :
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Intégration complète de rendu (graphe de rendu Bevy + utilitaires GPU headless) :
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Par défaut | Active |
| --- | --- | --- |
| `bevy` | Oui | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` + réexportations du runtime Bevy intégré) |
| `gpu` | Non | `simivo::gpu` (lecture `wgpu` headless et `Clock` de mesures GPU) |
| `render` | Non | `bevy` + `gpu` + [adaptateur de graphe de rendu](../../crates/bevy/src/graph.rs) (`RenderHost`) et [utilitaires de périphérique partagé](../../crates/bevy/src/gpu.rs) |

> Si votre application dépend aussi directement de `bevy`, faites pointer `simivo` et `bevy` vers ce même dépôt (avec le même `rev`). Consultez le [Guide Bevy intégré (en anglais)](../../BEVY.md) pour la configuration hôte, l'intégration du plugin et les mentions tierces.

Pour une durée de 25 ms, l’ordonnanceur exécute deux pas de 10 ms et reporte les 5 ms restantes sur la prochaine mise à jour.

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

## Vérification

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

Pour tous les tests et la compilation en mode release, utilisez une machine avec un GPU et Python 3.11 ou ultérieur. Exécutez `cargo fetch --locked` puis `python3 tools/round.py final`.

Les tests nécessitant un GPU (`readback`, `device`, `graph`) et la vérification de Bevy intégré sont détaillés dans [BEVY.md (en anglais)](../../BEVY.md#updating-and-verification).

## Licence et origine

Issu de [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp), Simivo est désormais indépendant. Cet espace de travail contient les bibliothèques, les applications d’exemple, les bancs d’essai et les tests.

Double licence au choix : [MIT](../../LICENSE-MIT) ou [Apache-2.0](../../LICENSE-APACHE). Bevy intégré et les composants tiers restent soumis à leurs [licences respectives (en anglais)](../../BEVY.md#licenses-and-attributions).
