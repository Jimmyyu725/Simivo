<div align="center">

# Simivo Engine

**Simulación de paso fijo, mecánica orbital y terrenos planetarios en Rust. Bevy es opcional.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · **Español** · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[Arquitectura](../../docs/ARCHITECTURE.md) · [API nativa](../../docs/NATIVE.md) · [Simulación planetaria](../../docs/ADAPTER.md) · [Pruebas de escala](../../docs/SCALE.md) (EN)

---

## Descripción general

Simivo es una biblioteca modular en Rust para mecánica orbital en doble precisión (`f64`), proyección de cámara relativa a gran escala y streaming de terreno planetario en esfera cúbica, con una capa opcional de integración para Bevy.

- **Precisión a escala planetaria** — las órbitas se propagan en `f64` (unidades del SI) y se recentran en un origen local antes de convertirse a `f32` para renderizado sin vibración.
- **Independiente o integrado con Bevy** — ejecuta los crates de simulación sin ventana ni GPU, o conéctalos directamente al ECS y sistema de assets de Bevy.
- **Repositorio autocontenido** — Bevy 0.20.0-dev y `bevy_mikktspace` están integrados en `vendor/bevy` (sin submódulos de Git ni forks externos). Los ejemplos usan únicamente matemáticas procedurales.

| Crate | Propósito |
| --- | --- |
| [simivo](../../src/lib.rs) | Crate de entrada unificado que reexporta los módulos mediante flags de features |
| [simivo-core](../../crates/core/src/lib.rs) | Pasos fijos, ejecución ordenada de módulos, recuperación limitada de pasos y avance manual |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Consultas por radio en coordenadas enteras y rutas a un destino común |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Tráfico a paso fijo en circuitos de un carril |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Órbitas de dos cuerpos, transferencias de Lambert, encuentros y entrada en SOI, ejes de impulso |
| [simivo-camera](../../crates/camera/src/lib.rs) | Coordenadas relativas a la cámara, proyección, recorte de frustum y picking |
| [simivo-planet](../../crates/planet/src/lib.rs) | LOD en quadtree de esfera cúbica, streaming asíncrono de mallas y muestreo de superficie `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Integración ECS/assets de Bevy (`PlanetLodPlugin`), grafo de render (`RenderHost`) y utilidades GPU compartidas |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Dispositivo `wgpu` headless, lectura de píxeles RGBA8 y medición pausable de pases GPU |

## Instalación

Requiere **Rust 1.101.0+** y las [dependencias de plataforma de Bevy](https://bevy.org/learn/quick-start/getting-started/setup/) al usar las features `bevy` o `render`. Los crates de Simivo tienen `publish = false` y se instalan desde Git.

### Añadir a `Cargo.toml`

```toml
[dependencies]
# Por defecto: core, orbit, camera, planet + integración embebida de Bevy (feature `bevy`)
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Solo simulación (sin Bevy ni wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Integración completa de renderizado (grafo de render de Bevy + utilidades GPU headless):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Por defecto | Habilita |
| --- | --- | --- |
| `bevy` | Sí | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin` + reexportaciones del runtime embebido de Bevy) |
| `gpu` | No | `simivo::gpu` (lectura `wgpu` headless y `Clock` de tiempos GPU) |
| `render` | No | `bevy` + `gpu` + [adaptador de grafo de render](../../crates/bevy/src/graph.rs) (`RenderHost`) y [utilidades de dispositivo compartido](../../crates/bevy/src/gpu.rs) |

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

> Si tu aplicación también depende directamente de `bevy`, apunta tanto `simivo` como `bevy` a este mismo repositorio (con el mismo `rev`). Consulta la [Guía de Bevy embebido (en inglés)](../../BEVY.md) para configuración de host, integración del plugin y avisos de terceros.

### Inicio rápido

Prueba tres ejemplos sin ventana: transferencia orbital sin Bevy, descenso al terreno con `PlanetRuntime` y sobrevuelo con el plugin.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

Otros ejemplos: [`embedded`](../../examples/embedded.rs) (`cargo run --locked --example embedded`) y [`speed`](../../crates/orbit/examples/speed.rs) (`cargo run --locked --release -p simivo-orbit --example speed`).

Para ejecutar comprobaciones y pruebas del workspace:

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

Las pruebas con GPU (`readback`, `device`, `graph`) y la verificación de Bevy embebido se documentan en [BEVY.md (en inglés)](../../BEVY.md#updating-and-verification).

## Licencia y procedencia

Originado en el proyecto de código abierto [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp) y mantenido como un workspace independiente del motor (solo motor, ejemplos y pruebas; no incluye juegos ni assets).

Doble licencia bajo [MIT](../../LICENSE-MIT) o [Apache-2.0](../../LICENSE-APACHE), a tu elección. El código embebido de Bevy y los componentes de terceros siguen sus [respectivas licencias (en inglés)](../../BEVY.md#licenses-and-attributions).
