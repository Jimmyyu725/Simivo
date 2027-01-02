<div align="center">

# Simivo Engine

**Motor de simulación en Rust con pasos de tiempo fijos, desde evacuaciones hasta órbitas planetarias.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · **Español** · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[Arquitectura](../../docs/ARCHITECTURE.md) · [API nativa](../../docs/NATIVE.md) · [Simulación planetaria](../../docs/ADAPTER.md) · [Pruebas de escala](../../docs/SCALE.md) · [Escenas y repeticiones](../../docs/SCENES.md) · [Progreso (chino)](../../simivo-progress.md)

Tu aplicación controla el estado del mundo y las reglas. Indica a Simivo el tiempo transcurrido o un número exacto de pasos. La misma lógica sirve para pruebas, repeticiones y sesiones interactivas, independientemente de la frecuencia de refresco.

Las [escenas de ejemplo (`simivo-scenes`)](../../docs/SCENES.md) simulan tráfico urbano, batallas, un entorno de órdenes y evacuaciones en pasos de 20 ms. [Playground para Mac](../../crates/playground/README.md) las dibuja al ritmo de la pantalla. Ninguno de los dos paquetes es obligatorio para usar `simivo`.

## Inicio rápido

Con Rust 1.101 o posterior, prueba estos ejemplos sin abrir una ventana: evacuar una multitud, empujar obstáculos con cuerpos rígidos o calcular una transferencia orbital.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## Módulos del motor

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| Crate | Propósito |
| --- | --- |
| [simivo](../../src/lib.rs) | Crate de entrada unificado que reexporta los módulos mediante flags de features |
| [simivo-core](../../crates/core/src/lib.rs) | Pasos fijos, ejecución ordenada de módulos, recuperación limitada de pasos y avance manual |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Consultas por radio en coordenadas enteras y rutas a un destino común |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Tráfico a paso fijo en circuitos de un carril |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | Rutas en cuadrícula, campos de flujo y evasión de obstáculos en grupo |
| [simivo-physics](../../crates/physics/src/lib.rs) | Consultas de colisión 2D, cuerpos rígidos e instantáneas |
| [simivo-ai](../../crates/ai/src/lib.rs) | Percepción, memoria, máquinas de estados y árboles de comportamiento |
| [simivo-scene](../../crates/scene/src/lib.rs) | Transiciones de escena e identificadores por generación |
| [simivo-save](../../crates/save/src/lib.rs) | Partidas individuales: guardado, carga, migración y reasignación de entidades |
| [simivo-media](../../crates/media/src/lib.rs) | Carga de recursos, mezcla de animaciones y mezcla de audio por software |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Órbitas de dos cuerpos, transferencias de Lambert, encuentros y entrada en SOI, ejes de impulso |
| [simivo-camera](../../crates/camera/src/lib.rs) | Coordenadas relativas a la cámara, proyección, recorte de frustum y picking |
| [simivo-planet](../../crates/planet/src/lib.rs) | LOD en quadtree de esfera cúbica, streaming asíncrono de mallas y muestreo de superficie `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS, terreno planetario, instantáneas de escena y cargadores multimedia |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Dispositivo `wgpu` headless, lectura de píxeles RGBA8 y medición pausable de pases GPU |

## Instalación

Usa Git en lugar de crates.io. La función `bevy`, activa por defecto, usa [Bevy incluido en el repositorio](../../BEVY.md). Sin las funciones predeterminadas conservas todos los módulos de simulación sin Bevy ni `wgpu`. Elige una sola línea de dependencia:

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Solo simulación (sin Bevy ni wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Integración completa de renderizado (grafo de render de Bevy + utilidades GPU headless):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Feature | Por defecto | Habilita |
| --- | --- | --- |
| `bevy` | Sí | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` + reexportaciones del runtime embebido de Bevy) |
| `gpu` | No | `simivo::gpu` (lectura `wgpu` headless y `Clock` de tiempos GPU) |
| `render` | No | `bevy` + `gpu` + [adaptador de grafo de render](../../crates/bevy/src/graph.rs) (`RenderHost`) y [utilidades de dispositivo compartido](../../crates/bevy/src/gpu.rs) |

> Si tu aplicación también depende directamente de `bevy`, apunta tanto `simivo` como `bevy` a este mismo repositorio (con el mismo `rev`). Consulta la [Guía de Bevy embebido (en inglés)](../../BEVY.md) para configuración de host, integración del plugin y avisos de terceros.

Al recibir 25 ms, el planificador ejecuta dos pasos de 10 ms y reserva 5 ms para la próxima actualización.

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

## Verificación

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

Para ejecutar todas las pruebas y compilar en modo release, usa un equipo con GPU y Python 3.11 o posterior. Ejecuta `cargo fetch --locked` y luego `python3 tools/round.py final`.

Las pruebas con GPU (`readback`, `device`, `graph`) y la verificación de Bevy embebido se documentan en [BEVY.md (en inglés)](../../BEVY.md#updating-and-verification).

## Licencia y procedencia

Simivo nació de [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp). Este espacio de trabajo independiente incluye bibliotecas, aplicaciones de ejemplo, pruebas de rendimiento y pruebas funcionales.

Doble licencia bajo [MIT](../../LICENSE-MIT) o [Apache-2.0](../../LICENSE-APACHE), a tu elección. El código embebido de Bevy y los componentes de terceros siguen sus [respectivas licencias (en inglés)](../../BEVY.md#licenses-and-attributions).
