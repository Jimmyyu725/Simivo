<div align="center">

# Simivo Engine

**Моделирование с фиксированным шагом, орбитальная механика и рельеф планет на Rust. Bevy подключается по желанию.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · **Русский** · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[Архитектура](../../docs/ARCHITECTURE.md) · [Нативный API](../../docs/NATIVE.md) · [Моделирование планеты](../../docs/ADAPTER.md) · [Тесты масштабирования](../../docs/SCALE.md) (EN)

---

## Обзор

Simivo — модульная библиотека на Rust для орбитальной механики в двойной точности (`f64`), проекции относительно камеры для миров больших масштабов и потоковой подгрузки планетарного ландшафта на кубической сфере с опциональным слоем интеграции Bevy.

- **Точность планетарного масштаба** — расчёт орбит ведётся в `f64` (в единицах СИ), а перед передачей в рендеринг координаты пересчитываются относительно локального начала и переводятся в `f32` без дрожания.
- **Автономно или вместе с Bevy** — базовые вычислительные крейты работают без окна и GPU, либо напрямую подключаются к ECS и ассетам Bevy.
- **Самодостаточный репозиторий** — исходники Bevy 0.20.0-dev и `bevy_mikktspace` встроены в `vendor/bevy` (без Git-подмодулей и внешних форков). Все примеры используют только процедурную математику.

| Крейт | Назначение |
| --- | --- |
| [simivo](../../src/lib.rs) | Единая точка входа, реэкспортирующая модули через флаги возможностей |
| [simivo-core](../../crates/core/src/lib.rs) | Фиксированный шаг, запуск модулей по порядку, ограничение догоняющих шагов и ручное управление |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Поиск в радиусе по целым координатам и маршруты к общей цели |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Моделирование движения с фиксированным шагом на однополосных кольцевых дорогах |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Задача двух тел, перелёты Ламберта, расчёт сближений и входа в сферу влияния, оси манёвра |
| [simivo-camera](../../crates/camera/src/lib.rs) | Координаты относительно камеры, проекция, отсечение по пирамиде видимости и выбор объектов |
| [simivo-planet](../../crates/planet/src/lib.rs) | Квадродерево LOD на кубической сфере, асинхронный стриминг мешей и выборка поверхности `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Интеграция с Bevy ECS/ассетами (`PlanetLodPlugin`), граф рендера (`RenderHost`) и утилиты общего GPU |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Headless-устройство `wgpu`, чтение пикселей RGBA8 и приостанавливаемые таймеры проходов GPU |

## Установка

Требуется **Rust 1.101.0+** и [платформенные зависимости Bevy](https://bevy.org/learn/quick-start/getting-started/setup/) при включении `bevy` или `render`. Для всех крейтов Simivo задано `publish = false`, установка выполняется через Git.

### Добавление в `Cargo.toml`

```toml
[dependencies]
# По умолчанию: core, orbit, camera, planet + встроенная интеграция Bevy (флаг `bevy`)
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Только симуляция (без Bevy и wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Полная интеграция рендеринга (граф рендера Bevy + headless-утилиты GPU):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Флаг | По умолчанию | Включает |
| --- | --- | --- |
| `bevy` | Да | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin` и реэкспорт встроенного рантайма Bevy) |
| `gpu` | Нет | `simivo::gpu` (headless-чтение `wgpu` и таймер `Clock` для проходов GPU) |
| `render` | Нет | `bevy` + `gpu` + [адаптер графа рендера](../../crates/bevy/src/graph.rs) (`RenderHost`) и [утилиты общего устройства](../../crates/bevy/src/gpu.rs) |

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

> Если ваше приложение также напрямую зависит от `bevy`, укажите этот же репозиторий (и одинаковый `rev`) для обоих пакетов. Подробности настройки хоста, интеграции плагина и сторонних уведомлений приведены в [руководстве по встроенному Bevy (на английском)](../../BEVY.md).

### Быстрый старт

Три примера без окна: орбитальный перелёт без Bevy, спуск к поверхности с `PlanetRuntime` и пролёт мимо планеты с использованием плагина напрямую.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

Другие примеры: [`embedded`](../../examples/embedded.rs) (`cargo run --locked --example embedded`) и [`speed`](../../crates/orbit/examples/speed.rs) (`cargo run --locked --release -p simivo-orbit --example speed`).

Запуск проверок и тестов рабочего пространства:

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

Тесты с реальным GPU (`readback`, `device`, `graph`) и проверка встроенного Bevy описаны в [BEVY.md (на английском)](../../BEVY.md#updating-and-verification).

## Лицензия и происхождение

Проект вырос из открытого [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp) и поддерживается как самостоятельный workspace движка (только движок, примеры и тесты — без игры и игровых ассетов).

Двойная лицензия на ваш выбор: [MIT](../../LICENSE-MIT) или [Apache-2.0](../../LICENSE-APACHE). Встроенный Bevy и сторонние компоненты распространяются по их [собственным лицензиям (на английском)](../../BEVY.md#licenses-and-attributions).
