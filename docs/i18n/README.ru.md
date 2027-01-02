<div align="center">

# Simivo Engine

**Движок на Rust с фиксированным шагом моделирования — от эвакуации людей до планетарных орбит.**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · **Русский** · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[Архитектура](../../docs/ARCHITECTURE.md) · [Нативный API](../../docs/NATIVE.md) · [Моделирование планеты](../../docs/ADAPTER.md) · [Тесты масштабирования](../../docs/SCALE.md) · [Сцены и повторы](../../docs/SCENES.md) · [Статус проекта (на китайском)](../../simivo-progress.md)

Приложение управляет миром и его правилами. Передайте Simivo прошедшее время или точное число шагов. Одна и та же логика работает в тестах, при воспроизведении записей и в интерактивном окне независимо от частоты обновления экрана.

[Примеры сцен (`simivo-scenes`)](../../docs/SCENES.md) моделируют городской транспорт, бой, песочницу для команд и эвакуацию с шагом 20 мс. [Playground для Mac](../../crates/playground/README.md) отрисовывает их в ритме экрана. Для `simivo` оба пакета необязательны.

## Быстрый старт

С Rust 1.101 или новее можно без окна смоделировать эвакуацию толпы, сдвинуть препятствия с помощью твёрдых тел или рассчитать межорбитальный перелёт.

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## Модули движка

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| Крейт | Назначение |
| --- | --- |
| [simivo](../../src/lib.rs) | Единая точка входа, реэкспортирующая модули через флаги возможностей |
| [simivo-core](../../crates/core/src/lib.rs) | Фиксированный шаг, запуск модулей по порядку, ограничение догоняющих шагов и ручное управление |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | Поиск в радиусе по целым координатам и маршруты к общей цели |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | Моделирование движения с фиксированным шагом на однополосных кольцевых дорогах |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | Поиск пути на сетке, поля потоков и обход препятствий в группе |
| [simivo-physics](../../crates/physics/src/lib.rs) | Проверка столкновений в 2D, динамика твёрдых тел и снимки состояния |
| [simivo-ai](../../crates/ai/src/lib.rs) | Восприятие, память, конечные автоматы и деревья поведения |
| [simivo-scene](../../crates/scene/src/lib.rs) | Смена сцен и привязка дескрипторов к поколениям |
| [simivo-save](../../crates/save/src/lib.rs) | Сохранение и загрузка одиночной игры, миграции и переназначение идентификаторов сущностей |
| [simivo-media](../../crates/media/src/lib.rs) | Загрузка ресурсов, смешивание анимаций и программное микширование звука |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | Задача двух тел, перелёты Ламберта, расчёт сближений и входа в сферу влияния, оси манёвра |
| [simivo-camera](../../crates/camera/src/lib.rs) | Координаты относительно камеры, проекция, отсечение по пирамиде видимости и выбор объектов |
| [simivo-planet](../../crates/planet/src/lib.rs) | Квадродерево LOD на кубической сфере, асинхронный стриминг мешей и выборка поверхности `Relief` |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS, рельеф планет, снимки сцен и загрузчики медиаресурсов |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | Headless-устройство `wgpu`, чтение пикселей RGBA8 и приостанавливаемые таймеры проходов GPU |

## Установка

Подключите Simivo через Git, а не через crates.io. Включённая по умолчанию функция `bevy` использует [встроенную копию Bevy](../../BEVY.md). Отключив стандартные функции, вы сохраните все модули моделирования без Bevy и `wgpu`. Выберите одну строку зависимости:

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# Только симуляция (без Bevy и wgpu):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# Полная интеграция рендеринга (граф рендера Bevy + headless-утилиты GPU):
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| Флаг | По умолчанию | Включает |
| --- | --- | --- |
| `bevy` | Да | `simivo::runtime::PlanetRuntime` + `simivo::bevy` (`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` и реэкспорт встроенного рантайма Bevy) |
| `gpu` | Нет | `simivo::gpu` (headless-чтение `wgpu` и таймер `Clock` для проходов GPU) |
| `render` | Нет | `bevy` + `gpu` + [адаптер графа рендера](../../crates/bevy/src/graph.rs) (`RenderHost`) и [утилиты общего устройства](../../crates/bevy/src/gpu.rs) |

> Если ваше приложение также напрямую зависит от `bevy`, укажите этот же репозиторий (и одинаковый `rev`) для обоих пакетов. Подробности настройки хоста, интеграции плагина и сторонних уведомлений приведены в [руководстве по встроенному Bevy (на английском)](../../BEVY.md).

За 25 мс планировщик выполнит два шага по 10 мс и перенесёт оставшиеся 5 мс на следующее обновление.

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

## Проверка

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

Для полного набора тестов и сборки в режиме release нужны GPU и Python 3.11 или новее. Выполните `cargo fetch --locked`, затем `python3 tools/round.py final`.

Тесты с реальным GPU (`readback`, `device`, `graph`) и проверка встроенного Bevy описаны в [BEVY.md (на английском)](../../BEVY.md#updating-and-verification).

## Лицензия и происхождение

Simivo вырос из [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp). В независимое рабочее пространство входят библиотеки, примеры приложений, тесты производительности и функциональные тесты.

Двойная лицензия на ваш выбор: [MIT](../../LICENSE-MIT) или [Apache-2.0](../../LICENSE-APACHE). Встроенный Bevy и сторонние компоненты распространяются по их [собственным лицензиям (на английском)](../../BEVY.md#licenses-and-attributions).
