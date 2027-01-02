<div align="center">

# Simivo Engine

**Rust 固定步长模拟引擎，从人群疏散到行星轨道。**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · **简体中文** · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[模块架构](../../docs/ARCHITECTURE.md) · [原生 API](../../docs/NATIVE.md) · [行星运行时](../../docs/ADAPTER.md) · [规模基准](../../docs/SCALE.md) · [场景与回放](../../docs/SCENES.md) · [开发进度](../../simivo-progress.md)

Simivo 提供寻路、二维物理、AI、场景管理和单机存档。应用管理世界状态、定义玩法规则。调度器既能根据经过的时间计算步数，也能按指定步数推进。测试、回放和交互窗口可以共用同一套模拟逻辑。

[`simivo-scenes`](../../docs/SCENES.md) 包含四个示例：城市交通、双阵营会战、指令沙盒和疏散救援。四个场景每步模拟 20 毫秒，[Mac Playground](../../crates/playground/README.md) 按屏幕节奏绘制。接入 `simivo` 无需引入场景包或客户端。

## 快速开始

使用 Rust 1.101 或更高版本，任选一条 `cargo run` 命令即可在终端体验人群疏散、刚体推障或轨道转移，无需打开窗口。

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## 引擎模块

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| 包 | 用途 |
| --- | --- |
| [simivo](../../src/lib.rs) | 统一入口包，按功能开关导出下列模块 |
| [simivo-core](../../crates/core/src/lib.rs) | 固定步长、按序执行模块、限制追帧步数和手动单步推进 |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | 整数坐标范围查询与共终点批量寻路 |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | 单车道环路的固定步长车流模拟 |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | 网格寻路、流场与群体避障 |
| [simivo-physics](../../crates/physics/src/lib.rs) | 二维碰撞查询、刚体动力学与快照 |
| [simivo-ai](../../crates/ai/src/lib.rs) | 感知、记忆、状态机与行为树 |
| [simivo-scene](../../crates/scene/src/lib.rs) | 场景切换与跨代句柄隔离 |
| [simivo-save](../../crates/save/src/lib.rs) | 单机存读档、版本迁移与实体重映射 |
| [simivo-media](../../crates/media/src/lib.rs) | 资源加载、动画混合与软件音频混音 |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | 二体轨道、Lambert 转移、相遇与引力影响范围求解、机动坐标轴 |
| [simivo-camera](../../crates/camera/src/lib.rs) | 相机相对坐标、透视投影、视锥裁剪与屏幕拾取 |
| [simivo-planet](../../crates/planet/src/lib.rs) | 立方球四叉树 LOD、异步网格流送与 `Relief` 地表采样 |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS、行星地形、场景快照与媒体加载器 |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | 离屏 `wgpu` 设备、RGBA8 像素读回与可暂停 GPU 分阶段计时 |

## 安装

在 `Cargo.toml` 中通过 Git 引入 Simivo，无需从 crates.io 安装引擎。默认启用 `bevy`，使用[仓库内置的 Bevy](../../BEVY.md)。关闭默认功能后，全部模拟模块仍可用，且不引入 Bevy 或 `wgpu`。以下依赖写法任选一种：

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# 保留模拟模块，不编译 Bevy 或 wgpu：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# 完整渲染接入（Bevy 渲染图 + 离屏 GPU 工具）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| 功能开关 | 默认开启 | 说明 |
| --- | --- | --- |
| `bevy` | 是 | 启用 `simivo::runtime::PlanetRuntime` + `simivo::bevy`（`PlanetLodPlugin`、`SimivoScenePlugin`、`SimivoMediaPlugin` 与内置 Bevy 运行时导出） |
| `gpu` | 否 | 启用 `simivo::gpu`（离屏 `wgpu` 读回与 GPU 分阶段 `Clock`） |
| `render` | 否 | 同时启用 `bevy`、`gpu`、[渲染图适配器](../../crates/bevy/src/graph.rs)（`RenderHost`）与[共享设备接口](../../crates/bevy/src/gpu.rs) |

> 如果宿主应用也直接依赖 `bevy`，请将 `simivo` 和 `bevy` 指向同一份 Simivo 仓库（并使用相同 `rev`）。宿主接入、插件用法与第三方署名详见 [内置 Bevy 指南（英文）](../../BEVY.md)。

下例传入 25 毫秒，调度器执行两个 10 毫秒的逻辑步，剩下的 5 毫秒留到下次更新。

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

## 验证

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

完整测试和发布构建需要可用的 GPU 与 Python 3.11+。先运行 `cargo fetch --locked` 准备依赖，再运行 `python3 tools/round.py final`。

GPU 实测（`readback`、`device`、`graph`）与内置 Bevy 核对流程见 [BEVY.md（英文）](../../BEVY.md#updating-and-verification)。

## 许可与来源

Simivo 源自 [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp)，现独立维护。仓库包含引擎库、示例应用、基准程序与测试。

代码按 [MIT](../../LICENSE-MIT) 或 [Apache-2.0](../../LICENSE-APACHE) 双重许可发布，可任选其一。内置 Bevy 及第三方组件遵循其[各自许可（英文）](../../BEVY.md#licenses-and-attributions)。
