<div align="center">

# Simivo Engine

**用 Rust 做固定步长模拟、轨道计算与行星地形流送，可选接入 Bevy。**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · **简体中文** · [繁體中文](README.zh-Hant.md) · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[模块架构](../../docs/ARCHITECTURE.md) · [原生 API](../../docs/NATIVE.md) · [行星运行时](../../docs/ADAPTER.md) · [规模基准](../../docs/SCALE.md) (EN)

---

## 简介

Simivo 是一个模块化的 Rust 引擎库，提供双精度（`f64`）轨道力学、相机相对大世界投影与立方球行星地形流送，并附带可选的 Bevy 接入层。

- **行星尺度精度** — 轨道在 `f64`（SI 单位制）下传播，渲染前减去局部原点再转为 `f32`，避免大世界抖动。
- **可独立使用，也可接入 Bevy** — 核心计算模块无需窗口或 GPU 即可运行，也能直接接入 Bevy ECS 与资产系统。
- **开箱即用** — 仓库已直接内置 Bevy 0.20.0-dev 与 `bevy_mikktspace`（位于 `vendor/bevy`），无需 Git 子模块或外部 Bevy Fork；所有示例仅使用数学构造的数据。

| 包 | 用途 |
| --- | --- |
| [simivo](../../src/lib.rs) | 统一入口包，按功能开关导出下列模块 |
| [simivo-core](../../crates/core/src/lib.rs) | 固定步长、按序执行模块、限制追帧步数和手动单步推进 |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | 整数坐标范围查询与共终点批量寻路 |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | 单车道环路的固定步长车流模拟 |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | 二体轨道、Lambert 转移、相遇与引力影响范围求解、机动坐标轴 |
| [simivo-camera](../../crates/camera/src/lib.rs) | 相机相对坐标、透视投影、视锥裁剪与屏幕拾取 |
| [simivo-planet](../../crates/planet/src/lib.rs) | 立方球四叉树 LOD、异步网格流送与 `Relief` 地表采样 |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS/资产接入（`PlanetLodPlugin`）、渲染图（`RenderHost`）与共享 GPU 辅助接口 |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | 离屏 `wgpu` 设备、RGBA8 像素读回与可暂停 GPU 分阶段计时 |

## 安装

需要 **Rust 1.101.0+**；启用 `bevy` 或 `render` 功能时还需安装 [Bevy 平台依赖](https://bevy.org/learn/quick-start/getting-started/setup/)。Simivo 各包均设置 `publish = false`，通过 Git 引入。

### 添加到 `Cargo.toml`

```toml
[dependencies]
# 默认配置：core、orbit、camera、planet + 内置 Bevy 接入（bevy 功能）
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# 仅使用核心计算模块（不编译 Bevy 或 wgpu）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# 完整渲染接入（Bevy 渲染图 + 离屏 GPU 工具）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| 功能开关 | 默认开启 | 说明 |
| --- | --- | --- |
| `bevy` | 是 | 启用 `simivo::runtime::PlanetRuntime` + `simivo::bevy`（`PlanetLodPlugin` 与内置 Bevy 运行时导出） |
| `gpu` | 否 | 启用 `simivo::gpu`（离屏 `wgpu` 读回与 GPU 分阶段 `Clock`） |
| `render` | 否 | 同时启用 `bevy`、`gpu`、[渲染图适配器](../../crates/bevy/src/graph.rs)（`RenderHost`）与[共享设备接口](../../crates/bevy/src/gpu.rs) |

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

> 如果宿主应用也直接依赖 `bevy`，请将 `simivo` 和 `bevy` 指向同一份 Simivo 仓库（并使用相同 `rev`）。宿主接入、插件用法与第三方署名详见 [内置 Bevy 指南（英文）](../../BEVY.md)。

### 快速开始

三个示例都不打开窗口：先在不依赖 Bevy 的情况下计算轨道转移，再用 `PlanetRuntime` 观察地形，最后直接用插件模拟行星飞掠。

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

其他示例：[`embedded`](../../examples/embedded.rs)（`cargo run --locked --example embedded`）与 [`speed`](../../crates/orbit/examples/speed.rs)（`cargo run --locked --release -p simivo-orbit --example speed`）。

运行工作区检查与测试：

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

GPU 实测（`readback`、`device`、`graph`）与内置 Bevy 核对流程见 [BEVY.md（英文）](../../BEVY.md#updating-and-verification)。

## 许可与来源

源自已开源的 [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp)，现作为独立引擎工作区维护（仅包含引擎、示例与测试，不包含游戏及资源）。

代码按 [MIT](../../LICENSE-MIT) 或 [Apache-2.0](../../LICENSE-APACHE) 双重许可发布，可任选其一。内置 Bevy 及第三方组件遵循其[各自许可（英文）](../../BEVY.md#licenses-and-attributions)。
