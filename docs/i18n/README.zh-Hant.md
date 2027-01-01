<div align="center">

# Simivo Engine

**用 Rust 進行固定時間步長模擬、軌道計算與行星地形串流，可選用 Bevy。**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · **繁體中文** · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[模組架構](../../docs/ARCHITECTURE.md) · [原生 API](../../docs/NATIVE.md) · [行星執行環境](../../docs/ADAPTER.md) · [規模基準](../../docs/SCALE.md) (EN)

---

## 簡介

Simivo 是一個模組化的 Rust 引擎程式庫，提供雙精度（`f64`）軌道力學、相機相對大世界投影與立方球行星地形串流，並附帶可選的 Bevy 整合層。

- **行星尺度精度** — 軌道以 `f64`（SI 單位制）推演，渲染前先減去局部原點再轉成 `f32`，避免大世界抖動。
- **可獨立使用，亦可整合 Bevy** — 核心運算模組無須視窗或 GPU 即可執行，也能直接接入 Bevy ECS 與資產系統。
- **開箱即用** — 儲存庫已直接內建 Bevy 0.20.0-dev 與 `bevy_mikktspace`（位於 `vendor/bevy`），不需 Git 子模組或外部 Bevy Fork；所有範例僅使用數學建構的資料。

| 套件 | 用途 |
| --- | --- |
| [simivo](../../src/lib.rs) | 統一入口套件，依功能旗標匯出下列模組 |
| [simivo-core](../../crates/core/src/lib.rs) | 固定時間步長、依序執行模組、限制追趕步數與手動單步推進 |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | 整數座標範圍查詢與共用終點的批次路徑規劃 |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | 單車道環路的固定時間步長車流模擬 |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | 二體軌道、Lambert 轉移、交會與引力影響範圍求解、機動座標軸 |
| [simivo-camera](../../crates/camera/src/lib.rs) | 相機相對座標、透視投影、視錐裁切與螢幕點選 |
| [simivo-planet](../../crates/planet/src/lib.rs) | 立方球四元樹 LOD、非同步網格串流與 `Relief` 地表取樣 |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS／資產整合（`PlanetLodPlugin`）、渲染圖（`RenderHost`）與共享 GPU 輔助函式 |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | 離屏 `wgpu` 裝置、RGBA8 像素回讀與可暫停 GPU 分階段計時 |

## 安裝

需要 **Rust 1.101.0+**；啟用 `bevy` 或 `render` 功能時亦須安裝 [Bevy 平台相依套件](https://bevy.org/learn/quick-start/getting-started/setup/)。Simivo 各套件皆設為 `publish = false`，透過 Git 引入。

### 加入 `Cargo.toml`

```toml
[dependencies]
# 預設配置：core、orbit、camera、planet + 內建 Bevy 整合（bevy 功能）
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# 僅使用核心運算模組（不編譯 Bevy 或 wgpu）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# 完整渲染整合（Bevy 渲染圖 + 離屏 GPU 工具）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| 功能旗標 | 預設啟用 | 說明 |
| --- | --- | --- |
| `bevy` | 是 | 啟用 `simivo::runtime::PlanetRuntime` + `simivo::bevy`（`PlanetLodPlugin` 與內建 Bevy 執行階段匯出） |
| `gpu` | 否 | 啟用 `simivo::gpu`（離屏 `wgpu` 回讀與 GPU 分階段 `Clock`） |
| `render` | 否 | 同時啟用 `bevy`、`gpu`、[渲染圖配接器](../../crates/bevy/src/graph.rs)（`RenderHost`）與[共享裝置輔助函式](../../crates/bevy/src/gpu.rs) |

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

> 若宿主應用程式同時直接相依 `bevy`，請將 `simivo` 與 `bevy` 指向同一份 Simivo 儲存庫（並使用相同 `rev`）。宿主整合、外掛用法與第三方署名詳見 [內建 Bevy 指南（英文）](../../BEVY.md)。

### 快速開始

以下三個範例都不開啟視窗：先在不依賴 Bevy 的情況下計算軌道轉移，再用 `PlanetRuntime` 觀察地形，最後直接使用外掛模擬行星飛掠。

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

其他範例：[`embedded`](../../examples/embedded.rs)（`cargo run --locked --example embedded`）與 [`speed`](../../crates/orbit/examples/speed.rs)（`cargo run --locked --release -p simivo-orbit --example speed`）。

執行工作區檢查與測試：

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

GPU 實測（`readback`、`device`、`graph`）與內建 Bevy 檢核流程見 [BEVY.md（英文）](../../BEVY.md#updating-and-verification)。

## 授權與來源

源自已開源的 [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp)，現以獨立引擎工作區維護（僅含引擎、範例與測試，不含遊戲及素材）。

程式碼採 [MIT](../../LICENSE-MIT) 或 [Apache-2.0](../../LICENSE-APACHE) 雙重授權發佈，可任選其一。內建 Bevy 與第三方元件遵循其[各自授權（英文）](../../BEVY.md#licenses-and-attributions)。
