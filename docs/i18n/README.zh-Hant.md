<div align="center">

# Simivo Engine

**用 Rust 進行固定步長模擬，從人群疏散到行星軌道。**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · **繁體中文** · [日本語](README.ja.md) · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[模組架構](../../docs/ARCHITECTURE.md) · [原生 API](../../docs/NATIVE.md) · [行星執行環境](../../docs/ADAPTER.md) · [規模基準](../../docs/SCALE.md) · [場景與重播](../../docs/SCENES.md) · [開發進度](../../simivo-progress.md)

應用程式管理世界狀態與遊戲規則。你可以將經過的時間交給 Simivo，也可以指定推進的步數。同一套邏輯可用於測試、重播與互動視窗，螢幕更新率不會決定模擬步長。

[範例場景（`simivo-scenes`）](../../docs/SCENES.md)將這些模組組合成城市交通、雙方會戰、指令沙盒與疏散救援。四個場景每步模擬 20 毫秒，[Mac Playground](../../crates/playground/README.md) 則按螢幕更新率繪製。使用 `simivo` 不必引入場景套件或用戶端。

## 快速開始

使用 Rust 1.101 以上版本，任選一條 `cargo run` 指令即可在終端機試跑人群疏散、剛體推障或軌道轉移，不會開啟視窗。

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## 引擎模組

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| 套件 | 用途 |
| --- | --- |
| [simivo](../../src/lib.rs) | 統一入口套件，依功能旗標匯出下列模組 |
| [simivo-core](../../crates/core/src/lib.rs) | 固定時間步長、依序執行模組、限制追趕步數與手動單步推進 |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | 整數座標範圍查詢與共用終點的批次路徑規劃 |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | 單車道環路的固定時間步長車流模擬 |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | 網格尋路、流場與群體避障 |
| [simivo-physics](../../crates/physics/src/lib.rs) | 二維碰撞查詢、剛體動力學與快照 |
| [simivo-ai](../../crates/ai/src/lib.rs) | 感知、記憶、狀態機與行為樹 |
| [simivo-scene](../../crates/scene/src/lib.rs) | 場景切換與跨世代控制代碼隔離 |
| [simivo-save](../../crates/save/src/lib.rs) | 單機存讀檔、版本遷移與實體重新對應 |
| [simivo-media](../../crates/media/src/lib.rs) | 資源載入、動畫混合與軟體混音 |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | 二體軌道、Lambert 轉移、交會與引力影響範圍求解、機動座標軸 |
| [simivo-camera](../../crates/camera/src/lib.rs) | 相機相對座標、透視投影、視錐裁切與螢幕點選 |
| [simivo-planet](../../crates/planet/src/lib.rs) | 立方球四元樹 LOD、非同步網格串流與 `Relief` 地表取樣 |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS、行星地形、場景快照與媒體載入器 |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | 離屏 `wgpu` 裝置、RGBA8 像素回讀與可暫停 GPU 分階段計時 |

## 安裝

透過 Git 引入，不從 crates.io 安裝。預設啟用 `bevy`，使用[內建的 Bevy](../../BEVY.md)。關閉預設功能後仍可使用全部模擬模組，且不引入 Bevy 或 `wgpu`。以下依賴寫法請擇一使用：

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# 僅使用核心運算模組（不編譯 Bevy 或 wgpu）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# 完整渲染整合（Bevy 渲染圖 + 離屏 GPU 工具）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| 功能旗標 | 預設啟用 | 說明 |
| --- | --- | --- |
| `bevy` | 是 | 啟用 `simivo::runtime::PlanetRuntime` + `simivo::bevy`（`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` 與內建 Bevy 執行階段匯出） |
| `gpu` | 否 | 啟用 `simivo::gpu`（離屏 `wgpu` 回讀與 GPU 分階段 `Clock`） |
| `render` | 否 | 同時啟用 `bevy`、`gpu`、[渲染圖配接器](../../crates/bevy/src/graph.rs)（`RenderHost`）與[共享裝置輔助函式](../../crates/bevy/src/gpu.rs) |

> 若宿主應用程式同時直接相依 `bevy`，請將 `simivo` 與 `bevy` 指向同一份 Simivo 儲存庫（並使用相同 `rev`）。宿主整合、外掛用法與第三方署名詳見 [內建 Bevy 指南（英文）](../../BEVY.md)。

傳入 25 毫秒時，排程器會執行兩個 10 毫秒的步驟，另外 5 毫秒留待下次更新。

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

## 驗證

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

完整測試與發行版建置需要可用的 GPU 和 Python 3.11 以上版本。先執行 `cargo fetch --locked` 準備依賴，再執行 `python3 tools/round.py final`。

GPU 實測（`readback`、`device`、`graph`）與內建 Bevy 檢核流程見 [BEVY.md（英文）](../../BEVY.md#updating-and-verification)。

## 授權與來源

Simivo 源自 [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp)，現獨立維護。此儲存庫包含引擎函式庫、範例程式、效能基準與測試。

程式碼採 [MIT](../../LICENSE-MIT) 或 [Apache-2.0](../../LICENSE-APACHE) 雙重授權發佈，可任選其一。內建 Bevy 與第三方元件遵循其[各自授權（英文）](../../BEVY.md#licenses-and-attributions)。
