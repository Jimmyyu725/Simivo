<div align="center">

# Simivo Engine

**群衆の避難から惑星の軌道まで、固定時間ステップでシミュレーションする Rust エンジン。**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · **日本語** · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[アーキテクチャ](../../docs/ARCHITECTURE.md) · [ネイティブ API](../../docs/NATIVE.md) · [惑星ランタイム](../../docs/ADAPTER.md) · [規模別ベンチマーク](../../docs/SCALE.md) · [シーンとリプレイ](../../docs/SCENES.md) · [開発状況（中国語）](../../simivo-progress.md)

ワールドの状態とルールはアプリ側で管理します。Simivo には経過時間またはステップ数を渡します。画面の更新頻度に左右されず、テスト、リプレイ、対話型アプリで同じロジックを使えます。

[サンプルシーン (`simivo-scenes`)](../../docs/SCENES.md)は、都市交通、戦闘、指令サンドボックス、避難救助を 20 ミリ秒刻みで進めます。[Mac Playground](../../crates/playground/README.md) は画面の更新に合わせて描画します。どちらも `simivo` の必須依存ではありません。

## クイックスタート

Rust 1.101 以降で、群衆の避難、剛体による障害物の移動、軌道遷移をウィンドウなしで試せます。

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-navigation --example evacuation
cargo run --locked -p simivo-physics --example rescue_push
cargo run --locked --no-default-features --example native
```

[`stealth_patrol`](../../crates/ai/examples/stealth_patrol.rs) · [`evacuation_feedback`](../../crates/media/examples/evacuation_feedback.rs) · [`headless`](../../crates/bevy/examples/headless.rs) · [`flyby`](../../crates/bevy/examples/flyby.rs)

## エンジンのモジュール

[`navigation`](../../docs/NAVIGATION_API.md) · [`physics`](../../crates/physics/README.md) · [`ai`](../../crates/ai/README.md) · [`scene + save`](../../docs/SCENE_SAVE_API.md) · [`media`](../../crates/media/README.md)

| クレート | 用途 |
| --- | --- |
| [simivo](../../src/lib.rs) | フィーチャーフラグ経由で各モジュールを再エクスポートする統合エントリー |
| [simivo-core](../../crates/core/src/lib.rs) | 固定ステップ、登録順のモジュール実行、追いつき処理の上限、手動ステップ |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | 整数座標の半径検索と共通目的地への経路探索 |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | 単車線の環状道路における固定ステップ交通シミュレーション |
| [simivo-navigation](../../crates/navigation/src/lib.rs) | グリッド経路探索、フローフィールド、群衆の衝突回避 |
| [simivo-physics](../../crates/physics/src/lib.rs) | 2D 衝突判定、剛体力学、スナップショット |
| [simivo-ai](../../crates/ai/src/lib.rs) | 知覚、記憶、状態機械、振る舞いツリー |
| [simivo-scene](../../crates/scene/src/lib.rs) | シーン遷移と世代別のハンドル管理 |
| [simivo-save](../../crates/save/src/lib.rs) | シングルプレイのセーブとロード、バージョン移行、エンティティの再マッピング |
| [simivo-media](../../crates/media/src/lib.rs) | アセット読み込み、アニメーション合成、ソフトウェアミキシング |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | 二体軌道、Lambert 遷移、最接近・重力圏進入ソルバー、噴射座標軸 |
| [simivo-camera](../../crates/camera/src/lib.rs) | カメラ相対座標、透視投影、視錐台クリッピング、ピッキング |
| [simivo-planet](../../crates/planet/src/lib.rs) | キューブスフィア四分木 LOD、非同期メッシュストリーミング、`Relief` 地表サンプリング |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS、惑星地形、シーンのスナップショット、メディアローダー |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | ヘッドレス `wgpu` デバイス、RGBA8 ピクセルリードバック、一時停止可能な GPU パス計測 |

## インストール

crates.io ではなく Git から導入します。既定の `bevy` は[同梱の Bevy](../../BEVY.md) を使います。既定機能を無効にしても、Bevy や `wgpu` なしですべてのシミュレーションモジュールを使えます。次の依存関係から 1 行を選んでください。

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# シミュレーションのみ（Bevy・wgpu なし）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# フルレンダリング統合（Bevy レンダーグラフ + ヘッドレス GPU ヘルパー）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| フィーチャー | デフォルト | 有効になる機能 |
| --- | --- | --- |
| `bevy` | 有効 | `simivo::runtime::PlanetRuntime` + `simivo::bevy`（`PlanetLodPlugin`, `SimivoScenePlugin`, `SimivoMediaPlugin` と組み込み Bevy ランタイムの再エクスポート） |
| `gpu` | 無効 | `simivo::gpu`（ヘッドレス `wgpu` リードバックおよび GPU パス `Clock`） |
| `render` | 無効 | `bevy` + `gpu` + [レンダーグラフアダプタ](../../crates/bevy/src/graph.rs)（`RenderHost`）および[共有デバイスヘルパー](../../crates/bevy/src/gpu.rs) |

> アプリ側でも `bevy` に直接依存する場合は、`simivo` と `bevy` の両方を同じ Simivo リポジトリ（同一 `rev`）に向けてください。ホスト設定、プラグイン統合、サードパーティ表記の詳細は [組み込み Bevy ガイド（英語）](../../BEVY.md) を参照してください。

25 ミリ秒を渡すと、10 ミリ秒のステップが 2 回実行され、残り 5 ミリ秒は次回に繰り越されます。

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

## 検証

```sh
python3 tools/check_docs.py
python3 tools/round.py check simivo --no-default-features
```

全テストとリリースビルドには GPU と Python 3.11 以降が必要です。`cargo fetch --locked` の後に `python3 tools/round.py final` を実行してください。

GPU 実機テスト（`readback`、`device`、`graph`）と組み込み Bevy の検証手順は [BEVY.md（英語）](../../BEVY.md#updating-and-verification) をご覧ください。

## ライセンスと来歴

Simivo は [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp) から独立しました。このワークスペースにはライブラリ、サンプルアプリ、ベンチマーク、テストが含まれます。

[MIT](../../LICENSE-MIT) または [Apache-2.0](../../LICENSE-APACHE) のデュアルライセンスで提供されます。組み込み Bevy およびサードパーティコンポーネントは[それぞれのライセンス（英語）](../../BEVY.md#licenses-and-attributions)に従います。
