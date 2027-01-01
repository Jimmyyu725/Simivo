<div align="center">

# Simivo Engine

**Rust による固定ステップシミュレーション、軌道計算、惑星地形のストリーミング。Bevy との連携は任意です。**

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](../../LICENSE-MIT)
[![Rust: 1.101+](https://img.shields.io/badge/rust-1.101%2B-orange.svg)](../../Cargo.toml)
[![Bevy: Embedded 0.20-dev](https://img.shields.io/badge/bevy-embedded%200.20--dev-232326.svg)](../../BEVY.md)

[English](../../README.md) · [简体中文](README.zh-Hans.md) · [繁體中文](README.zh-Hant.md) · **日本語** · [한국어](README.ko.md) · [Español](README.es.md) · [Français](README.fr.md) · [Deutsch](README.de.md) · [Português (Brasil)](README.pt-BR.md) · [Русский](README.ru.md) · [Italiano](README.it.md) · [العربية](README.ar.md)

</div>

[アーキテクチャ](../../docs/ARCHITECTURE.md) · [ネイティブ API](../../docs/NATIVE.md) · [惑星ランタイム](../../docs/ADAPTER.md) · [規模別ベンチマーク](../../docs/SCALE.md) (EN)

---

## 概要

Simivo は、倍精度（`f64`）の軌道力学、カメラ相対の大規模ワールド投影、キューブスフィア惑星地形ストリーミングを提供するモジュール式 Rust ライブラリであり、オプションの Bevy 統合レイヤーを備えています。

- **惑星スケールの精度** — 軌道は `f64`（SI 単位系）で伝播し、レンダリング直前にローカル原点基準へ変換して `f32` 化することでジッターを防ぎます。
- **単体利用も Bevy 統合も可能** — コア計算クレートはウィンドウや GPU なしで動作し、Bevy ECS・アセットにも直接統合できます。
- **自己完結リポジトリ** — Bevy 0.20.0-dev と `bevy_mikktspace` を `vendor/bevy` に組み込み済み（Git サブモジュールや外部フォーク不要）。サンプルは数式ベースのデータのみを使用します。

| クレート | 用途 |
| --- | --- |
| [simivo](../../src/lib.rs) | フィーチャーフラグ経由で各モジュールを再エクスポートする統合エントリー |
| [simivo-core](../../crates/core/src/lib.rs) | 固定ステップ、登録順のモジュール実行、追いつき処理の上限、手動ステップ |
| [simivo-spatial](../../crates/spatial/src/lib.rs) | 整数座標の半径検索と共通目的地への経路探索 |
| [simivo-traffic](../../crates/traffic/src/lib.rs) | 単車線の環状道路における固定ステップ交通シミュレーション |
| [simivo-orbit](../../crates/orbit/src/lib.rs) | 二体軌道、Lambert 遷移、最接近・重力圏進入ソルバー、噴射座標軸 |
| [simivo-camera](../../crates/camera/src/lib.rs) | カメラ相対座標、透視投影、視錐台クリッピング、ピッキング |
| [simivo-planet](../../crates/planet/src/lib.rs) | キューブスフィア四分木 LOD、非同期メッシュストリーミング、`Relief` 地表サンプリング |
| [simivo-bevy](../../crates/bevy/src/lib.rs) | Bevy ECS／アセット統合（`PlanetLodPlugin`）、レンダーグラフ（`RenderHost`）、共有 GPU ヘルパー |
| [simivo-gpu](../../crates/gpu/src/lib.rs) | ヘッドレス `wgpu` デバイス、RGBA8 ピクセルリードバック、一時停止可能な GPU パス計測 |

## インストール

**Rust 1.101.0 以上**が必要です。`bevy` または `render` フィーチャーを使う場合は [Bevy のプラットフォーム依存関係](https://bevy.org/learn/quick-start/getting-started/setup/)も導入してください。Simivo の各クレートは `publish = false` のため Git 経由で導入します。

### `Cargo.toml` に追加

```toml
[dependencies]
# デフォルト：core、orbit、camera、planet + 組み込み Bevy 統合（bevy フィーチャー）
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }

# シミュレーションのみ（Bevy・wgpu なし）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }

# フルレンダリング統合（Bevy レンダーグラフ + ヘッドレス GPU ヘルパー）：
# simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", features = ["render"] }
```

| フィーチャー | デフォルト | 有効になる機能 |
| --- | --- | --- |
| `bevy` | 有効 | `simivo::runtime::PlanetRuntime` + `simivo::bevy`（`PlanetLodPlugin` と組み込み Bevy ランタイムの再エクスポート） |
| `gpu` | 無効 | `simivo::gpu`（ヘッドレス `wgpu` リードバックおよび GPU パス `Clock`） |
| `render` | 無効 | `bevy` + `gpu` + [レンダーグラフアダプタ](../../crates/bevy/src/graph.rs)（`RenderHost`）および[共有デバイスヘルパー](../../crates/bevy/src/gpu.rs) |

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

> アプリ側でも `bevy` に直接依存する場合は、`simivo` と `bevy` の両方を同じ Simivo リポジトリ（同一 `rev`）に向けてください。ホスト設定、プラグイン統合、サードパーティ表記の詳細は [組み込み Bevy ガイド（英語）](../../BEVY.md) を参照してください。

### クイックスタート

ウィンドウを開かずに、Bevy なしの軌道遷移、`PlanetRuntime` を使った地表への降下、プラグインを直接使った惑星フライバイを順に試せます。

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked --no-default-features --example native
cargo run --locked -p simivo-bevy --example headless
cargo run --locked -p simivo-bevy --example flyby
```

その他のサンプル：[`embedded`](../../examples/embedded.rs)（`cargo run --locked --example embedded`）、[`speed`](../../crates/orbit/examples/speed.rs)（`cargo run --locked --release -p simivo-orbit --example speed`）。

ワークスペースのチェックとテストを実行：

```sh
python3 tools/check_docs.py
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

GPU 実機テスト（`readback`、`device`、`graph`）と組み込み Bevy の検証手順は [BEVY.md（英語）](../../BEVY.md#updating-and-verification) をご覧ください。

## ライセンスと来歴

オープンソースの [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp) に由来し、現在は独立したエンジンワークスペースとして保守されています（エンジン・サンプル・テストのみを含み、ゲームやゲームアセットは含まれません）。

[MIT](../../LICENSE-MIT) または [Apache-2.0](../../LICENSE-APACHE) のデュアルライセンスで提供されます。組み込み Bevy およびサードパーティコンポーネントは[それぞれのライセンス（英語）](../../BEVY.md#licenses-and-attributions)に従います。
