# Simivo Engine

**Rust 轨道力学、大世界相机与行星地形库，提供 Bevy 接入层。**

Simivo 提供可独立使用的计算模块，也可以作为 Bevy 插件接入已有应用。轨道计算使用双精度坐标；进入渲染层时，先减去局部原点，再转成单精度。示例只使用数学构造的轨道与地表，不需要游戏、外部素材或私有仓库。

## 跑一次行星飞掠

Bevy 引擎源码已经随仓库提供，不需要额外克隆 Bevy 或初始化子模块。准备 Rust 1.101.0 或更新版本，以及 [Bevy 的平台依赖](https://bevy.org/learn/quick-start/getting-started/setup/)。首次构建需要联网下载依赖。

```sh
git clone https://github.com/Jimmyyu725/Simivo.git
cd Simivo
cargo run --locked -p simivo-bevy --example flyby
```

[示例](crates/bevy/examples/flyby.rs)不开窗口，沿同一条椭圆轨道采样五次。相机到星球中心的距离从 16 倍半径缩短到 1.1 倍，再返回远点。每行输出距离、可见网格数、最高细分级别和缓存量。近地时应看到更高的细分级别；异步加载可能使缓存量略有不同。

## 选择模块

| 包 | 用途 |
| --- | --- |
| [simivo](src/lib.rs) | 统一入口，按功能开关引入下面的模块 |
| [simivo-orbit](crates/orbit/src/lib.rs) | 二体轨道传播、Lambert 转移、相遇与进入范围求解 |
| [simivo-camera](crates/camera/src/lib.rs) | 相机相对坐标、投影、裁剪与拾取 |
| [simivo-planet](crates/planet/src/lib.rs) | 立方球四叉树、网格流送、地表采样和山影调度 |
| [simivo-bevy](crates/bevy/src/lib.rs) | 将相机、地形网格与可见实体接入 Bevy ECS 和资产系统 |
| [simivo-gpu](crates/gpu/src/lib.rs) | wgpu 离屏设备、像素读回和可暂停的 GPU 分阶段计时 |

在应用的 `Cargo.toml` 中选择一个入口。例如，使用轨道、相机和地形计算，不编译 Bevy 或 wgpu：

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false }
```

```rust
use simivo::orbit::eccentric_anomaly;

let mean = 1.25;
assert!((eccentric_anomaly(mean, 0.0) - mean).abs() < 1e-12);
```

默认功能 `bevy` 提供 `simivo::bevy`。启用 `gpu` 可使用 `simivo::gpu`；启用 `render` 会同时启用这两项，并提供 [Bevy 渲染图适配器](crates/bevy/src/graph.rs)和[设备共享接口](crates/bevy/src/gpu.rs)。

## 接入 Bevy

Simivo 0.1 内置 Bevy 0.20.0-dev 和网格切线模块，图形接口使用 wgpu 31。默认只构建启用的组件。要试用 ECS 驱动的四分之一周期轨道更新，可以运行 `cargo run --locked --example embedded`；[该示例](examples/embedded.rs)只从 `simivo` 导入类型。

**迁移旧项目**：如果宿主另外依赖 Bevy，请将其来源也切换到同一份 Simivo 仓库，不再指向旧 Bevy Fork。具体配置、上游版本和许可见 [内置 Bevy 说明](BEVY.md)。

1. 在任务池、资产和网格插件之后添加 `PlanetLodPlugin`，传入 `Globe`、实现 `Relief` 的地表和工作线程池。见[最小配置](crates/bevy/examples/support/mod.rs)。
2. 在 `PlanetStreaming` 前更新 `PlanetView`。位置以米计，星球北极指向 +Z，Bevy 相机朝局部 −Z。用 `PlanetView::from_view` 传入相机、局部原点和预测位移。
3. 在该系统之后为 `PlanetTile` 实体添加自己的材质。零尺寸视口暂停更新，移除 `PlanetView` 会回收可见实体。目前插件面向一颗星球、一个视点。
4. 已有 GPU 设备的宿主可以用 `RenderHost` 组织准备、绘制、合成和提交回调。宿主保留窗口与最终呈现的控制权。像素读回会阻塞，应限于离线采集。

## 验证

```sh
cargo fmt --all --check
cargo clippy --locked --workspace --all-targets --all-features --no-deps -- -D warnings
cargo test --locked --workspace --all-targets --all-features
cargo test --locked --workspace --all-features --doc
```

[轨道参考数据](crates/orbit/tests/truth.txt)由[独立的高精度求解器](crates/orbit/tests/truth.py)生成。下列额外测试需要真实可用的图形适配器：

```sh
cargo test --locked -p simivo-gpu --test readback -- --ignored --nocapture
cargo test --locked -p simivo-bevy --features render --test device --test graph -- --ignored --nocapture
```

## 来源和许可

Simivo 源自已开源的 [Farlamp Engine](https://github.com/Jimmyyu725/bevy/tree/32fe022b3ab28bb0a70c87ae51c6d1cd21e7d001/farlamp)，现为独立 Rust 工作区。只发布引擎、示例和测试，不包含游戏及其资源。

引擎代码按 [MIT](LICENSE-MIT) 或 [Apache-2.0](LICENSE-APACHE) 双重许可发布，使用者可任选其一。[内置引擎和第三方组件](BEVY.md#许可和署名)遵循各自的许可。Simivo 自有包均设置 `publish = false`，当前通过 Git 分发。
