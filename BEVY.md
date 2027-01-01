# Simivo 内置的 Bevy

## 来源与范围

Simivo 直接从 [vendor/bevy](vendor/bevy) 编译，不使用 Git 子模块、构建时下载脚本或机器上的 Bevy 路径。上游模块沿用原包名，避免破坏过程宏的依赖解析。Simivo 与 Bevy 是两个 Cargo 工作区，运行时共享同一份 ECS 类型。

| 项目 | 来源 |
| --- | --- |
| 官方基线 | [bevyengine/bevy · dcba428](https://github.com/bevyengine/bevy/tree/dcba42879860faf8513a4b53c1cc2b8b04567c04) |
| 导入快照 | [Jimmyyu725/bevy · cc5d64a](https://github.com/Jimmyyu725/bevy/tree/cc5d64a2ce2523dcaceb3f7eccd975fe716bc254)，与此前 Simivo 锁定版本相同 |
| 相对官方基线的差异 | [相机精度、截图行对齐、GPU 计时与级联阴影缓存](https://github.com/bevyengine/bevy/compare/dcba42879860faf8513a4b53c1cc2b8b04567c04...Jimmyyu725:cc5d64a2ce2523dcaceb3f7eccd975fe716bc254) |
| 可选网格切线算法 | [bevy_mikktspace 1.0.0](https://crates.io/crates/bevy_mikktspace/1.0.0)，归档 SHA-256 为 `bff34eb29ff4b8a8688bc7299f14fb6b597461ca80fec03ed7d22939ab33e48f` |

内置 Bevy 0.20.0-dev 的入口、67 个直属组件目录、嵌套宏包、着色器、运行时查找表和字体。这里只描述可用源码，实际编译范围由功能开关决定。没有复制上游仓库历史、CI、根示例、演示素材库、基准工程或任何游戏项目。

## 相对导入快照的调整

- 保留 `src/`、`crates/`、`constants/`、`docs/cargo_features.md`、README、许可和格式配置。排除三个 `compile_fail` 目录、`bevy_ecs/fuzz` 和 `bevy_color/crates/gen_tests`；保留引擎包自身声明的示例。上游 README 中指向未收录文件的链接，请在原快照查看。
- 仅裁剪 [Bevy 工作区清单](vendor/bevy/Cargo.toml) 的开发依赖、根示例、工具和发行元数据，关闭该入口包的发布。保留运行时功能和上游 lint 规则。为可选的 WebAssembly CI 测试插件提供空事件配置。
- [bevy_mesh](vendor/bevy/crates/bevy_mesh/Cargo.toml) 的可选切线依赖改指向内置的 [bevy_mikktspace](vendor/bevy/third_party/bevy_mikktspace)，保留库、立方体示例、原始署名和许可，去除独立测试与基准依赖。
- Simivo 自身的 [工作区](Cargo.toml) 通过相对路径引用九个组件。其他通用依赖（例如 wgpu、glam、rayon）仍从 crates.io 解析。未缓存这些依赖时，需要先联网获取。

## 宿主接入

只用 Simivo 的运行时接口时，直接从 `simivo::bevy` 导入 `app`、`ecs`、`asset`、`math`、`mesh`、`camera` 和 `transform`。开启 `render` 后还有 `light`、`render` 与图形接口。见[单依赖示例](examples/embedded.rs)。

需要 Bevy 的派生宏、完整入口或其他组件时，两个依赖使用同一个 Simivo 仓库。下面是无窗口宿主的最小配置：

```toml
[dependencies]
simivo = { git = "https://github.com/Jimmyyu725/Simivo.git" }
bevy = { git = "https://github.com/Jimmyyu725/Simivo.git", default-features = false, features = ["std"] }
```

如果固定提交，两项必须使用相同的 `rev`。使用本地路径时分别指向 Simivo 根目录和根下的 `vendor/bevy`。不要在同一个应用中再引入来自其他仓库或 crates.io 的 Bevy 引擎包，否则同名 `App`、`Plugin`、`Component` 等类型可能不兼容。

## 更新与核对

更新时先比对上游提交、四项改动以及新增资产的来源，检查依赖是否增加了外部路径，再同步内置源码和清单。不要在 Simivo 根目录直接合并 Bevy 仓库的历史。

```sh
cargo fetch --locked
python3 tools/check_bevy.py
cargo run --frozen --example embedded
cargo run --frozen -p simivo-bevy --example flyby
cargo test --frozen --workspace --all-features --all-targets
```

检查脚本使用 Python 3.11+，遍历所有目标和可选依赖的清单，并用 Cargo 核对当前主机的实际解析结果。它不代替各平台的编译与运行测试。需要显卡的测试见[项目说明](README.md#验证)。

## 许可和署名

保留上游 [MIT](vendor/bevy/LICENSE-MIT)、[Apache-2.0](vendor/bevy/LICENSE-APACHE)、[CREDITS](vendor/bevy/CREDITS.md)、各组件和源文件内的声明，另见[补充署名](vendor/bevy/THIRD_PARTY_NOTICES.txt)。Simivo 并非 Bevy 官方发行版。

- 网格切线模块另有 [Zlib 声明](vendor/bevy/third_party/bevy_mikktspace/src/mikktspace.rs)和[许可说明](vendor/bevy/third_party/bevy_mikktspace/README.md#license-agreement)。
- 字体见 [FiraMono 许可](vendor/bevy/assets/fonts/FiraMono-LICENSE)与 [Feathers 字体目录](vendor/bevy/crates/bevy_feathers/src/assets/fonts)，图标见 [Inspector 署名](vendor/bevy/crates/bevy_inspector/src/assets/icons/CREDITS.md)。
- 色调映射数据沿用[上游转换记录](vendor/bevy/crates/bevy_core_pipeline/src/tonemapping/luts/info.txt)。PBR 查找表保留原始文件，参见 [STBN 引入提交](https://github.com/bevyengine/bevy/commit/7b866ee4c31f54ae2dfcd510a83b6e03825ba91a)及 [LTC 和 DFG 出处](vendor/bevy/crates/bevy_pbr/src/lib.rs)。
