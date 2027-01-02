# Simivo Rapier 2D 独立评估小试（`simivo-rapier-eval`）

本目录是第 7 轮碰撞与物理模块中用于评估 `rapier2d` 刚体引擎的**独立小试（spike）**，专门面向集成验证（E）与跨架构验收（V）核对依赖兼容性、跨平台确定性及逐步快照回放一致性，再决定是否纳入 Simivo 主引擎。

## 为什么刻意隔离在 Simivo 主工作区与 `Cargo.lock` 之外

1. **避免提前锁死根 `Cargo.lock`**：Simivo 根 `Cargo.toml` 使用 `members = ["crates/*"]`（单层目录匹配，不包含嵌套路径 `crates/physics/spikes/rapier-eval`），同时本目录的 `Cargo.toml` 显式声明了独立的空 `[workspace]` 表。即使在本目录或通过 `--manifest-path` 执行 Cargo 命令，也不会隐式并入主工作区，更不会改动主仓根 `Cargo.lock`。
2. **保护主仓 `--frozen` 与零依赖边界**：Simivo 的 `tools/round.py final` 全程使用 `--frozen` 离线锁死构建，且明确要求 `simivo-core` / `simivo-spatial` 零外部依赖、`simivo-physics` 仅依赖 `serde`、`simivo-scenes` 依赖树不渗入重型或图形依赖。在评估通过并做出采用决策前，刚体实验依赖不得进入主工作区。
3. **本小试不自行编译**：按照项目编译节奏规范，子任务仅提交代码、测试与静态核对清单；所有构建、测试与跨机对比均由 E / V 在独立清单上集中执行。

---

## 版本选择与依赖说明

- **选定版本**：`rapier2d = "0.23.1"`，启用 `features = ["enhanced-determinism", "serde-serialize"]`，配合 `serde = "1"`（`derive`）与 `serde_json = "1"`，不引入 `bincode` 等额外序列化库。
- **为何选 `0.23.1` 而非 `0.22.0`**：
  - `0.23.1` 沿用了稳定的 0.22/0.23 `PhysicsPipeline::step` 接口（`DefaultBroadPhase = BroadPhaseMultiSap`、`query_pipeline: Option<&mut QueryPipeline>`、`nalgebra 0.33`、`parry2d 0.18`、`simba 0.9`）。
  - 经源码核查，`rapier2d 0.22.0` 中 `SAPLayer.regions`（`HashMap<Point<i32>, BroadPhaseProxyIndex>`）缺少 `serialize_to_vec_tuple`，直接用 `serde_json` 序列化 `DefaultBroadPhase` 会在运行时报 `"key must be a string"` 失败；`0.23.0` / `0.23.1` 已为该字段补齐 `serialize_to_vec_tuple` / `deserialize_from_vec_tuple`，确保纯 `serde_json` 快照可完整往返。
  - 启用 `enhanced-determinism` 时，`parry2d 0.18` 将内部哈希表切换为基于 `FxHasher32` 的 `indexmap::IndexMap` 并启用 `simba/libm_force`，且 `BroadPhaseMultiSap` 对 `reporting` 工作区显式保留容量序列化、`SAPRegion::recycle` 重建空 `BitVec`，使快照恢复后迭代与接触求解顺序一致。
- **较新版本差异备注**：crates.io 当前最新版本已到 `rapier2d 0.36.1`（`edition = "2024"`、`rust-version = "1.86"`，`DefaultBroadPhase` 改为 `BroadPhaseBvh`，引入 `glamx 0.3` 并仍依赖 `nalgebra 0.35`，`PhysicsPipeline::step` 移除了 `query_pipeline` 参数）。若 E/V 决定在 `0.23.1` 基线之后另行评估 `0.36.x`，可按此清单对照 API 变更。

---

## 小试场景与回放校验设计

- **固定步长**：`FIXED_DT = 1.0 / 50.0`（20 ms，对齐 Simivo 50 Hz 固定步长），`min_ccd_dt = FIXED_DT / 100.0`，重力 `(0.0, -9.81)`。
- **场景 A（`stacked-boxes-impulse`）**：6 个 `1.0 × 1.0` 动态方块垂直堆叠在静态地面上，左侧发射台放置开启 CCD 的动态球体；第 `30` 步对球体施加水平冲量 `(42.0, 2.0)` 撞击堆叠，连续运行 `300` 步（单测覆盖第 `150` 步撞击后与第 `20` 步撞击前两次快照续跑）。
- **场景 B（`ramp-corridor-debris`）**：8 个圆形 + 6 个旋转方块沿左右对称双斜坡滚落进入宽 `2.30` 的窄通道，被锁定的动态闸门拦截堆积；第 `120` 步移除闸门并按 `(user_data, handle_raw_parts)` 排序确定性唤醒动态刚体，连续运行 `400` 步（单测覆盖第 `200` 步拆闸后与第 `90` 步拆闸前两次快照续跑）。
- **状态摘要 `world_digest(&RigidBodySet) -> u64`**：64 位 FNV-1a，按 `(body.user_data, handle.into_raw_parts())` 排序后依次哈希刚体数量、标签、句柄 `(slot, generation)`、位置 `(x, y)`、旋转 `(cos, sin)`、线速度 `(vx, vy)`、角速度 `angvel`（`-0.0` 规范化为 `+0.0`）。
- **三趟逐拍核对（`verify_scenario`）**：
  1. **Run 1**：从 0 连续步进到 `N`，记录 `0..=N` 每拍摘要。
  2. **Run 2**：新建全新管线从 0 步进到 `N`，逐拍断言位级一致。
  3. **Run 3**：步进到 `mid`，经 `serde_json` 完整序列化与反序列化到全新 `PhysicsPipeline`，续跑 `mid..=N`，逐拍断言位级一致。

---

## E 与 V 技术评估清单

### 1. 依赖树与离线 `--frozen` 影响

| 维度 | Simivo 现状 | 引入 `rapier2d 0.23.1` 后影响 |
| --- | --- | --- |
| 数学库 | 全仓统一 `glam 0.34`；`simivo-physics` 自持 `f64` 2D 数学类型 | 新增 `nalgebra 0.33` + `simba 0.9` + `parry2d 0.18` + `libm`，形成双数学库；且 `rapier2d` 默认为 `f32`（与 `simivo-physics` 的 `f64` 存在边界转换与大世界精度折中，若需 `f64` 须改用 `rapier2d-f64`） |
| 轻量/零依赖包 | `simivo-core` / `simivo-spatial` 零外部依赖；`simivo-physics` 仅依赖 `serde` | 会引入 `indexmap 2`、`bit-vec 0.7`、`arrayvec 0.7`、`bitflags 2`、`crossbeam 0.8`、`ordered-float 4`、`rustc-hash 2`、`downcast-rs 1.2`、`approx 0.5`、`num-traits`、`num-derive`、`thiserror 1`、`spade`、`slab`、`ena` 等传递依赖 |
| 离线构建与场景卫生 | `tools/round.py final` 全程 `--frozen`，且强制审计 `simivo-scenes` 依赖树 | 若纳入主仓，必须由 E 统一刷新根 `Cargo.lock`、同步离线 Cargo 缓存到 Mac 与 NAS，并确保 `simivo-core`、`simivo-spatial`、`simivo-physics` 默认特性与 `simivo-scenes` 不被无意串联依赖 |

### 2. 许可证兼容性

- Simivo 主仓许可证为 `MIT OR Apache-2.0`。
- 核对 `rapier2d 0.23.1` 及其核心依赖许可证：`rapier2d`、`parry2d 0.18.0`、`nalgebra 0.33.2`、`simba 0.9.0` 均为单许可 **`Apache-2.0`**；`libm`、`indexmap`、`bit-vec`、`arrayvec` 为 `MIT` 或 `MIT OR Apache-2.0`。
- **结论**：`Apache-2.0` 与 `MIT OR Apache-2.0` 兼容，但任何静态链接 `rapier2d` 的发行产物须遵守 `Apache-2.0` 条款（不能仅按 MIT 单方条款再分发）。若将其限制在独立可选 crate（例如 `simivo-rigidbody`）或可选 feature 下，核心引擎其余包仍可保持纯 `MIT OR Apache-2.0`。

### 3. `#![forbid(unsafe_code)]` 边界

- Simivo 通过根 `Cargo.toml` 的 `[workspace.lints.rust] unsafe_code = "forbid"` 禁止自有源码使用 `unsafe`；本小试的 `Cargo.toml`、`src/lib.rs`、`src/main.rs` 均保持 `#![forbid(unsafe_code)]`。
- Rust 的 `unsafe_code = "forbid"` 仅作用于本 crate，不会阻断或检查外部依赖内部实现。静态核查显示：`rapier2d 0.23.1` 内部含 44 处 `unsafe` 标记（13 个文件），`parry2d 0.18.0` 含 8 处（7 个文件），底层 `nalgebra` / `crossbeam` 亦包含 `unsafe`。
- **结论**：接入后 Simivo 适配层仍可保持 100% safe Rust，但必须在架构层面明确记录「刚体求解器位于外部可信 `unsafe` 依赖边界之内」。

### 4. 跨架构确定性验收流程（Mac arm64 ↔ NAS x86_64）

以下步骤由 E（集中构建与单测）和 V（跨机对拍）在独立清单上执行，不修改 Simivo 根 `Cargo.lock`：

```sh
# 1. 在首台机器（如 Mac arm64）集中编译、静态检查与单测，并生成独立 Cargo.lock
cargo clippy --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --all-targets --no-deps -- -D warnings
cargo test --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --release
cargo run --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --release -- \
  --dump-trace /tmp/rapier-eval-mac-arm64.csv

# 2. 将同一份 crates/physics/spikes/rapier-eval/Cargo.lock 同步到 NAS x86_64 后，离线复跑
cargo test --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --locked --release
cargo run --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --locked --release -- \
  --dump-trace /tmp/rapier-eval-nas-x86_64.csv

# 3. 逐拍位级对拍（共 702 行数据：场景 A 301 行 + 场景 B 401 行，CSV 不含主机/时间戳字段）
diff -u /tmp/rapier-eval-mac-arm64.csv /tmp/rapier-eval-nas-x86_64.csv
sha256sum /tmp/rapier-eval-mac-arm64.csv /tmp/rapier-eval-nas-x86_64.csv
```

验收记录需同时核对以下前提：

- 仅启用 `enhanced-determinism` 与 `serde-serialize`，**不得**启用 `parallel`、`simd-stable` 或 `simd-nightly`。
- 若 Debug 通过但 Release 下 Mac arm64 与 NAS x86_64 出现末位漂移，记录首个分叉拍号并检查目标架构是否启用了隐式 FMA 指令差异（对比 `Debug` 与 `Release` 输出）。
- 测试完成后清理临时生成的独立 `crates/physics/spikes/rapier-eval/Cargo.lock` 与 `/tmp/*.csv`（若不纳入版本控制）。

### 5. 采用决策门槛（Adoption Decision Gate）

| 决策维度 | 路线 A：作为独立可选包 `simivo-rigidbody`（或可选 feature）引入 Rapier | 路线 B：保留纯 Rust `simivo-physics` + 自研轻量确定性刚体求解器 |
| --- | --- | --- |
| 跨架构逐拍一致 | Mac arm64 与 NAS x86_64 在 Release 下全部 702 行 CSV 哈希 100% 位级一致（0 分叉） | 若 Rapier 在 Release 下跨架构存在无法稳定约束的 FMA/浮点分叉，则淘汰路线 A |
| 快照续跑一致 | 场景 A/B 均在事件前/后快照点通过 `serde_json` 恢复且后续每拍位级一致 | 若存在未序列化内部状态导致恢复后分叉，则不纳入核心确定性模拟 |
| 依赖与维护成本 | 可隔离在可选 crate 中，不增加 `simivo-core` / `simivo-spatial` / `simivo-physics` / `simivo-scenes` 依赖，且 `--frozen` 缓存增量可接受 | 若团队后续仅需 2D 推挤、弹性分离、简单冲量碰撞与运动学滑行（无需复杂堆叠、关节、多体与 CCD），优先保持零重依赖与统一 `f64` 坐标 |
| 玩法验证门槛 | 按 Simivo 规则，必须能用同一套引擎刚体接口验证至少两种不同玩法场景，且不得绑死任何特定游戏 | 同左：无论选择哪条路线，公开接口先于实现，游戏层规则留在游戏仓 |
