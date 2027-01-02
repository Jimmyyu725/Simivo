# Simivo Rapier 2D 独立评估小试（`simivo-rapier-eval`）

本目录是 Simivo 第 8 轮刚体物理路线评审中的**独立评估小试（spike）**，已对齐 R8 统一的跨架构确定性与快照恢复验收契约，用于由集成验证（E）与独立审计（V）在 Mac arm64 与 NAS x86_64 上直接执行实测对拍，再决定是否将 `rapier2d` 保留为独立可选后端，或彻底采用 Simivo 自研纯 Rust `f64` 刚体求解器。

> **诚实审计原则**：本小试**绝不预先假设** `rapier2d 0.23.1` 一定能通过跨架构位级一致（Mac arm64 ↔ NAS x86_64）或双切点 JSON 快照续跑校验。E 与 V 须按实际运行结果如实记录 `PASS` / `FAIL`、首个分叉拍号与 `diff -u` 证据。

---

## 为什么必须完全隔离在 Simivo 根工作区与根 `Cargo.lock` 之外

1. **严禁改动根 `Cargo.lock`**：Simivo 根 `Cargo.toml` 显式设置了 `exclude = ["vendor/bevy", "crates/physics/spikes/rapier-eval"]`，且本目录的 `Cargo.toml` 带有独立空 `[workspace]` 表。无论从主仓目录通过 `--manifest-path` 执行还是进入本目录执行，都只会读写本目录自己的独立 `Cargo.lock`，**不得**修改 Simivo 根目录的 `Cargo.toml` 或 `Cargo.lock`。
2. **保护主仓 `--frozen` 与轻量依赖边界**：`tools/round.py final` 全程以 `--frozen` 离线锁死构建，且要求 `simivo-core` / `simivo-spatial` 保持零外部依赖、`simivo-physics` 仅保留工作区共享的 `serde` 序列化接口、`simivo-scenes` 依赖树不引入重型物理或图形依赖。
3. **集中编译节奏**：子任务只交付源码、单测与静态审计清单，不在工作树中自行跑 `cargo`；编译、clippy、单测与双架构实测均由 E 在集中环境统一调度执行。

---

## 与 Simivo 内置纯 Rust `f64` 刚体求解器（`simivo-physics`）的定位对照

| 对比维度 | Simivo 内置 `simivo-physics`（R8 主线刚体求解器） | `simivo-rapier-eval`（外部 `rapier2d 0.23.1` 评估小试） |
| --- | --- | --- |
| 外部依赖与数学栈 | **零外部物理/数学/libm 依赖**（`crates/physics/Cargo.toml` 仅依赖工作区共享的 `serde`）；全 `f64` 坐标与自研多项式 `det_sin_cos` / `det_atan2` | 引入 `rapier2d 0.23.1`、`parry2d 0.18`、`nalgebra 0.33`、`simba 0.9`、`libm` 等十余个传递依赖，与主仓 `glam` / `f64` 形成双数学栈 |
| 数值精度与跨架构确定性 | 纯 IEEE-754 `f64`、`BTreeMap`/`BTreeSet` 确定性顺序、零平台 `libm`、零 `unsafe`，设计目标为**零容差跨架构位级一致** | 默认 `f32`（需开启 `enhanced-determinism` 禁用并行/SIMD 并走 `simba/libm_force`）；Mac arm64 ↔ NAS x86_64 在 Release 下是否 0 分叉须以实测为准，不得预设通过 |
| 快照与单机存档 | 内置版本化 `PhysicsSnapshot`（保存位姿、速度、待结算外力、槽位代数与活跃接触/传感器集合，恢复零伪事件） | 依赖 `rapier2d` 的 `serde-serialize` 全量序列化 8 个内部集合并在新 `PhysicsPipeline` 中恢复；需经 `tick = 120` 与 `tick = 250` 双切点实测验证摘要与逐刚体状态 |
| 统一观测格式 | `PhysicsWorld::format_trace_rows` 输出 11 列标准 CSV | `--dump-body-trace` 对齐同一套 11 列标准 CSV，便于 V 用同一套审计脚本做跨机与跨求解器核查 |
| `unsafe` 与许可证边界 | 100% `#![forbid(unsafe_code)]`，纯 `MIT OR Apache-2.0` | 适配层 `#![forbid(unsafe_code)]`，但 `rapier2d` / `parry2d` / `nalgebra` / `crossbeam` 内部含 `unsafe`；且核心依赖为单许可 `Apache-2.0` |

---

## R8 统一验证契约（参数、种子、双切点与 11 列 CSV）

- **固定步长**：`FIXED_DT = 1.0 / 50.0`（20 ms，50 Hz），`min_ccd_dt = FIXED_DT / 100.0`，重力 `(0.0, -9.81)`。
- **统一时长**：两个内置场景均扩展至 **`500` 拍**（10.0 s，含第 `0` 拍初态共 `501` 拍）：
  - **场景 A（`stacked-boxes-impulse`）**：6 个 `1.0 × 1.0` 动态方块垂直堆叠在静态地面上，左侧发射台放置开启 CCD 的球体；第 `30` 拍施加水平冲量撞击堆叠，运行至第 `500` 拍（每拍 9 个刚体，`0..=500` 共 `4,509` 条逐刚体记录）。
  - **场景 B（`ramp-corridor-debris`）**：8 个圆形与 6 个旋转方块沿双斜坡滑入窄通道，由锁定动态闸门拦截；第 `120` 拍移除闸门并按 `(user_data, handle_raw_parts)` 确定性唤醒动态刚体，倾泻入下方接料盆运行至第 `500` 拍（第 `0..=120` 拍 22 个刚体、第 `121..=500` 拍 21 个刚体，共 `10,642` 条逐刚体记录）。
- **双标准种子**：
  - `SEED_STANDARD = 0x524F554E`（十进制 `1380930894`，默认值）
  - `SEED_ALT = 1`
  - 种子经纯整数 SplitMix64（24 位尾数 + 精确 2 的幂缩放，零 `libm` 依赖）注入有界、无初始穿透的确定性扰动（场景 A 的方块横向微偏移、撞击球初位与冲量微扰；场景 B 的斜坡初始位置与角度微扰），确保双种子产生显著不同但各自确定且有限的轨迹。
- **双快照切点（`tick = 120` 与 `tick = 250`）**：
  - 对每个场景和种子，先连续运行 `0..=500`（Run 1）记录全部 501 拍的摘要和逐刚体状态；
  - 新建全新管线从头运行 `0..=500`（Run 2）逐拍比对摘要与逐刚体状态；
  - 分别在 **`tick = 120`**（场景 A 倒塌碰撞期；场景 B 拆闸前精确边界）与 **`tick = 250`**（后期碰撞与休眠收敛期）执行 `serde_json` 完整序列化 → 反序列化到全新 `PhysicsPipeline` → 续跑至 `tick = 500`，**同时校验位级摘要与每一个刚体的全部 11 列状态**（含 `px/py/rot/vx/vy/ang_vel`、休眠态 `sleeping` 与活跃接触数 `contacts`）。
- **11 列逐刚体确定性 CSV 协议（`--dump-body-trace <PATH>`）**：
  - 表头严格固定为：`step,body_id,px,py,rot,vx,vy,ang_vel,sleeping,contacts,digest`
  - 按 `(body.user_data, handle.into_raw_parts())` 规范排序；
  - 所有浮点字段将 `-0.0` 规范化为 `+0.0`，采用 Rust 最短精确往返十进制输出（确保任意 1-ULP 差异都能被 `diff -u` 直接捕获，不因固定小数位截断掩盖分叉）；
  - `rot` 取自 `body.rotation().angle()`（在 `enhanced-determinism` 下经 `simba/libm_force` 走纯 Rust `libm::atan2f`）；
  - `sleeping` 取自 `body.is_sleeping()`（`true` / `false`）；
  - `contacts` 通过 `narrow_phase.contact_pairs_with(collider_handle)` 统计 `pair.has_any_active_contact` 为真的活跃接触对数量；
  - `digest` 为当前拍 16 位小写十六进制 FNV-1a 世界摘要（与 Simivo 其余追踪 CSV 一致）。
- **向后兼容摘要 CSV（`--dump-trace <PATH>`）**：保留原 `scenario,tick,digest_hex` 三列格式（每场景 `501` 行，`all` 共 `1,002` 行数据）。
- **机器可读审计摘要（`--json-summary`）**：向 stdout 输出纯净 JSON（不含杂散文本与时间戳），包含架构、种子、双切点字节数、摘要/逐刚体比对布尔值、首个分叉拍号与 `body_id`，以及里程碑拍摘要，便于 E/V 直接归档。

---

## CLI 参数一览

```text
simivo-rapier-eval [--seed <U64>] [--scenario <ID>] [--dump-trace <PATH>]
                   [--dump-body-trace <PATH>] [--json-summary] [--print-all-ticks]
```

- `--seed <U64>`：确定性种子，默认 `1380930894`（支持十进制或 `0x` 十六进制，如 `0x524F554E`、`1`）。
- `--scenario <ID>`：`all`（默认）| `stacked-boxes-impulse` | `ramp-corridor-debris`。
- `--dump-trace <PATH>`：导出原 3 列摘要 CSV（`scenario,tick,digest_hex`）。
- `--dump-body-trace <PATH>`：导出 V 规定的 11 列逐刚体 CSV（`step,body_id,px,py,rot,vx,vy,ang_vel,sleeping,contacts,digest`）。
- `--json-summary`：仅在 stdout 输出结构化 JSON 审计摘要；任意校验失败时仍会输出完整失败定位 JSON 并返回非零退出码。
- `--print-all-ticks`：人类可读模式下打印全部 `0..=500` 拍摘要。

---

## 版本锁定说明（`rapier2d 0.23.1`）

- 锁定 `rapier2d = "0.23.1"`，仅启用 `features = ["enhanced-determinism", "serde-serialize"]`，配合 `serde = "1"`（`derive`）与 `serde_json = "1"`，**严禁**启用 `parallel`、`simd-stable` 或 `simd-nightly`。
- 相较 `0.22.0`，`0.23.1` 保留了稳定的 0.22/0.23 `PhysicsPipeline::step` 接口并修复了 `SAPLayer.regions` 在 `serde_json` 下因非字符串键导致的序列化报错（改为 `serialize_to_vec_tuple` / `deserialize_from_vec_tuple`）。
- 如后续需另行对比最新版 `rapier2d 0.36.x`（`BroadPhaseBvh`、`glamx 0.3`、移除 `query_pipeline` 参数），须另开独立评估，不改动本小试基线。

---

## E 与 V 的 R8 双架构实测命令（Mac arm64 ↔ NAS x86_64）

以下全部命令均针对独立清单 `crates/physics/spikes/rapier-eval/Cargo.toml` 执行。**操作前后务必确认 Simivo 根目录 `Cargo.lock` 保持完全未改动。**

### 1. 在首台机器（例如 Mac arm64）运行静态检查、单测与双种子采集

```sh
# 0. 先确认根 Cargo.lock 干净
git status -sb Cargo.lock

# 1. Clippy（-D warnings）与 Release 单测（覆盖双种子 1380930894/1、双切点 120/250、双场景 500 拍）
cargo clippy --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --all-targets --no-deps -- -D warnings
cargo test --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --release

# 2. 采集标准种子（1380930894 / 0x524F554E）与备用种子（1）的摘要 CSV、11 列逐刚体 CSV 与 JSON 审计摘要
mkdir -p /tmp/r8-rapier-mac-arm64
for SEED in 1380930894 1; do
  cargo run --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --release -- \
    --seed "$SEED" \
    --scenario all \
    --dump-trace "/tmp/r8-rapier-mac-arm64/summary-seed-${SEED}.csv" \
    --dump-body-trace "/tmp/r8-rapier-mac-arm64/bodies-all-seed-${SEED}.csv" \
    --json-summary > "/tmp/r8-rapier-mac-arm64/audit-seed-${SEED}.json"

  # 如 V 需要按单场景分文件核对 11 列逐刚体 CSV，可分别导出：
  for SCENARIO in stacked-boxes-impulse ramp-corridor-debris; do
    cargo run --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --release -- \
      --seed "$SEED" \
      --scenario "$SCENARIO" \
      --dump-body-trace "/tmp/r8-rapier-mac-arm64/bodies-${SCENARIO}-seed-${SEED}.csv" \
      --json-summary > "/tmp/r8-rapier-mac-arm64/audit-${SCENARIO}-seed-${SEED}.json"
  done
done

# 3. 再次核实根 Cargo.lock 完全未改动
git diff --stat Cargo.lock
```

### 2. 同步独立 `crates/physics/spikes/rapier-eval/Cargo.lock` 到 NAS x86_64 后锁定复跑

```sh
# 使用同一份 crates/physics/spikes/rapier-eval/Cargo.lock，加 --locked 保证依赖版本完全一致
cargo test --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --locked --release

mkdir -p /tmp/r8-rapier-nas-x86_64
for SEED in 1380930894 1; do
  cargo run --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --locked --release -- \
    --seed "$SEED" \
    --scenario all \
    --dump-trace "/tmp/r8-rapier-nas-x86_64/summary-seed-${SEED}.csv" \
    --dump-body-trace "/tmp/r8-rapier-nas-x86_64/bodies-all-seed-${SEED}.csv" \
    --json-summary > "/tmp/r8-rapier-nas-x86_64/audit-seed-${SEED}.json"

  for SCENARIO in stacked-boxes-impulse ramp-corridor-debris; do
    cargo run --manifest-path crates/physics/spikes/rapier-eval/Cargo.toml --locked --release -- \
      --seed "$SEED" \
      --scenario "$SCENARIO" \
      --dump-body-trace "/tmp/r8-rapier-nas-x86_64/bodies-${SCENARIO}-seed-${SEED}.csv" \
      --json-summary > "/tmp/r8-rapier-nas-x86_64/audit-${SCENARIO}-seed-${SEED}.json"
  done
done

git diff --stat Cargo.lock
```

### 3. 跨架构位级对拍与诚实记录

将两台机器的 CSV 汇总到同一目录后逐文件比对（摘要 CSV 每个种子 `1,002` 行数据；逐刚体 CSV 场景 A `4,509` 行、场景 B `10,642` 行、合计 `15,151` 行数据）：

```sh
for SEED in 1380930894 1; do
  diff -u "/tmp/r8-rapier-mac-arm64/summary-seed-${SEED}.csv" \
          "/tmp/r8-rapier-nas-x86_64/summary-seed-${SEED}.csv"
  diff -u "/tmp/r8-rapier-mac-arm64/bodies-all-seed-${SEED}.csv" \
          "/tmp/r8-rapier-nas-x86_64/bodies-all-seed-${SEED}.csv"
  sha256sum \
    "/tmp/r8-rapier-mac-arm64/summary-seed-${SEED}.csv" \
    "/tmp/r8-rapier-nas-x86_64/summary-seed-${SEED}.csv" \
    "/tmp/r8-rapier-mac-arm64/bodies-all-seed-${SEED}.csv" \
    "/tmp/r8-rapier-nas-x86_64/bodies-all-seed-${SEED}.csv"
done
```

验收记录必须如实报告以下事实（无论结果是 `PASS` 还是 `FAIL`）：

1. 两台机器各自的 `cargo test --release` 结论与 `audit-seed-*.json` 中的 `all_passed`、`snapshot_cuts[0..2]`（`cut_tick = 120, 250`）实测结果；
2. 若任一机器或跨架构对拍出现失败，如实记录首个分叉拍号、首个分叉 `body_id`、差异字段（位置/速度/角度/休眠/接触数）以及 `Debug` 与 `Release` 的对照（排查隐式 FMA 指令或 `f32` 漂移）；
3. 核验完成后，如独立生成的 `crates/physics/spikes/rapier-eval/Cargo.lock` 与 `/tmp/r8-rapier-*` 不入库，及时清理，同时再次确认根 `Cargo.lock` 零改动。

---

## 采用决策门槛（与 `simivo-physics` 对比）

| 决策维度 | 保留外部 Rapier 作为独立可选后端 | 坚持主线内置纯 Rust `f64` `simivo-physics` |
| --- | --- | --- |
| 跨架构位级一致 | Mac arm64 与 NAS x86_64 在 Release 下双种子（`1380930894`、`1`）全部 11 列逐刚体 CSV 100% 字节一致（0 分叉） | 若 Rapier 在 Release 下出现任何跨架构浮点/FMA 分叉，则不得作为确定性主求解器 |
| 双切点快照恢复 | `tick = 120` 与 `tick = 250` 经 `serde_json` 恢复至全新 `PhysicsPipeline` 后至 `tick = 500` 摘要与逐刚体状态全部 0 分叉 | 若 Rapier 出现未序列化内部状态导致恢复后接触数、休眠或位姿分叉，则不纳入单机确定性存档路径 |
| 依赖、精度与安全边界 | 须接受 `Apache-2.0` 单许可、外部 `unsafe` 边界、`f32` 精度（或切换 `rapier2d-f64`）与双数学栈，且必须隔离在可选 crate/feature 下 | 零外部物理/数学/libm 依赖、纯 `f64`、`#![forbid(unsafe_code)]`、纯 `MIT OR Apache-2.0`、零容差确定性与完整单机 `PhysicsSnapshot` 闭环 |
| 双玩法验证门槛 | 无论路线如何，Simivo 公开刚体接口均须通过至少两种不同玩法场景验收，游戏层规则留在游戏仓 | 同左 |
