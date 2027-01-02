# 场景管理与单机存读档（API v1）

[`simivo::scene`](../crates/scene/src/lib.rs) 管理场景及其生命周期，[`simivo::save`](../crates/save/src/lib.rs) 保存应用选定的状态。两者都可以在没有 Bevy、窗口、GPU 或音频设备的进程中运行。要直接复现跨进程续跑，见[疏散示例](SCENES.md#resume-an-evacuation)。

## 1. Crate 与依赖边界

- **`simivo-scene`**（`crates/scene`，根重导出 `simivo::scene`）
  - 依赖：仅 `serde` + `std`（零 `simivo-core`、零 Bevy、零 GPU/窗口/音频）。
  - `#![forbid(unsafe_code)]`，无墙钟读取、无非确定性哈希迭代、无游戏私有规则。
  - `SCENE_API_VERSION = 1`。
- **`simivo-save`**（`crates/save`，根重导出 `simivo::save`）
  - 依赖：仅 `serde`、`serde_json` + `std`（零 `simivo-core`、零 Bevy、零外部哈希 crate）。
  - `#![forbid(unsafe_code)]`，内置纯 Rust RFC 6234 SHA-256。
  - `SAVE_API_VERSION = 1`，`SAVE_ENVELOPE_VERSION = 1`，`SAVE_MAGIC = b"SIMIVO-SAVE/0001"`。
- **[`simivo::bevy::scene_save`](../crates/bevy/src/scene_save.rs)**（根包默认启用 `bevy` 功能）
  - 复用唯一内置 `vendor/bevy` 中的 `bevy_state`、`bevy_scene`、`bevy_world_serialization` 与 `bevy_reflect`（保留上游 MIT/Apache-2.0 许可与署名，不引入第二套 Bevy）。
  - `SimivoScenePlugin` 对接场景状态。`snapshot_bevy_world` 和 `restore_bevy_world` 处理已注册的反射数据。关闭根包的默认功能后，这层适配不再编译；纯模拟的媒体库仍可用于离线混音。

## 2. `simivo-scene` 核心导出

- 标识与句柄：`SceneId`（ASCII slug，禁 `..`/首尾 `/`）、`SceneGeneration(u64)`（`0` 为无效，单调递增）、`SceneHandle { id, generation }`、`EntitySlot(u32)`、`EntityGen(u32)`、`ScopedHandle { scene_gen, slot, entity_gen }`。
- 注册与元数据：`SceneDescriptor { id, title, schema_id, schema_version, supports_save }`、`SceneRegistry<S>`。
- 生命周期：`SceneInstance<Ctx>`（`on_enter` / `on_exit` / `on_unload`）、`SceneLifecycleState`、`SceneTransitionKind`、`SceneEventKind`、`SceneEvent { seq, tick, kind, scene_id, generation }`、`SceneManager<S>`。
  - 原子切场：`switch_to` / `reload` / `restore_instance` 在新实例构造并完成 `on_enter` 后才调用旧实例的 `on_exit` + `on_unload`；新实例失败时旧场景保持完好。
  - 严禁重入：过渡期间禁止嵌套调用转换接口，返回 `SceneError::ReentrantTransition`。
  - 读档换代：`restore_instance` 强制分配 `max(next_generation, restored_generation + 1)` 的新代际，旧句柄不再匹配新场景。宿主要把新代际传给关联的句柄表和队列，管理器不会自动清理外部容器。
- 过期句柄与旧事件隔离：
  - `HandleTable<T>`：按 `(scene_gen, slot, entity_gen)` 校验并按升序槽位确定性迭代，`reset_for_generation` 要求严格新代际。
  - `SceneQueue<T>`：有界代际绑定 FIFO 队列，拒绝旧代际入队，或在旧代际排空时自动丢弃并计入 `discarded_stale_total`，防止切场旧命令/消息/回调污染新场景。

## 3. `simivo-save` 信封格式与防污染契约

### 3.1 二进制信封布局

```text
[0..16]                         SAVE_MAGIC = "SIMIVO-SAVE/0001"
[16..20]                        envelope_version: u32 LE (= 1)
[20..24]                        header_len: u32 LE (> 0)
[24 .. 24 + header_len]         SaveHeader UTF-8 JSON (#[serde(deny_unknown_fields)])
[24 + header_len .. end - 32]   Payload UTF-8 JSON (精确长度 == header.payload_bytes)
[end - 32 .. end]               envelope_sha256: [u8; 32] = SHA-256([0 .. end - 32])
```

- [`SaveHeader`](../crates/save/src/envelope.rs) 记录格式、模式、规则版本、场景、世界代际、保存步号、步长、种子、负载长度与负载摘要。`step_ns` 由应用提供，必须大于零；20 ms 是示例场景的选择，不是通用库的默认值。
- `decode_save_raw` 检查大小、魔数、信封版本、长度、头部、两层摘要与 JSON 负载。默认上限常量 `DEFAULT_MAX_SAVE_BYTES` 为 64 MiB。摘要用于检查损坏，不是签名。头部拒绝未知字段；负载是否拒绝未知字段取决于目标类型。
- `decode_save<T>` 还会核对 `schema_id` 和版本。传入预期的 `rules_version` 时才比较规则版本。高于预期的版本、缺少迁移链的旧版本均被拒绝。
- `save_to_file` 先编码，`write_save_atomic` 通过同目录临时文件、`sync_all` 和重命名替换目标。读档时应用先校验并构建新状态，再替换活动世界；[疏散场景实现](../crates/scenes/src/save_support.rs)展示了这一顺序。

### 3.2 迁移、重映射与运行态辅助类型

- `MigrationRegistry`：注册顺序迁移步骤 `v -> v + 1`，按序升版并拒绝跳步/回退/重复注册。
- `EntityRemapTable` + `RemapEntities` + `remap_checked`：双射 `old_id -> new_id` 映射，拒绝重复旧/新 ID 与悬空引用。
- 时钟与随机数：`SimClockState` 保存步长、步号、时间余量和代际；`RngState` 记录 `DeterministicRng` 的状态。
- 队列：`CommandQueueState<T>` 和 `DelayedEventQueue<T>` 保存命令与延迟事件。若 `T` 实现 `RemapEntities`，队列可参与实体重映射。应用仍需决定哪些队列写入存档，以及未来的外部输入如何回放。

## 4. 验证范围

**仓库内可复现：疏散救援。** `simivo-save-probe` 使用 `simivo.scenes.evacuation` v1、规则 `evacuation-r8-v1`，固定步长 20 ms。48 名平民、12 名救援人员，种子为 1。第 90 步触发余震，显式指定 `--aftershock-end 180` 后在第 180 步解除。

| 存档时刻 | 新进程起点 | 对照结果（含起点） |
| --- | --- | --- |
| 第 60 步，余震前 | 第 60 步 | 到第 560 步共 501 行，与连续运行一致 |
| 第 120 步，余震中 | 第 120 步 | 到第 560 步共 441 行，与连续运行一致 |

两次均在第 560 步撤离全部 48 名平民。比较的是逐步 CSV 中的状态摘要、计数和结局。示例没有把未来的外部操作写入存档；续跑进程需按相同剧本输入。

**独立应用验证：即时战略对局。** 第八轮还在仓库外的单机 RTS 中验证了胜负两种结局的半局存档与续跑。该应用的规则、存档格式与运行程序不属于本仓库，也不是构建或运行上述示例的依赖。
