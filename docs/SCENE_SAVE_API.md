# Simivo R8 场景管理与单机存读档公共 API（v1）

本文档定义第八轮新增的两个纯模拟基础 crate（`simivo-scene`、`simivo-save`）以及内置 `vendor/bevy` 的可选桥接模块（`simivo-bevy::scene_save`），并固定本轮双玩法半局存读档验证的统一剧本、种子与切点。

## 1. Crate 与依赖边界

- **`simivo-scene`**（`crates/scene`，根重导出 `simivo::scene`）
  - 依赖：仅 `serde` + `std`（零 `simivo-core`、零 Bevy、零 GPU/窗口/音频）。
  - `#![forbid(unsafe_code)]`，无墙钟读取、无非确定性哈希迭代、无游戏私有规则。
  - `SCENE_API_VERSION = 1`。
- **`simivo-save`**（`crates/save`，根重导出 `simivo::save`）
  - 依赖：仅 `serde`、`serde_json` + `std`（零 `simivo-core`、零 Bevy、零外部哈希 crate）。
  - `#![forbid(unsafe_code)]`，内置纯 Rust RFC 6234 SHA-256。
  - `SAVE_API_VERSION = 1`，`SAVE_ENVELOPE_VERSION = 1`，`SAVE_MAGIC = b"SIMIVO-SAVE/0001"`。
- **`simivo-bevy::scene_save`**（`crates/bevy/src/scene_save.rs`，仅 `simivo --features bevy` 启用）
  - 复用唯一内置 `vendor/bevy` 中的 `bevy_state`、`bevy_scene`、`bevy_world_serialization` 与 `bevy_reflect`（保留上游 MIT/Apache-2.0 许可与署名，不引入第二套 Bevy）。
  - `simivo --no-default-features`（纯模拟模式）保持零 Bevy、零 `wgpu`、零音频依赖。

## 2. `simivo-scene` 核心导出

- 标识与句柄：`SceneId`（ASCII slug，禁 `..`/首尾 `/`）、`SceneGeneration(u64)`（`0` 为无效，单调递增）、`SceneHandle { id, generation }`、`EntitySlot(u32)`、`EntityGen(u32)`、`ScopedHandle { scene_gen, slot, entity_gen }`。
- 注册与元数据：`SceneDescriptor { id, title, schema_id, schema_version, supports_save }`、`SceneRegistry<S>`。
- 生命周期：`SceneInstance<Ctx>`（`on_enter` / `on_exit` / `on_unload`）、`SceneLifecycleState`、`SceneTransitionKind`、`SceneEventKind`、`SceneEvent { seq, tick, kind, scene_id, generation }`、`SceneManager<S>`。
  - 原子切场：`switch_to` / `reload` / `restore_instance` 在新实例构造并完成 `on_enter` 后才调用旧实例的 `on_exit` + `on_unload`；新实例失败时旧场景保持完好。
  - 严禁重入：过渡期间禁止嵌套调用转换接口，返回 `SceneError::ReentrantTransition`。
  - 读档换代：`restore_instance` 强制分配 `max(next_generation, restored_generation + 1)` 的新代际，立即作废旧场景所有句柄与挂起队列。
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

- `SaveHeader` 字段：`magic`、`envelope_version`、`schema_id`、`schema_version`（`>= 1`）、`rules_version`（非空）、`scene_id`（非空）、`world_generation`（`>= 1`）、`saved_tick`、`step_ns`（`> 0`，默认 `20_000_000`）、`seed`、`payload_bytes`、`payload_sha256`（64 位小写十六进制）。
- 强制拒绝反例：超限文件、截断、末尾多余字节、错误魔数、未知信封版本、整体或负载 SHA-256 校验错配、中间字节篡改、非法 JSON 或 `null` 根负载、未知字段、不匹配 `schema_id` / `rules_version`、未来版本（`found > expected`）、缺少迁移链的旧版本。
- 原子落盘：`write_save_atomic` / `save_to_file` 写同目录临时文件 -> `sync_all` -> `rename` 替换目标；任意步骤失败不破坏已有有效存档并清理临时文件。
- 失败不污染旧世界：所有反序列化、迁移、实体重映射与结构校验在临时副本上全部通过后才替换运行中世界；失败返回显式 `SaveError`，原世界状态与摘要逐位不变。

### 3.2 迁移、重映射与运行态辅助类型

- `MigrationRegistry`：注册顺序迁移步骤 `v -> v + 1`，按序升版并拒绝跳步/回退/重复注册。
- `EntityRemapTable` + `RemapEntities` + `remap_checked`：双射 `old_id -> new_id` 映射，拒绝重复旧/新 ID 与悬空引用。
- 运行态确定性组件：`SimClockState`、`RngState` / `DeterministicRng`（SplitMix64）、`QueuedCommand<T>` / `CommandQueueState<T>`、`DelayedEvent<T>` / `DelayedEventQueue<T>`（均支持 `#[serde(deny_unknown_fields)]`、代际校验与 `RemapEntities`）。

## 4. 本轮双玩法半局存读档统一基线（20 ms 固定步）

| 玩法 | Schema / 规则版本 | 固定种子与剧本 | 半局存盘点 | 独立新进程续跑验收目标 |
| --- | --- | --- | --- | --- |
| 《烬谷》RTS（`simivo-rts`） | `simivo.ember-basin.match` v1 / `ember-basin-r8-v1` | `seed = 1380930894`；`idle`（无干预败局）与 `commander`（指挥官胜局） | `T_snap = 1000`（`idle`）、`T_snap = 2000`（`commander`） | 独立进程 `--load` 直接从快照续跑至真实 HQ 摧毁终局，与不中断连续运行自 `T_snap` 起逐拍摘要、资金、HQ 血量、事件与终局逐字节一致 |
| 非战斗「疏散救援」（`simivo-scenes`） | `simivo.scenes.evacuation` v1 / `evacuation-r8-v1` | 默认疏散场景固定种子与人数（含第 90 拍余震塌方事件） | `T_snap = 60`（余震前）、`T_snap = 120`（余震后） | 独立进程 `load-and-continue` 直接从快照续跑至目标拍，与不中断连续运行自 `T_snap` 起逐拍摘要、撤离计数与实体状态逐字节一致 |
