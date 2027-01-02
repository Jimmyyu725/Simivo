# Simivo 第八轮（R8）独立黑盒验收规范

> 本文档为 Simivo 第八轮（R8）通用引擎能力与双玩法消费接入的权威黑盒验收规范，由独立验证线（V01）维护，遵循仓库根 [AGENTS.md](../../AGENTS.md) 与 [BEVY.md](../../BEVY.md) 的通用引擎设计原则、内置 Bevy 约束与集中构建节奏。

---

## 0. 适用范围与不可违背底线

1. **单一内置 Bevy 与上游许可保留**：引擎及全部消费方只能使用仓库内置的唯一一份 `vendor/bevy` 源码树；全仓与依赖图中严禁出现来自 crates.io、Git URL 或 `vendor/bevy` 外部路径的 `bevy` / `bevy_*` / `bevy-*` 依赖，且任一 Bevy crate 最多只能解析出 **1 个版本与 1 份副本**。必须完整保留上游许可与署名文件（`vendor/bevy/LICENSE-MIT`、`vendor/bevy/LICENSE-APACHE`、`vendor/bevy/CREDITS.md`、`vendor/bevy/THIRD_PARTY_NOTICES.txt`、`vendor/bevy/third_party/bevy_mikktspace/README.md` 及根 `BEVY.md`）。
2. **纯模拟隔离边界（`--no-default-features`）与 R8 定稿包边界**：
   - 纯模拟构建（`simivo --no-default-features` 及所有声明为纯模拟的引擎 crate）严禁直接或间接硬绑定任何 Bevy、窗口、GPU 或音频硬件 crate（`bevy`、`bevy_*`、`bevy-*`、`simivo-bevy`、`wgpu`、`simivo-gpu`、`winit`、`bevy_window`、`bevy_winit`、`bevy_render`、`bevy_audio`、`cpal`、`rodio`、`kira`、`symphonia`、`coreaudio-rs`、`alsa`、`minifb`、`objc2-app-kit`）。
   - **R8 已定稿 crate 与依赖契约（硬性门禁）**：
     - `simivo-physics`（`crates/physics`，冻结 API `f09a01b6`，`RIGID_BODY_API_VERSION = 1`、`PHYSICS_SNAPSHOT_VERSION = 1`）：仅允许 `serde` + `std`；零依赖 `simivo-core`、Bevy、宿主 `libm`、外部物理求解器或硬件 crate；跨架构（Mac arm64 ↔ NAS x86_64）与快照续跑均声明**严格位级全等（`tolerance = 0`，`-0.0 -> +0.0` 规范化）**。
     - `simivo-scene`（`crates/scene`）：仅允许 `serde` + `std`；零依赖 `simivo-core`、Bevy、GPU、窗口与音频硬件 crate。
     - `simivo-save`（`crates/save`）：仅允许 `serde`、`serde_json` + `std`；零依赖 `simivo-core`、Bevy 与外部哈希库；二进制魔数 `SIMIVO-SAVE/0001`，封装版本 `envelope version = 1`。
     - `simivo-media`（`crates/media`）：仅允许 `serde` + `std`；零依赖 `simivo-core`、Bevy、`wgpu`、`rodio`、`cpal` 及一切 GPU/窗口/音频硬件 crate。
     - 嵌入式 Bevy 适配层**仅**允许位于 `crates/bevy`（`simivo-bevy::scene_save` 复用 `vendor/bevy` 的 `bevy_state` / `bevy_scene` / `bevy_world_serialization` / `bevy_reflect`；`simivo-bevy::media` 复用 `vendor/bevy` 的 `bevy_asset`），且**仅**在 `--features bevy` 下启用，确保 `--no-default-features` 保持 100% 零 Bevy、零 GPU、零窗口、零音频硬件 crate。
3. **双玩法同公开接口验证门禁**：每个 R8 新增或升级的通用引擎模块，必须通过**至少两种本质不同的玩法场景**调用**完全同一套公开 Simivo API** 完成端到端黑盒验收（例如《烬谷》Ember Basin RTS 战局 + 非战斗撤离场景 Evacuation 或其他非 RTS 引擎玩法）。仅增减实体数量、调整地图尺寸、变更硬件配置、性能跑分达标、依赖写入 `Cargo.toml` 或编译通过，一律**不得**替代真实双玩法验收。
4. **严格独立于《铁锈战争》与零游戏规则泄漏**：Simivo 必须完全独立于《铁锈战争》（Rusted Warfare），引擎仓 `crates/`、`src/`、`Cargo.toml`、`Cargo.lock` 与依赖树中零 RW 依赖、代码、路径或素材；全部通用引擎 crate（含 R8 新增 crate）严禁渗入《烬谷》等具体游戏的兵种、经济、建筑或战术规则。
5. **单机优先，联网暂缓**：多人模式与联网同步继续维持 ⚪ 暂缓；单机场景管理、单机存读档与确定性回放不受此限制，按本规范全项验收。
6. **严格证据分级隔离**：所有验收记录与放行结论必须显式标注证据类型（`real` / `synthetic` / `headless` / `device` / `unverified`）与 L1–L5 层级，严禁以低级测试、合成假数据、无头结果或编译检查冒充真实端到端或硬件设备输出。

---

## A. 刚体物理与碰撞响应（Rigid-Body Physics & Collision Response）

| 编号 | 验收项 | 黑盒输入与场景条件 | 预期行为与通过判据 | 典型反例 / 失败条件 |
| :--- | :--- | :--- | :--- | :--- |
| **A1** | **碰撞响应与冲量求解** | 动-静、动-动正向与偏心碰撞、高速物体撞击静态墙体与动态目标（覆盖旋转角动量传递与穿透位置修正） | 碰撞产生确定性的法向/切向冲量与角速度变化，深度穿透在有限步内消除且无反弹爆炸、无穿墙飞出；全程零 `NaN` / `±Inf` | 物体穿墙隧道穿透、碰撞后速度发散、角速度失控、出现 `NaN`/`Inf` |
| **A2** | **弹性、摩擦、堆叠稳定性与休眠/唤醒** | (1) 弹性系数 `restitution ∈ {0.0, 0.5, 1.0}` 自由落体与对撞；(2) 斜面静摩擦与动摩擦滑行；(3) 多层刚体垂直堆叠静置；(4) 静止入睡后施加冲量/碰撞/移除底层支撑 | (1) `restitution = 0.0` 无反弹且能量单调不增，`restitution = 1.0` 弹性碰撞能量在预设漂移界内守恒；(2) 高摩擦静止不滑，低摩擦确定性加速下滑；(3) 堆叠在规定步数内稳定收敛，无持续抖动、塌陷或相互陷入；(4) 静止刚体确定性进入 `sleeping = true`，外力、撞击或支撑移除当拍/规定拍内确定性唤醒（`sleeping = false`） | 堆叠持续抖动倒塌、零弹性场景无故增能、刚体永不入睡或拆掉底部支撑后仍悬空沉睡 |
| **A3** | **同架构位级快照-恢复（Exact，`tolerance = 0`）** | 基于冻结 `simivo-physics` API（`RIGID_BODY_API_VERSION = 1`、`PHYSICS_SNAPSHOT_VERSION = 1`）与 `PhysicsWorld::format_trace_rows()` 标准 11 列 CSV（`step,body_id,px,py,rot,vx,vy,ang_vel,sleeping,contacts,digest`）：Run A 从 `0..500` 连续运行；Run B 在快照拍 `120` 与 `250` 分别保存快照并由独立新进程恢复续跑 `N..500` | 使用 `audit_rigid_trajectory.py --mode exact --expect-schema simivo-physics-r8 --start-step N --require-distinct-process` 比对，全部 11 列（浮点位置/旋转/速度/角速度、整数/布尔、状态摘要 `digest`）**严格零容差位级一致（`-0.0 -> +0.0` 规范化）**；重叠区间非空且严格齐尾至 `500` | 中间拍出现 `1e-9` 漂移、快照漏存接触缓存/休眠状态导致恢复后分叉、同 PID 冒充独立进程、尾部截断或列头不合契约 |
| **A4** | **跨架构对拍（Mac arm64 vs NAS x86_64）与首分叉门禁** | 同种子（`1380930894`、`1`；全量回归另覆 `2`）、同 `20 ms` 步长、同输入序列，分别在 Mac arm64 与 NAS x86_64 运行并导出标准 11 列刚体轨迹 | **P 组冻结契约（默认严格门禁）**：`simivo-physics` 采用纯 IEEE-754 `f64` + 纯 Rust 多项式 `det_sin_cos`/`det_atan2`（零宿主 `libm`、零 FMA、零 `HashMap`/`HashSet`、`-0.0 -> +0.0` 规范化），Mac arm64 ↔ NAS x86_64 须通过 **`--mode exact`（`tolerance = 0`，全部 11 列含 `digest` 位级全等）**。<br>**宽松跨架构模式（仅限未来非位级求解器评估）**：`--mode cross-arch` 对全部整数/布尔/拓扑列（`step`, `body_id`, `sleeping`, `contacts`, `event_count`）严格 **0 容差**，对浮点列执行预设容差（`pos <= 1e-6`、`rot <= 1e-6`、`vel <= 1e-5`、`ang_vel <= 1e-5`、`energy_rel <= 1e-4`）。两种模式均严格零 `NaN`/`±Inf`，精确定位首个分叉点，并支持 `--check-energy` 能量守恒/阻尼非增核验 | Mac↔NAS 出现任何位级漂移违反 `tolerance = 0` 契约、仅比对末帧漏过中间拍分叉、接触数或休眠标志不一致、出现 `NaN`/`Inf` 或阻尼场景能量反增 |
| **A5** | **陈旧句柄拒绝与退化输入防护** | 销毁刚体/碰撞体并创建新刚体复用槽位后，使用旧句柄查询/施加冲量/修改速度/移除；提交非法质量（`<= 0`）、非法惯量、`NaN`/`±Inf` 位姿与冲量 | 旧世代/已销毁句柄一律确定性拒绝且不误操作新刚体；非法参数返回明确错误且不污染世界状态与空间索引 | 旧句柄误删或误推复用槽位的新刚体、非法输入引发 `panic` 或 `NaN` 传染 |
| **A6** | **双玩法同接口验证（P07 + P08 及跨仓接入）** | 至少两种本质不同玩法消费**同一套公开 `simivo-physics` 刚体 API**：含 P07（撤离残骸清理与推动，Evacuation debris clearing & pushing）与 P08（仓库堆叠与弹体击倒，Warehouse stacking & projectile knockdown），均以 `20 ms` 步长、种子 `1380930894` & `1`、快照拍 `120` & `250` 跑至 `500` 步（以及后续《烬谷》与撤离场景双消费者接入） | `audit_bevy_isolation.py --dual-consumer` 验证双消费者均为正式 `[dependencies]` 且生产 `src/` 真实调用公开 API；P07/P08 双脚本均通过同架构续档与 Mac↔NAS `--mode exact` 位级对拍；`simivo-physics` 仅依赖 `serde` + `std`，零游戏专属规则泄漏 | 仅做刚体基准跑分、仅单场景接入、第二场景为空壳 `use ... as _` 或仅 `#[cfg(test)]` 调用 |

---

## B. 场景管理与单机存读档（Scene Management & Single-Player Save/Load）

| 编号 | 验收项 | 黑盒输入与场景条件 | 预期行为与通过判据 | 典型反例 / 失败条件 |
| :--- | :--- | :--- | :--- | :--- |
| **B1** | **场景生命周期完整闭环** | 依次执行：场景初始化 → 多拍推进 → 暂停/恢复 → 切换至另一场景 → 重开/卸载 → 再次进入 | 每次进入/切换/卸载按确定性钩子顺序执行；旧场景实体、计时器、局部队列、缓存与注册监听彻底清理，无跨场景残留或内存/实体泄漏 | 切场景后旧场景实体或计时器继续步进、重开后沿用旧局残留数据 |
| **B2** | **跨场景切换陈旧事件与句柄拒绝** | 场景 A 产生实体句柄、延迟指令或异步事件，切换至场景 B（或同场景重开使 `generation` 递增）后投递该旧句柄/旧事件 | 全部陈旧事件、指令与句柄被确定性拒绝，返回明确错误/拒收回执，对当前活场景零副作用 | 旧场景延迟指令误作用于新场景同槽位实体、切换后旧回调意外触发 |
| **B3** | **异常存档拒绝与零活世界污染** | 当前世界稳定运行至第 `K` 拍并记录完整活世界状态快照/摘要；针对 `simivo-save`（魔数 `SIMIVO-SAVE/0001`，封装版本 `1`）依次尝试加载：(1) 魔数错误或封装版本不匹配（version mismatch）；(2) 数据损坏（corrupt bytes/JSON 语法错）；(3) 截断存档（truncated）；(4) 校验和被篡改（checksum-tampered，含改内容不改校验和及重标版本）；(5) 必填字段缺失或越界 | 全部异常存档均返回明确结构化错误并拒绝加载；**每次失败加载后，当前活世界的 `tick`、`generation`、全部实体状态、待执行队列与完整状态摘要必须与加载尝试前 100% 位级一致（零活世界污染）** | 读档中途先清空旧世界再解析失败导致活世界损坏或半加载残留、错误魔数/版本或校验和篡改仍被放行 |
| **B4** | **独立新进程中局续档 vs 连续运行对拍（双玩法必备）** | **同时覆盖两种本质不同玩法**：(1) 《烬谷》（Ember Basin）战斗/建造/经济局；(2) 非战斗撤离场景（Evacuation），双方通过同一套 `simivo-scene` + `simivo-save` 公开 API 运行。对每个场景与统一测试种子：进程 1 从 `0..T_end` 无中断运行并导出轨迹；进程 1（或进程 A）在快照拍 `N` 落盘单机存档；**全新独立进程 2（不同 PID）** 加载该存档续跑 `N..T_end` 并导出轨迹 | 进程 2 与进程 1 在 `N..T_end` 的每拍状态摘要、关键实体轨迹、事件/回执计数、胜负或撤离结果 **100% 逐拍逐字段一致**；核验双进程 PID 不同、轨迹非同一文件、无尾部截断 | 仅测同进程内存往返不跨进程、只测《烬谷》不测撤离场景（或反之）、续档后时钟/RNG/AI 记忆/指令队列/物理状态偏移导致后续分叉 |
| **B5** | **存档元数据、时钟与指令队列完整性** | 在指令已入队但尚未执行的边界拍、AI 记忆未过期拍、动画/物理活跃拍保存存档并重载 | `simivo-save` 存档头固定包含二进制魔数 `SIMIVO-SAVE/0001`、封装版本 `1`、模式版本与内置校验和（零外部哈希库依赖）；加载后精确恢复模拟 `tick`、`generation`、RNG 种子/状态、待执行指令队列与各子系统内部状态，绝不依赖系统墙钟；Bevy 适配仅通过 `simivo-bevy::scene_save`（`--features bevy`）按需接入 | 加载后 `tick` 归零、在途指令丢失、RNG 重置导致分支漂移、或 `simivo-save`/`simivo-scene` 反向依赖 `simivo-core`/Bevy/外部哈希库 |

---

## C. 资源、动画与音频（Assets, Animation & Audio）

| 编号 | 验收项 | 黑盒输入与场景条件 | 预期行为与通过判据 | 典型反例 / 失败条件 |
| :--- | :--- | :--- | :--- | :--- |
| **C1** | **资源生命周期：去重、引用计数、重载、卸载与容错** | (1) 对同一资源键并发/重复请求加载；(2) 克隆与释放多个句柄观测引用计数变化；(3) 修改源数据触发热重载（reload）；(4) 全部句柄释放后触发卸载（unload）并复验内存/槽位回收；(5) 请求缺失路径（missing）与损坏内容（corrupt） | (1) 同键去重仅存一份底层实例，句柄等价一致；(2) 引用计数严格匹配活跃句柄数；(3) 重载更新目标资源内容与版本号，不破坏其他资源句柄，失败重载回滚保旧版；(4) 零引用卸载后干净释放，悬空/旧句柄被拒绝；(5) 缺失或损坏资源返回明确错误，不崩溃、不污染资产表 | 重复加载导致多份冗余副本、卸载后残留悬空访问、损坏资源导致整个资源管理器崩溃或覆盖健康缓存 |
| **C2** | **20 ms 固定步长确定性动画** | 在 `20 ms`（50 Hz）固定步长下驱动单次/循环动画片段、状态混合（blending / cross-fade）与关键帧事件（animation events）；改变主机执行耗时或引入人工睡眠延迟 | 动画采样时间、骨骼/通道插值权重、循环回绕与帧事件触发拍号**严格仅由 `20 ms` 模拟步计数决定**，不受墙钟快慢影响；同输入跨进程与存读档续跑输出逐拍一致；不漏触发也不重复触发边界帧事件 | 动画读取 `Instant::now()` 随机器快慢跳帧、权重混合归一化错误、存读档后帧事件丢失或重放两次 |
| **C3** | **音频时间轴、总线、声部上限、静音与无头无设备路径** | 配置多条混音总线（如 master/sfx/ui）、有限声部上限（voice limit）与抢占策略、单总线与全局静音（mute）；在无声卡/无音频设备（headless）环境下连续推进 `20 ms` 时间轴并触发高并发音频事件 | (1) 时间轴按 `20 ms` 步长确定性推进，播放起止与淡入淡出拍号可复现；(2) 总线增益与静音层级计算正确，静音状态不破坏逻辑进度或引发溢出；(3) 超过声部上限时按确定性优先级/淘汰策略裁剪，绝不无限增长或崩溃；(4) 无音频硬件时无头路径正常运行不报错，且 `--no-default-features` 不引入任何硬件音频 crate | 无声卡机器初始化直接 `panic`、声部无上限泄漏、抢占策略依赖哈希随机顺序、纯模拟构建误拉入 `cpal`/`rodio`/`kira`/`bevy_audio` |
| **C4** | **音频四级证据严格分离（严禁越级宣称）** | 所有音频测试、日志与验收报告必须按四类可观测状态分别计数与标注 | 严格区分以下四级并分别落证：<br>1. `event_triggered`：游戏/动画逻辑发出了播放事件；<br>2. `scheduled_voice`：音频调度器完成声部分配、总线路由与上限裁剪；<br>3. `rendered_pcm`：无头/软件混音器产出可核验的非空 PCM 样本缓冲（如校验帧数、峰值/RMS 与静音通道全零）；<br>4. `device_output`：真实物理音频输出设备端到端发声验证（无真实硬件验证时必须标注 `unverified`，绝不得将前三级上报为 `device_output`） | 仅打印事件回调就宣称“音频已出声”、把无头 `rendered_pcm` 标为 `device_output`、未标注证据层级 |
| **C5** | **双玩法同接口验证与纯模拟边界** | 资源、动画与音频公共接口统一由 `simivo-media`（`crates/media`，仅 `serde` + `std`，零 `simivo-core`/Bevy/`wgpu`/`rodio`/`cpal`）提供，Bevy 资源桥接仅通过 `simivo-bevy::media`（`bevy_asset`，`--features bevy`）提供；且至少两种本质不同的玩法场景通过同一公开 Simivo API 真实消费 | `audit_bevy_isolation.py --dual-consumer` 与纯模拟边界检查全通过；双场景均产出独立可核验的资产/动画/音频时间轴轨迹与确定性验证证据 | 仅单场景或单元测试内部自测、第二场景未调用真实生产 API、`simivo-media` 误引入 `bevy_asset`/`rodio`/`cpal`/`wgpu` 或 `simivo-core` |

---

## D. 单一内置 Bevy、上游许可、纯模拟隔离、双消费与反跑分替代门禁

| 编号 | 验收项 | 硬性判据 | 自动化门禁工具 |
| :--- | :--- | :--- | :--- |
| **D1** | **单一内置 `vendor/bevy`** | 解析根 `Cargo.toml`、`crates/*/Cargo.toml`、`vendor/bevy/**/Cargo.toml`、`Cargo.lock` 与 `cargo tree` 输出（`--tree-all` / `--tree-no-default` / `--tree-native`）：所有 `bevy` / `bevy_*` / `bevy-*` 依赖必须指向 `vendor/bevy` 内对应路径；零 crates.io、零 Git URL、零外部路径、零多版本/多副本 | `audit_bevy_isolation.py` + `tools/check_bevy.py` |
| **D2** | **上游许可与署名完整保留** | `vendor/bevy/LICENSE-MIT`、`vendor/bevy/LICENSE-APACHE`、`vendor/bevy/CREDITS.md`、`vendor/bevy/THIRD_PARTY_NOTICES.txt`、`vendor/bevy/third_party/bevy_mikktspace/README.md` 与根 `BEVY.md` 全部存在且非空 | `audit_bevy_isolation.py` |
| **D3** | **纯模拟构建隔离与 R8 包边界** | `--no-default-features` 依赖树（`--tree-no-default`）及静态无默认特性闭包中，100% 零 `bevy`/`bevy_*`/`bevy-*`/`simivo-bevy` 且零 `wgpu`、`simivo-gpu`、`winit`、`bevy_window`、`bevy_winit`、`bevy_render`、`bevy_audio`、`cpal`、`rodio`、`kira`、`symphonia`、`coreaudio-rs`、`alsa`、`minifb`、`objc2-app-kit`；同时硬性核查 `simivo-scene`（仅 `serde`）、`simivo-save`（仅 `serde` + `serde_json`，零外部哈希库）、`simivo-media`（仅 `serde`）均零依赖 `simivo-core`/Bevy/硬件 crate，且 Bevy 适配层仅存于 `crates/bevy` | `audit_bevy_isolation.py --tree-no-default ...` |
| **D4** | **双玩法同 API 消费门禁** | 对每个 R8 通用公开 crate 执行 `--dual-consumer CRATE:CONSUMER_A:CONSUMER_B`：确认双方为不同目录与不同包名、均在正式 `[dependencies]` 声明（非 `[dev-dependencies]` 独占），且生产 `src/` 中存在真实公开符号调用（剔除注释、`use ... as _`、未使用导入、纯重导出与 `#[cfg(test)]` 块） | `audit_bevy_isolation.py --dual-consumer ...` |
| **D5** | **反跑分替代门禁与五类证据标签** | 严禁以基准测试/吞吐跑分、依赖存在性检查、编译通过或合成 stub 冒充真实功能验收。所有报告条目必须标注证据标签：`real`（真实场景/真实数据实跑）、`synthetic`（合成夹具/工具自测）、`headless`（无头无窗口/无声卡实跑）、`device`（真实物理窗口/GPU/声卡设备实测）、`unverified`（尚未在目标环境实测）；并按 L1–L5 分层列示，低层不替代高层 | 验收报告人工核对 + `ACCEPTANCE_SPEC.md` 门禁 |
| **D6** | **零《铁锈战争》与零游戏规则泄漏** | 全仓零非法 RW 引用/依赖/路径（`crates/`、`src/`、`Cargo.toml`、`Cargo.lock` 与依赖树绝对禁区）；全部通用引擎 crate（含 R8 新增 `simivo-scene`、`simivo-save`、`simivo-media` 及刚体 crate）零《烬谷》及具体游戏规则泄漏 | `audit_bevy_isolation.py` |
| **D7** | **跨仓双软链钉扎与全边单 `simivo-core` 溯源** | 游戏仓保留 `.engine` → R5 `940c095`（`tools/engine.sha256` 校验），R8 模块挂载在 `.engine-r8` 并由 `tools/r8-modules.sha256` 逐文件校验（**必须包含 `.engine-r8/Cargo.toml`**）；全边依赖图与 `Cargo.lock` 中**恰好只解析出 1 个 `simivo-core` 且严格来源于 `.engine/crates/core`**，严禁解析出 `.engine-r8/crates/core`，且 R7/R8 纯模拟包均零直接/传递依赖 `simivo-core` | `audit_bevy_isolation.py --game-root ... --require-r8-pin --verify-single-core` |

### 证据层级与标签对照表

| 层级 | 名称 | 允许标注的证据标签 | 不可替代边界 |
| :--- | :--- | :--- | :--- |
| **L1** | **静态审计与工具自测** | `synthetic`（审计脚本自测与只读基线扫描） | 不证明 Rust 代码可编译、不证明 R8 特性已实现或运行正确 |
| **L2** | **编译检查** | `headless` / `real`（仅限类型与依赖解析） | 仅证明编译通过，不证明单测或运行行为正确 |
| **L3** | **自动化单测与集成测试** | `headless` / `synthetic` | 单进程或夹具测试通过，不替代跨进程续档与跨架构对拍 |
| **L4** | **无头端到端与跨架构对拍** | `headless` + `real`（真实双玩法无头实跑） | 覆盖刚体跨机、独立进程续档、无头 PCM 渲染；**不代表** `device_output` 或原生图形窗口呈现通过 |
| **L5** | **原生窗口与真实硬件设备端到端** | `device` + `real` | 唯一可签发 `device_output` 与物理显示/交互放行的层级；未测项必须明写 `unverified` |

---

## E. 统一参数基线、预定义容差与 CLI 用法

### 1. 统一确定性实验参数

| 参数 | 统一约定值 | 说明 |
| :--- | :--- | :--- |
| **统一随机种子（Seeds）** | `1380930894`、`1`、`2` | 覆盖基准回归种子（`1380930894`）与两组独立对照种子（`1`、`2`），消除单种子偶然通过 |
| **固定模拟步长（Fixed Step）** | `20 ms`（`50 Hz`，`dt = 0.02 s`） | 刚体求解、场景推进、单机存读档、动画采样与音频时间轴全链路统一 |
| **快照续跑拍号（Snapshot Ticks）** | 刚体双场景 P07（撤离残骸清理与推动）与 P08（仓库堆叠与弹体击倒）固定在 `120` 与 `250` 拍快照、跑至 `500` 步（种子 `1380930894` & `1`）；长局《烬谷》与撤离场景至少覆盖中段活跃拍如第 `150` / `300` 拍 | 严禁仅在 `step = 0` 或静止末帧取快照；须覆盖活跃动力学、在途指令与活跃动画/音频状态 |
| **刚体标准 CSV 契约** | `step,body_id,px,py,rot,vx,vy,ang_vel,sleeping,contacts,digest`（共 11 列，由 `PhysicsWorld::format_trace_rows()` 产出） | 可通过 `--expect-schema simivo-physics-r8` 校验精确列头与顺序 |

### 2. 刚体轨迹对比预定义容差

| 对比模式 | 适用对象 | 整数 / 布尔 / 拓扑列（`step`, `body_id`, `sleeping`, `contacts`, `event_count`） | 浮点位置 `pos` | 浮点旋转 `rot` | 线速度 `vel` | 角速度 `ang_vel` | 能量相对误差 `energy_rel` | `NaN` / `±Inf` | 状态摘要 `digest` |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`--mode exact`**（**默认**） | 同架构快照续跑 **以及** `simivo-physics` R8 跨架构 Mac arm64 ↔ NAS x86_64（冻结 `tolerance = 0` 契约） | **0（严格相等）** | **0（位级一致）** | **0（位级一致）** | **0（位级一致）** | **0（位级一致）** | **0（位级一致）** | **严格拒绝** | **0（严格相等）** |
| **`--mode cross-arch`**（可选宽松） | 仅用于未来非位级外部求解器的跨架构容差评估 | **0（严格相等）** | `<= 1e-6` | `<= 1e-6` | `<= 1e-5` | `<= 1e-5` | `<= 1e-4` | **严格拒绝** | 含浮点列时仅记录差异（加 `--strict-digest` 则 0 容差） |

> 注：`--mode exact` 默认采用规范化零值位级匹配（`-0.0` 规范为 `+0.0` 后按 IEEE-754 float64 比特全等，与 `simivo-physics` 规范化契约一致）；如需连符号零也严格区分，传入 `--strict-signed-zero`。

### 3. 审计工具 CLI 调用示例

所有审计脚本位于 `tests/r8/`，仅依赖 Python 3 标准库（3.11+），建议使用 `python3 -B` 运行以避免写入 `__pycache__`：

```bash
# 1. 运行 V01 审计工具全量单元测试（正向 + 全部对抗负例）
python3 -B -m unittest discover -s tests/r8 -v

# 2. simivo-physics R8（P07 / P08）同架构快照续跑位级审计（严格 0 容差 + 11 列契约 + 独立进程校验）
python3 -B tests/r8/audit_rigid_trajectory.py \
  --trace-a /path/to/p07_continuous_0_500.csv \
  --trace-b /path/to/p07_restored_120_500.csv \
  --mode exact \
  --expect-schema simivo-physics-r8 \
  --start-step 120 \
  --meta-a /path/to/continuous.meta.json \
  --meta-b /path/to/restored.meta.json \
  --require-distinct-process

# 3a. simivo-physics R8 跨架构严格位级对拍（Mac arm64 vs NAS x86_64，P 冻结 tolerance = 0 契约）
python3 -B tests/r8/audit_rigid_trajectory.py \
  --trace-a /path/to/p08_mac_arm64_0_500.csv \
  --trace-b /path/to/p08_nas_x86_64_0_500.csv \
  --mode exact \
  --expect-schema simivo-physics-r8

# 3b. 宽松跨架构容差模式（仅用于未来非位级求解器评估，整数/拓扑 0 容差 + 预设浮点容差 + 能量守恒）
python3 -B tests/r8/audit_rigid_trajectory.py \
  --trace-a /path/to/mac_arm64.jsonl \
  --trace-b /path/to/nas_x86_64.jsonl \
  --mode cross-arch \
  --tol-pos 1e-6 \
  --tol-rot 1e-6 \
  --tol-vel 1e-5 \
  --tol-ang-vel 1e-5 \
  --tol-energy-rel 1e-4 \
  --check-energy elastic

# 4. 单一内置 Bevy、许可保留、纯模拟隔离、R8 包边界、双玩法消费、跨仓钉扎与全边单 simivo-core 离线审计
python3 -B tests/r8/audit_bevy_isolation.py \
  --engine-root /path/to/simivo \
  --game-root /path/to/simivo-rts \
  --expected-r5-sha 940c095b3b8c8ead8f212aabf9e6bd268aa17ef7 \
  --expected-r8-sha <r8-40-hex-sha> \
  --require-r8-pin \
  --verify-single-core \
  --tree-all /path/to/cargo-tree-all.txt \
  --tree-no-default /path/to/cargo-tree-no-default.txt \
  --tree-native /path/to/cargo-tree-native.txt \
  --dual-consumer simivo-scene:/path/to/simivo-rts/crates/match:/path/to/simivo/crates/scenes \
  --dual-consumer simivo-save:/path/to/simivo-rts/crates/match:/path/to/simivo/crates/scenes \
  --dual-consumer simivo-media:/path/to/simivo-rts/crates/match:/path/to/simivo/crates/scenes
```
