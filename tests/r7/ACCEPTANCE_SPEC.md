# Simivo 第七轮（R7）独立黑盒验收规范

> 本文档为 Simivo 第七轮（R7）通用引擎模块与双玩法消费接入的权威黑盒验收清单，由独立验证线（V01）维护，遵循仓库根 [AGENTS.md](../../AGENTS.md) 的通用引擎设计原则与集中构建节奏。

## 0. 适用范围与不可违背底线

1. **严格独立于《铁锈战争》（Rusted Warfare）**：即使从本机彻底移除《铁锈战争》及其所有衍生仓库、数据与研究资料，Simivo 引擎仍须独立开发、编译、测试与运行。`crates/`、`src/`、`Cargo.toml`、`Cargo.lock` 与依赖树中严禁出现任何 RW 引用、路径依赖、Git 依赖或拷贝标识符/素材。
2. **通用能力与游戏规则严格分层**：引擎提供通用接口与确定性算法（R7 定稿三大新 crate：`simivo-navigation` 位于 `crates/navigation`，仅依赖 `simivo-spatial` + `std`；`simivo-physics` 位于 `crates/physics`，仅依赖 `serde` + `std`；`simivo-ai` 位于 `crates/ai`，仅依赖 `std`；**三者均严格零依赖 `simivo-core`**；以及既有 `simivo-core`、`simivo-spatial` 等），具体游戏单位、数值、经济与战术（如《烬谷》的 `EmberBasin`、`Barracks`、`Credits`、`Ore`、`Hq`、`Rifle`、`AntiArmor`、`Artillery`、`Engineer`、`Turret`）严禁渗入通用引擎包。
3. **双玩法消费门禁**：每个 R7 新增通用引擎模块必须由**至少两种本质不同的玩法场景**通过公开 API 真实消费并验证（例如《烬谷》RTS 战局 + 非战斗/不同规则的引擎 Playground 或城市场景）；仅增减单位数量、换地图尺寸或换硬件配置不算第二种场景，注释提及、未调用的 `use` 占位或仅在 `#[cfg(test)]` 出现不算真实消费。
4. **禁止静默回退**：游戏仓接入引擎通用模块后，严禁保留手写替代逻辑作为静默回退（例如 `simivo-rts/crates/match/src/` 在引擎导航返回 `None`/`Err` 时回落到自写网格 BFS）。
5. **证据分级隔离**：静态审计、增量检查、自动化测试、无头端到端回放、原生窗口端到端五级证据必须严格分开记录，低级通过绝不冒充高级通过（详见第 5 节）。

---

## A. 通用导航与群体避障（Generic Navigation & Crowd Avoidance）

| 编号 | 验收项 | 黑盒输入与场景条件 | 预期行为与通过判据 | 典型反例 / 失败条件 |
| :--- | :--- | :--- | :--- | :--- |
| **A1** | **常规寻路与确定性** | 静态障碍 + 可通行地形；覆盖 `size = 1..=3` 目标占地与 `reach >= 0` 接近半径 | 返回合法最短路径（不含起点），相邻步连通且无穿障；同输入跨次/跨进程输出逐项一致，平局按确定性规则打破 | 穿墙、越界、含起点导致首步空转、依赖哈希随机迭代顺序导致跨进程抖动 |
| **A2** | **不可达终点区分** | 终点被墙体/地形完全包围、位于越界坐标或 `reach = 0` 且终点不可通行 | 明确区分「不可达（`None` / `Unreachable`）」与「已在到达范围内（`Some([])` / `Arrived`）」；不崩溃、不死循环、不静默传送，按调用方策略有限等待或中止 | 将不可达静默当成已到达、陷入无限重算卡死、触发手写 BFS 静默回退 |
| **A3** | **窄口拥堵与防死锁** | 多实体（双向对冲或大编队）同时穿越 1 格宽/窄通道隘口 | 形成可预测的确定性通行秩序；无长期对顶死锁、无原地左右震荡（活锁）、无实体重叠占格或越墙瞬移；全员在有限步数内完成穿越或按确定性规则让位 | 两单位互卡超过上限步数仍无进展、重叠入同一独占格、吞掉移动指令 |
| **A4** | **友军占格目标恢复** | 目标格已被静止或移动中的友军单位占据（直接针对 R6 已知滞留问题） | 触发确定的恢复路径（如重分配附近合法落点、局部让位/绕行或有界等待后干净收敛），不违反占格约束，不在目标旁无限卡死 | 单位无限期停在友军身旁反复重试失败且既不到达也不收敛 |
| **A5** | **动态建筑重规划与拆除恢复** | 单位沿既定路线行进期间，在路径上新增建筑/动态障碍；随后再拆除该障碍 | 障碍落成后，下一次有效重规划及时绕开新障碍且不穿模；障碍拆除后，新规划或后续重规划恢复更短直达路线，无残影障碍 | 缓存路径未失效导致撞墙/穿建筑；拆除后残留幽灵占格导致永久绕远 |
| **A6** | **战争迷雾不泄露（孪生世界对拍）** | 构造两组仅在「未观测迷雾区内的敌方建筑/单位布局」不同的孪生世界，执行相同指令序列 | 直到单位视野实际观测到隐藏障碍前，两世界的寻路结果、移动轨迹、步序优先级与到达时刻逐拍一致；进入视野/邻格物理碰撞复核仅发生在可见或邻格边界 | 未见敌方建筑时路径提前绕行、耗费/优先级受未见单位数量或顺序影响 |
| **A7** | **双消费与反回退门禁** | (1) 《烬谷》用引擎公共 `simivo-navigation`（`crates/navigation`）替换自有 `route.rs` 并跑完开局→胜负结算；(2) Playground 或非战斗场景消费同一 `simivo-navigation` crate | `audit_independence.py` 双消费、反回退与 `verify_single_core` 检查通过（`simivo-navigation` 仅依赖 `simivo-spatial` + `std`，零依赖 `simivo-core`）；《烬谷》全流程经济、建造、交战、胜负与双进程回放通过；第二场景可独立编译运行并产生可验证导航轨迹 | `crates/match/src/` 仍留手写网格 BFS 或在引擎返回 `None`/`Err` 时回退自写寻路；`simivo-navigation` 误引入 `simivo-core`；第二场景仅为未调用 API 的空依赖 |

---

## B. 碰撞查询与物理（Collision Queries & Physics）

| 编号 | 验收项 | 黑盒输入与场景条件 | 预期行为与通过判据 | 典型反例 / 失败条件 |
| :--- | :--- | :--- | :--- | :--- |
| **B1** | **碰撞层与掩码过滤** | 多个形状挂载不同 `layer` 位与 `mask` 位（如地形/静态建筑/地面单位/空中/传感器），执行重叠查询、扫掠查询与射线检测 | 严格遵守层/掩码过滤语义（含单向/双向约束定义明确）及自身排除（self-exclusion）；API 不硬编码任何具体游戏单位或阵营类型 | 掩码过滤失效、自身误命中自身、引擎层写死 `Barracks`/`Tank` 等业务枚举 |
| **B2** | **相切与擦边边界** | 形状外边界恰好相切（距离等于半径和/边对齐）、射线刚好擦过顶点或两斜对角阻挡物夹缝 | 对相切包含/排除及双角封堵规则有明确一致的数学契约（如单角擦过可通、双角相邻阻挡封口），边界行为确定且不因浮点微小误差跨平台漂移 | 同一相切输入在相邻步或不同平台时而命中时而穿透、双角夹缝漏射线 |
| **B3** | **初始重叠与退化输入** | 起点已在实体内部发起射线/扫掠；零半径/负半径/零尺寸包围盒；零长度射线；`NaN`、`±Inf`、极值/越界坐标 | 所有退化与非法输入均返回明确错误或文档定义的确定性结果（例如初始重叠返回 `t = 0` 且法线定义清晰，非法数值被拒绝），绝不 `panic`、除零、死循环或产生 `NaN` 状态污染 | `NaN` 传播污染整个空间索引、零长度射线除零崩溃、初始重叠漏检 |
| **B4** | **射线检测与视线遮挡（LOS）** | 多障碍排布下执行最近命中（first-hit）、穿透全部命中（all-hits）与两点 LOS 遮挡判定 | 最近命中严格返回最小合法 `t` 与正确命中实体/法线；等距平局按确定性句柄序稳定排序；与地图/建筑视线遮挡规则等价一致，无越障误判 | 返回非最近遮挡体、等距命中顺序随机、穿过薄墙或漏检端点之间障碍 |
| **B5** | **动态增删改一致性** | 运行中高频新增、移动、缩放、移除碰撞体，随后执行区域重叠与射线查询 | 索引更新后立即可见；移除后的碰撞体在广相与窄相均彻底清除，绝不残留幽灵碰撞体；批量更新与逐个更新状态等价 | 移动后旧位置仍命中、删除后仍触发重叠/射线命中、广相桶泄漏导致性能劣化 |
| **B6** | **确定性定步长与陈旧句柄拒绝** | 连续定步长推进、实体销毁后重用槽位、跨世代（generation）重置世界 | 同输入跨进程定步长状态哈希逐拍一致；销毁或旧世代句柄在查询/修改/移除接口中被确定性拒绝，绝不误操作新实体；批量查询结果与内部哈希表顺序无关 | 槽位复用后旧句柄误删新碰撞体、定步长状态跨进程漂移 |
| **B7** | **依赖边界与 Rapier 兼容性/回放评估门禁** | 审计 `simivo-physics`（`crates/physics`）依赖边界；若另行开展刚体 Rapier 小范围评估，核查其依赖图、特性隔离与跨进程逐步回放 | (1) `simivo-physics` 正常依赖严格限定为 `serde` + `std`、**零依赖 `simivo-core`**，`Cargo.lock` 与 `cargo tree` 无外部 Bevy/RW/Git 依赖，不污染 `--no-default-features` 最小构建，遵守工作区 `unsafe_code = "forbid"` 策略；(2) 若评估 Rapier，双独立进程逐步状态哈希须 100% 一致，未过此门禁不得合入主通用模块 | `simivo-physics` 引入 `simivo-core` 或非预期外部依赖、破坏无默认特性边界、引入不可复现浮点漂移 |

---

## C. 通用 AI 框架（Generic AI Framework）

| 编号 | 验收项 | 黑盒输入与场景条件 | 预期行为与通过判据 | 典型反例 / 失败条件 |
| :--- | :--- | :--- | :--- | :--- |
| **C1** | **迷雾受限感知与孪生世界一致** | AI 仅接收当前可见公开快照；构造两份仅在迷雾未见区域存在差异（敌方位置/建造/队列/指令不同）的孪生世界 | 两世界在每个决策拍输出的决策与指令序列逐拍、逐字段完全一致；AI 内部及调试输出不持有/不暴露超出可见快照的全局真值或隐藏敌方句柄 | AI 直接读取世界真值、对未见敌军提前转向或改变队列顺序、日志泄露隐藏实体 ID |
| **C2** | **有限状态机（FSM）转换与钩子** | 多状态转换图，含守卫条件（guard）、同状态重入、同一拍多转移同时满足 | 生命周期钩子严格按 `on_exit` → 状态切换 → `on_enter` → `on_tick` 确定性顺序触发；多守卫同时成立时按显式优先级而非哈希顺序决断；不允许静默跳过退出钩子 | 转移时漏调 `on_exit` 或重复调 `on_enter`、多转移竞争结果不确定 |
| **C3** | **行为树（BT）优先级打断与子树中止清理** | 低优先级分支处于 `Running`（持有临时目标/计时器/预留槽位）时，高优先级条件分支在后续拍成立并抢占执行 | 抢占发生当拍，按确定性顺序对所有活跃的低优先级子树及子节点执行 `on_abort` / 清理钩子，彻底释放其内部运行态；后续回到该低优先级分支时从干净初始状态重入 | 被抢占子树残留 `Running` 游标或资源锁、未触发中止清理导致逻辑错乱 |
| **C4** | **基于 Tick 的记忆 TTL、重观测清鬼影与世代重置清理** | 观测到目标后移出视野：(1) 经过精确 `TTL` 拍；(2) 目标移动至新格并被重新观测；(3) 观测原格已空；(4) 发生 `generation` 递增或 `tick` 回退 | (1) 记忆过期严格按模拟 `tick` 计数（绝不读取墙钟 `SystemTime`/`Instant`）；(2) 观测到原格为空立即清除旧报告；(3) 同实体在新位置被重新观测时旧位置鬼影立即清除；(4) 世代重置或时钟回退清空全部历史记忆 | 使用真实时间导致回放不可复现、目标移走后原位残留鬼影、重开新局继承上一局敌人位置 |
| **C5** | **陈旧 ID 拒绝** | AI 或外部输入提交携带已阵亡实体 ID、旧世代（`generation` 不匹配）ID、不存在 ID 或对方阵营 ID 的指令 | 执行层与回执日志明确返回 `ok: false` 与非空错误码且 `id: null`，世界状态无副作用；`audit_replay_diff.py` 审计回执日志 0 违规 | 旧世代或已阵亡 ID 被接受为 `ok: true`、错误码与 `ok` 矛盾、拒绝回执仍分配了新 ID |
| **C6** | **输入快照顺序无关性** | 对同一拍的可见实体列表、目击事件列表或接触列表做任意排列（shuffle / reverse）后输入 AI 感知与决策器 | 无论输入切片顺序如何打乱，内部记忆表、选定目标、生成指令列表均与原序逐字节一致 | 依赖输入顺序或 `HashMap` 遍历顺序导致打乱输入后输出不同指令 |
| **C7** | **引擎层与策略层边界 + 双场景验证** | 审计通用 `simivo-ai`（`crates/ai`）crate 及至少两个消费场景（如《烬谷》指挥官 + 引擎内非 RTS 玩法场景） | `simivo-ai` 严格仅依赖 `std`（零依赖 `simivo-core` 与任何外部 crate），仅含通用状态机/行为树/黑板/感知记忆原语，零游戏兵种/经济/战术硬编码；双玩法场景均通过 `audit_independence.py` 真实消费检查 | 在 `simivo-ai` 中出现 `Barracks`/`Ore`/`Commander` 专属策略、引入 `simivo-core`/外部依赖或第二场景为空壳 |

---

## D. 跨进程回放、版本管理与溯源审计（Cross-process Replay, Versioning & Provenance）

| 编号 | 验收项 | 验收手段与硬性判据 | 自动化工具 |
| :--- | :--- | :--- | :--- |
| **D1** | **跨进程录制与独立重放对拍** | 录制进程与重放进程必须为不同 PID 的独立进程且输入/输出非同一文件；逐行逐字段比对（支持 `simivo-scenes` CSV 与 `ember-host` JSONL），一旦分叉精确报告**首个分叉点**（行号、step、tick、generation、字段名、A/B 值与原始行）；空轨迹或长度不一致（即使共同前缀全同）一律判失败 | `audit_replay_diff.py` |
| **D2** | **规则版本隔离与旧基线不可变** | 引擎场景回放兼容 `SIMIVO-REPLAY/1`、`SIMIVO-REPLAY/2` 及 R7 新增规则/版本；游戏仓保持 `VisibleView.version = 1` 兼容，离线 `tape.jsonl` 文件头与 `summary.json` 必须使用 `format = "ember-basin-r7"` 与 `rules = "ember-basin-r7-v1"`，严格拒绝 R6 `"ember-basin"` 重标或混用；已冻结的 R5 / R6 历史回放证据与基准文件原样保留、不得改写，须通过 SHA-256 清单逐文件核对 | `audit_replay_diff.py --ember-r7 --evidence-manifest` |
| **D3** | **防篡改负例门禁** | 必须能检测并拒绝以下全部负例：(1) 中间帧被篡改但末帧状态/哈希完全一致；(2) 修改文件头版本/规则名并重算末尾 `END` 校验和企图重标旧录像，或将 R6 `"ember-basin"` 与 R7 `"ember-basin-r7"` / `"ember-basin-r7-v1"` 混用/重标；(3) 截断归档或末尾夹带多余字节；(4) 轨迹长度不一致或空轨迹；(5) 回执日志中旧世代/已阵亡/重复分配 ID 被接受为 `ok: true`；(6) R5/R6 基线证据被改动或缺失 | `audit_replay_diff.py` + `test_r7_auditors.py` |
| **D4** | **候选版本、双软链钉扎与单核溯源审计** | 核实引擎与游戏候选 Git SHA；核实游戏仓双软链钉扎约定：保留 `.engine` → R5 `940c095` + `tools/engine.sha256` 校验，并新增 `.engine-r7` → 冻结 R7 引擎候选 + `tools/r7-modules.sha256` 校验；核实构建产物二进制 SHA-256 运行前后未变化；解析 `Cargo.lock` 与 `cargo tree` 输出，执行 `verify_single_core` 断言**全依赖图恰好只解析出一个 `simivo-core` 且来源于 `.engine/crates/core`**，同时 `simivo-navigation`、`simivo-physics`、`simivo-ai` 均零依赖 `simivo-core`、零 RW/未授权 `git+`/越界路径依赖 | `audit_independence.py --verify-single-core` |
| **D5** | **双消费与反回退静态门禁** | 对每个 R7 通用公开 crate 执行双消费检查（`Cargo.toml` 正常依赖 + 生产代码真实 API 调用，剔除注释、占位导入与仅测试调用）；对 `simivo-rts/crates/match/src/` 执行反回退检查，确认无手写网格 BFS 与 `None`/`Err` 静默回退链路 | `audit_independence.py` |

---

## E. 五级证据严格分层规范

所有验收报告与放行结论必须按以下五个层次分别列明通过与否，**严禁用前一级通过推断或替代后一级**：

| 层级 | 名称 | 涵盖内容 | 不可替代声明 |
| :--- | :--- | :--- | :--- |
| **L1** | **静态审计（Static Audit）** | `audit_independence.py`、`audit_replay_diff.py`、文档与清单校验、`git status`/SHA/软链核查 | 仅证明源码边界、依赖与数据格式合规，不证明代码能编译或运行正确 |
| **L2** | **编译检查（Compile Check）** | 集成人按批执行 `python3 tools/round.py check <packages>` / `--workspace` | 仅证明类型检查通过，不证明单元测试或运行行为正确 |
| **L3** | **自动化测试（Automated Tests）** | `python3 tools/round.py final`（含 `fmt`、`clippy -D warnings`、`cargo test`、doc test、无默认特性构建与 Release 产物）、`python3 -B -m unittest` | 单元测试和单进程断言通过，不等于跨进程真实回放或完整对局无分叉 |
| **L4** | **无头端到端（Headless E2E）** | 使用同一轮 Release 产物在独立进程间执行完整场景/完整战局录制与重放、孪生迷雾对拍、离线回执与经济/胜负核对 | 不代表原生图形窗口、Metal/Vulkan 呈现或高刷回调覆盖正常 |
| **L5** | **原生窗口端到端（Native Window E2E）** | 真实打包产物（核对二进制/签名 CDHash）在可见物理窗口下跑通输入、重开、胜负与呈现帧率/有效回调覆盖核验 | 须独立于性能压测或遮挡窗口单独取证；退出码 0 不替代有效呈现覆盖检查 |

---

## F. R7 审计工具调用入口

所有工具位于 `tests/r7/`，仅依赖 Python 3 标准库（3.11+），执行时建议使用 `python3 -B` 避免生成字节码缓存：

```bash
# 1. 运行审计工具全量自测（含全部正向与对抗负例）
python3 -B -m unittest discover -s tests/r7 -v

# 2. 独立性、边界泄漏、双消费、反回退、单 simivo-core 与双软链溯源审计
python3 -B tests/r7/audit_independence.py \
  --engine-root /path/to/simivo \
  --game-root /path/to/simivo-rts \
  --expected-engine-sha 940c095b3b8c8ead8f212aabf9e6bd268aa17ef7 \
  --expected-r7-sha <r7-40-hex-sha> \
  --require-r7-pin \
  --cargo-tree /path/to/cargo-tree.txt \
  --verify-single-core \
  --dual-consumer simivo-navigation:/path/to/simivo-rts/crates/match:/path/to/simivo/crates/scenes \
  --dual-consumer simivo-physics:/path/to/simivo-rts/crates/match:/path/to/simivo/crates/scenes \
  --dual-consumer simivo-ai:/path/to/simivo-rts/ai:/path/to/simivo/crates/scenes \
  --check-anti-fallback

# 3. 跨进程轨迹首分叉比对、R7 游戏录像格式校验、归档防篡改、回执旧世代核查与 R5/R6 基线哈希校验
python3 -B tests/r7/audit_replay_diff.py \
  --trace-a /path/to/run1/tape.jsonl \
  --trace-b /path/to/run2/tape.jsonl \
  --jsonl-tape /path/to/run1/tape.jsonl \
  --jsonl-summary /path/to/run1/summary.json \
  --ember-r7 \
  --evidence-manifest /path/to/r5-r6-baselines.json
```
