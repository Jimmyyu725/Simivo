# Simivo 通用导航公共契约（v1）

- Crate：`simivo-navigation`（路径 `crates/navigation`，统一由 `simivo::navigation` 与 `simivo::prelude` 重导出）
- 契约版本号：`NAVIGATION_API_VERSION = 1`
- 依赖边界：默认只依赖 `simivo-spatial` 与 Rust 标准库；可选的 `serde` 功能为导航数据提供序列化支持；`#![forbid(unsafe_code)]`，不依赖 `simivo-core`、Bevy、wgpu、壁钟或具体游戏类型，不含兵种、阵营、经济或战争迷雾规则。

## 1. 坐标、单位与代价

- 网格坐标：`Cell { x: i32, y: i32 }`，原点 `(0, 0)` 为左上/最小角，`+x` 向东，`+y` 向南，行主序索引 `y * width + x`；与 `simivo_spatial::Point` 互转。
- 网格尺寸：`GridSize { width, height }`，非零且 `width * height <= MAX_NAV_CELLS`（`simivo_spatial::MAX_BUCKETS - 1`，为多目标流场保留虚拟汇点）。
- 单元代价：`CellCost(u32)`；`0` 为不可通行（`CellCost::BLOCKED`），`1..=MAX_CELL_COST`（`1_000_000`）为进入该格的通行权重（默认 `CellCost::UNIT = 1`）。
- 连通拓扑（`Topology`）：
  - `FourWay`：四向正交，进入有效代价 `c` 的单步代价为 `c`。
  - `EightWayNoCornerCut`：八向且禁止切墙角（任一正交中间锚点受阻则禁斜走）；正交步 `10 * c`，对角步 `14 * c`。

## 2. 足迹与到达区域

- 静态/目标矩形足迹：`Footprint { origin: Cell, width: u16, height: u16 }`（非零宽高，左上锚点）。
- 代理体占位：`AgentFootprint { width: u16, height: u16 }`（默认 `1×1`）。锚点 `anchor` 可通行当且仅当覆盖的所有格均在边界内且可通行；进入代价取覆盖格的最大有效代价。
- 到达区域：`GoalRegion { footprint, reach }`，支持：
  - `ReachMetric::Exact`：`anchor == footprint.origin`
  - `ReachMetric::InsideFootprint`：`anchor` 落入 `footprint` 任一格（适用于疏散出口区）
  - `ReachMetric::Euclidean { radius }` / `Manhattan { radius }` / `Chebyshev { radius }`：代理足迹与目标足迹之间的最小轴对齐矩形间距满足对应度量。

## 3. 动态障碍差量与代际/版本失效

- `NavGrid` 维护静态底层代价、引用计数动态阻挡（`AddBlocker`/`RemoveBlocker`）、显式代价覆盖（`SetCostOverride`）与额外代价惩罚（`AddCostPenalty`/`RemoveCostPenalty`）。
- `NavGrid::apply_deltas(&[ObstacleDelta]) -> Result<DeltaReceipt, NavError>` 先全量校验再原子生效；仅当有效通行性或代价真正变化时递增 `NavRevision`，并返回 `dirty_bounds` 与 `changed_cells`。
- `NavEpoch { world_generation, grid_revision }` 绑定世界代际与网格修订；`NavGrid::reset_for_generation(next_gen)` 清空动态层并切换代际。旧代际的 `NavPath` 与 `FlowField` 会分别被 `validate_path` 与 `FlowField::status` 明确拒绝（`ReplanReason::WorldGenerationMismatch` / `FlowStatus::StaleGeneration`）。
- `InvalidationPolicy` 支持 `AnyGridChange`、`PathAffected { lookahead }` 与 `BlockedOnly { lookahead }`。

## 4. 可达性与失败原因

- 非法参数返回 `Err(NavError)`（越界、空目标、零预算、非法足迹、代际不匹配等）。
- 合法查询无路时返回 `Ok(PathOutcome::Unreachable { reason, epoch })`，显式区分：
  - `PathFailure::StartBlocked`
  - `PathFailure::GoalBlocked`
  - `PathFailure::Disconnected`
  - `PathFailure::BudgetExceeded { expanded }`
- `StartPolicy::AllowBlockedStart` 允许代理从被占起格走出至相邻可通行格（仍禁切角），且起格已满足目标时返回 `AlreadyAtGoal`。

## 5. 单点寻路、批量流场与群体槽位

- 单点/多目标寻路：`find_path(&NavGrid, &PathRequest, &mut PathScratch)`，复用 `PathScratch` 避免逐次分配；配合 `validate_path` 与 `replan_if_needed` 处理动态重规划。
- 批量流场：`FlowField::build(&NavGrid, &FlowSpec)` 复用 `simivo_spatial::RoadNetwork` / `RouteTree`，支持单目标与多出口，提供 `sample`、`sample_batch`（复用缓冲）与 `trace_path`，以及带代际/版本自动失效的 `FlowFieldCache`。
- 群体目标槽位：`assign_group_slots(&NavGrid, center, origins, topology, agent_footprint, tie_break)` 按连通分量分配互不重叠且可达的目标格，对输入顺序完全不变。起格被阻挡时遵循 `AllowBlockedStart` 语义经合法不切角邻格脱离至相邻分量；完全被围死或分量无剩余空槽时回退至原格并返回 `reachable = false`。

## 6. 局部群体避障与窄口/占格收敛

- 连续整数空间避障：`LocalAvoidance::solve` 与 `solve_on_grid` 复用 `simivo_spatial::PointGrid` 做半径邻域查询，受 `max_neighbors` 限制工作量，按 `(dist_sq, id)` 打破输入顺序依赖；重合位置按 `(min_id, max_id, coincident_salt)` 输出反向确定性推力；`solve_on_grid` 额外做分轴滑动防穿障碍。
- 离散网格人群解冲突：`resolve_grid_crowd(&NavGrid, &GridCrowdConfig, &[GridStepAgent], &mut Vec<GridStepDecision>)` 解决对向窄口互换（`Swap`）、单步让行/防双格抖动（参考 `prev_pos`）以及目标格被静止同伴占用时的临近落位（`SettleNearby`）或重规划触发（`Replan`）。

## 7. 确定性平局规则

- 全部算法零浮点、零哈希表遍历顺序依赖、零系统时钟读取。
- 路径与流场优先最小化 `(total_cost, hop_count)`，再按 `TieBreak` 决胜：
  - `TieBreak::RowMajor`（默认）：最小行主序邻格索引 `y * width + x`（四向 N, W, E, S；八向 NW, N, NE, W, E, SW, S, SE），与 `simivo_spatial::RoadNetwork::routes_to` 一致。
  - `TieBreak::CardinalClockwise`：顺时针正交优先 N, E, S, W（八向随后 NE, SE, SW, NW）。
- 单点 `find_path` 与 `FlowField::trace_path` 在相同 `TieBreak` 下给出逐格一致的最优路径。

## 8. 接入与示例

- 使用根包时，从 `simivo::navigation` 导入导航 API。直接依赖 `simivo-navigation` 时，从 `simivo_navigation` 导入。两种写法使用同一套实现，不需要额外的游戏仓库。
- [独立疏散示例](../crates/navigation/examples/evacuation.rs)在 48 × 32 的平面图上引导 80 名行人离开建筑。第 25 步封堵出口后，旧流场失效，代理需重新选择路径。
- [共享场景中的疏散救援](../crates/scenes/src/evacuation.rs)另有救援队、障碍物和余震事件。它使用相同的导航库，但不是上面的独立示例。[存档续跑](SCENES.md#resume-an-evacuation)使用这个场景。

在仓库根目录运行独立示例：

```sh
cargo run --locked -p simivo-navigation --example evacuation
```
