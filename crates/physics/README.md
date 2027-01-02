# simivo-physics

`simivo-physics`（`API_VERSION = 1`）是 Simivo 的确定性 2D 碰撞与空间查询引擎包，提供基础几何形状、64 位碰撞分层、重叠检测、接触计算、射线投射、线性扫掠（shape-cast）与运动学滑动查询。公开接口入口见 [`src/lib.rs`](src/lib.rs)。

## ABI v1 设计原则

- **完全独立于具体游戏与渲染**：不包含任何游戏玩法规则、单位类型、经济逻辑、渲染器、窗口系统或墙上时间（工作区 `clippy.toml` 禁止调用 `std::time::SystemTime::now`）。
- **极简依赖与内存安全**：仅依赖 Rust 标准库与 `serde`，全包强制 `#![forbid(unsafe_code)]`，不依赖 Bevy 或 GPU 后端。
- **只读并发与确定性**：`CollisionWorld` 的全部查询方法均以 `&self` 借用，结果与插入历史及宽相网格分桶布局无关，严格等价于按规范顺序执行的 `O(N)` 暴力扫描。

## 核心接口概览

| 类别 | 公开类型与函数 | 说明 |
|---|---|---|
| 数学与位姿 | `Vec2`、`Rot2`、`Pose2` | `f64` 2D 向量、显式 `(cos, sin)` 单位旋转与刚体位姿，查询期避免三角函数漂移 |
| 形状与碰撞体 | `Shape`、`Aabb`、`Collider`、`ColliderId`、`ColliderHandle` | 支持 `Circle`、`Box`（配合旋转位姿即 OBB）、`Capsule`、`Segment` 四种基础形状 |
| 分层与过滤 | `LayerMask`、`ColliderKind`、`CollisionFilter`、`QueryFilter` | 64 位无预设语义图层掩码；区分 `Solid` 与 `Sensor`；支持非对称过滤、`with_querier_layers` 对称过滤及 `excluding_handle` 排除 |
| 窄相与投射 | `shape_aabb`、`contains_point`、`closest_point`、`overlaps`、`contact`、`raycast_shape`、`sweep_shape` | 单形状级精确窄相、射线与线性扫掠求解 |
| 世界与运动学 | `CollisionWorld`、`DEFAULT_CELL_SIZE`、`slide_move`、`SlideConfig`、`SlideResult`、`PhysicsError` | 空间索引管理、批量/单次查询、确定性摘要 `digest()` 与防穿模运动学滑动 |

## 坐标、闭区间、容差与法线约定

- **坐标系**：采用宿主自定义的二维欧氏 `f64` 平面 `(x, y)`，可无损表示全部 `i32` 网格坐标，不假设 Y 轴朝上或朝下。
- **闭区间语义**：点包含（`dist^2 <= r^2`、`min <= p <= max`）、两两重叠（表面擦边返回 `depth == 0.0`）、射线区间 `[0.0, max_toi]` 与扫掠区间 `[0.0, 1.0]` 均为闭区间；闭区间内的精确切线与顶点擦碰均为确定性命中。
- **容差常量**：
  - `PARALLEL_EPSILON = 1e-12`：叉积分母低于该阈值时按平行处理。
  - `GEOMETRY_EPSILON = 1e-12`：二次判别式切线吸附与几何一致性容差。
  - `SWEEP_TOI_EPSILON = 1e-9`：迭代保守推进扫掠的收敛容差。
- **规范法线与初始重叠**：
  - 表面法线保持单位长度（`f64` 精度下 `|n| == 1.0`）。
  - `Contact` 发生完全同心或退化重叠且方向未定义时，规范分离法线固定为 `Vec2::X` `(1.0, 0.0)`，确保沿 `normal * depth` 平移可干净分离。
  - `InitialOverlapPolicy::ReportAtZero` 会在 `toi == 0.0` 报告初始重叠（`started_overlapping == true`）；对于 `RayHit`，此时 `point == ray.origin()` 且 `normal == Vec2::ZERO`。若设为 `InitialOverlapPolicy::Ignore`，则跳过 `toi == 0.0` 已重叠的碰撞体。

## 规范排序与状态摘要

- **重叠与接触查询**（`query_point`、`query_aabb`、`query_shape`、`query_contacts`）：严格按 `ColliderId` 升序返回。
- **射线与扫掠查询**（`raycast_first`、`raycast_all`、`sweep_first`、`sweep_all`、`cmp_ray_hits`、`cmp_sweep_hits`）：按规范化 `toi`（将 `-0.0` 归零为 `+0.0`）升序排序，相等时按 `ColliderId` 升序打破平局；保证 `*_first` 恒等于 `*_all` 的首元素。
- **两两重叠对**（`overlapping_pairs`）：严格按 `(a, b)` 升序且满足 `a < b`，`contact.normal` 由 `b` 指向 `a`。
- **确定性摘要**（`CollisionWorld::digest`）：基于 `world_generation` 与按 `ColliderId` 升序遍历的全部碰撞体计算 64 位 FNV-1a 摘要，不受插入/删除顺序与宽相分桶影响。

## 代际句柄 `ColliderHandle` 语义

- `ColliderHandle` 由 `world_generation: u64`（初始为 `1`，每次调用 `reset()` 递增）与打包 32 位槽代际和 32 位槽索引的 `ColliderId` 组成。
- 通过 `spawn` 复用已释放槽位时，该槽位的 32 位代际严格递增，避免旧句柄误操作或删除同一槽位的新碰撞体。
- 对已 `despawn` 或跨 `reset()` 失效的句柄调用 `get_handle`、`set_pose_handle`、`set_shape_handle`、`set_filter_handle`、`set_enabled_handle`、`despawn` 时，统一返回 `PhysicsError::StaleHandle { handle }`；`is_handle_valid` 返回 `false`。
- `QueryFilter::excluding_handle` 会同时比对 `world_generation` 与 `id`，因此过期句柄不会误排除槽位复用或世界重置后生成的新碰撞体。
- `clear()` 仅移除碰撞体而不递增 `world_generation`；`reset()` 移除全部碰撞体并递增 `world_generation`，一次性使此前签发的所有句柄失效。

## 示例程序

两个独立自校验示例位于 `examples/` 目录，涵盖纯引擎级空间查询与确定性运动学导航：

- [`examples/collision_queries.rs`](examples/collision_queries.rs)：演示 `LayerMask::single(0)` / `single(1)` / `single(2)` 多图层过滤、`ColliderKind::Solid` 与 `ColliderKind::Sensor`、对称与非对称 `QueryFilter`（`with_querier_layers`、`solids`、`sensors`、`excluding_handle`）、基于 `Ray::from_segment` / `raycast_first` / `raycast_all` 的动态插入/移动/禁用/删除遮挡体视线检测，以及 `despawn` 与 `reset()` 后的 `PhysicsError::StaleHandle` 校验。
- [`examples/corridor_sweep.rs`](examples/corridor_sweep.rs)：构建包含旋转 OBB `Box`、`Circle`、`Capsule`、`Segment` 障碍、传感器区与两个动态移动闸门的多通道场景，执行 120 步固定步长 `sweep_first` 与 `slide_move` 防穿模导航，并从全新 `CollisionWorld` 重放，校验 `world.digest()` 与最终 `Pose2` 逐位一致。

按照工作区集中构建节奏，待集成人完成本轮构建与验收后，可在仓库根目录运行：

```sh
cargo run -p simivo-physics --example collision_queries
cargo run -p simivo-physics --example corridor_sweep
```
