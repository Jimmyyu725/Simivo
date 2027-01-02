# simivo-physics

`simivo-physics`（碰撞查询 `API_VERSION = 1`；刚体动力学 `RIGID_BODY_API_VERSION = 1`；快照格式 `PHYSICS_SNAPSHOT_VERSION = 1`）是 Simivo 的确定性 2D 碰撞查询与刚体动力学引擎包，提供基础几何形状、64 位碰撞分层、重叠检测、接触计算、射线投射、线性扫掠（shape-cast）、运动学滑动、2D 刚体求解、碰撞/传感器事件、休眠唤醒与原子快照回放。公开接口入口见 [`src/lib.rs`](src/lib.rs)。

## ABI v1 设计原则

- **完全独立于具体游戏与渲染**：不包含任何游戏玩法规则、单位类型、经济逻辑、渲染器、窗口系统或墙上时间（工作区 `clippy.toml` 禁止调用 `std::time::SystemTime::now`）。
- **极简依赖与内存安全**：仅依赖 Rust 标准库与 `serde`，全包强制 `#![forbid(unsafe_code)]`，不依赖 Bevy、GPU 或音频后端。
- **内置 Bevy 复用核查**：经核查仓库内置 Bevy 源码（见 [`BEVY.md`](../../BEVY.md) 与 [开发进度表](../../simivo-progress.md)），内置 `bevy_shape` 仅包含基础包围体相交与 2D 射线，不提供 2D 刚体动力学、多点接触流形、序贯冲量约束求解或确定性休眠/快照能力；因此 `simivo-physics` 在保持零重型外部依赖与纯模拟边界的前提下独立实现 2D 刚体求解层。
- **只读并发与确定性**：`CollisionWorld` 的全部查询方法均以 `&self` 借用，结果与插入历史及宽相网格分桶布局无关，严格等价于按规范顺序执行的 `O(N)` 暴力扫描；`PhysicsWorld` 在此基础上保证固定步长刚体步进与跨架构逐拍零容差一致。

## R7 碰撞与空间查询接口概览

| 类别 | 公开类型与函数 | 说明 |
|---|---|---|
| 数学与位姿 | `Vec2`、`Rot2`、`Pose2` | `f64` 2D 向量、显式 `(cos, sin)` 单位旋转与刚体位姿，查询期避免三角函数漂移 |
| 形状与碰撞体 | `Shape`、`Aabb`、`Collider`、`ColliderId`、`ColliderHandle` | 支持 `Circle`、`Box`（配合旋转位姿即 OBB）、`Capsule`、`Segment` 四种基础形状 |
| 分层与过滤 | `LayerMask`、`ColliderKind`、`CollisionFilter`、`QueryFilter` | 64 位无预设语义图层掩码；区分 `Solid` 与 `Sensor`；支持非对称过滤、`with_querier_layers` 对称过滤及 `excluding_handle` 排除 |
| 窄相与投射 | `shape_aabb`、`contains_point`、`closest_point`、`overlaps`、`contact`、`raycast_shape`、`sweep_shape` | 单形状级精确窄相、射线与线性扫掠求解 |
| 世界与运动学 | `CollisionWorld`、`DEFAULT_CELL_SIZE`、`slide_move`、`SlideConfig`、`SlideResult`、`PhysicsError` | 空间索引管理、批量/单次查询、确定性摘要 `digest()` 与防穿模运动学滑动 |

## R8 2D 刚体动力学、事件、休眠与原子快照

R8 在完全兼容 R7 碰撞查询 ABI 的基础上，新增纯 Rust 确定性 2D 刚体动力学子系统：

| 模块 | 公开类型与接口 | 说明 |
|---|---|---|
| 刚体与材质（[`src/body.rs`](src/body.rs)） | `BodyId`、`BodyHandle`、`BodyType`、`RigidBodyDesc`、`RigidBody`、`MassProperties`、`Material`、`CombineRule` | 支持 `Static`、`Kinematic`、`Dynamic` 三类刚体；支持按形状与密度自动推导质量/转动惯量（`from_shape`）、显式质量（`from_mass_and_shape`）、自定义惯量（`custom`）及旋转锁定；`Material` 区分动摩擦 `friction` 与静摩擦 `static_friction`、弹性恢复系数 `restitution` 与可交换合并规则（`Max > Multiply > Min > Average`） |
| 接触流形（[`src/manifold.rs`](src/manifold.rs)） | `ContactManifold`、`ManifoldPoint`、`contact_manifold` | 1–2 点确定性 2D 接触流形（含 `Box-Box`、`Box-Segment`、`Box-Capsule` 等 Sutherland-Hodgman 边裁剪），按 `feature_id` 升序排列，支撑多箱稳定静置堆叠 |
| 约束求解与事件（[`src/solver.rs`](src/solver.rs)） | `SolverConfig`、`StepReport`、`CollisionEvent`、`CollisionEventKind`、`SensorEvent`、`SensorEventKind` | 确定性序贯冲量（Sequential Impulse / PGS）速度约束与非线性位置稳定（`slop`、`baumgarte`、`restitution_threshold`）；按 `(a, b)`（`a < b`）规范输出 `Started` / `Persisted` / `Ended` 碰撞事件（附 `total_normal_impulse` 与 `total_tangent_impulse`）及按 `(sensor, other)` 排序的 `Entered` / `Persisted` / `Exited` 传感器事件 |
| 刚体世界（[`src/physics_world.rs`](src/physics_world.rs)） | `PhysicsWorld`、`DEFAULT_FIXED_DT`（`0.02` s / 50 Hz） | 统一管理刚体增删、代际 `BodyHandle` 校验、`set_kinematic_target*` 运动学驱动、`apply_force*` / `apply_torque*` / `apply_impulse*`、`step` / `step_fixed`、同步只读 `CollisionWorld` 空间查询透传、`digest()` 与 `format_trace_rows()` |
| 休眠与唤醒 | `SolverConfig::allow_sleep`、`wake_body*`、`set_sleeping*`、`RigidBody::sleeping` / `sleep_timer` | 线速度与角速度连续低运动满 `sleep_time_threshold` 后自动休眠；施加力/冲量、运动学扰动或外部撞击立即唤醒静止堆叠，恢复全链路接触求解 |
| 原子快照（[`src/snapshot.rs`](src/snapshot.rs)） | `PhysicsSnapshot`、`PHYSICS_SNAPSHOT_VERSION`、`SnapshotErrorKind`、`PhysicsWorld::snapshot` / `from_snapshot` / `restore` | 版本化自校验快照，完整保存刚体位姿/速度/待施加力、槽池代际与活跃接触/传感器集合；实现 `serde::Serialize` + `Deserialize`，`restore` 校验失败时原子回滚不污染当前世界，恢复后零多余事件、逐拍零容差续跑 |

### 零容差跨架构确定性保障（0-Tolerance Cross-Arch Determinism）

- **零平台 `libm` 三角函数依赖**：[`src/math.rs`](src/math.rs) 内置纯 IEEE-754 `f64` 多项式实现的 `det_sin_cos`（范围归约至 `[-pi/4, pi/4]` 配合 15/16 阶无 FMA Horner 多项式）与 `det_atan2`（23 阶奇 Taylor 多项式），消除 Mac arm64 与 Linux x86_64 之间 `libm` 末位 ULP 漂移。
- **规范化数值与容器**：所有 `-0.0` 统一规范为 `+0.0`；全包零 `HashMap`/`HashSet`，全部遍历与求解严格按 `BodyId` / `ColliderId` 升序；全包零 `unsafe`。
- **跨机逐拍轨迹对拍**：`PhysicsWorld::format_trace_rows()` 按跨架构验收标准输出 11 列 CSV（`step,body_id,px,py,rot,vx,vy,ang_vel,sleeping,contacts,digest`），可直接用于 arm64 ↔ x86_64 逐拍零容差比对。

## 坐标、闭区间、容差与法线约定

- **坐标系**：采用宿主自定义的二维欧氏 `f64` 平面 `(x, y)`，可无损表示全部 `i32` 网格坐标，不假设 Y 轴朝上或朝下；重力由 `PhysicsWorld` 显式传入 `Vec2`。
- **闭区间语义**：点包含（`dist^2 <= r^2`、`min <= p <= max`）、两两重叠（表面擦边返回 `depth == 0.0`）、射线区间 `[0.0, max_toi]` 与扫掠区间 `[0.0, 1.0]` 均为闭区间；闭区间内的精确切线与顶点擦碰均为确定性命中。
- **容差常量**：
  - `PARALLEL_EPSILON = 1e-12`：叉积分母低于该阈值时按平行处理。
  - `GEOMETRY_EPSILON = 1e-12`：二次判别式切线吸附与几何一致性容差。
  - `SWEEP_TOI_EPSILON = 1e-9`：迭代保守推进扫掠的收敛容差。
- **规范法线与初始重叠**：
  - 表面法线保持单位长度（`f64` 精度下 `|n| == 1.0`）。
  - `Contact` / `ContactManifold` 发生完全同心或退化重叠且方向未定义时，规范分离法线固定为 `Vec2::X` `(1.0, 0.0)`，确保沿 `normal * depth` 平移可干净分离。
  - `InitialOverlapPolicy::ReportAtZero` 会在 `toi == 0.0` 报告初始重叠（`started_overlapping == true`）；对于 `RayHit`，此时 `point == ray.origin()` 且 `normal == Vec2::ZERO`。若设为 `InitialOverlapPolicy::Ignore`，则跳过 `toi == 0.0` 已重叠的碰撞体。

## 规范排序与状态摘要

- **重叠与接触查询**（`query_point`、`query_aabb`、`query_shape`、`query_contacts`）：严格按 `ColliderId` 升序返回。
- **射线与扫掠查询**（`raycast_first`、`raycast_all`、`sweep_first`、`sweep_all`、`cmp_ray_hits`、`cmp_sweep_hits`）：按规范化 `toi`（将 `-0.0` 归零为 `+0.0`）升序排序，相等时按 `ColliderId` 升序打破平局；保证 `*_first` 恒等于 `*_all` 的首元素。
- **两两重叠对与刚体事件**：`overlapping_pairs` 与 `CollisionEvent` 严格按 `(a, b)` 升序且满足 `a < b`，`normal` 由 `b` 指向 `a`；`SensorEvent` 严格按 `(sensor, other)` 升序。
- **确定性摘要**（`CollisionWorld::digest` / `PhysicsWorld::digest`）：基于世界代际、步号与按 ID 升序遍历的全部对象状态计算 64 位 FNV-1a 摘要，不受插入/删除顺序与宽相分桶影响。

## 代际句柄语义（`ColliderHandle` / `BodyHandle`）

- `ColliderHandle` 与 `BodyHandle` 均由 `world_generation: u64`（初始为 `1`，每次调用 `reset()` 递增）与打包 32 位槽代际和 32 位槽索引的 ID 组成。
- 通过 `spawn` / `spawn_body` 复用已释放槽位时，该槽位的 32 位代际严格递增，避免旧句柄误操作或删除同一槽位的新实体。
- 对已 `despawn` / `despawn_body` 或跨 `reset()` 失效的句柄调用 `*_handle` 方法时，统一返回 `PhysicsError::StaleHandle { handle }` 或 `PhysicsError::StaleBodyHandle { handle }`；`is_handle_valid` 返回 `false`。
- `QueryFilter::excluding_handle` 会同时比对 `world_generation` 与 `id`，因此过期句柄不会误排除槽位复用或世界重置后生成的新碰撞体。
- `clear()` 仅移除实体而不递增 `world_generation`；`reset()` 移除全部实体并递增 `world_generation`（`PhysicsWorld::reset` 同时将 `tick` 归零），一次性使此前签发的所有句柄失效。

## 隔离评估小试现状（`spikes/rapier-eval`）

- 位于 [`spikes/rapier-eval/README.md`](spikes/rapier-eval/README.md) 的 `simivo-rapier-eval` 仍保持独立 `[workspace]` 并被根 `Cargo.toml` 显式 `exclude`，不进入主工作区与根 `Cargo.lock`，不向 `simivo-physics` 或 `simivo-scenes` 注入任何外部物理求解依赖。
- 当前 Simivo R8 主线采用 `simivo-physics` 内置纯 Rust `f64` 确定性 2D 刚体求解器；`spikes/rapier-eval` 仅作为历史技术评估与外部参照留存。

## 示例程序

### R7 空间查询与运动学滑移示例

- [`examples/collision_queries.rs`](examples/collision_queries.rs)：演示 `LayerMask::single(0)` / `single(1)` / `single(2)` 多图层过滤、`ColliderKind::Solid` 与 `ColliderKind::Sensor`、对称与非对称 `QueryFilter`（`with_querier_layers`、`solids`、`sensors`、`excluding_handle`）、动态遮挡体视线检测，以及 `despawn` 与 `reset()` 后的 `PhysicsError::StaleHandle` 校验。
- [`examples/corridor_sweep.rs`](examples/corridor_sweep.rs)：构建包含旋转 OBB `Box`、`Circle`、`Capsule`、`Segment` 障碍、传感器区与两个动态移动闸门的多通道场景，执行 120 步固定步长 `sweep_first` 与 `slide_move` 防穿模导航，并校验全新 `CollisionWorld` 重放逐位一致。

### R8 双玩法 2D 刚体动力学验收示例

以下两个独立玩法场景分别在完全不同的物理机制下复用同一套 `PhysicsWorld` 公开接口，均支持 `--seed <u64>`（默认 `1380930894` / `0x524F554E`）与 `--dump-trace <PATH>` 导出 11 列跨架构对拍 CSV：

- [`examples/rescue_push.rs`](examples/rescue_push.rs)：**玩法场景 1 — 俯视推动与救援协同**（配套集成测试 [`tests/gameplay_rescue_push.rs`](tests/gameplay_rescue_push.rs)），验证零重力阻尼平面上的动态推挤、运动学安全门开合、射线/扫掠通道净空验证、接触/传感器事件与断点快照零容差续跑。
- [`examples/warehouse_knockdown.rs`](examples/warehouse_knockdown.rs)：**玩法场景 2 — 侧视仓储装卸与投射物击倒**（配套集成测试 [`tests/gameplay_warehouse_knockdown.rs`](tests/gameplay_warehouse_knockdown.rs)），在 `gravity = (0.0, -9.81)` 下运行 `500` 步（20 ms 固定步长）：
  - 3 层静态地面货箱塔稳定静置并自动休眠；
  - 运动学叉车（`BodyType::Kinematic` + `set_kinematic_target_handle`）平滑垂直抬升并靠摩擦力横向搬运货物至上层装卸平台，触发上层装卸区 `SensorEventKind::Entered`；
  - 非对称图层过滤弹道球体（`restitution = 0.75`、`friction = 0.2`，排除 `LAYER_FORKLIFT`）直接穿透停驻叉车零碰撞，偏心撞击唤醒全部 3 层休眠货箱并施加显著角速度倾倒至落物区传感器；
  - 第二枚高弹性小球（`restitution = 0.85`）在 `tick = 320` 撞击右侧挡墙高速回弹，随后全部货箱与球体在摩擦与阻尼下平稳重新休眠；
  - 在 `tick = 120`（`PhysicsWorld::from_snapshot`）与 `tick = 250`（`PhysicsWorld::restore`）两个切点完成至 `tick = 500` 的零容差续跑校验。

按照工作区集中构建节奏，待集成人完成本轮构建与验收后，可在仓库根目录运行：

```sh
cargo run -p simivo-physics --example collision_queries
cargo run -p simivo-physics --example corridor_sweep
cargo run -p simivo-physics --example rescue_push -- --seed 1380930894
cargo run -p simivo-physics --example warehouse_knockdown -- --seed 1380930894
cargo run -p simivo-physics --example warehouse_knockdown -- --seed 1 --dump-trace /tmp/warehouse-seed1.csv
```
