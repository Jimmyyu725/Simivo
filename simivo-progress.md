# Simivo 引擎开发进度

最近更新：2027-01-03

🟢 已具备　·　🔵 开发或验收中　·　🟡 部分完成　·　🔴 待开发或待封装　·　⚪ 暂缓

| 引擎系统 | 完成情况 |
| --- | --- |
| 核心调度器 | 🟢 已具备 |
| ECS 实体系统 | 🟢 已具备（基于 Bevy） |
| 多线程调度 | 🟢 已具备基础能力 |
| 大规模实体模拟 | 🟢 已具备 |
| GPU 渲染 | 🟢 已具备基础能力 |
| 大世界坐标系统 | 🟢 已具备 |
| 轨道力学 | 🟢 已具备 |
| 行星地形 | 🟡 部分完成 |
| 通用导航系统 | 🟢 已具备基础能力（2D 网格寻路、流场与群体避障） |
| 通用物理系统 | 🟢 已具备基础能力（2D 碰撞查询、滑移、确定性刚体动力学与跨架构快照） |
| 通用 AI 框架 | 🟢 已具备基础能力（感知、记忆、FSM 与行为树） |
| 场景管理 | 🟢 已具备基础能力（原子切场、代际隔离与内置 Bevy 状态/场景桥接） |
| 通用存档与加载 | 🟢 已具备基础能力（双层 SHA-256 信封、迁移重映射与双玩法独立进程续跑） |
| 资源管理系统 | 🟢 已具备基础能力（路径校验、去重计数、异步热重载与内置 Bevy 桥接） |
| 动画系统 | 🟢 已具备基础能力（20 ms 固定步混合、关键帧事件与可序列化续跑） |
| 音频系统 | 🟢 已具备基础能力（固定步分组软混、无设备降级与 Mac 提示音硬件输出） |
| UI 开发框架 | 🔴 待完善 |
| 网络与多人同步 | ⚪ 暂缓，优先单机 |
| 脚本系统 | 🔴 待开发 |
| 可视化编辑器 | 🔴 待开发 |
| 插件与模组系统 | 🔴 待开发 |
| 自动化构建与发行工具 | 🟡 部分完成 |

**怎么看这张表：** 绿色表示该行所写的能力已经可用，不代表整个系统功能齐全。只有底层库提供、尚未通过 Simivo 接口开放的功能，不算引擎已具备。

## 哪些功能可以直接复用 Bevy？

优先使用[仓库内置的 Bevy](BEVY.md)，不再复制一份。下面是源码入口，不代表已完成接入。

- **场景与存档**：[场景组合](vendor/bevy/crates/bevy_scene/src/lib.rs)、[状态切换](vendor/bevy/crates/bevy_state/src/lib.rs)和[世界序列化](vendor/bevy/crates/bevy_world_serialization/src/lib.rs)已有实现。存档版本迁移、恢复模拟时钟和指令队列仍需 Simivo 处理。
- **资源、动画与音频**：[资源加载](vendor/bevy/crates/bevy_asset/src/server/mod.rs)已由 [Simivo 的 Bevy 适配层](crates/bevy/src/lib.rs)开放基础接口。[动画播放](vendor/bevy/crates/bevy_animation/src/lib.rs)和[音频播放](vendor/bevy/crates/bevy_audio/src/audio.rs)可按需接入。
- **界面与交互**：复用 [UI 布局](vendor/bevy/crates/bevy_ui/src/lib.rs)、[控件](vendor/bevy/crates/bevy_ui_widgets/src/lib.rs)、[输入](vendor/bevy/crates/bevy_input/src/lib.rs)和[对象拾取](vendor/bevy/crates/bevy_picking/src/lib.rs)。
- **编辑器、脚本与模组**：[实体检查器](vendor/bevy/crates/bevy_inspector/src/lib.rs)、[反射调用](vendor/bevy/crates/bevy_reflect/src/func/mod.rs)和[插件接口](vendor/bevy/crates/bevy_app/src/plugin.rs)是基础组件，不等同于完整编辑器、脚本运行时或模组加载器。
- **物理、导航与 AI**：可参考[包围体和相交检测](vendor/bevy/crates/bevy_shape/src/bounding/mod.rs)与[二维射线](vendor/bevy/crates/bevy_shape/src/bounding/raycast2d.rs)。2D 网格寻路、碰撞查询与通用 AI 框架已在 R7 本地候选通过双玩法验收；刚体求解仍需单独选型与验证。
