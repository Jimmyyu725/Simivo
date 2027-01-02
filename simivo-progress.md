# Simivo 引擎开发进度

最近更新：2027-01-03

🟢 已具备　·　🔵 开发或验收中　·　🟡 部分完成　·　🔴 待开发或待封装　·　⚪ 暂缓

| 引擎系统 | 完成情况 |
| --- | --- |
| 核心调度器 | 🟢 已具备 |
| ECS 实体系统 | 🟢 已具备（基于 Bevy） |
| 多线程调度 | 🟢 已具备基础能力 |
| 大规模实体模拟 | 🟢 城市示例支持 100 万实体（含最多 10 万辆车），不代表同规模战斗或实窗帧率 |
| GPU 渲染 | 🟢 已具备基础能力 |
| 大世界坐标系统 | 🟢 已具备 |
| 轨道力学 | 🟢 已具备 |
| 行星地形 | 🟡 部分完成 |
| 通用导航系统 | 🟢 已具备基础能力（2D 网格寻路、流场与群体避障） |
| 通用物理系统 | 🟢 已具备基础能力（2D 碰撞查询、滑移、刚体动力学与快照恢复；两组示例通过跨架构轨迹比对） |
| 通用 AI 框架 | 🟢 已具备基础能力（感知、记忆、FSM 与行为树） |
| 场景管理 | 🟢 已具备基础能力（原子切场、代际隔离与内置 Bevy 状态/场景桥接） |
| 通用存档与加载 | 🟢 已具备基础能力（单机存档校验、版本迁移与实体重映射；两种玩法均已验证跨进程续跑） |
| 资源管理系统 | 🟢 已具备基础能力（资源键校验、引用计数、异步加载与显式重载、Bevy 适配） |
| 动画系统 | 🟢 已具备基础能力（固定步动画混合、标记事件与状态恢复） |
| 音频系统 | 🟢 已具备基础能力（分组软件混音、无设备降级；Mac 已验证提示音输出） |
| UI 开发框架 | 🔴 待封装（Playground 的原生面板不是通用 UI 框架） |
| 网络与多人同步 | ⚪ 暂缓，优先单机 |
| 脚本系统 | 🔴 待开发 |
| 可视化编辑器 | 🔴 待开发 |
| 插件与模组系统 | 🔴 待开发 |
| 自动化构建与发行工具 | 🟡 已有工作区检查、测试、Release 构建与 Mac 示例打包，尚无统一发行流程 |

**怎么看这张表：** 绿色表示该行所写的能力已经可用，不代表整个系统功能齐全。只有底层库提供、尚未通过 Simivo 接口开放的功能，不算引擎已具备。

## 主线能力与验证范围

- **导航与 AI**：[网格导航](docs/NAVIGATION_API.md)负责路径、流场与避障。[AI](crates/ai/README.md) 提供感知、记忆与行为选择。巡逻、调度等策略由应用定义。
- **二维物理**：[碰撞查询与刚体求解](crates/physics/README.md)是两套接口。推障救援和仓库击倒示例验证了刚体求解与快照恢复；[疏散场景](crates/scenes/src/evacuation.rs)使用碰撞查询，不代表所有场景都已接入刚体求解器。
- **场景与单机存档**：[场景管理器](crates/scene/src/manager.rs)负责切换与代际隔离。[存档库](docs/SCENE_SAVE_API.md)提供格式校验、迁移和时钟、队列等状态类型。具体保存哪些数据由应用决定。[疏散示例](docs/SCENES.md#resume-an-evacuation)可在新进程中续跑；命令回放则从初始状态重新执行。
- **资源、动画与音频**：[媒体库](crates/media/README.md)可以无设备运行。[Mac Playground](crates/playground/README.md) 根据提示事件在客户端合成并播放声音。离线混音不等于扬声器输出，其他平台的硬件播放未在本轮验证。

## 内置 Bevy 源码入口

[接入说明](BEVY.md)区分了 Simivo 已提供的接口与上游源码。仅使用模拟模块时可以关闭默认功能。

- **已接入**：[场景适配层](crates/bevy/src/scene_save.rs)复用[场景](vendor/bevy/crates/bevy_scene/src/lib.rs)、[状态](vendor/bevy/crates/bevy_state/src/lib.rs)和[世界序列化](vendor/bevy/crates/bevy_world_serialization/src/lib.rs)；[媒体适配层](crates/bevy/src/media.rs)复用[资源加载](vendor/bevy/crates/bevy_asset/src/server/mod.rs)。Simivo 自有的动画混合与软件混音不依赖 Bevy 的[动画](vendor/bevy/crates/bevy_animation/src/lib.rs)或[音频](vendor/bevy/crates/bevy_audio/src/audio.rs)模块。
- **界面与交互**：可供封装的组件包括 [UI 布局](vendor/bevy/crates/bevy_ui/src/lib.rs)、[控件](vendor/bevy/crates/bevy_ui_widgets/src/lib.rs)、[输入](vendor/bevy/crates/bevy_input/src/lib.rs)和[对象拾取](vendor/bevy/crates/bevy_picking/src/lib.rs)。
- **编辑器、脚本与模组**：[实体检查器](vendor/bevy/crates/bevy_inspector/src/lib.rs)、[反射调用](vendor/bevy/crates/bevy_reflect/src/func/mod.rs)和[插件接口](vendor/bevy/crates/bevy_app/src/plugin.rs)是可复用的组件，并非完整的编辑器、脚本运行时或模组加载器。
- **几何查询**：[包围体相交](vendor/bevy/crates/bevy_shape/src/bounding/mod.rs)和[二维射线](vendor/bevy/crates/bevy_shape/src/bounding/raycast2d.rs)可作参考。Simivo 的二维刚体求解器独立于 Bevy。
