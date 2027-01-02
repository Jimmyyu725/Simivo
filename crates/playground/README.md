# Simivo Playground · Mac

Playground 是 Simivo 的 Mac 示例应用。Rust 子进程运行[城市、会战、沙盒与疏散救援](../../docs/SCENES.md)，通过本地管道向 AppKit 与 Metal 客户端传送实时快照。关窗退出后不保留后台服务。

本文描述当前源码。已有安装包不会随 Git 更新；可在应用包内 `Contents/Info.plist` 的 `SimivoSource` 字段核对构建提交。运行另一份构建或开始验收前，先退出当前用户已打开的 Playground。

## 操作

窗口按所在屏幕支持的最高刷新率请求绘制，换屏时自动调整。右侧大数字是实际呈现 FPS，下方是目标值；两者可能不同。正常速度下模拟仍按每秒 50 步推进。底栏的“平滑”按钮（I 键）在相邻逻辑步之间绘制位置与朝向；切换“原步”可观察未插值的最新状态。

| 想做什么 | 如何操作 |
|---|---|
| 切换场景、规模 | 顶部四个标签或 1 / 2 / 3 / 4（城市、会战、沙盒、疏散），右上选择**总数**。切换与重置从新世界开始，不沿用旧选择、时钟欠账、指令或残留音轨。 |
| 看全图、移动相机 | F 适配全图；滚轮在指针处缩放，触控板可捏合；WASD 或按住中键拖动。 |
| 框选和下令 | 左键拖框，右键移动；城市只移动行人；疏散中左键框选救援队，右键派遣清障或护送受困平民。沙盒可以 F 后从地图边缘外拖到对角，一次框选全部单位。 |
| 攻击与编队 | 会战只选己方。右键靠近可见敌人自动攻击，Shift＋右键只攻击；Z / X / C 选择方阵、横队或楔形。 |
| 观察会战 | G 聚焦最近可见交战区，放大看血条；V 显示或隐藏迷雾，H 控制血条；侧栏切换密集与分散战场。V 只改变地表暗幕；仍不显示隐蔽敌人。 |
| 操纵时间 | 空格切换暂停，N 暂停并单步，− / + 在 0.25× 至 4× 间调速，R 重置，Esc 退出。 |
| 场景干预 | 城市和沙盒按 J 切换拥堵，观察本步等待变化；疏散按 J 触发余震或解除险情。 |
| 音效开关 | 底栏“音效 / 静音”按钮或按 M 键切换应用内静音，不修改 macOS 系统音量，静音时模拟与媒体排程继续运行。 |

城市中的青色点是行人，金色点是车辆，路口暖色表示驻留车辆较多。会战中的青色与珊瑚色图形分别是己方与可见对方，浅黄绿色标记为已选单位；亮点与闪环来自实时弹体和命中。近景坦克与步兵按稳定槽号分配外观，不代表模拟引入了不同兵种属性。建筑、道路和地形采用程序化图形，不是额外的物理碰撞判据。

## 从源码打包

需要 Apple Silicon、macOS 14 或更高版本、Xcode 与 Metal 工具链、Rust 1.101 或更高版本。在同一份源码的仓库根目录执行；输出目录 `target/playground/arm64` 必须尚不存在：

```sh
mkdir -p target/playground
CARGO_TARGET_DIR="$PWD/target/playground/build" crates/playground/package.sh "$PWD/target/playground/arm64"
```

打开产物中的 Simivo Playground.app。脚本仅本地临时签名，不安装、不公证。Rust 单元测试为 `cargo test --locked -p simivo-playground`。相机检查可运行 `swiftc -swift-version 5 crates/playground/mac/Session.swift crates/playground/tests/CameraChecks.swift -o target/playground/camera-check && target/playground/camera-check`。

## 窗口验证

每次使用新的目录。以下从项目根运行，所有有窗口的测试串行进行。普通双击启动是交互模式。自动模式不激活应用，窗口忽略用户鼠标，测试事件仅传给自己的 NSWindow，不向系统注入。

```sh
app="$PWD/target/playground/arm64/Simivo Playground.app/Contents/MacOS/SimivoPlayground"
"$app" --smoke "$PWD/target/playground/interaction" --scene city --count 10000 --frames 300
"$app" --benchmark "$PWD/target/playground/city" --scene city --count 1000000 --frames 421
"$app" --benchmark "$PWD/target/playground/battle" --scene battle --dense --count 50000 --frames 421
python3 crates/playground/tests/audit.py target/playground/interaction
python3 crates/playground/tests/audit.py target/playground/city
python3 crates/playground/tests/audit.py target/playground/battle
```

- **交互**：`--smoke` 至少 240 帧，交替经过两个场景。只证明本应用内构造的原生事件通过处理路径，不等于用户动过物理键鼠。PNG 由当帧 Metal 纹理回读和同一快照下的 AppKit 面板绘制构成，不是系统截屏。
- **稳态**：`--benchmark` 不发操作。每帧按单调时钟累计时间；逻辑步长固定 20 ms，最多追 8 步，超额单列丢步。模拟与绘制异步，一个请求在途，允许重复呈现同一快照。每个请求绑定世界代际，换场丢弃旧结果。首次 60 帧为预热，最少再记录 301 个时间戳。有效呈现记录不全时只报告提交数据。
- **时间与内存**：`frames.csv` 是主机提交、世界步数、累计丢步、最新模拟和场景计数；`presented.csv` 是 drawable 的呈现时间与回调时间，两者不同；`gpu.csv` 是完成回调及 GPU 时段。绘制耗时不含 CPU 生成状态。面板上的 CPU 数字为引擎推进时间除以步数，不是 CPU 百分比。内存为两个进程的 RSS 之和，可能重复计入共享页，不是独占物理占用。
- **无截图操作**：把 `--smoke` 换成 `--exercise`。应用会按固定顺序输入，包含 1×、2×、4×、暂停、单步、框选、移动、攻击与换场。命令首次确认时在视窗顶边绘制短反馈条；输入延迟指从命令意图入队到包含确认条的有效呈现，不是单位完成移动、命中或硬件端到端延迟。测试输入不是全局键鼠注入。
- **运动对照**：保持场景、单位数、相机和屏幕不变，分别用 `--motion NEW_DIR` 和 `--motion ANOTHER_DIR --raw`。用 `python3 crates/playground/tests/motion.py NEW_DIR` 校验。帧率测量最好另跑 `--benchmark`，例如每档 3661 帧。可指定 `--speed 1`、`2` 或 `4`。高倍率的目标是更快推进，不承诺达到屏幕刷新率或完全不丢步。

## 快照与复核约定

- 子进程逐行读取 JSON。scene/count/dense/reset 指定场景，steps 取 0–8，commands 为有序命令。先应用命令，再推进逻辑。无 wire 或 wire=1 为旧协议；显式 2 为新版，其他值拒绝。输出为小端 32 位头长、JSON 头、markers×4 字节当前点、**仅新版有的** markers×4 字节历史点、field 字节网格。
- wire=2 使用引擎快照版本 1。首 count 个槽位固定包含死亡槽。配对身份是世界代次、槽 ID 和实体代次，死亡、重生、跨墙、传送、隐藏或重现等断点不连线。按实体当前可见性裁剪；队列、血量、选中使用最新提交。弹体无稳定 ID，只绘当前；命中按世界代次、tick、序号保留本次批内发生时可见事件，短暂显示，不重复结算。
- 50 Hz 固定步不依赖屏幕刷新率。显示游标在世代内单调，不外推；保留最新和前一包的相邻步。按逻辑时钟减一步及通信缓冲求目标，百万城市 1× 目标落后逻辑时钟 52 ms，其他常用档 40 ms；端点钳制、暂停、缺包和调速会改变实际滞后。加速后目标逻辑步速达到或超过显示请求频率时使用最新端点（fast），不算插值成功；120 Hz 下 1×、2× 保留插值，4× 使用端点。cursor_state 区分确实推进、无端点等待和已有新步但游标持平。镜头、拖框和命令确认不等这一缓冲。
- frames.csv 的 tick 是最新提交；from_tick、to_tick 和 alpha 对应显示区间。逻辑时钟 sim_clock_ns 包含本步已提交时间、派发前 pending_ns 和已扣除但未返回的 in_flight 步数。dropped 为当前场景累计，dropped_total 跨代累计；retire 还单列旧在途、未派发余量及二者折算和。切换丢弃旧响应，旧请求返回前不再派发。
- motion.csv 每帧八个固定槽。采样用同一着色器函数在 GPU 计算，顶点阶段直接读取对应结果，命令完成后异步导出；不是 CPU 复算，也不是屏幕像素。位置按世界单位取整，像素中心加 0.5 后投影。alive、visible、in_view 必须结合使用；藏匿、死亡、裁剪行仅作对账。固定逻辑状态的显示位移须匹配有效呈现时间、同身份和固定相机，不能直接以提交次数代替。
- events.jsonl 按编号留存命令和请求。applyNS、simNS、packNS 分别度量命令、推进和打包的耗时，published.sent_ns 至 published.ns 包含进程往返。多步只用最后一对连续位置；命中序号段记录为 impactRuns。交互、截图、稳态与运动探针分别统计。

## 媒体、动画与音频反馈验证

- **双场景共用同一公开接口**：`evacuation`（疏散救援：救援脉冲、余震警报与同类提示去重抑制）与 `battle`（双阵营会战：命中脉冲、多路交火去重与语音上限抢占）使用同一套 [`simivo-media`](../media/README.md) 接口。哪些事件触发哪种反馈由场景决定。
- **向后兼容协议**：`wire = 2` 快照 JSON 头新增可选字段 `"media"`；旧快照或不含 `"media"` 字段的响应仍可正常解码与渲染，不破坏 `wire = 1` 或既有相机、运动与稳态审计。
- **四层音频真实性**：宿主按层分别上报事件触发数（`eventTriggered`）、排程音轨数（`scheduledVoice`）、合成 PCM 帧数（`renderedPcmFrames`）与设备输出音轨数（`deviceOutputVoices`），禁止以排程或空后端伪装真实发声。
- **播放路径**：Rust 端负责媒体事件和排程；[Swift 客户端](mac/MediaAudio.swift)根据管道传来的提示事件合成 44.1 kHz 波形并播放，不直接播放 Rust 离线混音产生的 PCM。设备输出计数反映客户端播放路径，不代表人工听感验证。
- **原生播放与无设备降级**：交互模式、`--smoke` 与 `--exercise` 在独立后台队列初始化 `AVAudioEngine`，按固定 6 路 `AVAudioPlayerNode` 与缓存单声道波形播放实时提示音，仅调节应用内混音音量，绝不改动 macOS 系统音量；切场或重置立即停止旧世代残留音轨。无输出设备或引擎启动失败时自动无崩溃降级为 `no-audio-device`；`--benchmark` 与 `--motion` 稳态模式自动跳过硬件音频（`benchmark-bypass`），不启动设备播放。该标记不表示所有媒体处理开销为零。
- **可观测界面与审计产物**：右侧栏实时展示已加载资产、活跃动画、活跃音轨、脉冲 / 警报强度条以及音频设备状态（`硬件就绪` / `已静音` / `无设备降级` / `基准跳过`）。自动化结束写入的 `result.json` 包含 `mediaAudio` 字段，同时汇总宿主侧 `host` 媒体统计与客户端 `AVAudioEngine` 实际输出计数（`clientDeviceAvailable`、`clientEngineRunning`、`clientDegradedNoDevice`、`clientCuesReceived`、`clientDeviceOutputVoices`、`clientMutedSkips`、`clientMuted`、`clientReason`）；`--smoke` / `--exercise` 的 `events.jsonl` 另记录非交互事件 `media-audio` 以便逐批对账。
