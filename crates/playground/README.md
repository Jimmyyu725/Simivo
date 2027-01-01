# Simivo Playground · Mac

在同一个 Mac 窗口观察城市交通、双阵营会战和指令沙盒。原生应用使用 AppKit 和 Metal；随包的 Rust 进程直接调用 `simivo-scenes`，不读取预录轨迹。两个进程之间只有本地管道，关窗后不保留服务。包不需要安装到“应用程序”。

## 操作

窗口按所在屏幕支持的最高刷新率请求绘制，换屏时自动调整。右侧大数字是实际呈现 FPS，下方是目标值；两者可能不同。正常速度下模拟仍按每秒 50 步推进，屏幕刷新更快时可能多次显示同一份模拟快照。

| 想做什么 | 如何操作 |
|---|---|
| 切换场景、规模 | 顶部三个标签或 1 / 2 / 3，右上选择**总数**。切换与重置从新世界开始，不沿用旧选择、时钟欠账或指令。 |
| 看全图、移动相机 | F 适配全图；滚轮在指针处缩放，触控板可捏合；WASD 或按住中键拖动。 |
| 框选和下令 | 左键拖框，右键移动；城市只移动行人。沙盒可以 F 后从地图边缘外拖到对角，一次框选全部单位。 |
| 攻击与编队 | 会战只选己方。右键靠近可见敌人自动攻击，Shift＋右键只攻击；Z / X / C 选择方阵、横队或楔形。 |
| 观察会战 | G 聚焦最近可见交战区，放大看血条；V 显示或隐藏迷雾，H 控制血条；侧栏切换密集与分散战场。关闭迷雾不改变索敌规则。 |
| 操纵时间 | 空格切换暂停，N 暂停并单步，− / + 在 0.25× 至 4× 间调速，R 重置，Esc 退出。 |
| 交通干预 | 城市和沙盒按 J 切换拥堵，观察本步等待变化。 |

城市中的青色点是行人，金色点是车辆，路口暖色表示驻留车辆较多。会战中的青色与珊瑚色菱形分别是己方与对方，浅黄绿色标记为已选单位；亮点与闪环来自实时弹体和命中。道路底图与地形等高线是程序化示意，不能据此判断寻路障碍或碰撞。

## 从源码打包

需要含 `crates/scenes`、`crates/playground` 和相应锁文件的同一候选检出，Apple Silicon、macOS 14 以上、Xcode 与 Metal 工具链、Rust 1.101。目录必须尚不存在：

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
- **协议**：应用子进程每行读取一条 JSON，场景参数为 scene/count/dense/reset，steps 为 0–8，commands 为有序意图。先执行命令，再推进逻辑，最后发出小端 32 位头长、JSON 头、每个标记 4 字节与场景网格。头中 markers 和 field 分别为标记数和网格字节数。原始状态摘要取自引擎，标记压缩只影响显示。
