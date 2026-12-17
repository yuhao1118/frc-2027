# 验收方式调研 · r1

## 从一次真实误判风险开始

本次只读复查了 2026-12-15 [自动验收报告](../20261215-auto-readiness/report.md)对应的 SIM 原日志 `akit_26-12-15_23-23-22.wpilog`。用[现有查询脚本](../../scripts/wpilog_query.py)的 `fields`、`where`、`values` 和 `events` 找到 7 个使能区间。以下时刻来自该历史日志，不代表当前分支重新跑过。

| 时间（秒） | 操作与观测 | 影响 |
| --- | --- | --- |
| 5041.161 → 5045.431 | straight 成功，随后禁用 | 这是上一段的结果。 |
| 5053.271 | 禁用，预览名称改为 arc，结果仍是 SUCCESS | 同时读名称和结果，甚至看到目标轨迹，都可能误报。 |
| 5053.776 → 5054.576 | FollowTrajectory 初始化，RUNNING，禁用带来 INTERRUPT 和 CANCELLED | 要以本次使能和事件为起点，包含禁用边沿。 |
| 5055.126 → 5055.916 | 新一次初始化，最后 FAULT / POSE_UNHEALTHY | 输入已到达，失败点在控制所需的定位状态。后面的成功不能覆盖本次失败。 |
| 5074.046 → 5074.966 | DpadUp 触发 MOVE_UPPER 时 AtGoal 仍为真，下一拍变假。5074.766 恢复为真，5074.966 请求才成功 | 先匹配本次请求，再判稳定完成。按键记录、一次到位和请求完成各有意义。 |

复查示例，`PY` 是装有项目 RobotPy SDK 的 Python 3.12，`L` 指向手中的源日志。按实际日志替换时间窗口。

```sh
"$PY" -I scripts/wpilog_query.py where "$L" --cond '/DriverStation/Enabled == true'
"$PY" -I scripts/wpilog_query.py values "$L" --start 5037 --end 5065 --field /DriverStation/Enabled --field /RealOutputs/Auto/Name --field /RealOutputs/Auto/Result --field /RealOutputs/Auto/Reason
"$PY" -I scripts/wpilog_query.py events "$L" --start 5053 --end 5056
```

## 现有工程有哪些可用能力

以下文件以 `yuhao1118/frc-2027@81e7db7` 为准。

- [README](../../README.md)、[运行 Skill](../../.agents/skills/frc-run/SKILL.md)、[搭建指南](../../docs/guidance/workspace-setup.md)都把 `ds_socket` 当主要路线。README 只看 SUCCESS。[标准场景](../../docs/reference/verification-scenarios.md)已有误差与取消判据，缺自动执行和按意图分工。[一次只跑了禁用 SIM 的报告](../20261212-robot-state/report.md)与[临时 Java 输入入口](../20261204-elevator-autonomy-demo/report.md)说明不同任务各自重新找路。
- [构建](../../build.gradle)声明 GUI 和 DS 扩展，GUI 默认关闭，未声明 WS。安装器 Maven 有 WS 包不等于当前仿真已加载它。GradleRIO `2027.0.0-alpha-8` 源码包中 `SimulationExtension.addGui/addDriverstation` 与 `WPIJavaExtension.configureRunTask` 处理各平台路径、JNI 和启动参数，可按所选模式设置 `defaultEnabled`。若外部遗留了扩展，未选择默认扩展也不等于环境干净。
- [运行模式](../../src/main/java/frc/robot/Constants.java)按 `AKIT_LOG_PATH` 是否存在区分 SIM 与 REPLAY。[Robot.configureLogging](../../src/main/java/frc/robot/Robot.java) 已读 `frc.log`，构建当前只转交 pose 与 seed。AdvantageKit `27.0.0-alpha-7` 源码包中 `WPILOGWriter(String, …)` 支持指定完整文件名关闭自动更名。可以隔离日志，不需要新日志键。
- 同一源码包的 `LoggedOpModeRobot.loopFunc` 按附着状态和 OpMode ID 创建实例，执行 `robotPeriodic` 后进入 `HAL.simPeriodicAfter`。其 `startCompetition` 在每轮外部包裹 Logger 采样。应在仿真周期边界提交输入，避免与机器人线程并行刷新驾驶站缓存。`WPILOGReader.updateTable` 可顺序读取原始周期，跳过旧 ReplayOutputs。`RobotBase.startRobot` 的正常结束路径调用 `System.exit(0)`，单看进程结果不足以判定行为。
- [ControlsAssembly](../../src/main/java/frc/robot/controls/ControlsAssembly.java) 在桌面读 port 0。[DriverIOGamepad](../../src/main/java/frc/robot/controls/DriverIOGamepad.java) 读 Gamepad，[ControlBindings](../../src/main/java/frc/robot/controls/ControlBindings.java) 按遥控使能、连接和按键上升沿提交电梯请求。[手柄测试](../../src/test/java/frc/robot/controls/DriverIOGamepadTest.java) 验证可用位掩码与轴方向。`simgui-ds.json` 的 Keyboard 0 为三轴、四按钮和一组 POV，见[配置](../../simgui-ds.json)。[2027 Gamepad](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/wpilibj/src/main/java/org/wpilib/driverstation/Gamepad.java) 把上下方向键作为按钮 11、12。需要单独配置和核实。
- [自动规则](../../src/main/java/frc/robot/pathplanning/AGENTS.md)区分预览和运行。[FollowTrajectory](../../src/main/java/frc/robot/commands/drive/FollowTrajectory.java) 的 `run` 可在同一周期直接拒绝路线，`onCancel` 会写最终结果。负例不能硬要求中间必有一帧 RUNNING。成功的长路线必须有本次命令和运动证据。

## 输入接口比较

| 候选 | 一手证据与选择 |
| --- | --- |
| HALSim WebSocket 单独驱动 | [2027 alpha-8 DS provider](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/simulation/halsim_ws_core/src/main/native/cpp/WSProvider_DriverStation.cpp) 可接收 `>robotMode`、使能、站位、连接和新数据。[Joystick provider](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/simulation/halsim_ws_core/src/main/native/cpp/WSProvider_Joystick.cpp) 支持轴、按钮、POV。DS 写入路径没有指定 OpMode ID 的字段，而 [OpModeRobot](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/wpilibj/src/main/java/org/wpilib/framework/OpModeRobot.java) 按该 ID 选择程序。只设 Autonomous 不能可靠选择 straight 或 arc。 |
| WS 加同 JVM 的 OpMode 设置 | 12 月 15 日的报告已用 JShell 设置 OpMode 并临时加载 WS。可行，但仍需要 Java 入口，还要管理扩展、网络端口、输入顺序和断连。[2026 协议](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/simulation/halsim_ws_core/src/main/native/cpp/WSProvider_DriverStation.cpp) 输入用 `>autonomous`、`>test`，不能把 2027 的兼容输出当作旧写法可用。当前需求不需要两条输入通路。 |
| 桌面 JVM 内的官方接口 | 选用 [DriverStationSim](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/wpilibj/src/main/java/org/wpilib/simulation/DriverStationSim.java)、[GamepadSim](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/wpilibj/src/main/java/org/wpilib/simulation/GamepadSim.java) 和 [HAL](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/hal/src/main/java/org/wpilib/hardware/hal/HAL.java)。本机同版本 sources.jar 确认 `OpModeOption.getMode`、`getOpModeOptions`、`setOpMode`、`notifyNewData` 及周期回调。使用当前程序注册的 ID，保留真实绑定、调度和 Sim IO。 |
| 人工入口 | [ds_socket](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/simulation/halsim_ds_socket/src/main/native/cpp/main.cpp) 将 DS 的模式、选项和手柄送入 HAL。[SimGUI](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/simulation/halsim_gui/src/main/native/cpp/DriverStationGui.cpp) 提供 Robot State、OpMode 和键盘按钮编辑。人工两种 SIM 各启一个扩展，实际映射靠读值核实。 |
| 跨年 | [2026 DriverStationSim](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/simulation/DriverStationSim.java) 使用 `edu.wpi.first`、`setAutonomous` 和数量接口，当前项目为 `org.wpilib`、RobotMode、OpMode 和可用位掩码。复用动作，分开年度 API。2026 自定义 chooser 必须按该项目实现适配，不能承诺按本队路线名通用。 |

## 相邻工程

本次只读下列提交的 `build.gradle`。三队都使用 GradleRIO 桌面仿真依赖、`addGui`、`addDriverstation` 与 JUnit。均看到默认开启 GUI，采用其标准工具配置，保留本项目回放和自动模式默认无界面。检查范围不足以判断各队是否另有自主验收工具。

- [1678 2026 · 0f403dd](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/build.gradle) 用 2026.2.1。
- [2910 2026 · 921c85b](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/build.gradle) 用 2026.2.1，另有 replayWatch。
- [254 2025 · ae1aa58](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/build.gradle) 用 2025.3.2，保留 simulateJavaRelease，不能直接移到本工程的 run。

新命令、实际退出清理、跨年兼容和手动设备路径仍须按[测试计划](test-plan.md)验证。
