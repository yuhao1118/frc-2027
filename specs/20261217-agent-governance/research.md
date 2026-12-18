# 调研与取舍

## 规则和现有代码

- 在 `80fee95`，根规则有任务阅读路径，但缺少新增约束时的归属判断。`docs/AGENTS.md` 维护入口、主文和反向检查。Full、Lite 模板已有设计与结果位置，沿用这些位置，避免再建一套登记表。原始核对见[治理调研](https://github.com/yuhao1118/frc-2027/blob/81e7db7fd3ea4e84de77439199484cd19ad76323/specs/20261217-agent-governance/research.md)。
- 在 `e329a99`，根规则要求同一任务只维护一份方案。模板却直接从创建目录开始，也没有说明写完报告后如何续改。分支上的模拟输入、整车目录和双手柄实际属于同一验收工作。先按交付对象查已有 spec，历史确认和验证分阶段保留。
- 从 `RobotContainer.beforeScheduler`、`PowerState.accept` 和 `Drive.runVelocity` 核对配电发布与消费。`VisionIOPhotonVisionSim` 仍有效，`Vision.updateInputs` 先筛选再去重。`ControlBindings.install` 在容器初始化阶段执行。按现有代码纠正导航、状态清单、定位导读和 Commands v3 说明。
- 对照 [ascope 安装说明](https://github.com/yuhao1118/ascope#安装)和当时的 npm 发布信息，完整工作站需同时核验 CLI 和桌面端。安装时以发布包 engines 和实际自检为准，不固定个人路径。

## 从一次真实误判风险开始

本次只读复查了 2026-12-15 [自动验收报告](../20261215-auto-readiness/report.md)对应的 SIM 原日志 `akit_26-12-15_23-23-22.wpilog`。用[现有查询脚本](../../scripts/wpilog_query.py)的 `fields`、`where`、`values` 和 `events` 找到 7 个使能区间。以下时刻来自该历史日志，不代表当前分支重新跑过。

| 时间（秒） | 操作与观测 | 影响 |
| --- | --- | --- |
| 5041.161 → 5045.431 | straight 成功，随后禁用 | 这是上一段的结果。 |
| 5053.271 | 禁用，预览名称改为 arc，结果仍是 SUCCESS | 同时读名称和结果，甚至看到目标轨迹，都可能误报。 |
| 5053.776 → 5054.576 | FollowTrajectory 初始化，RUNNING，禁用带来 INTERRUPT 和 CANCELLED | 要以本次使能和事件为起点，包含禁用边沿。 |
| 5055.126 → 5055.916 | 新一次初始化，最后 FAULT / POSE_UNHEALTHY | 输入已到达，失败点在控制所需的定位状态。后面的成功不能覆盖本次失败。 |
| 5074.046 → 5074.966 | DpadUp 触发 MOVE_UPPER 时 AtGoal 仍为真，下一拍变假。5074.766 恢复为真，5074.966 请求才成功 | 先匹配本次请求，再判稳定完成。按键记录、一次到位和请求完成各有意义。 |

## 为什么使用桌面 HAL

[原始对照](https://github.com/yuhao1118/frc-2027/blob/3e0a15f0eb071f7397c5b75f29e7bfa98323758e/specs/20261217-acceptance/research.md)核对了 WPILib 2027.0.0-alpha-8 与 2026.2.1。2027 需选择已注册的 OpMode，单独切换自动模式无法指定具体路线。

| 候选 | 证据与取舍 |
| --- | --- |
| HALSim WebSocket 单独驱动 | [2027 alpha-8 DS provider](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/simulation/halsim_ws_core/src/main/native/cpp/WSProvider_DriverStation.cpp) 可接收 `>robotMode`、使能、站位、连接和新数据。[Joystick provider](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/simulation/halsim_ws_core/src/main/native/cpp/WSProvider_Joystick.cpp) 支持轴、按钮、POV。DS 写入路径没有指定 OpMode ID 的字段，而 [OpModeRobot](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/wpilibj/src/main/java/org/wpilib/framework/OpModeRobot.java) 按该 ID 选择程序。只设 Autonomous 不能可靠选择 straight 或 arc。 |
| 桌面 JVM 内的官方接口 | 选用 [DriverStationSim](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/wpilibj/src/main/java/org/wpilib/simulation/DriverStationSim.java) 和 [HAL](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/hal/src/main/java/org/wpilib/hardware/hal/HAL.java)。本机同版本 sources.jar 确认 `OpModeOption.getMode`、`getOpModeOptions`、`setOpMode`、`notifyNewData` 及周期回调。使用当前程序注册的 ID，保留真实绑定、调度和 Sim IO。 |
| 人工入口 | [ds_socket](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/simulation/halsim_ds_socket/src/main/native/cpp/main.cpp) 将 DS 的模式、选项和手柄送入 HAL。[SimGUI](https://github.com/wpilibsuite/allwpilib/blob/v2027.0.0-alpha-8/simulation/halsim_gui/src/main/native/cpp/DriverStationGui.cpp) 提供 Robot State、OpMode 和键盘按钮编辑。人工两种 SIM 各启一个扩展，实际映射靠读值核实。 |
| 跨年 | [2026 DriverStationSim](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.1/wpilibj/src/main/java/edu/wpi/first/wpilibj/simulation/DriverStationSim.java) 使用 `edu.wpi.first`、`setAutonomous` 和数量接口，当前项目为 `org.wpilib`、RobotMode、OpMode 和可用位掩码。复用动作，分开年度 API。2026 自定义 chooser 必须按该项目实现适配，不能承诺按本队路线名通用。 |

采用桌面 JVM 接口。AdvantageKit 27.0.0-alpha-7 的 `LoggedOpModeRobot.loopFunc` 在机器人周期后进入 HAL 回调。`RobotBase.startRobot` 可能以进程退出结束，故在另一 JVM 读取本次指定文件。`WPILOGWriter` 复用已有 `frc.log`，无需新日志键或网络服务。

## 目录和终点

`3e0a15f` 的 [TeleopScenarios](https://github.com/yuhao1118/frc-2027/blob/3e0a15f0eb071f7397c5b75f29e7bfa98323758e/scripts/sim/frc2027/TeleopScenarios.java) 同时包含驾驶和电梯操作。按“电梯上限在哪改”找不到对应业务入口。将依赖本队 Robot 和日志的部分移到 `src/simtest`。普通测试可独立运行，移植驱动只带公共输入和年度实现。[原构建](https://github.com/yuhao1118/frc-2027/blob/3e0a15f0eb071f7397c5b75f29e7bfa98323758e/build.gradle#L119-L124) 会把 src 放进部署备份，迁移后需排除整车源集。

[原判据](https://github.com/yuhao1118/frc-2027/blob/3e0a15f0eb071f7397c5b75f29e7bfa98323758e/scripts/sim/tests/AutoChecks.java#L56) 从当前加载的路线读取目标。若程序选错路线，跟到错误目标也能成功。对照蓝方 [arc](../../src/main/deploy/choreo/arc.traj) 93 个点和 [straight](../../src/main/deploy/choreo/straight.traj) 48 个点，两者起点相同，终点不同。将业务预期独立写在 AutoChecks，运行时不从同一资产生成答案。

## 键位以实际库为准

核对本机 2026.2.1 wpilibj.jar（javap）和 2027.0.0-alpha-8 wpilibj-java 源码包。2026 参照官方 [XboxControllerSim](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/simulation/XboxControllerSim.html) 和 [PS5ControllerSim](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/wpilibj/simulation/PS5ControllerSim.html)。2027 使用 `org.wpilib.simulation.XboxControllerSim` 与 `DualSenseControllerSim`，核对 `org.wpilib.driverstation.Gamepad` 的标准位置。旧 NI DS 布局不混入 2027 标准 Gamepad。

| 输入 | Xbox | PS5 DualSense |
| --- | --- | --- |
| 双摇杆与按下 | 左右 X/Y，LS、RS | 左右 X/Y，L3、R3 |
| 下、右、左、上 | A、B、X、Y | ×、○、□、△ |
| 肩键、模拟扳机 | LB/RB、LT/RT | L1/R1、L2/R2。2026 另有 L2/R2 按钮，随扳机按下和释放。2027 标准布局为轴 |
| 功能键 | Back/View、Start/Menu，2027 另有 Xbox | Create、Options、PS、触控板按下，2027 另有麦克风键 |
| 方向 | 2026 POV，2027 四方向按钮 | 同左，支持斜向和松开 |

2026 Xbox 未暴露 Xbox 主键，2026 PS5 未暴露麦克风键。2027 PS5 触控板点击为按钮索引 20，原先的 0x7fff 会漏掉它。优先使用官方模拟类的设备能力。触控板按键与触摸坐标分开。

## 相邻工程

[三队构建对照](https://github.com/yuhao1118/frc-2027/blob/e329a995192b281f0121e355cf48fd941a683652/specs/20261218-simtest/research.md)核对 1678、2910、254 的 GradleRIO、桌面 JNI、JUnit 和打包入口。采用标准工具链，沿用本项目的显式运行与回放入口。构建脚本不能说明各队实际如何组织整车验收。

- [1678 2026 · 0f403dd · ControlBoardConstants](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/controlboard/ControlBoardConstants.java#L8-L9) 分别在 0、1 号口创建驾驶与操作员 Xbox。采用独立端口，不固定两名操作者或同一型号。
- [2910 2026 · 921c85b · RobotContainer](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L61) 使用端口 0 的 CommandXboxController，右杆参与方向计算。保留单手柄简写及两个摇杆的完整轴。
- [254 2025 · ae1aa58 · ControlBoard](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/controlboard/ControlBoard.java#L17-L23) 分离驾驶输入和按键职责。采用输入与业务分开的思路，不移植其接口层。

这些绑定用来判断实际手柄需求。键位与年度兼容性由官方库及桌面读回验证。
