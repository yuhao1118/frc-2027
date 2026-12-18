# 6766 · 2027 起始工程

6766 队的 FRC 2027 机器人起始工程，基于 Java 25 与 WPILib Commands v3。这是一套轮式底盘（swerve）控制代码，覆盖底盘遥控与驾驶辅助、自动轨迹跟随、AprilTag 多相机定位，以及一台由上层状态机调度的电梯。实车、SIM 与 REPLAY 共用控制代码。

**第一次标定或调参？** 保持驾驶站禁用。直接告诉项目里的 AI “带我把四个轮子调正”“电梯到了还要等一下”或“这是刚才的日志，帮我看看哪里慢”。也可以用 [`$frc-calibrate`](.agents/skills/frc-calibrate/SKILL.md)。没网打开[现场卡](docs/guidance/calibration.md)，可直接查[底盘](docs/guidance/calibration.md#底盘现场卡)、[电梯和动作配合](docs/guidance/calibration.md#电梯和动作配合)、[底盘 SysId](docs/guidance/calibration.md#底盘-sysid)。

## 快速启动

新电脑请走[完整工作站搭建](docs/guidance/workspace-setup.md)。如果只想编译和跑普通测试，准备好[编译必需项](docs/guidance/environment.md#1-编译必需项)就可以开始。

Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。构建：

```sh
./gradlew build
```

**第一次看机器人动起来**，试一次完整的电梯复位、上行和下行。无需打开驾驶站、SimGUI 或连接手柄。

```sh
./gradlew simAcceptance -Pscenario=elevator
```

终端会打印动作、到达高度和日志路径。看到 `elevator SUCCESS` 和构建成功，说明本次仿真的输入、动作和退出已通过检查。用 `./gradlew simScenarios` 查看六个场景，换成 `-Pscenario=arc` 就能跑弧线自动。

| 你想亲自做什么 | 如何开始 |
| --- | --- |
| 在实车上试 | 由现场人员按[实车步骤](docs/guidance/acceptance.md#实车)确认安全、连接机器人和手柄、操作 FIRST DS、启停程序 |
| 用真手柄开模拟器 | `./gradlew run -PsimInput=ds "-Dfrc.sim.pose=2,2,0"`，在同机 FIRST DS 连接 `127.0.0.1`，手柄放端口 0 |
| 用键盘开模拟器 | `./gradlew run -PsimInput=gui "-Dfrc.sim.pose=2,2,0"`，在 SimGUI 配置虚拟手柄，电梯要[另绑十字键](docs/guidance/acceptance.md#用键盘和-simgui) |
| 交付验收结果 | 把本次验收的 AdvantageScope 截图嵌入[验收报告](docs/guidance/acceptance.md#带图验收报告)，随报告提交 |
| 建分支、写提交或开 PR | 看 [Git 规范与短例](docs/guidance/git-workflow.md#分支提交和-pr) |
| 看刚才的轨迹和按键 | 在 AdvantageScope 打开本次 `source.wpilog`，或按[命令行观测](dashboards/advantagescope/README.md#命令行观测)用 ascope |

手动 SIM 启动后保持禁用，确认蓝方、模式和输入。选 Teleop 或自动 `straight` / `arc` 再使能。结束时回中、禁用，确认停车后用 `Ctrl+C` 退出。详见[验收操作](docs/guidance/acceptance.md)和[场景判据](docs/reference/verification-scenarios.md)。

## 核心功能

- **底盘驾驶**：手柄遥控、锁轮、保向、侧向对齐和完整对位。以下主按钮按手柄上的位置命名。

  | 按住 | 行为 |
  | --- | --- |
  | 下 | X 锁轮，优先级最高 |
  | 左 | 完整对位。先去练习目标前的接近点，再到最终点。已经接近时直接去最终点 |
  | 右 | 侧向对齐。驾驶员控制沿目标轴进退，程序校正侧偏与朝向 |
  | 上 | 保持按下时的车头朝向，驾驶员控制平移 |

  同时按下时按表中从上到下的顺序选择。锁轮、接管、失效或高优先级退出后，先松开全部辅助键再重按。未知联盟时两种对位只停车。Start 只在没有辅助键或锁轮时重置驾驶参考。练习点是蓝方 (3 m, 3 m, 0°) 和官方红方换边结果。仅在已确认净空的区域使用。详见[坐标与控制](docs/reference/coordinates-config.md)。

- **自动路线**：Choreo 制作轨迹、PathPlanner 约束四轮运动，`straight`/`arc` 示例路线。
- **视觉定位**：融合轮组、陀螺仪与多相机 AprilTag 观测，供驾驶辅助和自动控制使用。
- **电梯**：遥控中按十字键上、下到达对应高度；使能后电梯先自动复位到底部，再响应请求；位置闭环由 TalonFX 完成，流程由唯一的上层状态机根图调度。
- **仿真与日志**：AdvantageScope 查看仿真运动，AdvantageKit 记录传感器输入并从日志重算定位/控制；CANdle 分区灯效随驾驶状态与联盟色变化。

## 代码导航

- [`Robot`](src/main/java/frc/robot/Robot.java) — 管理日志与周期顺序；[`RobotContainer`](src/main/java/frc/robot/RobotContainer.java) — 装配模块与连接依赖、协调周期入口与关闭。
- [`controls/`](src/main/java/frc/robot/controls/) — 手柄输入与按钮绑定。
- [`commands/drive/`](src/main/java/frc/robot/commands/drive/) — 驾驶与自动动作命令。[DriveCommands](src/main/java/frc/robot/commands/drive/DriveCommands.java) 统一处理驾驶输入和速度限制。保向、侧向对齐、完整对位各自决定目标、接管与结束条件。
- [`subsystems/`](src/main/java/frc/robot/subsystems/) — 硬件机构（底盘、电梯）与模块（视觉、配电、灯效）及各模式 IO 实现；位姿估计在底盘内。
- [`robotstate/`](src/main/java/frc/robot/robotstate/AGENTS.md) — 查每份共享状态的来源和读取方。位姿从哪里来，见[定位全流程导读](docs/guidance/localization-walkthrough.md)。
- [`superstructure/`](src/main/java/frc/robot/superstructure/) — `buildRootGraph()` 装配唯一根图，各流程文件（如 `ElevatorGraph`）定义自己的状态和转移。
- [`lib/`](src/main/java/frc/robot/lib/) — 各机构共用、和赛题无关的代码：复位类、仿真用的硬限位。
- [`opmode/auto/`](src/main/java/frc/robot/opmode/auto/) 与 [`pathplanning/`](src/main/java/frc/robot/pathplanning/) — 自动程序、轨迹装载缓存与跟随算法。

测试从要回答的问题找起。

| 想知道什么 | 打开哪里 |
| --- | --- |
| 单个算法或模块是否正确 | [src/test](src/test/java/frc/robot/) 的单元和集成测试 |
| 整车跑完后怎么判断成功 | [src/simtest](src/simtest/java/frc/robot/) 按 [自动](src/simtest/java/frc/robot/auto/)、[驾驶](src/simtest/java/frc/robot/drive/)、[电梯](src/simtest/java/frc/robot/elevator/) 找操作步骤和本次日志的判据 |
| 如何模拟一到两支 Xbox 或 PS5 手柄 | [scripts/sim](scripts/sim/README.md) 的键位表、双手柄示例和跨年度移植说明 |

## 后续入口

- [AGENTS.md](AGENTS.md) — 改哪里、硬约束
- [架构](ARCHITECTURE.md) — 数据流与线程边界
- [开发入门](docs/guidance/development.md) — 设计、实现与验证
- [文档导航与维护](docs/AGENTS.md) — 查现行指南、增加或调整长期规则
