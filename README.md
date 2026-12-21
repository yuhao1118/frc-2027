# Team 6766 · FRC 2027

[快速启动](#快速启动) · [项目结构](#项目结构) · [系统架构](ARCHITECTURE.md) · [开发文档](#开发文档)

Team 6766 的 2027 赛季机器人控制软件，基于 Java 25 和 WPILib Commands v3 开发。项目面向 SystemCore 控制器，支持实车运行、桌面仿真和日志回放。

> [!NOTE]
> 项目处于**赛前开发阶段**，当前使用 [2026 REBUILT 场地布局](src/main/java/frc/robot/field/FieldConstants.java)。电梯机构、对位目标和自动路线均为练习示例。赛季机构与任务将在 2027 赛题公布后确定。

## 核心特性

- **[Swerve 底盘控制](src/main/java/frc/robot/subsystems/drive/Drive.java)** — 手动驾驶、辅助对位和自动跟随共用速度控制接口。PathPlanner 根据轮组约束生成转向角、轮速和轮力目标。
- **[多相机定位](src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java)** — 底盘按采样时间更新里程计，按曝光时间融合多路 AprilTag 观测，向驾驶和自动程序提供统一的位姿估计。默认三台 PhotonVision，可[按配置接入 Limelight](src/main/java/frc/robot/subsystems/vision/AGENTS.md#增加一台相机)。
- **[自动轨迹跟随](src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java)** — 按 Choreo 轨迹中的标记检查过点与停稳条件。到达终点后，位置、朝向和速度须持续满足容差，跟随器才报告成功。
- **[机构协调](src/main/java/frc/robot/superstructure/Superstructure.java)** — 自动与遥控模式共用一套上层状态机。各机构负责基础动作、到位判断和故障处理，状态机负责动作顺序与切换条件。
- **[两段自动练习](src/main/java/frc/robot/opmode/auto/ExampleOpMode.java)** — 从驾驶站选择 `example` 或运行 `./gradlew simAcceptance -Pscenario=example`。协程依次等待去程停稳、电梯就绪和返程完成。
- **[整车仿真测试](src/simtest/java/frc/robot/RobotBehaviorTest.java)** — 模拟驾驶站向实车控制程序提供输入，JUnit 读取本次 AdvantageKit 日志，验证命令调度、仿真模型的运动和退出状态。

## 快速启动

开发环境需要 Git、JDK 25 和 [WPILib 2027 Alpha](docs/guidance/environment.md#1-编译必需项)。首次使用请参阅[环境安装](docs/guidance/workspace-setup.md#1-安装环境)和[获取源码](docs/guidance/workspace-setup.md#2-克隆项目)。

### 构建与测试

在仓库根目录使用 Gradle Wrapper。Windows PowerShell 下将 `./gradlew` 替换为 `.\gradlew.bat`。

```sh
./gradlew build
```

构建包含代码格式检查、编译、单元测试和集成测试。

### 桌面仿真

```sh
./gradlew simScenarios
./gradlew simAcceptance -Pscenario=teleop
```

`simScenarios` 列出可用场景。`teleop` 场景模拟遥控驾驶、驾驶员接管和手柄断连，无需连接机器人、驾驶站或手柄。

测试通过时，终端显示 `teleop SUCCESS` 和 `BUILD SUCCESSFUL`，并输出 `source.wpilog` 的路径。使用 [AdvantageScope](dashboards/advantagescope/README.md) 查看本次运行，或通过 [AdvantageKit 回放](docs/guidance/acceptance.md#读日志或回放)在相同输入下重新计算控制输出。

### 下载程序到机器人

连接机器人网络，在 FIRST Driver Station 中保持机器人禁用（Disabled）。核对[部署队号](.wpilib/wpilib_preferences.json)（默认 `6766`）与目标车一致，经现场负责人同意后在仓库根目录执行以下命令。

```sh
./gradlew deploy
```

部署完成后，确认终端显示 `BUILD SUCCESSFUL`，驾驶站的 `Communications` 和 `Robot Code` 指示灯均为绿色。启动机器人前，请完成[实车检查](docs/guidance/acceptance.md#实车)。

## 项目结构

主程序位于 [`src/main/java/frc/robot/`](src/main/java/frc/robot/)。[`RobotContainer`](src/main/java/frc/robot/RobotContainer.java) 按运行模式装配各模块及其 IO，[`Robot`](src/main/java/frc/robot/Robot.java) 在 10 ms 主循环中协调输入采集、命令调度和输出更新。

| 模块 | 职责 |
| --- | --- |
| [`controls/`](src/main/java/frc/robot/controls/) · [`commands/`](src/main/java/frc/robot/commands/) | 手柄输入、按键绑定、驾驶命令与辅助控制 |
| [`opmode/`](src/main/java/frc/robot/opmode/) · [`pathplanning/`](src/main/java/frc/robot/pathplanning/) | 运行模式、自动程序、轨迹加载与跟随算法 |
| [`superstructure/`](src/main/java/frc/robot/superstructure/) | 机构请求、状态转移与动作编排 |
| [`subsystems/`](src/main/java/frc/robot/subsystems/) | 各子系统的控制逻辑、设备配置及实车与仿真 IO |
| [`robotstate/`](src/main/java/frc/robot/robotstate/) | 跨模块共享的位姿、电源和健康状态 |
| [`field/`](src/main/java/frc/robot/field/) | 场地布局、目标点与红蓝联盟坐标变换 |

[单元与集成测试](src/test/java/frc/robot/)位于 `src/test`，[整车仿真场景](src/simtest/java/frc/robot/)位于 `src/simtest`。其他 WPILib 项目可单独复用 [`scripts/sim`](scripts/sim/README.md) 中的驾驶站与手柄模拟接口。

## 开发文档

- **系统设计** · [架构与数据流](ARCHITECTURE.md) · [定位与视觉融合](docs/guidance/localization-walkthrough.md) · [机构开发](docs/reference/module-template.md)
- **仿真与调试** · [运行与回放](docs/guidance/acceptance.md) · [测试场景与按键](docs/reference/verification-scenarios.md) · [日志字段](docs/reference/logging.md)
- **实车测试** · [标定](docs/guidance/calibration.md) · [调参](docs/guidance/tuning.md)
- **参与开发** · [开发流程](docs/guidance/development.md) · [Git 规范](docs/guidance/git-workflow.md)
