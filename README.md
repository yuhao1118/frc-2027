# Team 6766 · FRC 2027

[快速启动](#快速启动) · [项目结构](#项目结构) · [系统架构](ARCHITECTURE.md) · [开发文档](#开发文档)

Team 6766 的 2027 赛季机器人控制软件，基于 Java 25 和 WPILib Commands v3 开发。项目面向 SystemCore 控制器，支持实车运行、桌面仿真和日志回放。

> [!NOTE]
> 项目处于**赛前开发阶段**，[构建配置](src/main/navigation/field.properties)与桌面仿真默认使用[综合训练场](simulation/fields/practice/README.md)，也可切换历年场地。电梯机构、对位目标和自动路线均为练习示例。赛季机构与任务将在 2027 赛题公布后确定。

## 核心特性

- **[Swerve 底盘控制](src/main/java/frc/robot/subsystems/drive/Drive.java)** — 手动驾驶、辅助对位和自动跟随共用速度控制接口。PathPlanner 根据轮组约束生成转向角、轮速和轮力目标。
- **[多相机定位](src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java)** — 底盘按采样时间更新里程计，按曝光时间融合多路 AprilTag 观测，向驾驶和自动程序提供统一的位姿估计。默认三台 PhotonVision，可[按配置接入 Limelight](src/main/java/frc/robot/subsystems/vision/AGENTS.md#增加一台相机)。
- **[动态寻路](src/main/deploy/README.md#动态寻路和地图)** — 桌面蓝方从当前位置规划。自动选 `practice-pathfind` 或三桩 `practice-three-post`，手动停稳后按住 Back。训练场绕岛和硬柱到绿框，历年场地绕当年的固定障碍。
- **[自动轨迹跟随](src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java)** — 按 Choreo 轨迹中的标记检查过点与停稳条件。到达终点后，位置、朝向和速度须持续满足容差，跟随器才报告成功。
- **[机构协调](src/main/java/frc/robot/superstructure/Superstructure.java)** — 自动与遥控模式共用一套上层状态机。各机构负责基础动作、到位判断和故障处理，状态机负责动作顺序与切换条件。
- **[固定路线练习](src/main/java/frc/robot/opmode/utility/CourseOpModes.java)** — 在 Utility → Course 选择折返、穿桩、双八或穿门。可用 `./gradlew simAcceptance -Pscenario=course-auto -Pcourse=slalom` 验证穿桩停车。
- **[整车仿真测试](src/simtest/java/frc/robot/RobotBehaviorTest.java)** — 模拟驾驶站向实车控制程序提供输入，JUnit 读取本次 AdvantageKit 日志，验证命令调度、仿真模型的运动和退出状态。

## 快速启动

开发环境需要 Git、JDK 25 和 [WPILib 2027 Alpha](docs/guidance/environment.md#1-编译必需项)。构建测试和运行桌面仿真还需 [CMake 3.24+ 与 C 编译工具](docs/guidance/workspace-setup.md#桌面物理库)。首次使用先[安装环境](docs/guidance/workspace-setup.md#1-安装环境)，再[获取源码](docs/guidance/workspace-setup.md#2-克隆项目)。

### 构建与测试

在仓库根目录使用 Gradle Wrapper。Windows PowerShell 下将 `./gradlew` 替换为 `.\gradlew.bat`。

```sh
./gradlew build
```

构建包含代码格式检查、编译、单元测试与桌面集成测试（需要上述 C 工具链）。只核对 Java 主程序编译可运行 `./gradlew :compileJava`；整车行为用下方 `simAcceptance` 另测。日常开发和提交按[测试分级](docs/guidance/development.md#改动后跑哪些测试)选择命令。

### 桌面仿真

```sh
./gradlew simScenarios
./gradlew simAcceptance -Pscenario=teleop -PsimWorld=practice
```

`simScenarios` 列出可用场景。`teleop` 场景模拟遥控驾驶、驾驶员接管和手柄断连，无需连接机器人、驾驶站或手柄。

测试通过时，终端显示 `teleop SUCCESS` 和 `BUILD SUCCESSFUL`，并输出 `source.wpilog` 的路径。使用 [AdvantageScope](dashboards/advantagescope/README.md) 查看本次运行，或通过 [AdvantageKit 回放](docs/guidance/acceptance.md#读日志或回放)在相同输入下重新计算控制输出。

### 进训练场开车

接手柄时，打开本机 FIRST Driver Station，目标选 `127.0.0.1`，接 0 号口、蓝方。用下列命令把车放在黄十字。

```sh
./gradlew run -PsimInput=ds "-Dfrc.sim.pose=5,4,0"
```

选 Teleop 后，左杆按场地方向平移，右杆转向。停稳、摇杆回中，按住 **Back / View** 去绿框，松开退出。切到 Autonomous 后选 **practice-pathfind** 可从当前位置自动规划。普通训练场还可选 **practice-three-post**，需从三桩放线框出发。短程只显示单目标。详见[手柄、短程和自动起步](docs/guidance/acceptance.md#用真手柄和本机-first-ds)。

用键盘练习时，先停止上一条命令，再运行下面的 SimGUI。

```sh
./gradlew run -PsimInput=gui
```

SimGUI 默认带有驾驶站、状态、告警和手柄分区布局，Keyboard 0 已映射到 0 号口。换真实手柄时仍可手动映射，确认蓝方、Teleop 和摇杆回中，再启动机器人。详见[键盘与 SimGUI](docs/guidance/acceptance.md#用键盘和-simgui)。按[驾驶布局](dashboards/advantagescope/README.md#驾驶训练场)安装场地和车辆，导入 `training.json`。在 AdvantageScope 选 **File → Connect to Simulator → NetworkTables (AdvantageKit)**。也可走 [FIRST Driver Station 本机入口](docs/guidance/acceptance.md#人辅助验收)。

![AdvantageScope 驾驶训练视图，蓝方绕桩、中央障碍、北侧直坡和红方窄门](specs/20261221-frc-simulation/assets/field-after.png)

- **手动**可沿长边做急停折返、进三桩区变向，或横穿场地进绿框。加 `-PwheelGrip=0.8` 或 `-PwheelWearMm=1` [模拟旧轮](docs/reference/verification-scenarios.md#换轮胎与梁高)。加 `-PsimWorld=2025` 可去当年场地练习。历年场地保留平面驾驶、固定障碍和标签。
- **过坡**可沿训练场北侧直接开上去，或加 `-Dfrc.sim.pose=8.5,7.15,0` 从坡前出发。`-PframeClearanceMm=44.45` 把梁底降到 44.45 mm。用[车底视图](dashboards/advantagescope/README.md#怎么看出车架在坡上)看哪里承重，也能[重跑腾空、刹车和托底](docs/reference/verification-scenarios.md#冲坡回中和托底)。
- **三桩八字自转六圈**用 `./gradlew simAcceptance -PsimWorld=practice -Pscenario=pathfind-three-post "-Dfrc.sim.pose=1.20,4.00,0"`。起步要在放线框内，避开软桩，留足车身和转向空间。
- **动态绕障**用 `./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5.35,4.35,10"` 试一次偏摆起步。在 SimGUI 用 `./gradlew run -PsimInput=gui "-Dfrc.sim.pose=5,4,0"`，选蓝方并等定位就绪。手动松开 Back 或推杆即可接管。见[按键配置](docs/guidance/acceptance.md#用键盘和-simgui)和[四场验证](docs/reference/verification-scenarios.md#动态寻路)。

- **固定训练**用 `./gradlew run -PsimInput=gui -Pcourse=double-eight` 把车放在双 8 起点，再从 DS 的 Utility → Course 选 `course-double-eight`。若改选另一条[自动路线](src/main/deploy/README.md)，先驾驶到对应起点并让车头与预览重合。切换选项和重置定位都不会移动实际车身。无人运行用 `./gradlew simAcceptance -Pscenario=course-auto -Pcourse=double-eight`。
- **验证定位**用 `./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=push`。后车从坡前追撞，空转的轮子仍会累计里程。对照实际车身和融合位置，看落地后多久能重新对准。[验收记录](specs/20261221-frc-simulation/report.md)分开记录物理表现、机器人响应和需要实车复核的假设。

### 下载程序到机器人

连接机器人网络，在 FIRST Driver Station 中保持机器人禁用（Disabled）。核对[部署队号](.wpilib/wpilib_preferences.json)（默认 `6766`）与目标车一致，经现场负责人同意后在仓库根目录执行以下命令。

```sh
./gradlew deploy
```

部署完成后，确认终端显示 `BUILD SUCCESSFUL`，驾驶站的 `Communications` 和 `Robot Code` 指示灯均为绿色。启动机器人前，请完成[实车检查](docs/guidance/acceptance.md#实车)。程序默认使用训练场，下载前先核对场地、标签和地图。实车不开放动态寻路或新增的响应试验。见[部署资源及打包说明](src/main/deploy/README.md#换车和打包)。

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

[普通测试](src/test/java/frc/robot/)和[整车场景](src/simtest/java/frc/robot/)分开运行。[simulation](simulation/README.md) 管理 MuJoCo、轮胎、电池、设备适配、场地和[车型接线](simulation/robots/combat-a/)。[练习场](simulation/fields/practice/README.md)可直接驾驶，[自动路线](src/main/deploy/README.md)随机器人程序提供。其他队伍也能单独复用 [驾驶站和手柄输入](scripts/sim/README.md)。

## 开发文档

- **系统设计** · [架构与数据流](ARCHITECTURE.md) · [定位与视觉融合](docs/guidance/localization-walkthrough.md) · [机构开发](docs/reference/module-template.md)
- **仿真与调试** · [运行与回放](docs/guidance/acceptance.md) · [测试场景与按键](docs/reference/verification-scenarios.md) · [日志字段](docs/reference/logging.md)
- **实车测试** · [标定](docs/guidance/calibration.md) · [调参](docs/guidance/tuning.md) · [底盘试验卡](docs/guidance/drive-validation.md)
- **参与开发** · [开发流程](docs/guidance/development.md) · [Git 规范](docs/guidance/git-workflow.md)
