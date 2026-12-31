# Team 6766 · FRC 2027

[快速启动](#快速启动) · [项目结构](#项目结构) · [系统架构](ARCHITECTURE.md) · [开发文档](#开发文档)

Team 6766 的 2027 赛季机器人控制软件，基于 Java 25 和 WPILib Commands v3 开发。项目面向 SystemCore 控制器，支持实车运行、桌面仿真和日志回放。

> [!NOTE]
> 项目处于**赛前开发阶段**，[构建配置](build.gradle)与桌面仿真默认使用[综合训练场](simulation/fields/practice/README.md)，也可切换历年场地。电梯机构、对位目标和寻路任务均为练习示例。赛季机构与任务将在 2027 赛题公布后确定。

## 核心特性

- **[Swerve 底盘控制](src/main/java/frc/robot/subsystems/drive/Drive.java)** — 普通驾驶和面键辅助用 Phoenix 解算轮组。自动跟随直接使用 PathPlanner 的轮组目标和轮力。
- **[多相机定位](src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java)** — 底盘按采样时间更新里程计，按曝光时间融合多路 AprilTag 观测，向驾驶和自动程序提供统一的位姿估计。默认三台 PhotonVision，可[按配置接入 Limelight](src/main/java/frc/robot/subsystems/vision/AGENTS.md#增加一台相机)。
- **[四种驾驶命令](src/main/java/frc/robot/commands/drive/AGENTS.md)** — 在已知净空处直接对位或沿线行驶。需要绕障时，PathPlanner 从实测位置规划到一个目标，或沿任务给出的多个位姿连续行驶。
- **[自动任务](src/main/java/frc/robot/opmode/auto/)** — 单点绕障前往任务区，多点沿已知通道连续行驶。需要在入口停车时用 Coroutine 串联。要直接接入点列则用原生寻路接续。升降前另查原工位和电梯反馈。
- **[机构协调](src/main/java/frc/robot/superstructure/Superstructure.java)** — 自动与遥控模式共用一套上层状态机。各机构负责基础动作、到位判断和故障处理，状态机负责动作顺序与切换条件。
- **[训练与调参](docs/guidance/tuning.md#三桩在线调参)** — 直接对位、单点和多点寻路共用平移与航向增益。每趟启动时读取一次原生 Tunable。
- **[整车仿真测试](src/simtest/java/frc/robot/RobotBehaviorTest.java)** — 模拟驾驶站向实车控制程序提供输入，JUnit 读取本次 AdvantageKit 日志，验证命令调度、仿真模型的运动和退出状态。

## 快速启动

开发环境需要 Git、JDK 25 和 [WPILib 2027 Beta 1](docs/guidance/environment.md#1-编译必需项)。构建测试和运行桌面仿真还需 [CMake 3.24+ 与 C 编译工具](docs/guidance/workspace-setup.md#桌面物理库)。首次使用先[安装环境](docs/guidance/workspace-setup.md#1-安装环境)，再[获取源码](docs/guidance/workspace-setup.md#2-克隆项目)。

### 双击打开工作台

在工程根目录双击 **[Launcher.sh](Launcher.sh)**。工作台在终端里打开，无需输入命令。首次下载依赖和编译可能需要几分钟。如果双击只看到脚本内容或空白终端，按[首次打开说明](docs/guidance/workspace-setup.md#首次打开工作台)选择打开方式。

| 按键 | 任务 | 怎么用 |
| --- | --- | --- |
| `1` | [本地仿真](#进训练场开车) | 默认打开这一页。选驾驶方式、场地和初始位置，再选「启动仿真」。换场前先选「停止仿真」 |
| `2` | [实车下载](#下载程序到机器人) | 现场获准后核对目标队号和场地。「下载」直接替换并重启车上程序，没有二次确认 |
| `3` | [编译与检查](#构建与测试) | 「快速编译」检查主程序。「构建与测试」还会检查格式、跑普通测试并打包 |

用 `↑` `↓` 移动，`←` `→` 改选，移到操作按钮按回车执行。编辑数值时，数字只填入当前格，回车完成，`Esc` 取消，`Ctrl+U` 清空。按 `L` 收放 Gradle 输出，展开后用 `PgUp` 和 `PgDn` 翻页，`C` 复制。空闲时按 `R` 重读工程，按 `Q` 退出。维护者见[工作台构建说明](launcher/README.md)。

### 构建与测试

在仓库根目录使用 Gradle Wrapper。Windows PowerShell 下将 `./gradlew` 替换为 `.\gradlew.bat`。

```sh
./gradlew build
```

构建包含代码格式检查、编译、单元测试与桌面集成测试（需要上述 C 工具链）。只核对 Java 主程序编译可运行 `./gradlew :compileJava`；整车行为用下方 `simAcceptance` 另测。日常开发和提交按[测试分级](docs/guidance/development.md#改动后跑哪些测试)选择命令。

### 桌面仿真

```sh
./gradlew simScenarios
./gradlew simAcceptance -Pscenario=teleop -Pworld=practice
```

[场地选择](src/main/deploy/README.md#动态寻路和地图)同时决定机器人包和仿真使用的资源，默认 `practice`。用 `-Pworld=2025` 只覆盖本次构建。

`simScenarios` 列出可用场景。`teleop` 场景模拟遥控驾驶、驾驶员接管和手柄断连，无需连接机器人、驾驶站或手柄。

测试通过时，终端显示 `teleop SUCCESS` 和 `BUILD SUCCESSFUL`，并输出 `source.wpilog` 的路径。使用 [AdvantageScope](dashboards/advantagescope/README.md) 查看本次运行，或通过 [AdvantageKit 回放](docs/guidance/acceptance.md#读日志或回放)在相同输入下重新计算控制输出。

### 进训练场开车

在工作台选「本地仿真」和「综合训练场」。用键盘练车选 **SimGUI**。用 **FIRST Driver Station** 时另开本机驾驶站，目标选 `127.0.0.1`，手柄接 0 号口，选蓝方。

两种方式都能在「初始位置」选「自定义」。按[场地中心坐标](simulation/fields/practice/README.md#现场怎样摆)依次填车心 X、Y（米）和朝向（度）。例如填 `3.259`、`0.0215`、`180` 从黄十字朝红方出发。切回「场地默认」取消摆位。

「高级设置」可以调轮胎、训练场车梁高度、视频流和随机种子。「电池模型」选 AGM 或 WPILib，分别对应 `-Pbattery=agm`、`-Pbattery=wpilib`。选「默认」时沿用工程设置，当前默认 AGM。「恢复默认」只重置高级项。

从命令行用本机驾驶站在黄十字起步，可运行以下命令。

```sh
./gradlew run -PsimInput=ds "-Dfrc.sim.pose=3.259,0.0215,180"
```

选 **Teleop** 后，左杆按场地方向平移，右杆转向。联盟已知、精定位确认后，停稳、摇杆回中，按住 **Back / View** 前往[训练场目标 (−6.941, 0.0215, 180°)](src/main/java/frc/robot/field/FieldConstants.java)，松开退出。

以下三项 **Auto** 是赛前练习，红蓝双方共用固定位置，要求联盟已知且未接入 FMS。启动前核对[摆位与预览](docs/guidance/acceptance.md#用真手柄和本机-first-ds)。

| 驾驶站选项 | 任务 |
| --- | --- |
| `practice-pathfind` | 与 Back 去同一目标。若目标被占，允许停在 PathPlanner 选出的附近可达点。2026 场地可观察这个差别 |
| `practice-three-post` | 从训练场起步框出发，按 31 个 waypoint 绕三桩，目标是在第 16 次放线访问时朝蓝方停稳。节点速度与交接距离见[三桩练习](src/main/deploy/README.md#三桩练习)。其他场地有必经点被占时拒绝出发 |
| `practice-cycle` | 仅训练场。电梯复位后出发，到达指定工位并停稳后升梯和降梯。等待每一步的实际到位反馈 |

用键盘练习时，先停止上一条命令，再运行下面的 SimGUI。

```sh
./gradlew run -PsimInput=gui
```

SimGUI 默认带有驾驶站、状态、告警和手柄分区布局，Keyboard 0 已映射到 0 号口。换真实手柄时仍可手动映射，确认站位、Teleop 和摇杆回中，再启动机器人。详见[键盘与 SimGUI](docs/guidance/acceptance.md#用键盘和-simgui)。按[驾驶布局](dashboards/advantagescope/README.md#驾驶训练场)安装场地和车辆，导入 `training.json`。在 AdvantageScope 选 **File → Connect to Simulator → NetworkTables (AdvantageKit)**。也可走 [FIRST Driver Station 本机入口](docs/guidance/acceptance.md#人辅助验收)。

![AdvantageScope 驾驶训练视图，蓝方绕桩、中央障碍、北侧直坡和红方窄门](specs/20261221-frc-simulation/assets/field-after.png)

- **手动**可沿长边做急停折返、进三桩区变向，或横穿场地进绿框。加 `-PwheelGrip=0.8` 或 `-PwheelWearMm=1` [模拟旧轮](docs/reference/verification-scenarios.md#换轮胎与梁高)。加 `-Pworld=2025` 可去当年场地练习。历年场地保留平面驾驶、固定障碍和标签。
- **过坡**可沿训练场北侧直接开上去，或加 `-Dfrc.sim.pose=-0.241,-3.1285,180` 从坡前出发。`-PframeClearanceMm=44.45` 把梁底降到 44.45 mm。用[车底视图](dashboards/advantagescope/README.md#怎么看出车架在坡上)看哪里承重，也能[重跑腾空、刹车和托底](docs/reference/verification-scenarios.md#冲坡回中和托底)。
- **三桩八字绕行**用 `./gradlew simAcceptance -Pworld=practice -Pscenario=pathfind-three-post`。在放线框内摆好车，按[三桩任务](src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java)的坐标和车头角连续通过。三根桩都有碰撞体，地图禁止穿桩。放线位姿在 [FieldConstants](src/main/java/frc/robot/field/FieldConstants.java)，改点后用这个场景复核净空。
- **视觉绕行**用 `./gradlew simAcceptance -Pscenario=pathfind-auto -Pworld=practice -Pcondition=avoid -Dfrc.sim.vision.streams=false`。前视相机检测横移车的保险杠，单点导航途中换路。看[整车判据](docs/reference/verification-scenarios.md#动态寻路)和[寻路日志](docs/reference/logging.md#动态寻路)。实车默认只装三路标签相机。
- **单点寻路**用 `./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=2.909,-0.3285,-170"` 试一次偏摆起步。在 SimGUI 用 `./gradlew run -PsimInput=gui "-Dfrc.sim.pose=3.259,0.0215,180"`，选蓝方并等定位就绪。手动松开 Back 或推杆即可接管。见[按键配置](docs/guidance/acceptance.md#用键盘和-simgui)和[四场验证](docs/reference/verification-scenarios.md#动态寻路)。
- **重启练习**用 `./gradlew simAcceptance -Pscenario=restart -Pworld=practice`。三桩起步转向后停用，模拟车手按融合位姿开回起点，重新启动完成 16 次放线访问。手动练习也可用 `-Dfrc.sim.pose=4.259,0.0215,180` 等[摆车选项](simulation/fields/practice/README.md)。
- **验证定位**用 `./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=push`。后车从坡前追撞，空转的轮子仍会累计里程。对照实际车身和融合位置，看落地后多久能重新对准。[验收记录](specs/20261221-frc-simulation/report.md)分开记录物理表现、机器人响应和需要实车复核的假设。

### 下载程序到机器人

先取得现场负责人许可，连接机器人网络，在 FIRST Driver Station 中保持机器人禁用（Disabled）。**核对电脑实际连接的机器人**，检查场地、地图、标签和净空。GradleRIO 也会尝试 USB 等共享地址，选中队号不能证明连对了车。

**在 `event/` 分支下载前先看 `git status`。** 工作台和命令行都会把未忽略的改动（含新文件）提交到本地，再开始连接机器人。不会自动推送。见[比赛分支与部署快照](docs/guidance/git-workflow.md#比赛分支与部署快照)。

在工作台按 `2`，选择与目标车一致的队号，再选实车场地。这一页不沿用仿真设置。移到「下载」按一次回车就会替换并重启车上程序。下载中不要关闭终端。若连接中断或终端意外关闭，请现场核查结果再决定是否重试。

从命令行下载时，核对[部署队号](.wpilib/wpilib_preferences.json)（默认 `6766`）与目标车一致后，在仓库根目录执行以下命令。

```sh
./gradlew deploy
```

部署完成后，确认 Gradle 输出显示 `BUILD SUCCESSFUL`，驾驶站的 `Communications` 和 `Robot Code` 指示灯均为绿色。启动机器人前，请完成[实车检查](docs/guidance/acceptance.md#实车)。实车运行和调参另行授权。程序默认使用训练场，实车包提供实时寻路和三项底盘响应。见[部署资源及打包说明](src/main/deploy/README.md#换车和打包)。

## 项目结构

主程序位于 [`src/main/java/frc/robot/`](src/main/java/frc/robot/)。[`RobotContainer`](src/main/java/frc/robot/RobotContainer.java) 按运行模式装配各模块及其 IO，[`Robot`](src/main/java/frc/robot/Robot.java) 在 10 ms 主循环中协调输入采集、命令调度和输出更新。

| 模块 | 职责 |
| --- | --- |
| [`controls/`](src/main/java/frc/robot/controls/) · [`commands/`](src/main/java/frc/robot/commands/) | 手柄输入、按键绑定、驾驶命令与辅助控制 |
| [`opmode/`](src/main/java/frc/robot/opmode/) · [`commands/drive/`](src/main/java/frc/robot/commands/drive/) | 运行模式与任务编排、手动驾驶、对位和寻路 |
| [`superstructure/`](src/main/java/frc/robot/superstructure/) | 机构请求、状态转移与动作编排 |
| [`subsystems/`](src/main/java/frc/robot/subsystems/) | 各子系统的控制逻辑、设备配置及实车与仿真 IO |
| [`robotstate/`](src/main/java/frc/robot/robotstate/) | 跨模块共享的位姿、电源和健康状态 |
| [`field/`](src/main/java/frc/robot/field/) | 选场装配、标签布局、策略坐标与红蓝联盟坐标变换 |

[普通测试](src/test/java/frc/robot/)和[整车场景](src/simtest/java/frc/robot/)分开运行。[simulation](simulation/README.md) 管理 MuJoCo、轮胎、电池、设备适配、场地和[车型接线](simulation/robots/combat-a/)。[练习场](simulation/fields/practice/README.md)可直接驾驶，[地图和训练点](src/main/deploy/README.md)按所选场地打包。其他队伍也能单独复用 [驾驶站和手柄输入](scripts/sim/README.md)。

## 开发文档

- **比赛现场** · [赛前准备、快照和赛后留档](docs/guidance/git-workflow.md#比赛分支与部署快照) · [上一场资格赛 Q12 用的哪份代码](docs/guidance/workspace-setup.md#按场次找比赛日志)
- **系统设计** · [架构与数据流](ARCHITECTURE.md) · [定位与视觉融合](docs/guidance/localization-walkthrough.md) · [机构开发](docs/reference/module-template.md)
- **仿真与调试** · [运行与回放](docs/guidance/acceptance.md) · [测试场景与按键](docs/reference/verification-scenarios.md) · [日志字段](docs/reference/logging.md)
- **实车测试** · [标定](docs/guidance/calibration.md) · [调参](docs/guidance/tuning.md) · [底盘试验卡](docs/guidance/drive-validation.md)
- **参与开发** · [开发流程](docs/guidance/development.md) · [Git 规范](docs/guidance/git-workflow.md)
