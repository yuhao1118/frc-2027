# 6766 · 2027 起始工程

机器人 profile 共用 Commands v2 控制代码，包含 Phoenix 底盘、Choreo 自动、PathPlanner 约束解算、多相机定位、驾驶辅助和 CANdle 灯效。SIM 使用官方 SimSwerveDrivetrain 物理模型（5 ms Notifier 推进），REPLAY 从原始传感器输入重新计算定位与控制。

当前配置中 CombatA（6766）已迁移 2026 旧工程硬件参数（KrakenX60、几何/传动/CAN/ID/零位/电流限值）并 `commissioned=true`（仅底盘；实车驱动仍需固件/接线核实与用户授权）；CombatB（12429）仍是未标定示例。仿真与回放用 CombatA 配置。未知代号与未 commissioning 的实车配置不创建运动设备。

## 1. 快速运行

需要 Java 25（`JAVA_HOME` 指向你的 JDK）。首次克隆先按 [工作区搭建](docs/guidance/workspace-setup.md) 安装依赖并初始化研究仓库。以下命令在工程根目录执行；Windows PowerShell 使用 `.\gradlew.bat`：

```sh
./gradlew build
./gradlew run -Dfrc.sim.pose=0,0,0
```

`build` 编译 Java/JNI 并运行普通测试与格式检查。`run` 启动交互仿真，手柄与自动见下方第 2 节；回放走 AdvantageKit 原生 REPLAY 模式，见第 3 节。

## 2. 手柄与自动

交互仿真：

```sh
./gradlew run -Dfrc.sim.pose=0,0,0
```

`run` 是持续运行入口，默认物理与估计零点一致。通过官方 DS 输入需先按 [工作区搭建](docs/guidance/workspace-setup.md) 4.1 节加载 `HALSIM_EXTENSIONS` 对应平台 DS 扩展；裸 `./gradlew run` 只启动 SIM，不默认已能接 DS 输入。通过 Driver Station 配置 Gamepad 0 并使能 Teleop；WPILib “Simulate Robot Code”可启用 GUI。交互自动需在启动时把真值摆到路径起点，例如 `-Dfrc.sim.pose=2,2,0`，再在 DS 选对应自动 opmode 使能；不能靠 reset 移动车身。

SIM 视觉经 NT 往返（生产端发布原始 PhotonPipelineResult，读取端复用实车入口）；标准场地图发布在 `VisionSystemSim-main/Sim Field`，显示机器人真值、本轮曝光相机位姿、apriltag 和二维可见目标（三台相机均接入，画面不固定同时显示三台）。三维识别线使用 `RealOutputs/Vision/<相机>/TagPoses`，保留标签高度与相机来源；估计机器人读取 `Localization/FusedPose`，绑定步骤见 [AdvantageScope 指引](dashboards/advantagescope/README.md)。模拟相机画面（含标签检测叠加）默认开启，在 AdvantageScope Camera Streams 查看 `sim-6766-A-<相机>-processed`；性能敏感时用 `-Dfrc.sim.vision.streams=false` 关闭。识别与定位用 WPILib 内置 2026 Rebuilt welded 布局（`Fields.FRC_2026_REBUILT_WELDED`，2027 官方场地发布后替换）。

场地由 RobotContainer 经 `FieldAssembly.create()` 必需装配，视觉直接使用同一原生 `Field`。布局选择、练习点、尺寸查询和联盟转换统一在 `src/main/java/frc/robot/field/` 维护，换场地时不修改视觉或容器；Choreo 路线资源另按新场地制作。

| 操作 | 行为 |
| --- | --- |
| 左摇杆 / 右摇杆 X | 场地平移 / 转向；左肩键切换机器人坐标 |
| 右肩键 | 25% 慢速 |
| 下方主按钮 | 按住 X 锁轮，优先于辅助和方向重置 |
| 上方主按钮 | 按住保持开始时的场地朝向；转向输入超过 0.15 时退出 |
| 左方主按钮 | 按住对位到练习点 `(3,3,0)`，红方按场长镜像；定位不足、接管或超时退出 |
| Start | 重置驾驶员前方参考，保持场地位姿和 IMU 原始零点 |

自动由 DS 的 opmode 选择器选择：`Hold`、两条简单测试路径 `straight / arc`，以及轮径标定和行走/转向正反向动态、准静态电压辨识。联盟在自动 opmode 开始时冻结；赛季路线在 2027 开题后自行制作。

## 3. 验证与回放

```sh
./gradlew test
```

普通测试覆盖调度、绑定、定位、视觉、灯效与自动生命周期。回放走 AdvantageKit 原生 REPLAY 模式：源日志的原始输入由 `Logger.processInputs` 恢复，控制重新运行，不再维护自定义回放工具。实车精度、CAN、固件与 CANdle 动画恢复仍需设备验收。

## 4. 配置与生成

| 依赖 | 固定版本 |
| --- | --- |
| WPILib / GradleRIO / Commands v2 | `2027.0.0-alpha-8` / Java 25 |
| AdvantageKit | `27.0.0-alpha-7` |
| Phoenix / corvus | `26.70.0-alpha-2` / `26.70.0` |
| PathPlanner / Choreo | `2027.0.0-alpha-4.1` / `2027.0.0-alpha-3` |
| PhotonVision | `dev-v2027.0.0-alpha-2-90-g36248706`，相机端需匹配 |

```sh
python3 scripts/generate_swerve.py
```

CTRE 的标准输入和官方原始输出保存在 `generation/ctre/`。生成链只有一种官方输入：底盘身份（`swerve.json` / `swerve-b.json` → `TunerConstants6766.java` / `TunerConstants12429.java`）。A（6766）的 `swerve.json` 已填旧真车值（`can_s1`、Pigeon30、四模块 ID/零位/传动/几何、slip60/steer60），B（12429）仍是未测量示例。真实 IO 直接使用对应生成的底盘和四轮常量；行走轮/方位增益写在 `TunerConstants` 的 `driveGains`/`steerGains`，由 native `SwerveModule` 构造时读取四轮常量中的增益并应用，不在真实 IO 追加第二次 apply。原始输出分别保存为对应 `*.java.raw`。官方生成结构不手改；标定参数允许人工二次标定，再生成会覆盖标定值，重生成后必须 review 核对/恢复。接入流程见 [CTRE 底盘接入](docs/guidance/ctre-integration.md)。

`TunerConstants6766` 的 drive 增益为基线转子单位电压值（kP 0.15965973333333333 / kS 0.2568625 / kV 0.12205576154074074 / kA 0.008675472213333334），drive 与 steer 均用 Voltage + FOC；A/B 默认 Pro=true，B 未 commissioning。质量/惯量（46.2/10.11099365）源旧 Choreo 导入、非本轮实测，实测极速 5.12 已人工回填到 `kSpeedAt12Volts`；DriveConfig 轮组限速仍为 5.12，native 速度闭环不以 `SpeedAt12Volts` 限制输出。

下载[官方 Choreo](https://choreo.autos/)，打开 `src/main/deploy/choreo/6766-A.chor`，填写机器人模型、制作路线并求解导出 `.traj`。质量、惯量与驾驶限制在 DriveConfig 维护，共享轮组几何从 CTRE 常量读取；修改物理参数后同时在 Choreo 更新模型并重新求解（CLI `--generate --all-trajectory`）。本轮保留现有 Choreo 模型参数和 `straight/arc` 资产，PathPlanner 的电机数学模型已切换为 FOC。

实际部署使用标准 `./gradlew deploy -PteamNumber=<实际队号>`，需完成 [实车标定](docs/guidance/calibration.md)。本次未执行部署。

## 5. 开发导航

- [架构与线程边界](ARCHITECTURE.md) · [AI/开发硬约束](AGENTS.md) · [spec 驱动开发](docs/guidance/spec-driven-development.md)
- [新电脑搭建](docs/guidance/workspace-setup.md) · [环境与依赖](docs/guidance/environment.md) · [开发入门](docs/guidance/development.md)
- [代码风格](docs/guidance/code-style.md) · [分支管理](docs/guidance/git-workflow.md) · [技术调研](docs/guidance/research.md) · [CTRE 电机使用手册](docs/guidance/ctre-motor-best-practices.md)
- [坐标、时间与配置](docs/reference/coordinates-config.md) · [日志契约与诊断](docs/reference/logging.md) · [仿真验证场景](docs/reference/verification-scenarios.md) · [调参规则](docs/guidance/tuning.md)
- [底盘](src/main/java/frc/robot/subsystems/drive/AGENTS.md) · [视觉/定位](src/main/java/frc/robot/localization/AGENTS.md) · [自动](src/main/java/frc/robot/pathplanning/AGENTS.md) · [灯效](src/main/java/frc/robot/subsystems/lights/AGENTS.md)
- [AdvantageScope 布局](dashboards/advantagescope/README.md) · [模块模板](docs/reference/module-template.md)
- Agent Skill：[setup](.agents/skills/frc-setup/SKILL.md) · [run](.agents/skills/frc-run/SKILL.md) · [observe](.agents/skills/frc-observe/SKILL.md) · [debug](.agents/skills/frc-debug/SKILL.md)

所有改动先按 [spec 驱动开发](docs/guidance/spec-driven-development.md) 分类：Full / Lite 经当前版本 review 后实施；符合 Fast path 条件的改动说明理由后直接实施。

AdvantageScope 的通用坐标网格不代表 2027 官方场地。Windows/Linux 运行与实车 CAN、固件、精度、CANdle 动画恢复仍需在对应平台验收。
