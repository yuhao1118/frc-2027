# 6766 · 2027 起始工程

机器人 profile 共用 Commands v2 控制代码，包含 Phoenix 底盘、Choreo 自动、PathPlanner 约束解算、多相机定位、驾驶辅助和 CANdle 灯效。SIM 使用独立轮力物理模型，REPLAY 从原始传感器输入重新计算定位与控制。

当前配置是未标定示例，CombatA（6766）与 CombatB（12429）参数未齐时均保持未配置；仿真与回放用 CombatA 配置。未知代号与未 commissioning 的实车配置不创建运动设备。

## 1. 快速运行

需要 Java 25（`JAVA_HOME` 指向你的 JDK）。以下命令在工程根目录执行：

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

`run` 是持续运行入口，默认物理与估计零点一致。通过 Driver Station 配置 Gamepad 0 并使能 Teleop；WPILib “Simulate Robot Code”可启用 GUI。交互自动需在启动时把真值摆到路径起点，例如 `-Dfrc.sim.pose=2,2,0`，再在 DS 选对应自动 opmode 使能；不能靠 reset 移动车身。

SIM 视觉经 NT 往返（生产端发布原始 PhotonPipelineResult，读取端复用实车入口）；标准场地图发布在 `VisionSystemSim-main/Sim Field`，显示机器人真值、三台相机、apriltag 和二维可见目标。三维识别线使用 `RealOutputs/Vision/<相机>/TagPoses`，保留标签高度与相机来源；估计机器人读取 `Localization/FusedPose`，绑定步骤见 [AdvantageScope 指引](dashboards/advantagescope/README.md)。模拟相机画面（含标签检测叠加）默认开启，在 AdvantageScope Camera Streams 查看 `sim-6766-A-<相机>-processed`；性能敏感时用 `-Dfrc.sim.vision.streams=false` 关闭。识别与定位用 WPILib 内置 2026 Rebuilt welded 布局（`Fields.FRC_2026_REBUILT_WELDED`，2027 官方场地发布后替换）。

场地由 RobotContainer 经 `FieldAssembly.create()` 必需装配，视觉直接使用同一原生 `Field`。布局选择、练习点、尺寸查询和联盟转换统一在 `src/main/java/frc/robot/field/` 维护，换场地时不修改视觉或容器；Choreo 路线资源另按新场地制作。

| 操作 | 行为 |
| --- | --- |
| 左摇杆 / 右摇杆 X | 场地平移 / 转向；左肩键切换机器人坐标 |
| 右肩键 | 25% 慢速 |
| 下方主按钮 | 按住 X 锁轮，优先于辅助和方向重置 |
| 上方主按钮 | 按住保持开始时的场地朝向；转向输入超过 0.15 时退出 |
| 左方主按钮 | 按住对位到练习点 `(3,3,0)`，红方按场长镜像；定位不足、接管或超时退出 |
| Start | 重置驾驶员前方参考，保持场地位姿和 IMU 原始零点 |

自动由 DS 的 opmode 选择器选择：`Hold`、六条标定路径 `straight / arc / figure8 / rotateTranslate / return / continuous`，以及轮径标定和行走/转向正反向动态、准静态电压辨识。联盟在自动 opmode 开始时冻结。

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
./gradlew exportModels
python3 tools/generate_trajectories.py
python3 tools/verify_assets.py
./gradlew packageSystemCore
```

生成输入、corvus 原始输出、版本与校验和保存在 `generation/`。轨迹是本工程脚本按 Choreo alpha3 格式生成的保守标定路线，未经过 Choreo 求解器优化；Java `ChoreoVars` 也由该脚本导出。正式赛季路线在 Choreo GUI 生成后需更新资产清单并重新验证模型。

`packageSystemCore` 生成离线归档 `build/distributions/frc-2027-systemcore.zip`，包含程序 JAR、Java 依赖、SystemCore 原生 ZIP、deploy 资源和生成来源。此任务不连接机器人。实际部署使用 `./gradlew deploy -PteamNumber=<实际队号>`，需完成 [实车标定](docs/guidance/calibration.md)；本次未执行部署。

## 5. 开发导航

- [架构与线程边界](ARCHITECTURE.md) · [AI/开发硬约束](AGENTS.md) · [入门与新增模块](docs/guidance/development.md)
- [坐标、时间与配置](docs/reference/coordinates-config.md) · [日志契约与诊断](docs/reference/logging.md) · [调参规则](docs/guidance/tuning.md)
- [底盘](src/main/java/frc/robot/subsystems/drive/AGENTS.md) · [视觉/定位](src/main/java/frc/robot/localization/AGENTS.md) · [自动](src/main/java/frc/robot/pathplanning/AGENTS.md) · [灯效](src/main/java/frc/robot/subsystems/lights/AGENTS.md)
- [AdvantageScope 布局](dashboards/advantagescope/README.md) · [模块模板](docs/reference/module-template.md) · [迁移记录](specs/20261130-season-starter/migration.md)

练习场 JSON 和 AdvantageScope 的通用坐标网格均不代表 2027 官方场地。Windows/Linux Phoenix 原生烟测入口已编译，尚未在相应平台运行；实车 CAN、固件、精度和 CANdle 动画恢复仍需设备验收。
