# 调研记录

Revision r2 / approved（实施中）/ 用户确认：r2 已批准，原话（2026-12-05）「可以执行」。

记录旧工程、当前工程、Phoenix native、corvus configs、1778 模型与三队参考的一手证据。规则见 [调研指南](../../docs/guidance/research.md)。本轮只读；未改代码/配置/依赖/生成资产。

## 1. 旧工程 AdvantageKit6766 配置（commit `dbbac622`）

仓库 `https://github.com/ATOM-STORM-6766/AdvantageKit6766`（已 `git remote get-url origin` 核实；commit `dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7`）。`src/main/java/frc/robot/generated/TunerConstants.java`（手放仓库的生成产物，旧工程无 corvus 标准输入）：

- `kCANBus = new CANBus("CANivore", "./logs/example.hoot")`（:84）；`kSpeedAt12Volts=5.12`（:89，注释「实测」）；`kCoupleRatio=3.857142857`（:93）；`kDriveGearRatio=6.026785714285714`（:95）；`kSteerGearRatio=26.09090909090909`（:96）；`kWheelRadius=Inches.of(1.960)`（:97）；`kFront2BackDis=kLeft2RightDis=Millimeter.of(554.55)=21.833in`（:99-100）；`kInvertLeftSide=kInvertRightSide=true`（:102-103）；`kPigeonId=30`（:105）；`kSlipCurrent=60A`（:57）；`kSteerFeedbackType=FusedCANcoder`；drive/steer `TalonFX_Integrated`；输出 Voltage。
- 增益：`steerGains` KP100/KD0.5/KS0.1/KV2.501277226446281（:23-31）；`driveGains` KP0.962235/KS0.2568625/KV0.73560392/KA0.052285212（:34-35，KI/KD 未设=0）。
- drive supply 70A（:61-68）；steer stator 60A（:69-77）——这是旧 Tuner source 配置值，作为迁移源；旧 `ModuleIOTalonFX` 实际 `turnConfig = new TalonFXConfiguration()`（不读 steerInitialConfigs），故不声称旧 IO 运行时已实测 60A 生效，只作为新 native 将应用的配置值。
- 四模块 ID/offset：FL drive7/steer8/enc12 offset0.18677；FR 1/2/9 0.27905；BL 5/6/11 0.38525；BR 3/4/10 -0.23267（:147-185）。模块位置 FL(+x,+y) 等。
- 旧 `ModuleIOTalonFX`（:52-267）手动 `new TalonFX`，apply `Slot0`，`Feedback.SensorToMechanismRatio=DriveMotorGearRatio`，`VelocityVoltage` 请求**轮**转/s。
- 旧 `ModuleIOSim.java:42-43`：drive 与 turn 均用 `DCMotor.getKrakenX60Foc(1)`。**这是旧 SIM 的数学模型选择，不证明真车电机型号**。
- 旧 Choreo `1.chor/config`：mass46.2、inertia10.11099365、gearing6.026785714285714、radius1.98in=.050292m、frontLeft/backLeft±.277275m、vmax5000RPM、tmax.7924Nm、cof1.2。
- 旧 PathPlanner `settings.json`：mass74.088/MOI6.883/track.546/radius.048/gear5.143/speed5.45/`krakenX60FOC`——与 Tuner 不符，不采用当硬件真值。

**电机型号来源澄清（用户已确认）**：协调者 `git grep` 核实旧工程全部 Git 跟踪文件**无 Falcon 500**；旧底盘仿真用 `KrakenX60Foc`，旧 PP settings 注释 `krakenX60FOC`。`Falcon500` 只出现在新工程模板配置 `DriveConfig.java:82`。用户已确认真车行走电机为 **Kraken X60**，不再待确认。

**采纳**：上述硬件身份（几何/传动/ID/offset/电流）作 CombatA 迁移源；增益按单位换算迁移；mass/inertia 用旧 Choreo 值（标注非实测）。**不采纳**：旧 hoot 路径、旧手写 IO 架构、旧 PP 不一致 settings、旧 SIM 的 FOC 工厂当新硬件许可。

## 2. 当前工程 frc-2027 现状（基线 `e96491a`）

- 工具链：`org.wpilib.GradleRIO 2027.0.0-alpha-8`、Java25、SystemCore target、AKit `27.0.0-alpha-7`、Phoenix `26.70.0-alpha-2`、PathPlanner `2027.0.0-alpha-4.1`、Choreo `2027.0.0-alpha-3`。
- `swerve.json`（CombatA）为 corvus 示例值：track22.83in/wheel2.0in/drive6.75/steer12.8/coupling0/`can_s1`/Pigeon13/offset全0/不反转/free_speed96.7/slip80/steer_stator40。CAN 字段已是原生 `can_s1`（本工程现有 `CANPort.CAN_S1`），无需新 CAN 路径设计。
- 生成 `TunerConstants6766`：`kCANBus=new CANBus(CANPort.CAN_S1)`、`kSpeedAt12Volts=4.57`（计算）、driveGains KP0.2/KS0/KV0.124、steerGains KV1.59。
- `DriveConfig.java:50-98` `combatA()`：`commissioned=false`、`model(...)` 共享方法返回 motor=`"Falcon500"`、mass54、inertia6.0、maxVel4.0、maxModule=`frontLeft.SpeedAt12Volts`(=4.57)、maxOmega6、friction1.2、slip gen80、maxSteerRate12、canFd true、pro false。`combatB()` 复用同一 `model(...)`，故当前 A/B 物理模型同源；CombatB 生成输入与标定状态为 `swerve-b.json`/未标定。
- `DriveIOPhoenix.java:36-63`：用 `TunerConstants6766.TunerSwerveDrivetrain`，构造后 `configureSignals()`，**不手动 apply Slot0**，增益来自生成常量。`ModuleRequest`（:300-333）下发 `SwerveModuleVelocity`+`withWheelForceFeedforwardX/Y`+`withUpdatePeriod(0)`+`withEnableFOC(pro)`，未传 drive acceleration。
- `Drive.runVelocity`：限速→`SwerveSetpointGenerator.generateSetpoint`（一次离散化+最终轮力）→`io.setModuleTargets(states, forceX, forceY)`。
- `PhysicsWorld`/`MotorModels`：`Falcon500`→`getFalcon500(1)`、`KrakenX60`→`getKrakenX60(1)`，无 FOC 变体。`proLicensed=false` 沿用。
- 电梯（`subsystems/elevator/`，r3 approved 已验收）：`Elevator/Inputs`(processInputs) 含 `positionMeters`；`Elevator/Position`(recordOutput)=`inputs.positionMeters`；D-pad 控制；SIM 验收完成。
- 日志：`Localization/FusedPose`(Pose2d)、`Drive/State`(processInputs，含 modulePositions/moduleVelocities)、`Drive/Pose`、`Simulation/GroundTruth`、`Elevator/Position`。

## 3. Phoenix native 增益单位（source jar 26.70.0-alpha-2）

jar：`/Users/yuhao1118/.gradle/caches/modules-2/files-2.1/com.ctre.phoenix6/wpiapi-java/26.70.0-alpha-2/1be7e3856db6ed6be22463ca8e32a6ea7531ed38/wpiapi-java-26.70.0-alpha-2-sources.jar`，内含 `com/ctre/phoenix6/swerve/SwerveModule.java` 与 `com/ctre/phoenix6/swerve/SwerveModuleConstants.java`。

- `SwerveModule.java:478-485`：drive `driveConfigs.Slot0 = constants.DriveMotorGains`；`Feedback.RotorToSensorRatio=1.0`；`Feedback.SensorToMechanismRatio=1.0`。
- `SwerveModuleConstants.java:340-351`：`SteerMotorGains`（:342，注释 :340「operate on azimuth rotations (after the gear ratio)」）；`DriveMotorGains`（:351，注释 :348-349「operate on motor rotor rotations (before the gear ratio)」）。
- `SwerveModule.java:615-616`：steer `Feedback.RotorToSensorRatio=SteerMotorGearRatio`、`SensorToMechanismRatio=1.0`。
- 本项目 `DriveIOPhoenix.ModuleRequest`（`DriveIOPhoenix.java:300-333`）：`withWheelForceFeedforwardX/Y` + `withDriveRequest(Velocity)` + `withUpdatePeriod(0)`，未传 drive acceleration。**这是本项目代码行号，不是 vendor SwerveModule 源码行号。**

**结论**：drive 增益按转子单位，旧按轮单位 → kP/kV/kA ÷ driveRatio，kS 不变；steer 单位与旧一致，原值迁移。kA 是否被 native `VelocityVoltage` 实际消费取决于请求是否带加速度目标——当前不带，无法证实生效，列真车验证项。

## 4. corvus configs 官方生成入口（已实证可用）

2026-12-05 协调者运行本项目官方 corvus 26.70.0：

- `corvus swerve java --help` 确认除 swerve 外有 `configs`（Generate a device configuration object）。
- `corvus json configs` 输出官方标准输入示例：`schema_version="1"`、`model="TalonFX"`、`configs[].name`、`params[].name`/`type`/`param_value`。示例文件 `/tmp/frc-drive-visualization.LZ9oXv/corvus-configs-example.json`（`MotorOutput`/`Inverted`/`NeutralMode` 的 enum 示例）。
- `corvus configs java -i <input> -o <raw>` 实际成功（exit 0），输出官方 `TalonFXConfiguration` 表达式（不含 package/import/class，是局部表达式）。
- 有效 drive gain 输入 `/tmp/frc-drive-visualization.LZ9oXv/corvus-drive-gains-probe.json`：`configs[].name="Slot0"`，params `kP/kS/kV/kA`，`type="double"`，`param_value` 为 JSON **数字**（传字符串会被 generator 解释为 enum 输出 `double.<value>`，不可用）。
- 有效 raw `/tmp/frc-drive-visualization.LZ9oXv/corvus-drive-gains-numeric.java.raw`：

```java
final TalonFXConfiguration talonFXCfg = new TalonFXConfiguration()
    .withSlot0(
        new Slot0Configs()
            .withKP(0.15965973333333333)
            .withKS(0.2568625)
            .withKV(0.12205576154074074)
            .withKA(0.008675472213333334)
    );
```

- 原换算（drive，÷ driveRatio 6.026785714285714）：kP=.15965973333333333、kS=.2568625（不变）、kV=.12205576154074074、kA=.008675472213333334；kI/kD=0。steer 原值：kP100/kI0/kD.5/kS.1/kV2.501277226446281/kA0（源配置换算，非本轮实测）。

**结论**：corvus 26.70.0 实际存在 `configs` 标准生成入口，能生成 Slot0 标定增益。增益属官方生成链，**不需要手写 DriveConfig 增益、不需要「生成输入唯一来源」规则例外**。方案：`generation/ctre/` 增加标准 drive/steer configs JSON；`scripts/generate_swerve.py` 扩展调用 `corvus configs java`，保留对应 `*.java.raw`；输出生成 factory（`generated/TalonConfigs6766.java`），raw 是 `TalonFXConfiguration` 局部表达式无 package/import/class，包装成正常 factory 返回新配置对象，原 raw 不手改。

## 5. 1778 2025 模型（commit `217cfdb`）

来源 `https://github.com/FIRST1778/2025-Robot-Code-Public/tree/217cfdb6589dd6054423131d7f218d7c9b74bc71/AdvantageScopeUserAssets/Robot_1778`；本机 `/tmp/frc-1778-2025-reference`（同 commit）。6 GLB（Open CASCADE 7.6 导出，raw Y 向上）：

| 文件 | 节点 | raw bbox(m) |
| --- | --- | --- |
| model.glb | 底盘+bumper | x±.4572, y.014–.152, z±.4572 |
| model_0.glb | BaseStage | x±.1778, y.019–1.010, z-.051–0 |
| model_1.glb | FirstStage | x±.146, y.070–1.035, z-.051–0 |
| model_2.glb | Carriage | x±.114, y.095–.349, z-.051–.089 |
| model_3.glb | 主臂(pivot置零, translation[0,-.22225,-.0889]) | — |
| model_4.glb | 侧面机构(pivot置零, translation[0,-.17145,-.3302]) | — |

几何预览见本 spec 目录 `assets/1778-geometry-preview.png`（原字节读取应用 Rz90*Rx90，raw x→robot y、raw y→robot z、raw z→robot x）。展示安装基准 `mount=(-.18,0,.10)`；model_0 固定 mount；model_1 `mount+(0,0,h/2)`；model_2 `mount+(0,0,h)`；model_3 `mount+(.0889,0,.22225+h)`；model_4 **绝对 `(-.3302,0,.17145)`**（固定侧面机构，不随 h）。h=`Elevator/Position`，本工程单自由度电梯级联规则，非 1778 实测。该图是 GLB 几何研究预览，非 AdvantageScope 截图或 SIM 验收。

**采纳**：6 GLB 原字节复用 + config 变换；`Pose3d[]` 恰好 5 项对应 model_0..4；base robot 绑 FusedPose。**不采纳**：把 model 当 6766 真车尺寸；虚构 swerve 轮 mesh；声称复原 1778 多机构物理；照搬 1778 控制代码。

## 6. 三队参考

- **1678-2026**（`https://github.com/frc1678/C2026-Public`，commit `0f403dd8`）：`MechanismRegistry.publish()` 发单 `Pose3d`（非数组）；手改 TunerConstants 增益。采纳「组件位姿=机身+局部 Transform」概念；不采纳自建 mechviz 库与手改生成文件。
- **2910-2026**（`https://github.com/FRCTeam2910/2026CompetitionRobot-Public`，commit `921c85bf`）：手写 Java `SwerveModuleConstants` builder，命名 CANivore。采纳「Phoenix builder 可表达全部参数」证据；不采纳手写配置类。
- **254-2025**（`https://github.com/Team254/FRC-2025-Public`，commit `ae1aa582`）：`RobotViz.updateViz()` 从实测电梯高度算级，`Logger.recordOutput(..., new Pose3d[]{...})`，注释 model_0..5 映射。**主要采纳**：`Pose3d[]` + `recordOutput` + `model_n` 映射 + 电梯级用实测高度（非 goal）。

## 7. 部署边界证据（协调者核实）

- WPILib alpha-8：SystemCore image14+/DS alpha7+；2027 changelog：roboRIO→SystemCore、Java25、`edu.wpi.first`→`org.wpilib`。官方 release https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.0.0-alpha-8 ；2027 changelog https://docs.wpilib.org/en/2027/docs/yearly-overview/yearly-changelog.html 。
- CTRE changelog https://api.ctr-electronics.com/changelog.html#20260918：26.70.0-alpha-2 支持 SystemCore image14、**不支持 roboRIO**、要求 26.70.x 设备固件。`CANBus(CANPort)` 取代旧 Systemcore 入口；原生 port 已有官方枚举（`CANPort.CAN_S1`）。
- AdvantageScope 资产/3D field 参考：https://docs.advantagescope.org/more-features/custom-assets/ 与 https://docs.advantagescope.org/tab-reference/3d-field/ 。
- 用户答复（2026-12-05）：「机器人会换 SystemCore，保持当前 2027 工程」「改接 SystemCore 内置 CAN」「Kraken X60」——目标与硬件方向选择，非 spec 批准。本轮 CAN 用本工程现有 `CANPort.CAN_S1`（`can_s1`）；旧 `CANBus("CANivore")` 仅作历史来源配置，CANivore 设备本轮已不用，从本轮固件必需清单移除。
- 本机 AdvantageScope 26.0.0（`/Applications/AdvantageScope (WPILib).app`）；菜单实测 `AdvantageScope → Use Custom Assets Folder`；未完成模型加载，不写 GUI 通过。

## 8. 未证实项（不写成事实）

- 旧 `kSpeedAt12Volts=5.12` 标注实测但本轮无报告 → 标注来源，不称本轮实测。
- 旧 `getKrakenX60Foc` 仅证明旧 SIM 选择；真车电机型号用户已确认 Kraken X60，`proLicensed=false` 沿既有值，数学模型用 `getKrakenX60(1)`，不声称开启 FOC/Pro。
- kA 在 native 内部是否生效 → 真车验证项。
- 体质量/惯量（46.2/10.11099365）非本轮实测 → 标注旧 Choreo 导入，不承诺真车自动精度。
- 1778 模型是否在本机 AdvantageScope 26.0.0 加载成功 → 待真实截图验收（不写假版本）。
