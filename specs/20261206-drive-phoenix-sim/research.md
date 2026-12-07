# 调研记录

记录相关三队源码、本项目实现与需求目标的差异。每项含仓库、commit、文件/关键符号、一手证据、采纳/不采纳理由。Pinned Phoenix 26.70.0-alpha-2 API 结论以版本化源码 jar 为准，源码已展开可读。

## 1. 参考仓库

### AdvantageKit6766（commit dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7）

路径：`/Users/yuhao1118/frc-workspace/AdvantageKit6766`。真实文件：
- `src/main/java/frc/robot/subsystems/hood/HoodIOSim.java`
- `src/main/java/frc/robot/subsystems/flywheel/FlywheelIOSim.java`
- `src/main/java/frc/robot/subsystems/drive/ModuleIOSim.java`

- **hood/flywheel**：继承真实 TalonFX IO，再连接 WPILib 物理与官方 SimState。flywheel 仅回填 velocity 有缺口；hood 在 `simulatedStall` 时覆盖 `inputs.currentStatorAmps`/`currentSupplyAmps` 为人工堵转电流反馈——这段人工反馈不能作为原生电流验收证据。
- **drivetrain `ModuleIOSim`**：用 sim-only Java PID + `DCMotorSim`，不连接 native `SwerveModule` 控制链。**不采纳**：sim-only Java PID 是本任务要消除的模式。

采纳：继承真实 IO + 连接官方 SimState 的分工思路。不采纳：sim-only Java PID。

### 1678-2026（commit 0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677）

路径：`research/repos/1678-2026`。真实文件：`src/main/java/frc/robot/subsystems/drive/GeneratedDrivetrain.java`（`startSimThread`/`updateSimState`）。版本化链接：https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/GeneratedDrivetrain.java

- **`GeneratedDrivetrain.startSimThread`/`updateSimState`**：5 ms Notifier 调用官方 `updateSimState(deltaTime, batteryVoltage)`，推进 `SwerveDrivetrain` 内置 `SimSwerveDrivetrain`。1678 drive/steer 均用 `Voltage` 输出（`TunerConstants` 未改输出类型）。
- **采纳（r2）**：官方 `updateSimState` 推进路径正是 r2 采用的核心；本任务直接采纳 5 ms Notifier 推进官方模型 + 发布只读位姿快照，主周期只读缓存，后台不运行控制决策。r3 drive 输出选型与 1678 一致，均用 Voltage+FOC。

### 2910-2026（commit 921c85bf725fbd9c488eb7d557e0e065640da095）

路径：`research/repos/2910-2026`。真实文件路径：
- `src/main/java/org/frc2910/robot/subsystems/drive/SwerveIOSim.java`（`SwerveIOSim extends SwerveIOCTRE`）
- `src/main/java/org/frc2910/robot/utils/simulation/MapleSimSwerveDrivetrain.java`
- `src/main/java/org/frc2910/robot/subsystems/drive/CommandSwerveDrivetrain.java`

版本化链接：https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveIOSim.java

- **`SwerveIOSim extends SwerveIOCTRE`**：默认 `useMapleSim=false`，用官方仿真；可选 MapleSim 桥接。2910 默认走官方 sim 路径，印证 r2 方向可行。
- **`regulateModuleConstantsForSimulation`**：会清零 offset/invert、改 steer gains/friction/inertia。这是 sim-only 配置改写。
- **采纳**：`SimIO extends RealIO` 结构；官方仿真默认路径。不采纳：MapleSim 依赖；`regulateModuleConstantsForSimulation` sim-only 配置改写。

### 254-2025（commit ae1aa582b1cadb8462e6cb90718880d11a8f42b1）

路径：`research/repos/254-2025`。真实文件路径：
- `src/main/java/com/team254/frc2025/subsystems/drive/CompTunerConstants.java`（实车常量，行 18–43）
- `src/main/java/com/team254/frc2025/subsystems/drive/DriveIOSim.java`（`DriveIOSim extends DriveIOHardware`，`startSimThread`/`updateSimState`）
- `src/main/java/com/team254/frc2025/utils/simulations/MapleSimSwerveDrivetrain.java`
- `src/main/java/com/team254/frc2025/subsystems/drive/SimTunerConstants.java`（sim 类，非实车依据）

版本化链接：https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/CompTunerConstants.java

- **`CompTunerConstants`（实车证据，行 18–43）**：drive `driveClosedLoopOutput=TorqueCurrentFOC`，drive gains `KP=10/KS=1.5/KV=0`；steer `Voltage`。`SimTunerConstants` 是 sim 类，不作为实车力矩依据。254 默认 `MapleSim=true`。
- **采纳（r2）→ r3 修订**：r2 曾采纳 A drive `TorqueCurrentFOC` + steer `Voltage` 的控制选型分工。r3 用户 review 明确不采用 TorqueCurrentFOC（实施难度大、收益不高），drive 与 steer 均用 Voltage+FOC。254 的 `KP=10/KS=1.5/KV=0` 是 254 标定结果，不作 6766 标定值。
- **不采纳**：MapleSim 依赖；`SimTunerConstants` 改 offsets/invert/steer gains。不把 254 数值当 6766 标定结果。

三队 `src/main/java` 搜索 `UseTimesync`/`ControlTimesyncFreqHz` 均无显式配置，不宣称强队显式用了控制 timesync。

## 2. 本项目当前实现

- **`DriveIOSim`**（`src/main/java/frc/robot/subsystems/drive/DriveIOSim.java`）：独立 `implements DriveIO`，`setModuleTargets` → `world.setTargets`；不经过 native `SwerveModule`。**问题**：SIM 不参与 Phoenix 控制链。r2 改为 `extends DriveIOPhoenix`。
- **`PhysicsWorld`**（`src/main/java/frc/robot/simulation/PhysicsWorld.java`）：自写 `updateAngle`（`error/.025` 限速）、`stepContact`（`450*(targetSpeed-wheelSpeed)` 轮力）、`updateMotor`（自算电压 + `slipCurrentAmps` 限流）、接触/打滑/电池/故障/真值历史。**r2 全部删除**。
- **`SensorFaults`**（`src/main/java/frc/robot/simulation/SensorFaults.java`）：传感器故障注入参数，只被 `PhysicsWorld` 和 `VisionSimProducer` 使用。**r2 删除**；视觉延迟改固定配置值。
- **`DriveIOPhoenix`**：`ModuleRequest` 用 `Velocity`/`Position` + 轮力 FF + `withUpdatePeriod(0)` + `withEnableFOC(config.drive().proLicensed())`；DAQ 只复制入队。**复用**：REAL/SIM 共用的请求和反馈逻辑。
- **`DriveConfig`**：A 为 KrakenX60、46.2kg、惯量 10.11099365、`proLicensed=false`、`commissioned=true`、硬件来自 `TunerConstants6766`；B 为 Falcon500、54kg、惯量 6.0、`proLicensed=false`、`commissioned=false`、硬件来自 `TunerConstants12429`。**本次**：A/B `proLicensed` 均改 true；drive 与 steer 均用 Voltage+FOC；其余参数不改。
- **`TunerConstants6766`**：当前 `kDriveClosedLoopOutput=Voltage`、`kSteerClosedLoopOutput=Voltage`、`kSteerFeedbackType=FusedCANcoder`；drive gains 为转子单位电压值。**本次（r3）**：保持 `kDriveClosedLoopOutput=Voltage`，drive gains 恢复基线转子单位实际值（kP=0.15965973333333333、kS=0.2568625、kV=0.12205576154074074、kA=0.008675472213333334）。
- **`MotorModels`**：`DCMotor.getKrakenX60(1)`/`getFalcon500(1)`。**本次**：按 Pro 选 FOC 数学参数（如 `getKrakenX60Foc`），新增 `KrakenX44` 分支。

## 3. Pinned Phoenix 26.70.0-alpha-2 API 结论

Pinned 源码 jar：https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar 。已展开可读，路径：`/Users/yuhao1118/frc-workspace/frc-2027/.trae/drive-sim/phoenix-sources/com/ctre/phoenix6/`，关键文件：

- **`swerve/SimSwerveDrivetrain.java`**：`update(double dtSeconds, double supplyVoltage, SwerveModule... modulesToApply)` 是 `final`，真正物理（`DCMotorSim` 电磁/负载、摩擦电压、传动比回填）全在此类内。`m_modules`/`m_kinem`/`m_lastAngle` 是 `protected` 可读，r2 极薄子类/封装从这些字段用 WPILib 几何转换记录位姿供相机/场地图。Javadoc 明确"assumes no scrub and no slip"——这是模型假设，不等于 `SwerveDriveState.Pose` 是物理真值；`Pose` 是 native 估计器产物，受 `resetPose`/`addVisionMeasurement`/传感器配置影响，不作为相机输入的物理真值。
- **`swerve/SwerveDrivetrain.java`**：`updateSimState(double dtSeconds, double supplyVoltage)` 是 `public`，内部调用 `m_simDrive.update(...)`（`m_simDrive` 为 `private`）。`resetPose(Pose2d)` 是 `public`，重置 native 估计器位姿，不移动模型参考位姿；SIM 初始摆放由极薄封装设置模型初值，不用 `drivetrain.resetPose` 冒充物理摆放。`getStateCopy()` 返回 `SwerveDriveState`（含 `Pose`/`Velocity`/`ModulePositions`/`RawHeading`/`Timestamp`）。`registerTelemetry` 回调在 odometry 线程执行。`close()` 销毁 native。
- **`swerve/SwerveModule.java`**：`ModuleRequest` 公开字段只有 `Velocity`/`WheelForceFeedforwardX`/`WheelForceFeedforwardY`/`DriveRequest`/`SteerRequest`/`UpdatePeriod`/`EnableFOC`，没有 `UseTimesync`。`apply(ControlRequest, ControlRequest)` Javadoc 明确"only characterization, do not use normal"。`DriveRequestType.Velocity` 的输出类型由 `SwerveModuleConstants.DriveMotorClosedLoopOutput` 决定（`Voltage` 或 `TorqueCurrentFOC`）。
- **`swerve/SwerveModuleConstants.java`**：`ClosedLoopOutputType` 有 `Voltage`/`TorqueCurrentFOC`（requires Pro）。`SwerveModuleConstantsFactory.withDriveMotorClosedLoopOutput()` 是设置输出类型的官方 `with*` API。
- **`sim/TalonFXSimState.java`**：`getMotorVoltage()`/`getTorqueCurrent()`/`getSupplyCurrent()` 可读；`setRawRotorPosition`/`setRotorVelocity` 由官方 `SimSwerveDrivetrain` 调用。
- **`sim/CANcoderSimState.java`**：`SensorOffset` 为原始角减固定机械偏置；`Orientation` 为固定安装方向，不随控制 invert 变化。
- **`sim/Pigeon2SimState.java`**：`setRawYaw`/`setAngularVelocityZ` 由官方 `SimSwerveDrivetrain` 调用。

API 探针已执行通过：`HAL.initialize` + `TunerConstants6766.TunerSwerveDrivetrain` 在 macOS 创建 4 模块，drive/CANcoder/Pigeon SimState 反馈 OK，100 ms 后 `odometryValid=true`。日志：`/Users/yuhao1118/frc-workspace/frc-2027/.trae/drive-sim/api-probe.log`。只证明原生入口/反馈 API 可加载，不证明 r2 运动/闭环/FOC 控制通过。

## 4. timesync 证据边界

- **控制 timesync（唯一待确认项）**：`MotorOutputConfigs.ControlTimesyncFreqHz` 默认 0，Javadoc 明确"when set to 0 Hz, timesync will never be used for control requests, regardless of UseTimesync"。普通 `VelocityTorqueCurrentFOC` 有 `UseTimesync`，但 native `SwerveModule.ModuleRequest` 不暴露它；`SwerveModule.apply(ControlRequest, ControlRequest)` 明确仅 characterization。SystemCore 支持请求 timesync 的明确证据尚缺。三队源码无显式 `UseTimesync`/`ControlTimesyncFreqHz` 配置。本轮不启用控制 timesync，不伪造 enabled 开关。桌面探针运行后 `MotorOutputConfigs.refresh=OK`、`ControlTimesyncFreqHz=0`（见 §5 native-torque-probe.log），印证默认控制同步未启用。
- **DAQ 采样同步**：26.70 changelog（https://api.ctr-electronics.com/changelog.html ，2026/09/18）明确跨 CAN 总线 `waitForAll`/`refreshAll` 可用，active timesync 设备跨总线同步。本轮确认其适用条件/时间戳，继续用，不称为控制请求同步。

## 5. 基线构建事实

当前原始 main 基线（未改代码）macOS 执行 `JAVA_HOME=/Users/yuhao1118/.wpilib/2027_alpha7/jdk ./gradlew build` 已通过，25 s，普通测试/格式/JNI 桌面加载完成。日志：`/Users/yuhao1118/frc-workspace/frc-2027/.trae/drive-sim/baseline-build.log`。未做新方案 SIM/REPLAY 或实车验收。

桌面力矩探针：原生 `SwerveModule` drive `TorqueCurrentFOC`，official `updateSimState` 每 5 ms 推进，`proLicensed=true`、实际 `controlMode=VelocityTorqueCurrentFOC`、`moduleVelocity=0.9607948124828968 m/s`（目标 1 m/s，约 0.5 s）、`odometryValid=true`；运行后 `MotorOutputConfigs.refresh=OK`、`ControlTimesyncFreqHz=0`。日志：`/tmp/frc-drive-official-r2/native-torque-probe.log`。只证明当前 native 力矩/官方仿真入口可工作、默认控制同步未启用，不是 r2 实现验收或实车标定。无需把探针代码作为永久项目测试交付。

## 6. 采纳结论汇总

| 来源 | 采纳点 | 不采纳点 |
| --- | --- | --- |
| AdvantageKit6766 | 继承真实 IO + 官方 SimState 分工 | sim-only Java PID；hood 人工堵转电流反馈 |
| 1678-2026 | 官方 `updateSimState` + 5 ms Notifier 推进路径（r2 核心） | — |
| 2910-2026 | `SimIO extends RealIO` 结构；官方仿真默认路径 | MapleSim 依赖；`regulateModuleConstantsForSimulation` |
| 254-2025 | 254 实车 `TorqueCurrentFOC` 事实保留作调研 | r3 不采用 TorqueCurrentFOC；MapleSim 依赖；`SimTunerConstants` 改 offsets/invert/gains；254 数值当 6766 标定 |
| 本项目 | `ModuleRequest`/DAQ/信号订阅复用；`MotorModels` FOC 参数 | `DriveIOSim` 独立 implements；`PhysicsWorld`/`SensorFaults` 全部 |
