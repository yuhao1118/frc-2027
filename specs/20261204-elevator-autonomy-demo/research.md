# 调研记录

Revision：r3；approved 2026-12-04（用户原话"批准 r3，交给 GLM 5.2 执行"）。

记录三队 2025 电梯实现、本项目现状与需求差异。每项含仓库、commit、文件/符号、证据、取舍。
规则见 [调研指南](../../docs/guidance/research.md)。

## 1. 1778（2025）— 主要参照对象

仓库 https://github.com/FIRST1778/2025-Robot-Code-Public.git，本地 `/tmp/frc-1778-2025-reference`，
commit `217cfdb6589dd6054423131d7f218d7c9b74bc71`。

### Elevator.kt（`src/main/java/org/chillout1778/subsystems/Elevator.kt`）

- 两个 TalonFX（main + follower），`MotionMagicVoltage` 控制，`periodic` 每周期下 `clampSetpoint(state.extension)`。
- `height`/`velocity` 读 `mainMotor.position/velocity`；`atSetpoint = abs(height − state.extension) < SETPOINT_THRESHOLD`。
- `setZeroingVoltage()`/`zero()` 归零（电流检测）；`setCoastEnabled` 切 brake/coast。
- 多赛季 State 枚举（Down/L2/L3/L4/Barge/...）、`clampSetpoint` 含 Arm 碰撞插值——**不搬**。

### Constants.kt:278-308（`object Elevator`）

```
SPOOL_RADIUS = Units.inchesToMeters(0.75)   // 0.01905 m
GEAR_RATIO = 4.0
SETPOINT_THRESHOLD = 0.01
MAX_EXTENSION = Units.inchesToMeters(55.0)  // 1.397 m
Slot0.kG = 0.37 ; Slot0.kP = 70
MotionMagicAcceleration = 14 ; MotionMagicCruiseVelocity = 3
```

### ZeroElevatorCommand.kt

归零命令：下 `ZERO_VOLTAGE`（-0.2），`isFinished = statorCurrent > ZERO_MIN_CURRENT(1.7)`，`end` 调 `zero()`。

**采纳**：spool radius、gearing、MAX_EXTENSION、kG、kP 作为演示起始参数。
**不采纳**：TalonFX/MotionMagic（本项目仿真用官方 ElevatorSim + 电压比例控制/重力补偿，无 Phoenix 电梯 IO）；
归零电流检测、Arm 碰撞插值、多赛季点位、Algae 逻辑。
**注意**：1778 代码用 TalonFX 作控制器，实际电机物理类型未在源码证实——**不声称 1778 用 Kraken**；
mock 用 2× KrakenX60 + 10 kg 是本演示假设，明确非 1778 实测。

sourceURL（固定 commit）：
https://github.com/FIRST1778/2025-Robot-Code-Public/blob/217cfdb6589dd6054423131d7f218d7c9b74bc71/src/main/java/org/chillout1778/subsystems/Elevator.kt

## 2. 1678（2025）— LinearSim 封装

仓库 https://github.com/frc1678/C2025-Public.git，本地 `/Users/yuhao1118/frc-workspace/research/repos/1678-2025`，
commit `413a90e6e4c61083dc9497a07ede19749744192e`。

### LinearSim.java（`src/main/java/frc/lib/sim/LinearSim.java`）

- 封装 `ElevatorSim`：`setInputVoltage`、`update(dt)`、`getPosition()`→`getPositionMeters()`、`getVelocity()`→`getVelocityMetersPerSecond()`、`getCurrentDrawAmps()`。
- `LinearSimConstants`：motor、gearing、carriageMass、min/max、simGravity、startingHeight。

### ElevatorConstants.java（`src/main/java/frc/robot/subsystems/elevator/ElevatorConstants.java`）

- `kGearing = 3.0`；drum = 2.125 in；`getKrakenX60Foc(1)`；carriageMass 27 lb；`simGravity = false`（注意：1678 仿真关 gravity）。
- TalonFX PID：kP=16.3、kD=0.5、kS=0.45、kG=0.35；MotionMagic cruise 20；软限位、brake。
- 多赛季点位（L1-L4/Algae/Net/Climb）——不搬。

**采纳**：`ElevatorSim` 构造参数模型（min/max/startingHeight/motor/gearing/mass）。
**不采纳**：1678 的 `simGravity=false`（本演示**开 gravity** 以验证禁用下落）；DistanceAngleConverter、Phoenix IO、多赛季点位。

sourceURL：
https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/lib/sim/LinearSim.java

## 3. 254（2025）— 官方 ElevatorSim 用法

仓库 https://github.com/Team254/FRC-2025-Public.git，本地 `/Users/yuhao1118/frc-workspace/research/repos/254-2025`，
commit `ae1aa582b1cadb8462e6cb90718880d11a8f42b1`。

### SimElevator.java（`src/main/java/com/team254/lib/subsystems/SimElevator.java`）

- `ElevatorSim sim = new ElevatorSim(DCMotor.getKrakenX60Foc(followers+1), 1/gearing, carriageMass, drumRadius, min, max, true, 0.0)`——**gravity=true**。
- `Notifier` 5 ms 周期 `updateSimState`：`sim.setInput(voltage)`、`sim.update(dt)`、读 `getPositionMeters()`/`getVelocityMetersPerSecond()` 回填 TalonFXSimState。
- `addFriction` 静摩擦处理。

### ElevatorFactory.java（`src/main/java/com/team254/frc2025/factories/ElevatorFactory.java`）

工厂方法创建 `motionMagicSetpointCommandBlocking` 命令，tolerance 可配。

**采纳**：官方 `ElevatorSim` + gravity=true 的模式；`DCMotor.getKrakenX60Foc(n)` 多电机叠加。
**不采纳**：Phoenix `TalonFXSimState` 回填（本项目无 Phoenix 电梯 IO）、Notifier 独立线程（本项目在主循环 `updateInputs` 内 `sim.update(dt)`）。
**API 注意**：254 用 2025 API（`edu.wpi.first.wpilibj.simulation.ElevatorSim`、`getPositionMeters()`）；
本项目用 2027 alpha-8 `org.wpilib.*` 包，getter 为 `getPosition()`/`getVelocity()`（§4.2 已证实）。

sourceURL：
https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/lib/subsystems/SimElevator.java

## 4. 本项目现状与 alpha-8 API 证据（r3 落实）

### 4.1 已由现有工程代码证实

- `org.wpilib.math.system.DCMotor`（`MotorModels.java`：`getFalcon500(1)`/`getKrakenX60(1)`）。
- `org.wpilib.simulation.DriverStationSim`/`SimHooks`（`RobotContainerTest.java`：`setDsAttached`/`setRobotMode`/`setEnabled`/`notifyNewData`/`stepTiming`）。
- `org.wpilib.driverstation.internal.DriverStationBackend.observeUserProgramStarting()`。
- `org.wpilib.hardware.hal.HAL.initialize()`/`RobotMode`。

### 4.2 已由 alpha-8 sources jar 证实

协调者读 `~/.wpilib/2027_alpha7/maven/org/wpilib/wpilibj/wpilibj-java/2027.0.0-alpha-8/*-sources.jar` 与 wpimath 同版本确认：

- `org.wpilib.simulation.ElevatorSim`：构造 `(DCMotor motor, double gearing, double massKg, double drumRadiusMeters, double minHeightMeters, double maxHeightMeters, boolean gravity, double startingHeightMeters)`；`getPosition()`/`getVelocity()`/`getCurrentDraw()`/`setInputVoltage(double)`——`setInputVoltage` 会 clamp 到 `RobotController.getBatteryVoltage()`。
- `org.wpilib.math.system.DCMotor`：`getKrakenX60(int)` 与 `getKrakenX60Foc(int)` 均存在。
- `Gamepad.getDpadUpButton()`/`getDpadDownButton()` 存在。
- `GamepadSim.setButton(Gamepad.Button.DPAD_UP/DPAD_DOWN, boolean)` 存在。
- `DriverStationSim.getOpModeOptions()`/`setOpMode(long)` 存在。

### 4.3 只读 baseline input probe（协调者，审前 SDK/输入路径核实）

- 证据：`/tmp/frc-elevator-autonomy.kp1Zov/input-probe-result.json`、`input-probe.log`、`DriverStationProbe.java`、`input-probe.init.gradle`。
- 方式：标准 `./gradlew --no-daemon --init-script ... run` 启动真实 `RobotBase.startRobot(Robot::new)`→`Robot`→`OpModeRobot.startCompetition` 及实际 Teleop；用官方 `DriverStationSim.setOpMode(teleop.id)`（id 从 `getOpModeOptions()` 读，实测 name=`"Teleop"` id=`216172780320258859`，**不写死**）+ `GamepadSim.setButton(DPAD_UP,...)` 注入；观察 raw `Gamepad.getDpadUpButton()`。
- 结果：`INPUT_PROBE_PASS teleop=true productionConnected=true dpadPress=true dpadRelease=false`，exit 0，**未改生产代码**；首轮启动 overrun 0.510727 s。
- 已证：无需 GUI 的官方 API 输入路径已验证；Teleop option 名称为 `"Teleop"`；alpha-8 输入 API 可驱动真实生产 Robot。
- **未证（不预填通过）**：电梯功能与稳态运行；baseline `DriverIO` 无 dpad 字段，故 raw `Gamepad` getter 观察不等于生产绑定已验收。后续 harness 须 warmup/心跳并核实真实生产日志 `/Driver/DpadUp`、`/Driver/DpadDown` 读到按下/释放，及 `/RealOutputs/Elevator/RequestSequence` 请求事件，才宣称按键注入成功。

### 4.4 Timer 与 DataLogReader 时间单位证据（r3 已读源码）

- `Timer.getTimestamp()`：alpha-8 源码返回 `RobotController.getTime() / 1_000_000_000.0`（秒）。生产 `now() = Timer::getTimestamp` 保持不改、不二次除 1e9。
- `DataLogReader`（SDK 2027.0.0a8 实际 inspect）：`get_timestamp` 的 `__doc__` 记录返回纳秒，读出时 `/1e9` 转秒；NT 时间戳同理纳秒。方法 `get_start_data`/`get_entry`/`get_double`/`get_string`/`get_string_array`/`is_start`/`is_control` 均为 snake_case。

### 4.5 调度器源码证据（r3 已读源码）

`commandsv2-java-2027.0.0-alpha-8-sources.jar` `org/wpilib/command2/CommandScheduler.java` `run()`：

- disabled `RobotState` 下仍执行 `loopCache.poll()`（按钮绑定 Trigger 仍被轮询）。
- raw dpad Trigger 跨 disabled 状态持续跟踪状态，不因 disabled 产生额外上升沿→无伪触发。
- `RobotState` disabled 与 `CommandScheduler.disable()` 不同语义；不改变生产默认。
