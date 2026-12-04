# 实施计划

Revision：r3；approved 2026-12-04（用户原话"批准 r3，交给 GLM 5.2 执行"）。

## 技术设计

### 职责与线程边界

| 层 | 职责 | 边界 |
| --- | --- | --- |
| `ElevatorIO` | 只读传感器 + 写电压 | 不读定位/底盘/按钮；SIM 内部 `ElevatorSim` |
| `ElevatorIOSim` | `ElevatorSim`（gravity=true）积分出真值 | 真值独立于估计器；时间取传入 clock |
| `Elevator` | 持有状态机（goal/state/requestSequence/timer）、读输入、算电压、记录日志 | 命令通过 `addRequirements` 获得资源；状态跨命令中断保留 |
| `ElevatorDefault`（默认命令） | 每周期调 `elevator.updateControl()`；`end` 走零电压出口 | `isFinished()` 恒 false；`initialize` 为 no-op（不重置 goal、不消费 reset） |
| `RequestElevatorGoal`（设置目标命令） | `initialize` 在容器注入 `teleopPermitted` 为 true 时调 `requestGoal` 写请求+序号、立即结束 | 持有 Elevator requirement；不直接写电压；`teleopPermitted` 由容器传 `BooleanSupplier` |
| `DriverIO`/`DriverControls` | 记录 dpad 快照 | `beforeScheduler` 读一次，调度只用快照 |
| RobotContainer | 装配 + onTrue 绑定（raw dpad Trigger） | 不直调电梯命令 |

主循环顺序（`beforeScheduler` 内新增 `elevator.readInputs()`，紧跟 `controls.update()` 之后）：
`controls.update() → elevator.readInputs() → drive.readInputs() → vision → lights → drive.updateLocalization()`。
调度阶段 `CommandScheduler.run()` 跑默认命令与按钮触发；`Elevator` 无 `afterScheduler` 输出。

### 状态机与数据变化（r3 重构，统一 reset 时序）

`Elevator` 持有：`goalMeters`、`State{IDLE,MOVING,HOLDING,TIMEOUT}`、`pendingGoal`、`requestSequence(long)`、`lastProcessedSeq`、`movingSinceSec`、`resetPending`，以及容器注入的 `BooleanSupplier enabled`。**控制不直接读取 `RobotState` 静态状态；`enabled` 引用只在容器边界。**

- `requestGoal(setpoint)`：`pendingGoal=clamp(setpoint)`；`requestSequence++`。（被 `RequestElevatorGoal.initialize` 在 `teleopPermitted` 为 true 时调用）
- `handleDisabled()`：`resetPending=true`；走零电压出口（`setVoltage(0)`）。（由 `Robot.disabledInit → container.modeChanged → elevator.handleDisabled` 调用）
- `readInputs()`：读输入 + `Logger.processInputs` 后，**在 `enabled` 首次周期**消费 `resetPending`：`goalMeters=positionMeters; state=IDLE; pendingGoal=goalMeters; lastProcessedSeq=requestSequence; resetPending=false;`。此步在 scheduler 之前，之后新按键请求不被覆盖。`resetPending` 初值 `true`。
- `ElevatorDefault.initialize()`：no-op。
- `updateControl()`（每周期 execute 调，**不重复消费 reset**）：
  1. `if(!enabled.getAsBoolean() || !inputs.connected)` → **唯一电压出口门控**：`setVoltage(0); recordOutput Volts=0; return;`（FR-007，覆盖任何控制输出）
  2. `if(requestSequence != lastProcessedSeq){ goalMeters=pendingGoal; state=MOVING; movingSinceSec=now; lastProcessedSeq=requestSequence; }`
  3. `switch(state)`：
     - IDLE：`volts=0`。
     - MOVING：`error=goal−position; volts=clamp(kG + kP*error, -12, 12)`；若 `|error|<tol && |vel|<settleVel` 持续 `settleSec`→`HOLDING`；若 `now−movingSinceSec > timeoutSec`→`TIMEOUT`（`volts=0`）。
     - HOLDING：`volts=clamp(kG + kP*error, -12, 12)`。
     - TIMEOUT：`volts=0`（锁定，仅新 `requestGoal` 解锁→步骤 2 转 MOVING）。
  4. `setVoltage(volts)`；记录 `Goal/Position/Velocity/Volts/AtGoal/RequestSequence/State`（只留 `State`，无 `Result`）。
- `ElevatorDefault.end(interrupted)`：走与 `handleDisabled` 同一零电压出口（`setVoltage(0)`）。

**不变量对应：**
- 目标不被重调度覆盖：`initialize` no-op；reset 在 `readInputs`（scheduler 前）消费。
- 安全在唯一电压出口：`updateControl` 步骤 1 门控 `enabled/connected`；`end` 与 `handleDisabled` 走同一零出口。
- 单次触发：`requestSequence` 自增；FR-005 计序号 + `Scheduler/Events` 完整事件流统计 INITIALIZE，不用被多次覆盖的 `Scheduler/Command`/`Event`。
- 不续旧目标：`resetPending` 由 `disabledInit` 置位、`readInputs` 在 enabled 首周期消费→goal=当前位置、IDLE、清旧请求。

### 复用与风险

- 复用模块模板、`@AutoLog`、`DriverStationSim`/`SimHooks`（已由 `RobotContainerTest` 证实）。
- 复用 `org.wpilib.math.system.DCMotor`（已由 `MotorModels` 证实）。
- alpha-8 `ElevatorSim`/`DCMotor.getKrakenX60(Foc)`/`Gamepad` dpad/`GamepadSim`/`DriverStationSim.getOpModeOptions`/`setOpMode` 已由 sources jar + 输入 probe 证实（见 research §4），不再是待核实项。
- `Timer.getTimestamp()` 单位已读源码确认：返回 `RobotController.getTime() / 1_000_000_000.0`（秒）；生产 `now() = Timer::getTimestamp` 保持不改、不二次除 1e9。`DataLogReader.get_timestamp` 与 NT 时间戳在 alpha-8 返回纳秒，读出时 `/1e9` 转秒。不再是风险项。

### 物理模型

- 只用官方 `ElevatorSim`（gravity=true），不自建物理；`PhysicsWorld` 不改。
- mock 参数（§3.4）写入 `ElevatorConfig`，标注非实测。

### 实施顺序

1. `subsystems/elevator/`：`ElevatorIO` + `ElevatorConfig` + `ElevatorIOSim` + `Elevator`（状态机）+ `ElevatorAssembly` + `ElevatorDefault` + `RequestElevatorGoal`。
2. `controls/`：`DriverIOInputs` 加 dpadUp/dpadDown；`DriverIOGamepad` 读 dpad；`DriverControls` 暴露快照。
3. `Robot.java`：`configsFor` 加 `ElevatorConfig`；构造 `RobotContainer` 传配置；`disabledInit` 传递 reset。
4. `RobotContainer.java`：两构造器装配电梯；`beforeScheduler` 加 `elevator.readInputs()`；`configureBindings` 加 raw dpad `onTrue(RequestElevatorGoal)`；`close()` 关电梯。
5. `RobotContainerTest.java`：注入构造器补 `FakeElevatorIO`/电梯；现有用例不回归。
6. 普通编译 `./gradlew build` + 状态机 fake-clock 单元测试。
7. 项目外 feeder harness + 一次性 Gradle init 脚本（warmup/心跳/核实生产日志 DpadUp/Down + RequestSequence）。
8. 跑仿真、取 wpilog、画图、判定、按需修正复跑。
9. 写报告（Markdown → HTML）。

## 改动对应

| 需求 | 涉及文件/行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001..006,009,012 | `subsystems/elevator/*` + 默认命令 + RequestElevatorGoal | 新模块 + 状态机 | harness 仿真曲线 |
| FR-001..006,011 | `controls/DriverIO*` + `DriverControls` | 加 dpad 输入 | 回放记录 |
| FR-001..004,007,008 | `Robot`/`RobotContainer` | 装配 + reset 信号 + onTrue + 输入排序 | 仿真日志 |
| FR-005 | `Elevator`(requestSequence) + `RequestElevatorGoal` | 序号计数 | `RequestSequence` + `Scheduler/Events` |
| FR-007,008 | `Elevator.updateControl` 步骤1 + `ElevatorDefault.end` + `handleDisabled` | 输出边界安全 + resetPending | disabled→enable 场景 |
| FR-009 | `ElevatorConfig`/`Elevator` | goal/电压钳制 | 普通组件测试 |
| FR-010 | `Elevator` 状态机 | 超时→TIMEOUT/0V/锁定 | fake-clock 单元测试 |
| FR-011 | `RobotContainer.beforeScheduler` | 输入读一次 | 代码 + 回放 |
| FR-012 | `ElevatorIOSim`/`Elevator` | 真值独立、传 clock | 代码审查 |
| FR-013,014 | harness + 报告 | 实测取证、如实记录 | 报告 |

## 执行责任表

| 主体 | 本轮（r3 修订） | 批准后 |
| --- | --- | --- |
| GPT 协调者 | 准备 worktree、核实 alpha-8 sources jar、跑只读 baseline input probe；两轮静态复核 r1/r2 缺陷（r1 控制架构矛盾、r2 reset 窗口/计数/Timer 单位） | 不替 GLM 操作 GUI、不代写功能代码假称 GLM 自主；可继续只读协助 |
| GLM | 写 r3 五件套（本计划） | 自写电梯功能/仿真输入夹具/运行/观测/诊断修复/重跑/报告 |
| 人工 | 无（无需 GUI 的官方 API 输入路径已验证） | 仅当 harness 确需人工操作时如实记，不预填成功 |

runtime 输入夹具是本例按规范新增的临时件，不声称旧 frc-run skill 已内置无人输入功能；是否通用化另行任务。本轮 GPT 协调者只做只读与静态复核，GLM 负责持久实现与验收；不声称单个 GLM 纯自主完成全部工作。
