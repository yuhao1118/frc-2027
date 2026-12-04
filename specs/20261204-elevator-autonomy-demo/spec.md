# 电梯自主演示 Full Spec

日期：2026-12-04；Revision：r3；状态：approved。
用户确认：r3 approved（2026-12-04，用户原话"批准 r3，交给 GLM 5.2 执行"）。
关联/替代/被替代的 spec：无；本 spec 为实验性 worktree 演示，不合并入 main，完成后归档。

## 1. 背景与目标

本任务在独立 worktree `experiment/elevator-autonomy-demo`（基线 main `f927585`）上验证：
当前 Agent 工作流能否**自主完成逻辑开发 + 完整仿真验收 + 依据证据修正复测**，
不依赖人工按 GUI、不伪造结果。

示例需求（参照 1778 2025 电梯设计，物理量 mock）：

- 手柄 D-pad **按一次上**→电梯运行到上 setpoint；**按一次下**→运行到下 setpoint。
- **松手后继续运动直到目标**，到达后**稳定保持**。
- 物理量（质量、电机类型、gearing、spool radius）为演示 mock 值，明确标注**不是 1778 实测、不是真车**。

明确不做的事项（非目标）：

- 不搬 1778 的 Arm/Intake 碰撞避让、插值表、多赛季点位、Algae 逻辑。
- 不新增赛季得分机构、不接真实硬件、不提交/推送/合入 main。
- 不新增依赖、不打包厂商 patch、不自建物理模型（只用官方 `ElevatorSim`）。
- 不自建 DS 服务器或驱动、不加通用测试框架、不加兼容层。
- 不给生产代码加自动按键、模式旁路或虚构 DriveIO。
- 不在仿真中偷改物理或阈值令结果通过；首轮若自然失败须真实记录→改逻辑→复跑。
- 不为本实验新建 real 电梯 IO（`ElevatorIOReal`）；实车代号模式下电梯为空 IO，详见 §3.1 边界。

## 2. 现状与调研

工程是 Commands v2 swerve 起始工程。`RobotContainer` 是纯组合根，`beforeScheduler` 读一次输入、
`CommandScheduler.run()` 调度、`afterScheduler` 输出灯效。底盘 `Drive` 是唯一底盘 requirement。
新增机构按 `docs/reference/module-template.md`：Subsystem + Config + Assembly + IO（SIM/REPLAY/未标定 real 边界）。

关键现状代码已读：

- `Constants.MODE`：实车按队号落 COMBAT_A/B，未 commissioning 不建运动硬件；SIM/REPLAY 用 CombatA。
- `Robot`：`configsFor(mode)` 选 DriveConfig/VisionConfig/LightsConfig，构造 `RobotContainer(mode, drive, vision, lights)`；`disabledInit()` 调 `cancelAll()` + `container.modeChanged()`。**新增电梯需在此处接入 ElevatorConfig 与电梯 reset 信号**（见 §3.7 文件范围）。
- `RobotContainer`：两个构造器——模式/配置构造器（生产）与 4 参注入构造器（测试）。`beforeScheduler()` 顺序 `controls.update() → drive.readInputs() → vision → lights → drive.updateLocalization()`；`afterScheduler()` 续租灯效 + 渲染。`configureBindings` 用 `teleopConnected` 复合 Trigger 绑底盘辅助。
- `DriverIO` / `DriverIOInputs`（`@AutoLog`）：已有 forward/left/turn/按钮字段，**无 D-pad**。
- `DriverIOGamepad`：用 `Gamepad` 读按钮；回放用空 `DriverIO(){}`。
- `RobotContainerTest`：用 4 参注入构造器与 `FakeDriveIO`；`tick()` 调 `beforeScheduler()` + `scheduler.run()`。**新增电梯后 `beforeScheduler` 会调 `elevator.readInputs()`，注入构造器与测试须补电梯（FakeElevatorIO），否则 NPE**（见 §3.7）。
- `PhysicsWorld` / `MotorModels`：已证实 `org.wpilib.math.system.DCMotor` 存在（`getFalcon500(1)`/`getKrakenX60(1)`）。
- 三队源码证据见 [调研](research.md)；alpha-8 API 与输入路径证据见 §3.6 与 [调研](research.md) §4。

## 3. 拟议方案

### 3.1 新增 Elevator 子系统

`subsystems/elevator/`，套模块模板：

| 组件 | 职责 |
| --- | --- |
| `Elevator extends SubsystemBase` | 唯一电梯资源持有者；持有状态机（goal/state/requestSequence/timer）、读输入、算电压、记录日志；命令通过 `addRequirements` 获得它 |
| `ElevatorConfig`（record） | 不可变参数：setpoint、容差、稳定速度/时间、超时、电机模型名、质量、gearing、spool radius、min/max 行程；`combatA()` 未 commissioned |
| `ElevatorAssembly.create(mode, config, clock)` | 模式选 IO：SIM→`ElevatorIOSim`（官方 `ElevatorSim` 开 gravity）；REPLAY→空 IO；COMBAT_A/B→空 IO（**本实验不建 real 电梯 IO**，实车电梯为空操作） |
| `ElevatorIO`（接口 + `@AutoLog Inputs`） | 输入：`positionMeters`、`velocityMps`、`appliedVolts`、`connected`；输出：`setVoltage(double)` |

- **真值独立**：`ElevatorIOSim` 内部持有 `ElevatorSim`，`updateInputs` 调 `sim.update(dt)` 并读位置/速度；不读估计器、不读定位、不读底盘。
- **算法传 clock**：比例控制 + 重力补偿（kP+kG）在 `Elevator` 内算电压，时间取容器传入的 `DoubleSupplier`；不直接访问 CAN/NT。时钟单位见 §3.6 契约。
- **硬限位**：goal 钳制在 `[minMeters, maxMeters]`；电压钳制在 `[-12, 12]`（`ElevatorSim.setInputVoltage` 已 clamp 到电池电压，仍显式钳制作边界）。
- **A/B 未 commissioned 边界**：SIM/REPLAY 一律用 `combatA()` 配置；COMBAT_A/B 模式下电梯 IO 为空（不建运动硬件、不新增 real 电机 IO）。本实验电梯运动只在 SIM 验收。

### 3.2 DriverIO 新增可回放 D-pad 输入

- `DriverIOInputs` 新增 `boolean dpadUp`、`boolean dpadDown`。
- `DriverIOGamepad` 用 `gamepad.getDpadUpButton()` / `gamepad.getDpadDownButton()`（alpha-8 源码已确认方法名，见 [调研](research.md) §4）。
- `DriverControls` 暴露 `dpadUp()` / `dpadDown()` 只读快照；输入在 `beforeScheduler` 经 `controls.update()` 读一次、`Logger.processInputs("Driver", inputs)` 记录。
- 回放由空 IO 恢复记录输入。

### 3.3 Commands v2 资源所有权与生产绑定（r3 重构）

> r1 用"默认命令 `initialize` 重置 goal=当前位置 + `onTrue(runOnce(setGoal))`"。GPT 协调者静态复核发现真实矛盾：setter 命令若持 requirement 会中断默认命令、结束后默认命令 `initialize` 又把 goal 重置为当前位置，新目标被吞；若不持 requirement 则绕过资源约束。r2 改为状态机+边沿请求，但 `ElevatorDefault.initialize` 消费 `resetPending` 仍有"首次 enable 按键可能先 request 再 reset 吞首请求"的窗口，且 `updateControl` 重复消费 `resetPending` 是内部冗余；r3 统一为下述自洽架构。

**架构选择：单一默认命令 + 边沿请求，状态机放在 `Elevator` 上；`RobotState` 引用只在容器边界，不进纯算法。**

- `ElevatorDefault`（默认命令，`isFinished()` 恒 false，持有 Elevator requirement）：每周期 `execute` 调 `elevator.updateControl()`，由 `Elevator` 算电压并 `setVoltage`。`initialize()` 为 no-op（不重置 goal、不消费 reset）。`end(interrupted)` 走与禁用同一的零电压出口。
- `RequestElevatorGoal`（设置运动目标的命令，**持有 Elevator requirement**）：`initialize` 在容器注入的 `BooleanSupplier teleopPermitted`（`() -> RobotState.isTeleopEnabled() && controls.connected()`，只在容器/输入边界）为 true 时调 `elevator.requestGoal(setpoint)`（写 `pendingGoal`、`requestSequence++`），随即 `isFinished=true` 结束。它中断 `ElevatorDefault` 写请求后立即结束，默认命令重调度读请求驱动——新请求不会被覆盖。
- 状态机（在 `Elevator`，跨命令中断/重调度保留）：
  - **IDLE**：输出 0 V（gravity 下 carriage 自由漂移）；不自动恢复旧 goal。
  - **MOVING**：比例控制 + 重力补偿（kP+kG）驱动到 goal；到点稳定→HOLDING；超时→TIMEOUT。
  - **HOLDING**：比例控制 + 重力补偿（kP+kG）在 goal 保持（kG 抵消重力）。
  - **TIMEOUT**：输出 0 V，锁定；仅新的有效按键请求（`requestGoal`）解锁→MOVING。

**容器注入与 reset 时序（r3 统一，修复 r2 reset 窗口）：**

1. 容器给 `Elevator` 注入 `BooleanSupplier enabled`（`RobotState::isEnabled`，引用只在容器边界，不进纯算法）。控制不得直接读取 `RobotState` 静态状态。
2. `resetPending` 初值 `true`。`handleDisabled()`（由 `Robot.disabledInit → container.modeChanged → elevator.handleDisabled` 调用）置 `resetPending=true` 并走零电压出口。
3. `readInputs()` 读一次输入并 `Logger.processInputs` 处理后，**在 `enabled` 首次周期**消费 `resetPending`：`goalMeters=positionMeters; state=IDLE; 清旧请求（pendingGoal=goalMeters; lastProcessedSeq=requestSequence）; resetPending=false;`。此步在 scheduler 之前，因此之后的新按键请求不被覆盖；`ElevatorDefault.initialize` 无 reset，setter 重调度不触发 reset。
4. `updateControl()`（默认命令 `execute` 调）不重复消费 `resetPending`；最终唯一电压出口受注入 `enabled` 与设备 `connected` 门控：`!enabled || !connected`→`setVoltage(0)`（FR-007），覆盖任何控制输出。`ElevatorDefault.end` 与 `handleDisabled` 走同一零电压出口。

**请求模型与单次触发：**
- `requestGoal` 自增 `requestSequence`；`updateControl` 若 `requestSequence` 变化→采纳 `pendingGoal`、state=MOVING、重置超时计时。FR-005 用 `requestSequence` 计数，并用 `/RealOutputs/Scheduler/Events`（string[]，每周期完整 JSON 事件流，对象含 `command`/`event`/`interruptor`/`requirements`）统计 `RequestElevatorGoal` 的 INITIALIZE 事件次数佐证单次触发。**不要用 `/RealOutputs/Scheduler/Command` 或 `/Scheduler/Event` 推断次数**——`Robot.recordCommand` 每周期可能多次覆盖这两项，只保留最后一项。不靠 goal 数值跳变（同 goal 重复设置不跳变）。

**生产绑定（修复 r1 复合 Trigger 边沿缺陷）：**

- `new Trigger(buttons, controls::dpadUp).onTrue(new RequestElevatorGoal(elevator, UP, teleopPermitted))`
- `new Trigger(buttons, controls::dpadDown).onTrue(new RequestElevatorGoal(elevator, DOWN, teleopPermitted))`
- 上升沿跟的是**真实 dpad 按键**（非 `teleopConnected.and(dpad)`）。dpad 跨 disable→enable 一直按住时，Trigger 状态连续跟踪、不产生新上升沿→无伪触发（FR-008 验证项）。`RequestElevatorGoal.initialize` 仍校验 `teleopPermitted`，disabled 期间按下不采纳（双层防御）。
- 松手不取消（`onTrue` 非 `whileTrue`）→松手继续到目标。
- 途中反向：新 `onTrue` 调度反向 `RequestElevatorGoal`→中断默认命令写新请求→默认命令重调度改向（FR-006）。
- 不直调电梯命令绕过手柄：电梯运动只来自默认命令 + 手柄 `onTrue`；harness 禁止直调 `requestGoal` 绕手柄。
- `Elevator` 加入 `beforeScheduler` 输入阶段（`elevator.readInputs()`，紧跟 `controls.update()` 之后）；`afterScheduler` 无电梯输出（无灯效接入）。

### 3.4 mock 物理参数（演示假设，非实测）

| 参数 | 值 | 来源说明 |
| --- | --- | --- |
| 电机 | 2× KrakenX60（FOC） | mock 假设；1778 代码用 TalonFX 控制器，实际电机物理类型未在源码证实，不声称 1778 用 Kraken |
| 载荷质量 | 10 kg | mock 演示值 |
| spool radius | 0.01905 m（0.75 in） | 取自 1778 `Constants.Elevator.SPOOL_RADIUS` |
| gearing | 4.0 | 取自 1778 `GEAR_RATIO` |
| 最大行程 | 1.397 m（55 in） | 取自 1778 `MAX_EXTENSION` |
| gravity | 开启 | 官方 `ElevatorSim` gravity=true |
| kG | 0.37 | 取自 1778 `Slot0.kG`（演示起始值，仿真调参可改） |
| kP | 70 | 取自 1778 `Slot0.kP`（演示起始值） |

### 3.5 演示 setpoint 与容差（r3 approved 值，已实施）

| 项 | 建议值 | 说明 |
| --- | --- | --- |
| 下 setpoint | 0.20 m | 低档 |
| 上 setpoint | 1.10 m | 高档 |
| 到点位置容差 | 0.02 m | `\|position − goal\| < 容差` 判到点；**演示容差，非 1778 源码 0.01 m**，实施后不擅自放宽 |
| 稳定速度 | < 0.05 m/s 持续 ≥ 0.2 s | 到点且速度稳定才判"稳定保持" |
| 超时 | 4 s | goal 改后 4 s 未稳定→state=TIMEOUT、输出 0 V、锁定，新按键才解锁 |

上述数值均为 r3 批准值，已实施，不擅自放宽容差。

### 3.6 仿真验收 harness（项目外，一次性）与日志契约

**入口**：项目外 Java feeder/harness（本轮批准后由 GLM 编写），经一次性 Gradle init 脚本编译并 `JavaExec`，classpath 含工程 `runtimeClasspath`；启动 `RobotBase.startRobot(Robot::new)` 跑真实 `Robot`/`RobotContainer`/全部 SimIO 与 TimedRobot/OpMode loop（普通 `./gradlew run` 同源）。协调者已用此路线做只读输入 probe（见下），证实无需 GUI 的官方 API 输入路径已验证。

**注入**：`DriverStationSim`（`setDsAttached`/`setRobotMode(TELEOPERATED)`/`setOpMode(id)`/`setEnabled`/`notifyNewData`）+ `GamepadSim`（`setButton(Gamepad.Button.DPAD_UP/DPAD_DOWN, bool)`，port 0，`setButtonsAvailable` mask 让手柄显示已连接）。opmode 名称为 `"Teleop"`，id 从 `DriverStationSim.getOpModeOptions()` 返回项读取（probe 实测 id=`216172780320258859`，**不写死数字、不自造 hash**）。

**harness 必须（修复 r1 取证不足）：**
- warmup/心跳：enable 后等 `RobotState.isTeleopEnabled() && controls.connected()` 稳定再注入按键（probe 首轮有 0.510727 s 启动 overrun）。
- 每次按下/释放后**核实生产日志** `/Driver/DpadUp`、`/Driver/DpadDown` 真实读到按下/释放，**不能只看 raw `Gamepad` getter 或退出码**（baseline DriverIO 无 dpad 字段，raw getter 观察不等于生产绑定已验收）。
- 核实 `/RealOutputs/Elevator/Goal`、`/RealOutputs/Elevator/RequestSequence` 有对应请求事件，才宣称按键注入成功。

**取证**：读产出的 `.wpilog`；用项目外 CPython venv `from wpilog import DataLogReader` 导出曲线。

**停止/重启**：代码变更必须停旧进程再重启；helper 只提供 DS/按键/读证据/有界停止，不实现电梯控制或物理、不创建 DS 服务器。

**日志契约（代码与验收同一份，精确路径与大小写）：**

| 类别 | 源日志（wpilog）键 | NT 键 |
| --- | --- | --- |
| D-pad 输入（AutoLog，字段 `dpadUp`/`dpadDown`，AutoLog 首字母大写） | `/Driver/DpadUp`、`/Driver/DpadDown` | `/AdvantageKit/Driver/DpadUp` 等 |
| 电梯输入（`processInputs("Elevator/Inputs", inputs)`） | `/Elevator/Inputs/PositionMeters`、`/Elevator/Inputs/VelocityMps`、`/Elevator/Inputs/AppliedVolts`、`/Elevator/Inputs/Connected` | `/AdvantageKit/Elevator/Inputs/...` |
| 电梯输出（`recordOutput`） | `/RealOutputs/Elevator/Goal`、`/RealOutputs/Elevator/Position`、`/RealOutputs/Elevator/Velocity`、`/RealOutputs/Elevator/Volts`、`/RealOutputs/Elevator/AtGoal`、`/RealOutputs/Elevator/RequestSequence`、`/RealOutputs/Elevator/State` | `/AdvantageKit/RealOutputs/Elevator/...` |
| 仿真真值（`recordOutput("Simulation/Elevator/...")`） | `/RealOutputs/Simulation/Elevator/Position` 等（**`recordOutput` 在源日志带 `RealOutputs/` 前缀，非裸 `/Simulation`**） | `/AdvantageKit/RealOutputs/Simulation/Elevator/...` |
| 调度器事件流（已有） | `/RealOutputs/Scheduler/Events`（string[]，每周期完整 JSON 事件流，对象含 `command`/`event`/`interruptor`/`requirements`） | `/AdvantageKit/RealOutputs/Scheduler/Events` |

- 键名定义：`Goal`=当前 goal(m)、`Position`=位置(m)、`Velocity`=速度(m/s)、`Volts`=输出电压(V)、`AtGoal`=bool、`RequestSequence`=long（每 `requestGoal` +1）、`State`=`"IDLE"/"MOVING"/"HOLDING"/"TIMEOUT"`。**只保留 `State` 枚举文本一个日志，不重复出 `Result`**（r3 approved，无兼容负担）。
- 计数说明：`/RealOutputs/Scheduler/Command`、`/Scheduler/Event`、`/Scheduler/Requirements`、`/Scheduler/Interruptor` 由 `Robot.recordCommand` 每周期可能多次覆盖、只留最后一项，**不得用于推断事件次数**；计数只看 `Scheduler/Events` 完整事件流。
- 时间戳：`Timer.getTimestamp()` 源码已确认返回 `RobotController.getTime()/1_000_000_000.0`（秒）；生产 `now()=Timer::getTimestamp` 保持不改、不二次除 1e9。`DataLogReader.get_timestamp` 与 NT 时间戳在 alpha-8 返回纳秒，读出时 `/1e9` 转秒。

### 3.7 文件范围（r2 补全）

| 文件 | 改动 |
| --- | --- |
| `subsystems/elevator/*`（新） | ElevatorIO、ElevatorConfig、ElevatorIOSim、Elevator、ElevatorAssembly、ElevatorDefault、RequestElevatorGoal |
| `controls/DriverIO.java`、`DriverIOGamepad.java`、`DriverControls.java` | 加 dpadUp/dpadDown 字段、读取、快照 |
| `Robot.java` | `configsFor` 增加 `ElevatorConfig`（SIM/REPLAY/combatA）；构造 `RobotContainer` 传入 elevator 配置；`disabledInit` 的 `modeChanged` 传递电梯 reset 信号 |
| `RobotContainer.java` | 两个构造器均装配 `Elevator`；`beforeScheduler` 加 `elevator.readInputs()`；`configureBindings` 加 dpad `onTrue`；`close()` 关电梯 |
| `RobotContainerTest.java` | 4 参注入构造器补 `FakeElevatorIO`/电梯；`tick` 的 `beforeScheduler` 含电梯；现有用例不回归 |
| 项目外 harness + init 脚本（新，临时） | `/tmp/frc-elevator-autonomy.kp1Zov/` 或项目外目录，不入 Git |

### 3.8 最终报告

- 先 Markdown 定稿，再自包含 HTML（inline SVG），输出到主工作区 `/Users/yuhao1118/frc-workspace/frc-2027/.trae/elevator-autonomy-demo/`。
- 含：电梯机制示意、按键→目标过程、真实仿真曲线（位置/目标/电压/速度/请求序号）、若有失败则迭代前后对比、各步骤由谁完成与人工介入。
- 图由实际仿真数据生成独立 SVG/PNG 并 inline；mock 参数与仿真测量明确区分；无 AI 假图/装饰截图；不建网站/部署/发飞书。
- **报告记录各主体真实动作**：本轮 GPT 协调者只准备 worktree/核实资料/baseline input probe/静态复核；批准后 GLM 自写功能+仿真输入夹具+运行+观测+诊断修复+重跑。GPT 不替 GLM 操作 GUI 或代写代码假称自主。是否需要人工操作如实记。runtime 输入夹具是本例按规范新增的临时件，**不声称旧 frc-run skill 已内置无人输入功能**；是否通用化另行任务。
- **报告配图用 AdvantageScope 真实截图为主图**（用户 2026-12-04 澄清）：报告正文主图采用 GPT 在 AdvantageScope 桌面应用打开最终 18-36-10 wpilog 的真实 GUI 截图；原由仿真数据生成的 inline SVG 可作为补充数据图保留，不替代真实截图。分工：GLM 负责实施/输入夹具/运行/观测/分析/写文/HTML 生成器改造；GPT 按用户新要求独立操作 AdvantageScope 并截图。**r3 验收目标与控制阈值不变**（kP70/kG0.37、preset 1.10/0.20、容差/超时等均不动），本澄清仅补充报告配图形式，不触发新审批。截图工作一度受阻于桌面工具（ordinary desktop lock state changed），恢复后四张截图（ascope-01/02/03/04）已全部由 GPT 实际截取完成，报告 §3 主图已改用真实截图、原 SVG 降为 §6 补充数据、HTML 已重跑内嵌，分工与「无 GUI」类过时表述已修正。

### 3.9 不变化的项

- 底盘/视觉/灯效仍由生产 `Robot` 正常装配；底盘 `Drive` 仍是唯一底盘 requirement。
- 不改 vendordeps、不加依赖、不改生成文件、不改物理模型（`PhysicsWorld` 不动）。
- 回放契约：新增 `Driver` 的 dpad 字段与 `Elevator/Inputs` 走 `@AutoLog`，可记录回放。

## 4. 需求与验收

| ID | 需求 | 验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | D-pad 上 onTrue 一次→运行到上 setpoint | `RequestSequence` +1，`Goal`=1.10，位置收敛 | harness 注入按键 + wpilog |
| FR-002 | D-pad 下 onTrue 一次→运行到下 setpoint | 同上，`Goal`=0.20 并收敛 | 同上 |
| FR-003 | 松手继续到目标 | 上升沿后 `DpadUp/Down` 释放，位置仍继续到 goal | 日志按键与位置曲线对照 |
| FR-004 | 到达稳定保持 | 位置在容差内、速度 < 阈值持续 ≥ 0.2 s，`State`=HOLDING | wpilog 位置/速度 |
| FR-005 | 短按/长按不重复触发 | 单次上升沿 `RequestSequence` 只 +1；`Scheduler/Events` 中 `RequestElevatorGoal` INITIALIZE 事件计数=1 | `RequestSequence` + `Scheduler/Events` 事件流 |
| FR-006 | 途中反向接管 | 反向按下后 `RequestSequence` +1、`Goal` 改向、位置反向 | 日志曲线 |
| FR-007 | 禁用归零电压 | disabled 后 `Volts`=0；gravity 下位置自然下落 | disabled 场景日志 |
| FR-008 | 不自动续旧目标 | disable→enable 后 `Goal`=当前位置、`State`=IDLE、`Volts`=0；dpad 跨 disable→enable 一直按住不产生新 `RequestSequence` | disable→enable 日志 + 跨禁用边沿验证 |
| FR-009 | 硬限位 | goal 钳制 [0, 1.397]；电压钳制 [-12,12] | 代码 + 普通组件边界测试（含最大/超界 goal）；整机 sim 只测 0.20/1.10 两个 preset 过程位置∈[0,1.397]、电压∈[-12,12] |
| FR-010 | 超时锁定 | goal 改后 4 s 未稳定→`State`=TIMEOUT、`Volts`=0、锁定，新按键才解锁 | 状态机单元测试（fake clock）；本轮不注入机械卡阻，若真实完整 sim 自然超时如实失败并修正 |
| FR-011 | 输入在 beforeScheduler 读一次 | dpad 经 `controls.update()` 记录，调度只用快照 | 代码 + 回放 |
| FR-012 | 真值独立、算法传 clock | `ElevatorIOSim` 不读估计器；控制算法时间取传入 clock | 代码审查 |
| FR-013 | 不伪造通过 | 首轮自然失败如实记录迭代；首轮通过写 0 次算法修正 | 报告 + 复跑证据 |
| FR-014 | 报告自包含、数据真实 | Markdown+HTML，inline SVG 来自实测数据，区分 mock/实测 | 交付物 review |

## 5. 实施与未决问题

实施顺序与文件对应见 [实施计划](plan.md)，任务清单见 [tasks.md](tasks.md)，验证见 [test-plan.md](test-plan.md)。

已批准并实施的行为与数值（r3 approved；不要求用户逐项决定常规架构/不加灯效/无 realIO）：

**可见行为与数值（已批准并实施）：**

- **两个 preset**：上 setpoint 1.10 m、下 setpoint 0.20 m；手柄 D-pad 按一次上→运行到 1.10、按一次下→运行到 0.20。
- **松手继续到点保持**：`onTrue` 非 `whileTrue`，松手后继续运动到目标，到点稳定保持（位置容差 0.02 m、速度 <0.05 m/s 持续 ≥0.2 s）。
- **禁用 0 V 开 gravity 下落**：禁用/失联走同一零电压出口，gravity 开启下 carriage 自然下落。
- **重使能 IDLE 0 V 不续旧**：disable→enable 后 goal 重置为当前位置、state=IDLE、Volts=0，不自动回旧 setpoint；dpad 跨 disable→enable 一直按住不产生新请求。
- **长按一次**：单次上升沿 `RequestSequence` 只 +1，长按不重复触发。
- **超时 4 s**：goal 改后 4 s 未稳定→TIMEOUT、0 V、锁定，新按键才解锁；本轮不注入机械卡阻，timeout 由 fake-clock 单元测试覆盖，真实完整 sim 若自然超时如实失败并修正。
- **常规架构（不逐项要求用户决定）**：单一默认命令 + 带 requirement 瞬时请求 + Elevator 状态机；电梯不接灯效（`WithLights`）；本实验不建 `ElevatorIOReal`，实车代号电梯为空 IO。
- **物理参数**（§3.4，mock 非实测）：2× KrakenX60 FOC、10 kg、spool 0.01905 m、gearing 4.0、行程 1.397 m、gravity 开、kG 0.37、kP 70。

以上整版获批即可；批准后 GLM 自写功能 + 仿真输入夹具 + 运行 + 观测 + 诊断修复 + 重跑 + 报告。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版 | spec、plan、research、tasks、test-plan | 待 review |
| r2 | GPT 协调者静态复核发现 r1 控制架构矛盾（默认命令 goal 重置吞目标）、禁用保护不在输出边界、TIMEOUT 非零电压、FR-005 用 goal 跳变不可靠、test-plan 故障场景不可触发、文件范围与日志契约不全、API 待核实项已由 sources jar + 输入 probe 证实。r2 重写架构（§3.3 状态机+边沿请求）、补文件范围（§3.7）、统一日志契约（§3.6）、精简 test-plan、落实执行责任表。 | 五件套同步 | 待 review |
| r3 | GPT 复核 r2 收敛（见上）。 | 五件套同步 | approved 2026-12-04（用户原话"批准 r3，交给 GLM 5.2 执行"） |

目标/范围/行为/验收/关键方案变化时先更新并 review 修订版。
完成后把最终行为与实际验收写入 report.md，不改写已完成历史 spec。
本实验不合并 main、不提交推送、不动真车。保持 main `f927585` 干净。
