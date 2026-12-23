# 调研记录

本地路径：强队仓库在 `/Users/yuhao1118/frc-workspace/research/repos/`，父项目在 `/Users/yuhao1118/frc-workspace/AdvantageKit6766`，1778 复刻分支在 `.trae/worktrees/1778-2025-superstructure`。

## 1. 复位的现有做法

| 来源 | 关键符号 | 做法 | 结论 |
| --- | --- | --- | --- |
| 父项目 `AdvantageKit6766`，`dbbac62`，`subsystems/hood/Hood.java` | `resetToLimitCommand`、`isCalibrationStalled` | 开环 −1.5 V 推向最小角度；定子电流 ≥ 10 A 去抖 0.1 秒，并且速度 ≤ 0.1 rad/s，判定顶住；`setPosition(最小角度)` 后状态由 `UNINITIALIZED` 变为 `INITIALIZED` | 采纳判定规则：电流和速度两个条件同时满足并持续一段时间 |
| 同上，`subsystems/intake/Intake.java` | `resetToLimitCommand`、`unProtectedExtend`、`isSlipStalled` | 和 hood 相同的复位；另有推向最大角度、只看电流的复位 | 采纳：两端都可以作为复位起点，由机构自己决定 |
| 同上，`HoodIOSim.java`、`IntakeIOSim.java` | `simulatedStall`、`SIM_STALL_CURRENT_AMPS` | 仿真 IO 继承真实 IO；机构模型到达行程端点时位置钳制、速度置 0，并在 `readInputs` 里把电流改写成“阈值 + 5 A”；初始位置取非零值 | 采纳：仿真从非零位置开始、顶住时速度置 0。不采纳改写电流：官方仿真自己会算，见第 3 节 |
| 1778 分支，`33ff0fb`，`subsystems/arm/ArmIOPhoenix.java` | `calibrateFromAbsoluteEncoder`、`prepareCalibration`、`calibrationSignalReady` | 上电后读一次 CANcoder，减偏置并规范化到 ±0.5 圈，乘传动比后 `setPosition`；成功前不下发位置请求。仿真子类在读取前回填编码器位置，并检查回填值已经发布 | 采纳：读一次后写入电机位置，失败重试。不采纳三处写死的钩子，改成一个接口方法 |
| 1678 2026，`0f403dd`，`frc/lib/bases/ServoMotorSubsystem.java` | `ServoHomingConfig`、`mHoming`、`mNeedsToHome` | 目标在原点附近时开始复位；速度低于阈值持续一段时间后写入原点位置；用 `DelayedBoolean` 限制时长 | 采纳：复位有超时。不采纳继承基类的组织方式，本项目机构不继承基类 |
| 2910 2026，`921c85b`，`subsystems/base/servo/ServoMotorSubsystem.java` | `home(...)` | 复位时关闭软限位，速度低于阈值并保持一段时间后写入位置；仿真里直接写位置并返回成功 | 采纳：软限位可能挡住复位路径。不采纳仿真跳过复位，本项目要求仿真走同一条控制链 |
| 254 2025，`ae1aa58`，`lib/subsystems/ServoMotorSubsystemWithCanCoder.java`、`SimTalonFXWithCancoder.java` | `hasSetOffset`、`getSupplierForCancoder` | 没用 FusedCANcoder 时，上电后读一次绝对位置并写入电机位置；仿真按转子位置乘传动比给出编码器读数 | 采纳：绝对编码器复位放在 IO，仿真只提供编码器读数 |

三支强队都把复位做在共用的基类里，机构不需要各写一遍。本项目的机构不继承基类，所以把共用的判定拆成独立的类，机构按模板调用。

## 2. 上层流程骨架的来源

1778 分支的骨架 spec（`specs/20261210-superstructure-skeleton/spec.md`，r4 已由用户确认）定义了角色表、命名和每个状态命令的固定顺序，并在 `superstructure/` 里按它重组。本任务沿用：

- 角色和数量：宿主类、状态表、流程、上下文、数值、模块规则。
- 命名后缀：`XxxState`、`XxxGraph`、`XxxContext`、`XxxConstants`。
- 机构的查询：`applyGoal`、`atTarget`、`startMotion`、`tickMotion`、`motionTimedOut`。1778 的 `MotionTimer` 不搬：r7 对照 WPILib 2027 alpha-8 的源码（本机 wpimath、wpilibj 的 sources jar），`Debouncer.calculate` 的上升沿去抖覆盖稳定时间，`Timer` 的 `start`、`stop`、`hasElapsed` 覆盖可运动时间。

1778 宿主类里和那台机器人绑定的部分不搬到 main：

| 内容 | 为什么不搬 |
| --- | --- |
| 动作键保持（`ActionKey`、`held`、`keyReleased`） | main 的请求是十字键的按下沿，没有需要保持的动作键 |
| 取消状态、reef 与手臂限制、出料时机 | 依赖手臂、intake 和 reef，main 上没有这些机构 |
| 物料确认（`confirmPiece` 等） | 只有持有物料的机构需要 |

## 3. 官方仿真在限位处的行为（实测）

用 main 的 `ElevatorIOPhoenix` 加 `ElevatorSim`，测试里使能 DriverStation 并调用 `Unmanaged.feedEnable`，每个周期推进 10 ms。临时测试已删除，未进入版本管理。

| 场景 | 结果 |
| --- | --- |
| 电梯在行程最低点，下发 −1.5 V | 位置 0 m，速度 0；定子电流 59.4 A（配置的定子限流是 60 A） |
| 同上，−0.8 V、−1.0 V | 定子电流 31.7 A、39.6 A |
| 电梯在行程最高点，下发 +3 V | 位置停在 1.397 m，速度 0；定子电流 59.8 A |
| 从最低点下发 +3 V 两秒 | 升到 1.078 m，速度 0.65 m/s |
| 在 1.397 m 处调用 `setPosition(0.5 m)`，随后下降到最低点 | 读数 −0.897 m，等于物理位置减去 1.397 m 的偏置，下一个周期生效 |

结论：

- `ElevatorSim` 自带行程限位，顶住时模型速度为 0，仿真 IO 不需要另写限位逻辑。
- CTRE 官方仿真按零转速和输出电压算出堵转电流，仿真 IO 不需要改写电流。
- `setPosition` 在仿真里和实车一样平移之后的读数，所以给转子位置加一个固定偏置就能模拟“上电时零位未知”。

单元测试里驱动官方设备仿真的前提：初始化 HAL、使能 DriverStation，并在推进前调用 `Unmanaged.feedEnable`；缺少后两步时电机电压为 0。

## 4. 完整复位链路的实测

同样的驱动方式，转子位置回填时加 0.3 m 的零位偏置，复位判定用官方 `Debouncer`（电流 ≥ 15 A 且速度 ≤ 0.05 m/s，持续 0.1 秒）。

| 场景 | 结果 |
| --- | --- |
| 从 0.6 m 开始，零输出 1 秒 | 下降约 7 cm，定子电流约 −9 A：刹车模式在仿真里不完全锁住 |
| 从 0.6 m 开始，−1.5 V 复位 | 1.62 秒判定顶住；物理位置 0 m，读数 0.300 m（零位偏置），定子电流 59.5 A |
| 从行程顶端 1.397 m 开始 | 3.40 秒判定顶住 |
| 已经在底部 | 0.10 秒判定顶住（就是去抖时间） |
| 顶住后 `setPosition(行程下限)`，再用 Motion Magic 去上位 | 读数偏置消失；停止后读数与物理位置相差 4 mm 内 |

结论：零位偏置下整条链路成立——真实 IO 下发复位电压，官方设备仿真算出堵转电流，判定后清零，之后位置控制的读数正确。复位超时取 5 秒，比顶端下到底部的 3.4 秒多出余量。

## 5. 复位规则放在哪里

| 做法 | 优点 | 代价 |
| --- | --- | --- |
| 共用类（r1 的 `StallHoming`）：IO 只提供“输出复位电压”和“清零位置”两个原语，判定和计时在机构里 | 规则只写一次；回放时由原始输入重算 | 机构多一个每周期的方法；IO 多两个原语；绝对编码器复位必须读设备，做不到同样的形状 |
| IO 接口（r2）：真实 IO 实现复位方法，输入里报告 `initialized` 和 `resetTimedOut` | 两种复位方式形状相同；仿真 IO 继承后只补物理事实；机构层的代码对两种方式完全一样 | 堵转判定写在每个用堵转复位的 IO 里，约 20 行，由模板给出，电梯是第一份实现 |

采纳 IO 接口。用户 review 时的意见是“定一下结构复位的几种接口，不同机构根据实际设计选一种实现，实现时参考文档补齐模板代码”。

## 6. 2027 的 API 位置

`Debouncer` 在 `org.wpilib.math.filter`，去抖类型是 `Debouncer.DebounceType.BOTH`；2026 及以前的 `edu.wpi.first.math.filter.Debouncer` 和 `kBoth` 在 2027 里不存在。

## 7. WPILib 2027 怎么分包

直接读取本机的 WPILib 2027 jar（`wpilibj-java-2027.0.0-alpha-8`、`commands3-java-2027.0.0-alpha-6`、`wpimath`、`wpiutil`），列出包和类。

| 事实 | 例子 |
| --- | --- |
| 包按“这块代码管什么”命名，直接放在顶层 | `org.wpilib.simulation`、`org.wpilib.driverstation`、`org.wpilib.opmode`、`org.wpilib.framework`、`org.wpilib.system`、`org.wpilib.event`、`org.wpilib.command3` |
| 没有 `lib`、`base`、`common` 这类总包，也没有按“谁来调用”分的包 | 四个 jar 里都没有这些包名 |
| 一个领域一个包，包内平铺 | `simulation` 有 52 个类：`ElevatorSim`、`DCMotorSim`、`DIOSim`、`DriverStationSim`、`SimHooks` 都在同一个包里；`command3` 有 23 个类：`Command`、`Mechanism`、`Scheduler`、`StateMachine`、`Trigger` 都在同一个包里 |
| 子包只在同一类东西有多个种类时才有 | `hardware/motor`、`hardware/rotation`、`hardware/led`；`command3/button`；`util/collections` |
| 能力接口用普通名词 | `MotorController`、`Encoder`、`OpMode`、`Mechanism` |
| 与设备有关的能力接口和它的助手放在同一个设备包里 | `hardware/motor` 里有 `MotorController`（接口）、`MotorSafety`（安全助手）、`PWMMotorController`（基类） |
| 仿真类以 `Sim` 结尾，全部放在 `simulation` | `ElevatorSim`、`EncoderSim`、`SimDeviceSim` |
| 计时和通用工具各有领域包 | `system` 里有 `Timer`、`Watchdog`、`Notifier`；`wpiutil` 的 `org.wpilib.util` 是平铺的通用类 |

对照本工程 r3 的分法：`mechanism`、`io` 是按“谁来调用”分的，和 WPILib 的做法相反。WPILib 自己没有 `lib` 总包；本工程仍然用 `lib/` 作为通用代码和赛题代码的边界，依据是强队的做法（第 8 节），`lib/` 里面则按 WPILib 的方式分领域包。

## 8. 强队沉淀通用代码时的目录结构

本地路径 `/Users/yuhao1118/frc-workspace/research/repos/`，统计 `src/main/java` 下的包和文件数。

| 队伍与版本 | 通用代码的边界 | 通用代码内部的分包 |
| --- | --- | --- |
| 254 2025，`ae1aa58` | `com.team254.lib`（92 个文件）和 `com.team254.frc2025` 分开 | `subsystems`（设备 IO 与机构基类）、`util`（19 个）、`pathplanner`、`commands`、`time`、`drivers`、`reefscape` |
| 1678 2026，`0f403dd` | `frc.lib` 和 `frc.robot` 分开 | `util`（45 个）、`io`（26 个）、`mechviz`、`sim`（12 个）、`math`、`bases`、`logging`、`command`、`rebuilt` |
| 2910 2026，`921c85b` | 没有单独的通用模块，通用代码在 `org.frc2910.robot.subsystems.base` | `base`（设备 IO、`servo/`、`roller/`）、`util`、`simulation`、`config`、`autos` |

从三支队伍的包里能读出四条做法：

| 做法 | 证据 |
| --- | --- |
| 通用代码和赛题代码有明确的边界 | 254 的 `lib` 与 `frc2025`、1678 的 `lib` 与 `robot`、2910 的 `subsystems/base` |
| 通用代码内部按“东西的种类”分包 | 1678 `lib/io` 下是 `MotorIO`、`vision/`、`lights/`、`trigger/`、`battery/`；`lib/sim` 下是 `PivotSim`、`RollerSim`、`LinearSim`；254 `lib/subsystems` 下是 `MotorIO`、`TalonFXIO`、`CanCoderIO` 和 `ServoMotorSubsystem` |
| 真实 IO 和它的仿真版本放在一起，靠命名区分 | 1678 `io/MotorIOTalonFX` 与 `io/MotorIOTalonFXSim`；2910 `base/MotorIOTalonFX` 与 `base/SimMotorIOTalonFX`；254 `TalonFXIO` 与 `SimTalonFXIO` |
| 赛题专属的内容不混进通用部分，或者用赛题名字单独成包 | 254 `lib/reefscape/ReefBranch`、`lib/reefscape/ScoringLocation`；1678 `lib/rebuilt`、`lib/sim/field/rebuilt` |

三支强队都有 `util` 包。本工程按用户的要求不使用 `util` 这类大而全的名字。

综合 WPILib 和强队的做法，本工程的分法：

| 本工程 | 依据 |
| --- | --- |
| 通用代码放在 `frc/robot/lib/` 下，和赛题代码分开 | 254 的 `lib` 与 `frc2025`、1678 的 `lib` 与 `robot`、2910 的 `subsystems/base` |
| `lib/` 里按领域分包，包内平铺 | WPILib 的顶层领域包；1678 `lib/io`、`lib/sim` 的分法 |
| `lib/hardware/io/`：`LimitReset`、`AbsoluteEncoderReset` | WPILib `hardware/<设备类别>` 的能力接口；1678 的 `lib/io` |
| `lib/hardware/simulation/`：`HardStopSim` | 仿真用的类和它服务的设备代码放在同一个领域下，类名以 `Sim` 结尾 |

## 9. 父项目里可以复用的通用能力

父项目 `AdvantageKit6766`（`dbbac62`）没有单独的通用模块，通用代码分散在 `util/`、`commands/`、`match/` 和各机构包里。

| 能力 | 位置 | 做法 | 结论 |
| --- | --- | --- | --- |
| 堵转复位 | `subsystems/hood/Hood.java`、`subsystems/intake/Intake.java` | 电流和速度同时满足条件并持续一段时间，判定顶住限位 | 采纳，作为 `LimitReset` 的判定规则 |
| 机构仿真 | `HoodIOSim.java`、`IntakeIOSim.java` | 继承真实 IO；模型限位；从非零位置开始 | 采纳做法，限位统一用 `HardStopSim` |
| 上电统一复位 | `Robot.java` 第 189 到 199 行、`commands/GamePieceCommands.java` | 把各机构的 `resetToLimitCommand` 并排调度，已复位的机构跳过 | 不照搬：本任务由宿主类里的复位规则承担 |
| CTRE 配置重试 | `util/PhoenixUtil.java`（6328 的代码） | `tryUntilOk`：配置写入失败时重试 | 暂不搬：本工程在装配期检查一次写入结果 |
| 高频里程计线程 | `subsystems/drive/PhoenixOdometryThread.java`（6328 的代码） | 异步读取信号并累积增量 | 不搬：本工程用 CTRE 原生底盘的采样 |
| 可调参数 | `util/LoggedTunableNumber.java`、`LoggedTunableBoolean.java` | 在网络表上实时改数值并记录 | 暂不搬：本工程的 Config 是不可变的 |
| 红蓝换边、自动选择器、轨迹跟随 | `util/AllianceFlipUtil.java`、`AutoModeSelector.java`、`commands/FollowTrajectory.java`、`FollowPoint.java`（AdvantageKit 模板的代码） | 各自是换边、选模式、跟轨迹的小工具 | 不搬：本工程已有对应实现 |
| 瞄准解算 | `util/GenericShooterResolver.java`（193 行） | 按距离插值出飞轮转速、俯仰和飞行时间，带前瞻迭代 | 2026 赛题专属，2027 有发射机构时再评估 |
| 比赛阶段计时 | `match/TeleopPhaseCalculator.java`、`TeleopPhaseSnapshot.java`、`TeleopPhaseTracker.java` | 计算遥控赛段的剩余时间并记录 | 2026 赛题专属 |
| 机器人状态缓存 | `RobotState.java` | 给瞄准用的位姿和速度缓存 | 不搬：位姿出现了第二个来源，本工程规定位姿只读 `Drive` |

## 10. 复位的逻辑放在哪

| 来源 | 做法 | 结论 |
| --- | --- | --- |
| 1678 2026，`frc/lib/bases/ServoMotorSubsystem.java` | 复位写在机构基类里：`io.applySetpoint(电压)`，读速度低于阈值并保持一段时间后 `setCurrentPosition(零点)`，`DelayedBoolean` 限制时长；机构通过带 `ServoHomingConfig` 的构造函数获得复位 | 采纳：判定逻辑只写一次，机构只提供参数。不采纳基类继承，本工程的机构不继承基类 |
| 254 2025，`lib/subsystems/ServoMotorSubsystem.java`、`TalonFXIO.java` | 基类通过统一的电机 IO 访问设备：`setVoltageOutput`、`readInputs`、`setCurrentPosition`、`setCurrentPositionAsZero`，复位不需要知道具体机构 | 采纳：复位对象只依赖统一的电机读写（输出电压、读电流和速度、写入位置），不依赖机构 |
| CTRE `wpiapi-java` 26.2.0（本机 Gradle 缓存） | 类列表里没有堵转复位或归零相关的类，只有硬件限位开关和软件限位的配置 | 堵转判定需要自己写；写一次，放在复位类里 |

r8 的结论：`LimitReset`、`AbsoluteEncoderReset` 做成类，封装计时、去抖、读取电流和速度、写入零点和超时，在机构的真实 IO 里组合；两种复位共用接口 `PositionReset`。
