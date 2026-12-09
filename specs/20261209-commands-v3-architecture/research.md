# 调研记录

记录 Commands v3 一手依据与项目选择，区分官方事实与项目取舍。强队参考只借鉴机构归属，不把 v2 行为当 v3 证据。

源码的正式出处是 WPILib 仓库 `v2027.0.0-alpha-8` 标签下的 [commandsv3 源码目录](https://github.com/wpilibsuite/allwpilib/tree/v2027.0.0-alpha-8/commandsv3/src/main/java/org/wpilib/command3)。表中 `/tmp` 开头的路径是核对时留下的本地副本和 jar。

## 官方事实

| 来源 | 路径/符号 | 事实 | 采用 |
| --- | --- | --- | --- |
| WPILib 教程 | https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/structuring-your-project.html （2026-12-09 查阅） | v3 用 `Mechanism` 作资源身份，`Command` 声明 `requirements()` 返回 `Set<Mechanism>` | 采用：机构 `Name` 实现 `Mechanism` |
| WPILib 教程 | https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/state-machines.html （2026-12-09 查阅） | `StateMachine` 是 `Command`，`addState(Command)` 绑定一个 Command，`switchTo/when/whenComplete` 表达转移 | 采用：唯一上层图 |
| WPILib 教程 | https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/creating-commands.html （2026-12-09 查阅） | `Command.noRequirements(Consumer<Coroutine>)`、`Mechanism.run(Consumer<Coroutine>)`/`runRepeatedly(Runnable)`、`Coroutine.waitUntil/fork/await` | 采用：示例 API |
| WPILib 教程 | https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/scopes.html （2026-12-09 查阅） | `BindingScope`（Global/Autonomous/Teleop/Utility/ForOpmode）管控绑定生命周期；OpMode/Command 作用域自动清理所属命令/绑定 | 采用：OpMode 注册根图；全局默认命令在构造阶段安装 |
| API 源码 | alpha-8 `StateMachine.java` 的 `requirements()` | 返回 `Set.of()`，图自身无 requirement | 采用：根图 requirements 空 |
| API 源码 | 同上 `StateMachine.run` | 孩子被 fork 失败（资源冲突）则图退出；`onEnter` 在 fork 之后调用，回调作用域是整图而非该状态 | 采用：目标准备放 Command 体，onEnter 只观测 |
| API 源码 | 同上 `Transition.shouldTransition` | `when(BooleanSupplier)` 内部做上升沿检测，每条边保留 `m_previousSignal`；该值只在状态活跃时更新，离开状态后不复位 | 采用：通用循环避免依赖 `when` 上升沿 |
| API 源码 | 同上 `State.nextState` / `whenCompleteAnd` | `whenComplete` 设默认下一态；`whenCompleteAnd` 在完成当时判断，非等待；完成无出口则图退出 | 采用：动作状态挂 `whenComplete` 回 dispatch |
| API 源码 | alpha-8 `Scheduler.java`：`setDefaultCommand` 注释、`handleCoroutineIRQ`、`evictConflictingRunningCommands` | 在运行中的命令或 OpMode 内设置默认命令，只在它活跃期间生效，退出后恢复原设置；子命令 fork 失败时取消根命令；外部命令能被调度时，取消与它冲突的命令树的根 | 采用：默认命令在构造阶段安装；抢占会取消整张根图 |
| API 源码 | alpha-8 `Scheduler.cancelCommandsThatCannotRunInDisabled`、`processDefaultCommands`；`Mechanism.controllableDuringDisabled`（默认 false） | 机器人禁用时，取消占用「禁用期间不可控制」机构的命令树的根；禁用期间不调度这类机构的默认命令 | 采用：规范步骤表列出禁用路径 |
| API 源码 | alpha-8 `Mechanism.setDefaultCommand` 注释 | 默认命令的优先级是该机构上命令可用的最低优先级，建议低于 `Command.DEFAULT_PRIORITY` | 采用：默认命令取 `LOWEST_PRIORITY` |
| jar javap | 本地 `/tmp/frc-command-v3-alpha8.jar` `org.wpilib.command3.Scheduler`（协调者 javap 验证） | `getDefault()`/`createIndependentScheduler()`/`schedule(Command)`/`cancel(Command)`/`cancelAll()`/`setDefaultCommand(Mechanism,Command)` | 采用：end 用 `cancel(本根)` 不用 `cancelAll`；底盘轨迹与根图同在 `getDefault()` 调度，不用 `createIndependentScheduler` 隔离共享硬件 |
| jar javap | 同 jar `org.wpilib.command3.Command`（协调者 javap 验证） | `noRequirements`/`requiring`/`sequence`/`parallel`/`race`/`waitUntil`/`waitFor`/`andThen`/`alongWith`；`LOWEST_PRIORITY` 常量 | 采用：状态动作组合 |
| jar javap | 同 jar `org.wpilib.command3.Mechanism`（协调者 javap 验证） | `setDefaultCommand`/`run(Consumer<Coroutine>)`/`runRepeatedly(Runnable)`/`idle`/`idleFor`；`run`/`runRepeatedly` 返回 `NeedsNameBuilderStage`（含 `whenExited`/`withPriority`/`named`） | 采用：局部默认命令与基础动作工厂 |
| jar javap | 同 jar `org.wpilib.command3.Coroutine`（协调者 javap 验证） | `fork`/`await`/`awaitAll`/`awaitAny`/`waitUntil`/`wait`/`yield`/`scheduler` | 采用：状态内子流程 |
| wpilibj 源码 | `org.wpilib.opmode.OpMode`/`Teleop`（wpilibj-java alpha-8，不在 commands3 jar；协调者验证） | `OpMode` 是接口 `start()`/`end()`；`@Teleop(name="...")` 在 `org.wpilib.opmode.Teleop` | 采用：OpMode 直接实现接口 |
| wpilibj 源码 | 同版本 `OpMode` 接口注释 | DS 从禁用转为使能时调用一次 `start()`；从使能转为禁用、或使能时切换 OpMode，会先调用 `end()` 再调用 `close()`，对象不再复用 | 采用：每次 `start` 构造新的根图实例 |
| 教学例子 | 本地 `/tmp/frc-v3-basics/src/`（Slide.java/SlideDemo.java） | API 演示，非本项目仿真验收 | 不直接复制其硬件创建方式 |

## 项目选择

| 主张 | 官方依据 | 项目取舍 |
| --- | --- | --- |
| 保留 Config/Assembly/IO 与模式边界 | 本项目选择（v3 教程不涉及 IO 模式，不等于要求保留） | `Mechanism` 是资源身份不替代 IO；一次读输入→定位→调度→输出；REPLAY 不建设备 |
| 基础动作由 `Name` 返回 Command，两行命令不拆转发包装 | `Mechanism.run`/`Command.requiring` | 简单动作直接在机构类工厂；复杂可复用单机构算法可放 `commands/<module>/`，仍经 `Name` 暴露 |
| 唯一上层图，状态绑定 Command | `StateMachine` 教程与源码 | 不自建 Stage，不复制第二份状态迁移器；目标选择/物料/故障信息可持久，但用于观察的阶段值不得反过来驱动第二份 FSM |
| 根图 `requirements()` 为空，资源由状态 Command 声明 | 源码 `Set.of()` | 图不能作为某机构默认命令；局部 hold/stop 是最低优先级默认命令 |
| OpMode.start 构造根图并调度，end 显式取消本根 | `OpMode` 接口注释（使能时调用 `start`，禁用时调用 `end`）、`Scheduler.cancel(Command)`、`BindingScope` 教程 | `end` 取消本根是本项目选择，不写成官方唯一做法；不用 `cancelAll`；请求进入不新建图 |
| 自动与遥控复用图定义 | `BindingScope` 分模式但图定义无关模式 | 由业务请求驱动；底盘轨迹与根图同在 `getDefault()` 调度 |
| 资源冲突不承诺自动恢复 | 源码：fork 失败时取消根命令；外部同级或更高级别命令抢占子命令时，取消冲突命令树的根 | 运行中请求走图内转移/排队/拒绝，不另调同资源动作抢根 |
| onEnter 只观测 | 源码 onEnter 在 fork 后调用 | 目标准备放 Command 体或动态 `Supplier`；`whenComplete` 动态 `switchTo(Supplier<State>)` 在完成当时读消费请求 |
| 通用循环不依赖 `when` 上升沿 | 源码 `Transition` 保留 `m_previousSignal` | 调度节点用 `noRequirements(c -> c.waitUntil(...))` + `whenComplete`；动作完成 `whenComplete` 回 dispatch；同一请求可反复执行 |
| 全局默认命令在构造阶段安装 | `Scheduler.setDefaultCommand` 注释 | 不在根图 Command 或 OpMode 内设默认命令：那样设置只在它活跃期间生效 |
| 规范不预设赛题 | v3 教程与 API 均不含赛题 | 用无赛题滑台伸出/缩回做极小示例，只解释结构 |

## 强队参考

只借鉴单机构/跨机构归属，不复制 Commands v2、自研状态机或赛季逻辑；v2 行为不作 v3 行为证据。

| 仓库 | commit | 路径/符号 | 借鉴 | 不采用 |
| --- | --- | --- | --- | --- |
| 1678-2026 | commit 0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677 | `src/main/java/frc/robot/subsystems/superstructure/Superstructure.java` 机构 `setpointCommandWithWait`、superstructure 组合 | 跨机构流程归 superstructure | 其 v2 命令组合与赛季物料 |
| 254-2025 | commit ae1aa582b1cadb8462e6cb90718880d11a8f42b1 | `src/main/java/com/team254/frc2025/subsystems/superstructure/SuperstructureStateMachine.java`、`src/main/java/com/team254/frc2025/factories/SuperstructureFactory.java`、`src/main/java/com/team254/frc2025/factories/IntakeFactory.java` | 单机构 Factory 归属、上层状态机集中 | 其自研状态机与 v2 调度 |
| 2910-2026 | commit 921c85bf725fbd9c488eb7d557e0e065640da095 | `src/main/java/org/frc2910/robot/subsystems/intake/IntakeSubsystem.java`（自有 `WantedState`/`SystemState`/`periodic`/`handleStateTransition`）、`src/main/java/org/frc2910/robot/RobotContainer.java` | 参考目标/执行区分 | 不照搬其分散业务迁移的做法 |
| 本地 1778 | commit 72f68bcdeb0729333fa245ab5d46d1cf5c7437e8 | `src/main/java/frc/robot/subsystems/superstructure/Superstructure.java`（switch FSM）、`src/main/java/frc/robot/subsystems/superstructure/CoralStageMachine.java`、`src/main/java/frc/robot/subsystems/superstructure/AlgaeStageMachine.java`、`src/main/java/frc/robot/commands/superstructure/TeleopSuperstructureCommand.java`、`src/main/java/frc/robot/opmode/teleop/DriverTeleop.java` | 实际参考上层流程归属 | 1778 实际是 switch FSM；旧 `superstructure-v3-design` 提议每动作新建图是旧目标设计，本规范取代该方向 |

旧 `superstructure-v3-design` worktree 曾提议每个业务动作分别新建图（旧目标设计）；1778 实际是 switch FSM。本规范取代该冲突方向，不修改旧 worktree 文件。

## 迁移依赖与框架事实

r2 的代码迁移用到以下事实。

| 事实 | 依据 |
| --- | --- |
| Commands v3 通过官方离线 vendordep 接入：`CommandsV3.json`，坐标 `org.wpilib:commandsv3-java:wpilib` | 本机 `~/.wpilib/2027_alpha7/vendordeps/CommandsV3.json` |
| `CommandsV3.json` 与 `CommandsV2.json` 互相声明冲突，不能同时留在最终产物 | 两个 vendordep 文件的 `conflictsWith` 字段 |
| commandsv3-java 的版本是 2027.0.0-alpha-8，包含 `StateMachine`、`Scheduler`、`Trigger`、`Mechanism`、`button/*`、`sysid/SysIdRoutine` | jar 的类清单与 javap |
| GradleRIO 2027.0.0-alpha-8 在应用插件时检查 `conflictsWith`：两份 vendordep 并存时构建配置阶段就报 `Conflicting Vendor Dependency`（实施时实测）。r1 这一行原先写的是「构建时不检查」，结论有误，已更正；迁移因此一次性切换依赖，不能分批编译 | 实测报错信息 |
| 机器人从禁用转为使能时框架调用一次 `start()`，转回禁用时调用 `end()` | wpilibj `OpMode` 接口注释 |
| 机器人禁用时，调度器取消占用「禁用期间不可控制」机构的命令树的根；禁用期间不调度这类机构的默认命令 | `Scheduler.cancelCommandsThatCannotRunInDisabled`、`processDefaultCommands` |
| 机器人未使能时，占用这类机构的命令不能被调度 | `Scheduler.isSchedulable` |
| v3 调度器提供 `addEventListener`，事件类型有 Scheduled、Mounted、Yielded、Completed、CompletedWithError、Interrupted、Canceled、ForkFailure | jar 类清单与 javap |
| 事件是 record，`Interrupted` 带 `command()` 和 `interrupter()` | javap `SchedulerEvent` |
| 一次抢占会先后发出 Interrupted 和 Canceled 两个事件 | `Scheduler.evictConflictingRunningCommands` 与 `cancel` |
| 命令构建器提供 `whenCanceled`、`whenExited`、`until`，`whenCanceled` 只在命令被取消时执行 | javap `NeedsNameBuilderStage` |

实施中补充核对的框架事实（alpha-8，javap 与源码）：

| 事实 | 依据 | 对项目的影响 |
| --- | --- | --- |
| 绑定的作用域在创建时确定，取当时最窄的范围：正在执行的命令 → 当前 OpMode → 当时的机器人模式 → 全局。机器人模式未知时才是全局 | `BindingScope.createNarrowestScope`；`DriverStationBackend.getRobotMode` 在 `observeUserProgramStarting()` 之前返回 `UNKNOWN` | 默认命令和按钮绑定必须在 `Robot` 构造阶段创建。使能中创建的绑定只属于当时的模式，离开该模式时被移除 |
| alpha-8 的 `Scheduler` 没有 `removeDefaultCommand` 和 `requiring`，只有 `getRunningCommandsFor(Mechanism)` | javap `Scheduler` | 关闭容器时取消仍在占用机构的命令；测试用它查询占用者 |
| 默认命令在触发器轮询之后的同一周期调度 | `Scheduler.run` 的步骤顺序 | 抢占命令释放的当周期默认命令就恢复；v2 要晚一个周期 |
| `Trigger.onTrue` 是上升沿调度；`whileTrue` 是上升沿调度、下降沿取消；只有 `retryWhileTrue` 才在命令结束后持续重调度 | `Trigger.poll` 字节码 | 现有绑定的语义与 v2 的 `onTrue`、`whileTrue` 一致 |
| 仿真电池电压用 `RoboRioSim.setVInVoltage`；2027 没有 `RobotControllerSim` | javap `wpilibj-java` 仿真类清单 | 低供电场景用它触发电梯超时 |
| JSON 事件文本里键的顺序来自 `Map.of`，不同进程可能不同 | 源日志与回放日志的 `Scheduler/Events` 逐条比较 | 回放比较按解析后的 JSON 内容判定，不比较文本 |

## 厂商库与 Commands v2 的关系

| 库 | 版本 | 引用 v2 的类 | 本项目用到的部分 |
| --- | --- | --- | --- |
| ChoreoLib | 2027.0.0-alpha-3 | `choreo.auto.*` | `choreo.Choreo`、`choreo.trajectory.*` |
| PathPlannerLib | 2027.0.0-alpha-4.1 | `auto`、`commands`、`events` 包，以及 `path/EventMarker`、`path/PathPlannerPath`、`trajectory/PathPlannerTrajectory` | `config.*`、`util.DriveFeedforwards`、`util.swerve.*` |
| AdvantageKit | 27.0.0-alpha-7 | 无 | 日志与回放 |
| PhotonLib、Phoenix 6 | 当前版本 | 无 | 视觉与底盘设备 |

依据是对各库 jar 的字符串扫描。本项目引用的类都不在引用 v2 的类里，但这些类在运行时是否会被间接加载，要靠构建、仿真和回放来确认。

没有核对这两个库是否有支持 v3 的新版本。如果运行时出现 `NoClassDefFoundError`，先停止并上报。

## v2 用量清单

`src/main` 中引用 `org.wpilib.command2` 的 31 个文件：

- `Robot`、`RobotContainer`：调度器运行、事件日志、关闭时清理。
- `opmode/`：`RobotOpMode`、`AutoFactory`、三个自动 OpMode、九个 utility OpMode。多数只在 `start` 里调度一个命令。
- `commands/drive/`：`TeleopDrive`、`DriveToPose`、`DriveWithHeading`、`FollowTrajectory`、`CharacterizeDrive`、`WheelRadiusCalibration`、`DriveCommands`。它们大多直接继承 v2 的 `Command`。
- `commands/lights/WithLights`：继承 v2 的 `WrapperCommand`。
- `controls/ControlBindings`：默认命令、`Trigger` 绑定、`Commands.defer`。
- `subsystems/`：`Drive`、`Elevator`、`Lights`、`Vision` 继承 `SubsystemBase`，`ElevatorDefault`、`RequestElevatorGoal` 继承 `Command`。

`src/test` 中的 3 个文件是 `RobotContainerTest`、`LightsTest`、`VisionTest`。其中 `RobotContainerTest` 依赖 v2 调度器的行为最多，包括默认命令、抢占、断连取消和禁用取消。

## 迁移后要同步的文档

含 v2 现状说明的文档有十份，迁移完成后逐个更新：

- 根目录：`AGENTS.md`、`ARCHITECTURE.md`、`README.md`
- 文档导航与模板：`docs/AGENTS.md`、`docs/reference/module-template.md`、`docs/reference/templates/Mechanism.java.template`
- 指南：`docs/guidance/environment.md`、`docs/guidance/localization-walkthrough.md`
- 子系统规则：`subsystems/AGENTS.md`、`subsystems/drive/AGENTS.md`

`AGENT-HANDOFF.md` 是历史记录，不修改。

## 电梯 IO 的现状与依据

要求写在两处。[子系统 AGENTS 的仿真边界](../../src/main/java/frc/robot/subsystems/AGENTS.md)规定：机构物理由 Sim IO 计算，控制器行为交给官方 SimState，REAL 和 SIM 共用配置、请求和反馈读取。[CTRE 电机使用手册](../../docs/guidance/ctre-motor-best-practices.md) 1.3 节规定：电梯用 `MotionMagicVoltage` 或 `MotionMagicTorqueCurrentFOC` 做位置控制，带重力前馈。

| 对象 | 状态 | 依据 |
| --- | --- | --- |
| 文档里的要求 | 已在 main | main 的子系统 AGENTS 仿真边界节和 CTRE 手册，来自提交 9e77ed1 |
| 底盘的实现 | 已在 main | `DriveIOSim` 继承 `DriveIOPhoenix`，用官方 `SimSwerveDrivetrain`，来自提交 3a6aca5 |
| 电梯的实现 | 只在 1778 worktree，没有合入 main | 分支 `feature/1778-2025-superstructure` 的提交 72f68bc，`git merge-base --is-ancestor` 判断它不在 main 上 |
| main 上的电梯 | 没有按要求实现 | 没有真实 IO，`ElevatorIO` 的实车实现是空操作。`ElevatorIOSim` 持有 WPILib `ElevatorSim`，接收 Java 里按 `kG + kP` 算出的电压 |

1778 worktree 里电梯实现与要求一致的部分：

| 文件 | 做法 | 对应的规则 |
| --- | --- | --- |
| `ElevatorIOPhoenix` | 创建 leader 和 follower 两台 TalonFX。用 `MotionMagicVoltage` 做位置闭环，Slot0 配置 `kP` 和 `kG`。米和机构转数在 IO 边界换算 | 手册 1.3 节、2.3 节 |
| `ElevatorIOPhoenix` | 装配时完整 `apply` 配置并检查 `StatusCode`。依赖信号显式设频。请求实例复用，目标不变时不重复下发。请求显式开启 FOC | 手册 2.1 节、3.3 节、4.1 节、1.3 节 |
| `ElevatorIOSim` | 继承 `ElevatorIOPhoenix`。读取两台 `TalonFXSimState` 的输出电压，驱动机构物理模型，再把位置和速度回填给设备 | 子系统 AGENTS 仿真边界 |

迁移时不沿用 1778 的两处：

- `ElevatorConfig` 里 1778 赛季专用的位置常量。
- `ElevatorAssembly` 里的 `commissioned` 开关。实车模式直接创建真实设备，不用布尔开关做门槛。
