# 实施任务

按 plan 第 8 节的顺序实施，每个提交对应一步。

- [x] FR-001：新建 `lib/motion/` 并搬入 `MotionTimer`；`Elevator` 改为 `applyGoal` 和四项标准查询，删除 `moveTo`、`stop`、`atGoal`、`goalMeters`；`ElevatorConfig` 的上下位设定点移到 `SuperstructureConstants`。根图和调用方改为调用新的查询。补 `ElevatorQueriesTest`。
- [x] FR-002：`superstructure/` 拆成宿主类、状态表、流程、上下文、数值五个文件，新增 `AGENTS.md`；宿主类按 plan 5.2 到 5.5 节实现。改 `RobotContainer`、`ControlBindings`、`RobotContainerTest`。
- [x] FR-003：`SuperstructureTest` 按新的接口改写，保留原有五项行为的断言。
- [x] FR-004、FR-005：新建 `lib/hardware/io/` 并新增 `LimitReset`；`ElevatorIO` 继承它并增加 `initialized`、`resetTimedOut`；`ElevatorIOPhoenix` 实现 `reset`；`ElevatorConfig` 加五个复位参数；`Elevator` 加 `resetPosition`、`isInitialized`、`isResetTimedOut`，复位完成前不下发位置目标。`FakeElevatorIO` 同步实现。
- [x] FR-004、FR-005：宿主类接入复位：测量时调用 `resetPosition`，复位超时按故障处理，请求在复位完成后才接受，目标在复位完成后才锁定。
- [x] FR-006：`ElevatorIOSim` 改为从行程中部开始，回填转子位置时加零位偏置。
- [x] FR-007：新增 `lib/hardware/io/AbsoluteEncoderReset` 和 `lib/hardware/simulation/HardStopSim`，补 `HardStopSimTest`。
- [x] FR-001、FR-007：更新 `Mechanism.java.template` 和 `module-template.md`，新增复位一节，两种复位各给完整代码。
- [x] FR-002、FR-008：新增 `StateTable.java.template`、`Flow.java.template`、`superstructure-template.md`；同步 `subsystems/AGENTS.md`、根 `AGENTS.md`（包结构里加 `lib/` 及其下的 `hardware/`、`motion/`）、`docs/AGENTS.md`、`ARCHITECTURE.md`、`README.md`、`commands-v3-architecture.md`、`logging.md`、`verification-scenarios.md`。
- [x] 完成 test-plan 的验证，逐项记录实际结果。
- [x] 核对最终 diff 与 spec，写 report，交用户 review。

r7（用户 2026-12-13 的两条 review 意见）：

- [x] FR-009：删除 `lib/motion/MotionTimer`；`Elevator` 改用 WPILib 的 `Debouncer` 和 `Timer`，构造函数和 `ElevatorAssembly.create` 去掉时钟参数；同步 `RobotContainer` 和三处测试，`ElevatorQueriesTest` 改用 `SimHooks` 推进时间。
- [x] FR-010：重写三份模板和 `superstructure-template.md`，只写跨机构、跨机器人都成立的结构；`subsystems/AGENTS.md`、`superstructure/AGENTS.md`、`module-template.md` 里由本任务加入的段落改成通用表述；清掉各处对 `MotionTimer` 的引用。
- [x] 完成 test-plan 第 7 节和整套测试，结果记入 report。

r8（用户 2026-12-14 确认「可以，开始实现」）：

- [x] FR-011、FR-012：新增 `PositionReset` 接口（内含 `Device`）；`LimitReset`、`AbsoluteEncoderReset` 从接口改成不依赖厂商的类，从 `lib/hardware/io/` 移到 `lib/hardware/reset/`；`ElevatorIOPhoenix` 实现 `PositionReset.Device`，复位逻辑移进 `LimitReset`，只保留五处接入；`ElevatorConfig` 的五个复位参数改由 `LimitReset.Config` 承载。
- [x] FR-007、FR-008：模板的复位一节改为五处接入；同步两份 AGENTS、`module-template.md`、`superstructure-template.md`、根 `AGENTS.md`、`README`、`ARCHITECTURE`、`commands-v3-architecture.md` 里的包名和接口名。
- [x] 完成 test-plan 第 8 节和整套测试，结果记入 report。
- [x] 常量归属的规则（机构参数、姿态与互锁、场地与赛题三层）写进 `superstructure-template.md` 和 `superstructure/AGENTS.md`，用户 2026-12-14 确认。
- [x] `superstructure/AGENTS.md` 去掉“当前机器人对应的文件”一表，规则里不再出现当前设想的具体机构（用户 2026-12-14 意见）。

r9（用户 2026-12-14 确认「好的，按这个方案实施 r9」）：

- [x] FR-002：重写 `Superstructure`，直接使用 WPILib 的状态机；删除 `SystemState`、`states`、`kinds`、`stage()`、`stageState()`、`idleState()`、`ready()`，删除 `SuperstructureState`；`ElevatorContext` 改为暴露正在执行的请求。
- [x] 按用户 2026-12-14 确认的方案拆分文件：不随流程变化的部分留在 `Superstructure`（装配、状态命令的模板、故障检查、停止状态），电梯流程移到 `ElevatorGraph`，只做代码迁移，不引入新概念；等待状态的完成条件不再需要引用电梯，“复位完成、目标锁定之前状态不会结束”改进命令模板。
- [x] `SuperstructureTest` 的 5 处状态比较改为比较状态名称，断言的意图不变。
- [x] FR-008：`StateTable.java.template` 改为 `RootGraph.java.template`（根图的装配），`Flow.java.template` 改为一条流程的写法；重写 `superstructure/AGENTS.md` 和 `superstructure-template.md`；同步根 `AGENTS.md`、`README`、`ARCHITECTURE`、`commands-v3-architecture.md`、`docs/AGENTS.md`、`module-template.md`。
- [x] 完成 test-plan 第 9 节和整套测试，结果记入 report。

r10（用户 2026-12-14 确认「好的，按这个方案实施」）：

- [x] FR-013：`Elevator` 用 `Mechanism.run(...)` 提供 `moveTo(米)`、`hold()`、`stop()` 三个基础命令，复位、目标、到位、超时和故障的判断写进命令；`applyGoal`、`atTarget`、`startMotion`、`tickMotion`、`motionTimedOut`、`resetPosition` 改为私有，删除 `isResetTimedOut`、`connected`；新增 `inFault()`。
- [x] FR-002：`Superstructure` 删除状态命令的模板、目标锁定和故障检查，只保留装配、请求入口、停止状态和状态日志；`ElevatorGraph` 的状态直接用电梯的基础命令，等待请求和停止状态用 WPILib 自带的 `until(...)` 加条件；故障转移改为 `when(elevator::inFault)`。
- [x] 请求的提交改在状态的 `onExit` 里：`until(...)` 的条件会被框架重复读取，带副作用的 `commit()` 不能放进条件。
- [x] `SuperstructureTest` 按新的状态行为更新断言（复位期间的状态是动作状态）；`ElevatorQueriesTest` 改为通过 `moveTo` 命令验证；`ElevatorResetTest.positionControlWorksAfterReset` 改为通过命令走完整链路。
- [x] FR-008：同步三份模板、`superstructure/AGENTS.md`、`subsystems/AGENTS.md`、`superstructure-template.md`、`module-template.md`、根 `AGENTS.md`、`ARCHITECTURE.md`、`commands-v3-architecture.md`、`logging.md`、`docs/AGENTS.md`。
- [x] 完成 test-plan 第 10 节和整套测试，结果记入 report。

r11（用户 2026-12-14 提出「复位期间建议屏蔽按键输入」）：

- [x] FR-014：`Superstructure` 的请求入口在电梯复位完成前丢弃请求，故障锁定期间照常接受；复位期间状态保持 `IDLE`。
- [x] `SuperstructureTest` 新增“复位期间按键被丢弃”；三个在电梯读入输入之前就按键的用例改为先读一次输入。
- [x] FR-008：根图模板、`superstructure-template.md`、`superstructure/AGENTS.md`、`ARCHITECTURE.md` 补上这条规则。
- [x] 完成 test-plan 第 11 节和整套测试，结果记入 report。
