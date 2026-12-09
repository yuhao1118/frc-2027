# 测试计划

测试分两部分：r1 的文档审读、链接核查与示例编译已经完成；r2 的迁移验证待代码迁移后执行，结果不预先填写。

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 |
| --- | --- | --- | --- |
| FR-001 | 机构层无 `SubsystemBase` 继承 | 迁移后 `rg -n "SubsystemBase" src/main/java/frc/robot/subsystems/` | 迁移后无命中；本轮 main 仍有命中属 v2 现状 |
| FR-002 | 基础动作返回 `Command` | 审读 plan 示例 `Slide.extend()` 签名 | 返回 `org.wpilib.command3.Command`，`run(...).whenExited(...).named(...)` |
| FR-003 | 生产上层流程仅一份根图定义 | 审读 `superstructure/` 图定义；请求入口仅入队/标记，不构造新图 | 生产上层流程仅一份根图定义；请求进入不新建图；不自建 Stage（测试与官方示例的 `StateMachine` 构造不计） |
| FR-004 | OpMode 不调 `cancelAll` | 迁移后 `rg -n "cancelAll" src/main/java/frc/robot/opmode/` | 无命中；`end` 调 `cancel(rootGraph)`（本项目选择） |
| FR-005 | auto/teleop 共用 `buildRootGraph()` | 审读 `opmode/auto/` 与 `opmode/teleop/` | 两处均调 `superstructure.buildRootGraph()`，无 per-opmode 图定义 |
| FR-007 | 状态 Command 声明 Mechanism | 审读图定义 | 动作状态由 `slide.extend()` 等声明 Slide 资源；图自身 `requirements()` 空 |
| FR-008 | 规范不含赛题字段 | 审读 spec/plan | 无 reef/algae/coral 等赛题状态名或物料字段 |

### 示例 API 验证

对 alpha-8 jar 验证 plan 示例用到的 API 真实存在，不写伪接口：

```sh
javap -cp /tmp/frc-command-v3-alpha8.jar -public org.wpilib.command3.Command
javap -cp /tmp/frc-command-v3-alpha8.jar -public org.wpilib.command3.Coroutine
javap -cp /tmp/frc-command-v3-alpha8.jar -public org.wpilib.command3.Mechanism
javap -cp /tmp/frc-command-v3-alpha8.jar -public org.wpilib.command3.Scheduler
```

预期 API 已由协调者通过 javap 和源码核对：

- 命令工厂：`noRequirements`、`Mechanism.run/runRepeatedly`，以及 builder 的 `whenExited/withPriority/named`。
- 图与调度：`StateMachine.addState/switchTo/whenComplete`、`Scheduler.getDefault().schedule/cancel`。
- 生命周期：`OpMode.start/end` 与 `@Teleop`。

实际结果：从 plan.md 的 Java 代码块还原四文件，用 Java 25（Temurin 25.0.2）独立编译，退出码 0，生成 5 个 class 文件。类路径是 `/tmp/frc-command-v3-alpha8.jar` 加 Gradle 缓存里全部 `2027.0.0-alpha-8` 的 WPILib 构件：

```sh
javac --release 25 -proc:none -cp "$CP" -d out $(find src -name '*.java'); echo $?
```

编译使用 `-proc:none`，验证的是 Java 与 API 类型。框架编译插件（包括它对 `setInitialState` 的检查）、DS 注册和机器人运行都不在验证范围内。javac 成功时不输出内容，所以成功那次没有日志可留；`.trae/commands-v3-javac.log` 保留了首次失败记录（`queue.isEmpty` 缺调用括号，修正后复测通过）。

正式规范的骨架复核：从 `docs/reference/commands-v3-architecture.md` 提取三段 Java 代码，配上仅用于编译的 `Robot`、`RobotContainer` 桩，按同一命令编译，退出码 0，生成 6 个 class 文件。

### 文档审读

- [x] spec 覆盖目录、Command 归属、唯一上层图、OpMode 生命周期、输入/IO/日志边界，验收可判定。
- [x] plan 以 main 为基线；四文件编译通过；步骤表覆盖重复请求与退出后重新进入。
- [x] research 分开官方事实与项目选择；旧 stable 引用已更换为读取过的 latest 文档；三队及1778源码路径、commit已核对。
- [x] 六份文档内部链接无缺失。

### 正式规范验收

- [x] 正式 reference 与已批准 spec/plan 一致，清楚区分 v3 目标与当前 v2：第 1、2 节对应 spec 的 3.1 与 3.3，开头和第 5 节写明 main 仍是 v2。
- [x] 根 AGENTS 与 docs/AGENTS 的入口可达，各增加一行；现有 v2 技术栈、硬约束与模块模板未改。
- [x] 通用循环覆盖等待、请求（含动作进行中提交）、完成、重复请求、取消、禁用、抢占与重新进入；文内 7 个相对链接都指向存在的文件，4 个官方教程链接返回 200。
- [x] 作者自检与独立读者复核完成，shape_scan 候选逐项判读，记录在 review。
- [x] 最终变更仅为规范、导航与本任务 spec；main 干净且基线不变。

### 迁移验证（r2）

范围是 macOS 上的构建、JUnit 测试、桌面仿真和回放。实车不在范围内，迁移命令用 `rg`。

| 需求 | 场景或边界 | 命令或操作 | 预期结果 |
| --- | --- | --- | --- |
| FR-009 | 依赖与残留 | `ls vendordeps`；`rg -n "org.wpilib.command2" src` | 只有 `CommandsV3.json`；搜索无命中 |
| FR-009、FR-004 | 构建与框架规则 | `./gradlew build` | 构建和测试通过，框架编译插件没有报错 |
| FR-010 | 电梯结构 | `rg -n "SubsystemBase\|enum State\|ElevatorDefault" src/main/java/frc/robot/subsystems/elevator` | 无命中；`Elevator` 里没有电压计算 |
| FR-018 | 真实 IO 与仿真继承 | `rg -n "class ElevatorIOSim" src/main/java`；审读 `ElevatorIOPhoenix` 和 `ElevatorAssembly` | `ElevatorIOSim extends ElevatorIOPhoenix`；位置闭环用 `MotionMagicVoltage`；实车模式直接创建真实设备 |
| FR-018 | 仿真里的闭环 | 仿真中请求电梯到设定点 | 电梯在 CTRE 仿真下到达设定点并保持，`Elevator/Position` 停在 `Elevator/Goal` 附近 |
| FR-010、FR-011 | 根图行为 | 新增的根图测试。测试开始前先把机器人状态模拟为使能 | 提交请求后进入对应动作状态，移动期间有电压输出；到位后回到 dispatch |
| FR-011 | 移动中改目标 | 根图测试中在移动期间提交另一个请求 | 立即回到 dispatch，再进入新的动作状态 |
| FR-011 | 超时 | 根图测试中让电梯始终不到位 | 进入 Stopped 状态，输出零电压；之后提交请求能回到移动状态。重复「超时、按键、再超时」不会卡住 |
| FR-011 | 取消 | 根图测试中在移动期间取消根图 | 动作退出，输出归零 |
| FR-003 | 只有一份根图 | `rg -n "new StateMachine" src/main/java` | 只在 `Superstructure.buildRootGraph()` 里出现 |
| FR-004 | OpMode 生命周期 | `rg -n "cancelAll" src/main/java/frc/robot` | 无命中；`RobotOpMode` 持有根图并在 `end` 取消 |
| FR-011 | 电梯遥控 | 仿真中选择遥控，按十字键上、下；移动中再按另一个方向 | 电梯到达对应设定点并保持；移动中按键后立即改目标。`Superstructure/State` 与动作一致 |
| FR-011 | 手柄断开 | 仿真中断开手柄后按十字键 | 请求不被接受，与迁移前一致 |
| FR-012 | 禁用 | 仿真中电梯移动时禁用机器人 | 输出立即变为零电压，`Elevator/Volts` 在禁用期间连续记录 |
| FR-012 | 重新使能 | 禁用后重新使能 | 根图重新建立并处于 dispatch；电梯目标回到当前位置 |
| FR-013 | 底盘行为 | 迁移后的 `RobotContainerTest` | 默认驾驶、锁轮、朝向辅助、对位、方向重置、断连和禁用的断言全部通过 |
| FR-013 | 自动路线 | 仿真中运行 straight、arc 两条自动路线 | 与迁移前的轨迹跟随表现一致 |
| FR-003、FR-013 | 底盘与根图共存 | 仿真中同时运行自动路线和电梯请求 | 两者在同一个调度器里运行，互不抢占 |
| FR-011、FR-013 | 厂商库加载 | 仿真运行自动路线和遥控 | 没有与 Commands v2 相关的 `NoClassDefFoundError` |
| FR-014 | 调度日志 | 查看仿真日志中的 `Scheduler/Command`、`Event`、`Requirements`、`Interruptor`、`Events` | 键都存在；一次中断只有一条事件，值为 INITIALIZE、FINISH 或 INTERRUPT |
| FR-015 | 回放 | 用迁移后的仿真日志以 REPLAY 模式运行 | 控制输出与源日志一致 |
| FR-017 | 文档同步 | 审读调研列出的十份文档 | 没有残留的 v2 现状说明 |

未验证项：实车部署、真实电梯 IO、框架的 DS 注册界面。电梯目前只有仿真演示，这些项目不在范围内。

### 迁移验证结果（r2，2026-12-09）

环境：macOS，Java 25，WPILib 2027.0.0-alpha-8。仿真用项目外的临时夹具启动真实 `Robot` 循环，经官方 `DriverStationSim`、`GamepadSim` 注入 DS 和手柄输入；夹具和日志在 `/tmp/frc-v3-sim/`，没有写进仓库。

| 需求 | 结果 | 依据 |
| --- | --- | --- |
| FR-009 | 通过 | `vendordeps` 只有 `CommandsV3.json`；`src` 中没有 `org.wpilib.command2`、`SubsystemBase` |
| FR-009、FR-004 | 通过 | `./gradlew spotlessApply build` 成功；99 个 JUnit 测试全部通过；框架编译插件没有报错 |
| FR-010、FR-018 | 通过（代码审读） | 电梯包里没有 `SubsystemBase`、状态枚举、默认命令和电压计算；`ElevatorIOSim extends ElevatorIOPhoenix`；位置闭环用 `MotionMagicVoltage`；实车模式直接创建 `ElevatorIOPhoenix` |
| FR-018、FR-011 | 通过 | 仿真中按十字键上后 `Superstructure/State` 由 Dispatch 变为 MoveToUpper，0.9 s 后回到 Dispatch，位置停在 1.101 m（目标 1.100 m）；保持期间 leader 与 follower 各约 12 A，电压 0.30 V。按十字键下后停在 0.201 m |
| FR-011 移动中改目标 | 通过 | 上行到 0.62 m 时按十字键下，同一周期回到 Dispatch，下一周期进入 MoveToLower，最终停在 0.201 m |
| FR-011 超时 | 通过 | 供电设为 1 V 时电梯带不动负载，4.0 s 后进入 Stopped；恢复供电并再次请求后回到 MoveToUpper 并到位 |
| FR-012 禁用 | 通过 | 移动中禁用：三个运行中的命令各记一条 INTERRUPT；`Elevator/Volts` 在禁用后一个周期内变为 0 并保持连续 |
| FR-012 重新使能 | 通过 | 重新使能时根图重建并处于 Dispatch，`Elevator/Goal` 等于当时位置 0.094 m |
| FR-013 底盘绑定 | 通过 | `RobotContainerTest` 的九个用例全部通过 |
| FR-013 自动路线 | 通过，带说明 | 起点和随机种子与基线相同时（`frc.sim.pose=2,2,0`、`frc.sim.seed=6766`）：straight 迁移后 3 次全部 SUCCESS，基线 3 次全部 SUCCESS；禁用取消后重新使能重跑 SUCCESS。arc 在迁移后 3 次都是 TIMEOUT（1 次未固定种子、2 次固定种子）；基线固定种子的 2 次也是 TIMEOUT，未固定种子的 1 次是 SUCCESS。arc 的终点位置误差 0.024–0.034 m，到位判据本身处于临界，是基线已有的问题，不是迁移引入的 |
| FR-014 | 通过 | 五个 `Scheduler/*` 键存在；一次抢占或取消对每个命令只记一条 INTERRUPT |
| FR-015 | 通过 | 遥控日志和自动重跑日志各回放一次：`Scheduler/Command`、`Superstructure/State`、`Elevator/Goal`、`Elevator/AtGoal`、`Drive/RequestedVelocity`、`Drive/ModuleTargets`、`Drive/Request`、`Auto/Result`、`Auto/Phase` 与源日志逐条一致；`Scheduler/Events` 内容一致，文本只在 JSON 键顺序上不同 |
| FR-017 | 通过 | 调研列出的十份文档都已更新，另外更新了 `lights/AGENTS.md`、`development.md`、`ctre-integration.md`、`spec-full-template.md` 和正式规范 |

根图测试 `SuperstructureTest` 五个用例覆盖请求到位、移动中改目标、超时、取消和禁用，全部通过。

与迁移前不同的测试断言，逐条原因如下：

- `RobotContainerTest` 在 DS 模式未知时构造容器，再使能。v3 绑定的作用域取创建时的机器人模式；使能中创建的默认命令绑定会在离开该模式时被移除。
- `lockPreemptsDefaultAndReleaseRestoresDriving` 和 `alignUnknownAllianceHoldsAndStopsReleaseRestoresDriving` 去掉了「释放后先停车一个周期」的断言。v3 在触发器轮询后的同一周期调度默认命令，释放锁轮或对位的当周期就恢复驾驶。
- 查询占用者的方式从 `scheduler.requiring(drive)` 改为 `getRunningCommandsFor(drive)`；对位时占用者包含并行组和它的子命令。
- `DriveAssistTest`、`FollowTrajectoryTest` 从直接调用 `initialize`、`execute`、`isFinished`、`end` 改为经调度器运行，并让 DS 处于使能状态，因为 v3 不允许在禁用时调度占用机构的命令。新增一个用例，确认被取消时 `DriveToPose` 的结果是 CANCELLED。
- `LightsTest` 的装饰器用例改为经调度器调度后取消；断言改为「装饰后的资源要求等于被包装命令的资源要求」。
- `ElevatorStateMachineTest` 删除，由 `SuperstructureTest` 取代，因为电梯内部不再有状态机。

没有执行的场景：仿真中断开手柄后按十字键、仿真中同时运行自动路线和电梯请求（根图测试和仿真日志已覆盖禁用取消时的同调度器运行，但没有在自动模式下注入电梯请求）。
