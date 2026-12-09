# 验收报告

本 spec 分两步。r1 落实已批准的 Commands v3 架构规范与工程导航。r2 把代码迁移到 Commands v3，并按仿真边界重写电梯。r2 已实施完成，等待用户验收。

分支：`docs/commands-v3-architecture`（任务 worktree）。基线：`main`，`638fa89bbb3d9f63bce316e17e14ea89cdb99ecc`。spec revision：r2。

## 1. 交付内容

| 范围 | 文件 | 改动 |
| --- | --- | --- |
| 依赖 | `vendordeps/` | 加入 `CommandsV3.json`，删除 `CommandsV2.json` |
| 机构 | `Drive`、`Elevator` | 实现并声明占用机构的 `Mechanism`；`Drive` 增加 `lockWheels()` |
| 机构 | `Vision`、`Lights` | 改为普通类，输入读取和周期入口不变 |
| 电梯 IO | `ElevatorIO`、`ElevatorIOPhoenix`（新增）、`ElevatorIOSim`、`ElevatorAssembly`、`ElevatorConfig` | 真实 IO 用 `MotionMagicVoltage` 做位置闭环，带重力前馈和 FOC；Sim IO 继承真实 IO，只模拟机构物理；实车模式直接创建真实设备 |
| 电梯 | `Elevator` | 删除内部状态机和 Java 里的电压计算，提供 `moveTo`、`stop`；删除 `ElevatorDefault`、`RequestElevatorGoal` |
| 上层流程 | `superstructure/Superstructure`（新增） | 请求队列和唯一的根图 `buildRootGraph()` |
| 底盘命令 | `commands/drive/` 的七个文件 | 改为 v3 写法，行为不变 |
| 灯效 | `WithLights` | 改为静态工厂 `decorate`，租期与占用规则不变 |
| 绑定 | `ControlBindings` | 改用 v3 `Trigger`；电梯按键只提交请求 |
| 入口 | `Robot`、`RobotContainer`、`RobotOpMode` 及子类 | v3 调度器与事件日志；OpMode `start` 构图调度、`end` 取消根图 |
| 测试 | `RobotContainerTest`、`LightsTest`、`VisionTest`、`DriveAssistTest`、`FollowTrajectoryTest`、`FakeElevatorIO` | 改用 v3 调度器；新增 `SuperstructureTest`；删除 `ElevatorStateMachineTest` |
| 文档 | 根 `AGENTS.md`、`ARCHITECTURE.md`、`README.md`、`docs/` 下的导航、模板和指南、三个模块的 `AGENTS.md`、正式架构规范 | 现状说明从 v2 改为 v3 |

## 2. 需求对应

| 需求 | 落点 | 结果 |
| --- | --- | --- |
| FR-001、FR-002 | `Drive`、`Elevator` 实现 `Mechanism`；`Elevator.moveTo`、`stop`、`Drive.lockWheels` 返回 `Command` | 通过 |
| FR-003、FR-005 | `Superstructure.buildRootGraph()` 是生产代码里唯一的 `StateMachine`；自动和遥控的 OpMode 共用 | 通过 |
| FR-004、FR-007 | `RobotOpMode.start` 构图并在 `Scheduler.getDefault()` 调度，`end` 取消本根；图自身不占用机构 | 通过 |
| FR-006、FR-008 | 周期顺序与 IO 边界不变；规范不含赛题内容 | 通过 |
| FR-009 | 依赖只有 v3，`src` 没有 v2 引用 | 通过 |
| FR-010、FR-018 | 电梯按目标结构重写 | 通过；真实 IO 只在仿真里验证 |
| FR-011、FR-012 | 电梯遥控、超时、禁用与重新使能 | 通过，见第 3 节 |
| FR-013 | 底盘行为 | 通过，自动路线带说明 |
| FR-014、FR-015 | 调度日志与回放 | 通过 |
| FR-016 | 新增机构改动的范围 | 机构包、`RobotContainer` 装配与输入读取、`Superstructure` 根图、`ControlBindings` 绑定四处 |
| FR-017 | 文档同步 | 通过 |

## 3. 验证记录

验证环境：macOS，Java 25，WPILib 2027.0.0-alpha-8。全部是普通测试、桌面仿真和回放，没有实车验证。

| 验证项 | 操作 | 结果 |
| --- | --- | --- |
| 构建与框架规则 | `./gradlew spotlessApply build` | 成功；99 个 JUnit 测试通过；框架编译插件没有报错 |
| 根图行为 | `SuperstructureTest` | 请求到位、移动中改目标、超时、取消、禁用五个用例通过 |
| 电梯遥控 | 仿真中按十字键上、下 | 0.9 s 后到达对应设定点并保持，保持时两台电机各约 12 A |
| 移动中改目标 | 上行途中按另一个方向 | 同一周期回到 Dispatch，下一周期进入新的动作，最终停在新的目标 |
| 超时 | 供电 1 V，使电梯带不动负载 | 4.0 s 后进入 Stopped；恢复供电并再次请求后到位 |
| 禁用与重新使能 | 移动中禁用，再使能 | 禁用后电压变为 0 并连续记录；重新使能时根图重建，目标等于当前位置 |
| 默认驾驶 | 仿真中前推摇杆 1 s | 请求速度 4.0 m/s，仿真真值前进约 4.2 m |
| 调度日志 | 遥控日志的 `Scheduler/*` | 五个键都在；一次取消对每个命令只记一条 INTERRUPT |
| 回放 | 遥控日志和自动重跑日志各回放一次 | 控制输出与源日志逐条一致；`Scheduler/Events` 的文本只在 JSON 键顺序上不同 |
| 自动路线对照 | 基线和迁移后用同一夹具、同一起点、同一随机种子各跑 3 次 straight | 两边都是 3 次 SUCCESS，终点误差不超过 0.007 m |
| 自动取消重跑 | 自动开始后禁用，再使能同一路线 | 第一次 CANCELLED，第二次 SUCCESS |

逐项数据和测试断言的调整原因见 [测试计划](test-plan.md)。

## 4. 未验证

- 实车部署、真实电梯 IO、设备 ID 13 和 14、增益和电流限制的取值。这些都是沿用 1778 的演示值。
- 仿真中断开手柄后按十字键；自动模式下同时运行自动路线和电梯请求。
- Windows 和 Linux 上的构建与仿真。
- 框架的 DS 注册界面。

## 5. 需要你知道的几点

实施过程中做出的取舍，与批准的文本不完全相同：

- **依赖一次性切换**。GradleRIO 在应用插件时就拒绝两份 vendordep 并存，所以没有分批编译。调研里原先「构建时不检查」的结论有误，已更正。
- **底盘算法直接构造**。复杂的底盘算法保留在 `commands/drive/`，由绑定、OpMode 和自动工厂直接构造，没有在 `Drive` 上加只做转发的工厂。规范里「仍通过 `Name` 的工厂暴露」这一句已按实际做法改写。如果你希望统一经 `Drive` 的工厂暴露，需要另外调整调用点和测试。
- **绑定的创建时机**。v3 绑定的作用域取创建时的机器人模式。默认命令和按钮绑定都在 `Robot` 构造阶段创建，此时模式未知，绑定是全局作用域。使能后再创建的绑定只属于当时的模式，离开该模式时会被移除。这条规则已写进根 `AGENTS.md` 和架构文档。
- **`Elevator/Volts` 的取值**。电梯不再有 Java 侧的电压命令，这个键改为记录设备的输出电压。
- **`Elevator/AtGoal` 在空闲时的取值**。重新使能后目标等于当前位置，所以电梯空闲且已连接时这个值为真；迁移前空闲状态为假。
- **自动 Hold 的命令名**。调度日志里它从 `AutonomousHold` 变为 `LockWheels`，两者是同一个锁轮命令。
- **`Robot.disabledInit()` 不再取消全部命令**。占用机构的命令由调度器在禁用时取消，根图由 OpMode `end` 取消。

自动路线的一点观察：arc 在迁移后和基线上，固定随机种子时都是 TIMEOUT，终点位置误差 0.024–0.034 m，差一点满足 0.03 m 的到位判据。straight 不固定随机种子时，迁移后 3 次里有 2 次在终点小幅往复后 TIMEOUT。沿轨迹行驶时两边没有差别，差别只在终点的稳定判定。建议单独检查终点稳定判定的余量，这不属于本次迁移的范围。

操作上的一次失误：有一批仿真运行没有先切到任务 worktree，在 `main` 的工作目录里跑了 3 次仿真和 1 次回放。`main` 没有任何受跟踪文件被改动（`git status` 为空），但留下了被忽略的缓存：`logs/` 下 3 个空目录、`build/tmp/compileMigrationHarness` 空目录（各含一个 `.DS_Store`，我没能删除），以及 `ctre_sim/`、`bin/` 下被重新生成的文件。

## 6. 交付状态

所有改动在任务 worktree，没有提交、合并或推送。临时夹具、日志和基线导出目录都在 `/tmp/frc-v3-sim/`、`/tmp/frc-v3-baseline/`，不在仓库里。
