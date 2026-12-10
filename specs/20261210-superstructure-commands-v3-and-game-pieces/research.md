# 调研记录

记录本任务用到的一手依据，区分官方事实、本地代码事实和用户决定。Commands v3 的通用框架事实与强队参考，见 `main` 上的[调研记录](../20261209-commands-v3-architecture/research.md)，这里不重复。

## 官方文档

2026-12-10 查阅。

| 来源 | 事实 | 采用 |
| --- | --- | --- |
| [State Machines with Commands](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/state-machines.html) | 每个状态运行一个 `Command`；进入状态时调度该命令，离开时取消。状态机自身没有资源，资源由当前状态的命令声明 | 30 个 `SystemState` 各对应一个状态，状态的命令占用三个机构 |
| 同上 | 转移写法：`switchTo(target).when(condition)`、`whenComplete()`、`whenCompleteAnd(condition)`；`switchFromAny()` 定义从多个状态出发的全局转移 | 按键转移、完成转移、全局转移三类写法 |
| 同上 | `when` 条件按上升沿触发；同一周期内多条转移同时成立时，先声明的生效 | 同一状态的转移按原判定顺序声明 |
| 同上 | 示例用 `when(driverController.y())`、`when(driverController.b())` 把手柄按键直接写成转移条件，全局取消用 `switchFromAny().to(idleState)` | 输入模型：按键作为根图的转移条件 |
| [Structuring Your Project](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/structuring-your-project.html) | 单机构命令写成机构类里返回 `Command` 的方法；多机构命令写在相关的辅助类里，或用状态机协调；始终生效的触发器绑定放在机器人入口 | 状态命令放在 `superstructure/`，请求类按键的绑定放在 `ControlBindings` |

## 框架 API

本机 `commandsv3-java-2027.0.0-alpha-8.jar`，用 `javap` 查看。

| 类 | 可用的成员 | 用途 |
| --- | --- | --- |
| `Trigger` | `onTrue`、`onFalse`、`whileTrue`、`whileFalse`、`risingEdge`、`fallingEdge`、`and`、`or`、`negate`、`debounce` | 请求类按键的绑定，转移条件的组合 |
| `StateMachine.State` | `switchTo(State)`、`switchTo(Supplier<State>)`、`exitStateMachine()`、`onEnter`、`onExit` | 状态与转移 |
| `StateMachine.State` 的转移构造 | `when`、`whenComplete`、`whenCompleteAnd` | 三类转移 |

`main` 的调研记录已核对过的两条行为，本方案依赖它们：

- `when` 的上升沿记忆只在状态活跃时更新，离开状态后不复位。按键转移的条件因此必须在进入状态时为假。
- `Trigger.onTrue` 按上升沿调度，`whileTrue` 在上升沿调度、下降沿取消。

## 本地代码事实

| 事实 | 依据 |
| --- | --- |
| 分叉点是 `3a6aca5`，`main` 多 8 个提交，分支多 2 个提交 | `git log --oneline HEAD..main`、`git rev-list --count main..HEAD` |
| 与本任务相关的 `main` 提交 | `510b012` 组合根与联盟入口，`58762ae` 道具可视化，`3e53fac` Commands v3 迁移与电梯重写，`ad37a76` 轮组模型 |
| 两套命令库同时存在于本机：`commandsv2-java` 65 个类，`commandsv3-java` 120 个类 | 两个 jar 的类清单 |
| 两份 vendordep 不能并存 | `main` 调研记录中的实测：并存时构建配置阶段报 `Conflicting Vendor Dependency` |
| 分支有 30 个 `SystemState`，`Superstructure.update()` 每周期执行 13 步 | `subsystems/superstructure/SuperstructureState.java`、`Superstructure.java` |
| 分支的输入快照有 17 个布尔值，流程直接读取 | `SuperstructureInputs.java` |
| 分支的宿主是 `TeleopSuperstructureCommand`，它在 `execute` 中调用 `update()` | `commands/superstructure/TeleopSuperstructureCommand.java` |
| 分支有 30 个文件引用 `org.wpilib.command2` | `grep -rl 'org.wpilib.command2' src/main/java` |
| 电梯在 `main` 上已被重写成 `Mechanism`；`main` 的调研记录明确不沿用分支的赛季高度常量和 `commissioned` 开关 | `main` 调研记录“电梯 IO 的现状与依据” |
| 分支的 `ElevatorConfig` 有 20 个高度常量，流程依赖它们 | `subsystems/elevator/ElevatorConfig.java` |
| `main` 的 `GamePieceVisualizer` 未注册任何来源 | `RobotContainer.java` 中的 `List.of()` |
| `GamePieceVisualizer.Source` 由 `key`、`robotRelativeAnchor`、`localPieces` 组成，按 `fieldRobot × robotAnchor × localPiece` 变换 | `visualization/GamePieceVisualizer.java` |
| `RobotVisualizer` 的 9 项组件及其装配尺寸，两个分支的取值一致 | 两边的 `RobotVisualizer.java` 与 `coordinates-config.md` |

## 试合并

用 `git merge-tree --write-tree HEAD main` 计算，没有改动工作区。19 个冲突文件：

| 分组 | 文件 |
| --- | --- |
| 电梯 | `Elevator.java`、`ElevatorAssembly.java`、`ElevatorConfig.java`、`ElevatorIO.java`、`ElevatorIOPhoenix.java`、`ElevatorIOSim.java` |
| 装配与输入 | `RobotContainer.java`、`DriverControls.java`、`DriverIOGamepad.java` |
| 可视化 | `RobotVisualizer.java` |
| 测试 | `RobotContainerTest.java`、`RobotVisualizerTest.java`、`FakeElevatorIO.java`、`ElevatorStateMachineTest.java`（`main` 已删除） |
| 文档 | `README.md`、`ARCHITECTURE.md`、`dashboards/advantagescope/README.md`、`docs/reference/coordinates-config.md`、`docs/reference/logging.md` |

`Robot.java`、`DriverIO.java`、轮组模型和 `config.json` 可以自动合并。电梯的冲突最多：两边各自重写过这个机构，`ElevatorIOPhoenix.java` 是两边分别新增的文件。

## 手柄键位

| 按键 | 当前 worktree | `main` |
| --- | --- | --- |
| A | 臂源站取料 | 锁轮 |
| X | 切换模式 | 对位 |
| Y | 源站取料 | 保向 |
| RB | 得分 | 慢速 |
| LB | 慢速 | 车体坐标切换 |
| L3 | 锁轮 | 未使用 |

当前 worktree 没有保向、对位和车体坐标切换的绑定，依据是 `RobotContainer.configureBindings()`。用户决定沿用 worktree 的键位，这三个辅助在本 worktree 不绑定按键，命令保留。

## 道具释放后的去向

`main` 上[道具可视化的 spec](../20261207-game-piece-visualizer/spec.md)把“释放后消失”定为 v1 的行为，并把场地固定位置的道具来源列在不做的事项里。用户决定释放后直接消失，与 v1 一致，`GamePieceVisualizer` 不需要修改。

该 spec 预留的接入方式是“装配层从已记录的机构输入算挂点，SimIO 的简化逻辑给出局部道具”。本任务用流程已经确认的物料归属判断有无道具，比读取原始传感器更贴近操作者看到的流程状态，并且在 REPLAY 中同样可算。
