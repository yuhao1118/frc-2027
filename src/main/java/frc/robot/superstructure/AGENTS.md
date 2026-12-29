# 上层流程规则

本文件是 `superstructure/` 的模块规则：上层流程由哪些文件组成、状态和转移怎么写、每周期怎么运行。机构的规则见[子系统 AGENTS](../subsystems/AGENTS.md)，写法见代码模板（[机构](../../../../../../docs/reference/templates/Mechanism.java.template) · [根图](../../../../../../docs/reference/templates/RootGraph.java.template)）。

## 组件表

| 角色 | 文件 | 数量 | 职责 |
| --- | --- | --- | --- |
| 根图 | `Superstructure.java` | 1，必选 | 持有机构和请求上下文；把各条流程装配成根图；提供请求入口、停止状态和状态日志。不随流程变化 |
| 流程 | `XxxGraph.java` | 每条业务流程 1 个，必选 | 这条流程的全部状态和转移，直接用 WPILib 的状态机 API 写；状态的命令直接用机构的基础命令 |
| 请求上下文 | `XxxContext.java` | 每类请求 1 个 | 待处理的请求和已提交的请求 |
| 联动解算 | `XxxKinematics.java` | 多条流程共用时才建 | 由实测姿态和原目标算允许目标，不读设备、不写请求 |
| 数值 | `XxxConstants.java` | 1，必选 | 只放数据 |
| 模块规则 | `AGENTS.md` | 1，必选 | 本文件 |

不在这张表里的角色不新增文件；确需新增时，先修改本表和[上层流程模板说明](../../../../../../docs/reference/superstructure-template.md)。目录里的现有文件按上表的角色命名，写法以它们为例。换成其他机构时，改根图里持有的机构，以及各条流程文件里的状态和转移。

## 当前的两种装配

默认装配用 `ElevatorGraph`。SubZero 在同一根图中接入 `CoralGraph` 和 `AlgaeGraph`，共用回零、回收、自动请求及故障停止。`GameContext` 保存持料、方向和待选目标，`MechanismKinematics` 只计算允许运动的范围。状态转移和成功判据不读仿真真值或物料开关。图只读 `GameContext` 提供的操作意图，持按映射在 `DriverControls`，边沿请求在 `ControlBindings`。持续请求回收时维持安全状态，松开且就绪后退出。故障和停机不提交待选目标。自动动作要求三个机构都到位。

## 怎么写

直接使用 WPILib 的状态机，不为状态另建枚举或映射表。状态的标识就是 `machine.addState(...)` 返回的 `State` 对象。

流程文件（`XxxGraph`）写这条流程的全部内容，不随流程变化的部分留在 `Superstructure`：

1. **状态**：`machine.addState(命令)`，每个状态一个命令。能直接用机构基础命令的就直接用，例如 `machine.addState(elevator.moveTo(目标))`；需要附加条件的，用 WPILib 自带的组合，例如 `elevator.hold().until(context::hasPending).named(...)`。每周期怎么动写在机构里，流程文件不写每周期的逻辑。
2. **故障转移**：每条流程写一条，`machine.switchFromAny(这条流程的全部状态).to(stopped).when(机构::inFault)`。`stopped` 由根图提供。全局转移先声明，同一周期内多条转移同时成立时先声明的生效。
3. **业务转移**：紧跟在状态后面声明，用 `state.switchTo(目标).whenComplete()` 或 `.when(条件)`。目标可以是一个 `Supplier<State>`，在转移发生时才读取。
4. **入口**：`addTo(...)` 返回流程的入口状态，根图把它设为状态机的初始状态。
5. **请求**：只保存在上下文里，转移条件读取上下文。`until(...)` 和 `when(...)` 的条件只做判断、不改状态，因为框架会重复读取同一个条件；提交请求写在能收到请求的状态的 `onExit` 里，退出回调在计算下一个状态之前执行。复位中拒绝请求，不补发。故障锁定后只有手动新请求可以尝试恢复。
6. **完成与就绪**：自动调用 `root.request(Goal.UPPER)` 等取得本次 `Action`。只保留当前项和待处理项。运动完成时由机构锁存稳定结果，图退出动作后把同时到达的新请求留给 IDLE。运行中换目标才直接替换。条件读取和显示不得推进去抖器。已完成看 `succeeded()`，允许后续动作看 `ready()`，未就绪查 `blockedBy()`。取消时通过原句柄 `withdraw()`，不取消根图或其他请求。

检测到故障时，机构的命令自己零输出并停下，流程随即转入停止状态。

## 常量放在哪里

见[上层流程模板说明](../../../../../../docs/reference/superstructure-template.md)的“常量放在哪里”。

## 怎么改

| 要做的事 | 改哪里 |
| --- | --- |
| 加一个状态 | 这条流程的文件里加一行 `addState`、它的转移，并把状态加进 `switchFromAny` 的列表 |
| 加一条流程 | 新增一个 `XxxGraph.java`，在 `buildRootGraph()` 里加一行 `addTo(...)`；流程用到新请求时，加对应的请求上下文 |
| 改机构每周期怎么动（目标、到位、超时、故障） | 机构类的基础命令，不在流程文件里加每周期的逻辑 |
| 改某个状态的目标 | 改流程文件里声明这个状态时传给机构命令的目标 |
| 改某个状态的转移或完成条件 | 转移改流程文件里紧跟在这个状态后面的那一条；完成条件（到位、超时、故障）在机构的基础命令里 |
| 加一类请求 | 新增或修改请求上下文，在 `buildRootGraph()` 里加对应的动作状态和转移 |
| 加一个数值 | 按它描述的对象放：机构自己的参数进机构的 Config，姿态和互锁进 `XxxConstants`，场地和赛题的进 `field/` 或赛题常量 |

## 验证

- 普通测试：`./gradlew spotlessCheck build`。
- 行为不变的重构：用同一批源日志回放，`scripts/wpilog_query.py replay-compare` 的结果与重构前相同。
- 改了流程：跑[标准场景](../../../../../../docs/reference/verification-scenarios.md)，核对状态序列和机构的位置。
