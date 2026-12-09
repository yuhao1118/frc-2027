# Commands v3 架构规范与迁移 Full Spec

日期：2026-12-09；Revision：r2；状态：approved，r2 已实施，待用户验收（r1 已完成规范落地；r2 的代码迁移已完成，结果见 [验收报告](report.md)）。

用户确认：2026-12-09，用户消息「可以开始实现」批准 r1；同日用户消息「好的，按这个方案开始迁移」批准 r2，包括第 5 节列出的待确认项。分支一项用户没有指定，迁移先在当前 worktree 的 `docs/commands-v3-architecture` 分支上进行。

关联：旧 `superstructure-v3-design` worktree 曾提议每个业务动作分别新建图（旧目标设计）；1778 当前代码实为 switch FSM。本规范取代该冲突方向，不修改旧 worktree 文件。

## 1. 背景与目标

本规范为迁移到 Commands v3（`org.wpilib.command3`，2027.0.0-alpha-8）定通用架构边界。

核心判断四条：

- 机构层保留 Config/Assembly/IO，以 `Mechanism` 作资源身份；
- 上层流程收拢到唯一一张 `StateMachine`；
- OpMode 只注册并调度该图；
- 输入/IO/日志边界与模式创建规则不变。

规范只定边界，不预设赛题、请求枚举、碰撞表或物料模型。

本 spec 分两步落地。r1 是目标规范和导航，已经完成。r2 把工程迁移到 Commands v3，并把电梯改成目标结构，作为 2027 工程的起点。之后新增机构时，要改四处：机构包、`RobotContainer` 的装配与输入读取、根图里的状态与请求、按钮绑定。周期顺序、调度方式和 OpMode 基类不需要改。

迁移不做的事：

- 除电梯外，不改各机构的 IO、Config、Assembly 设备方案和物理模型。
- 不升级厂商库版本。

电梯在迁移时重写。main 上的电梯没有按仿真边界的要求实现：没有真实 IO，仿真 IO 模拟了整个电机，控制是在 Java 里算电压。重写后先有真实 IO，Sim IO 继承它并只模拟机构物理，控制器行为由 CTRE 自带的仿真完成，位置控制用 TalonFX 的闭环。

## 2. 现状与调研

main（638fa89）有 `subsystems/{drive,elevator,vision,lights}`，无 `superstructure`、`arm`、`intake`。

`Elevator` 继承 `SubsystemBase`，内部手写 IDLE/MOVING/HOLDING/TIMEOUT 枚举；`RobotOpMode.start/end` 调 `CommandScheduler.cancelAll()`。

迁移相关的现状：

- `src/main` 有 31 个文件、`src/test` 有 3 个文件引用 `org.wpilib.command2`，清单见 [调研](research.md)。
- Commands v2 和 v3 是互斥的 vendordep，迁移必须覆盖整个工程。
- ChoreoLib 和 PathPlannerLib 的部分类引用 v2。本项目只用它们的轨迹、配置和解算类。

以上是 v2 现状。一手依据与强队参考见 [调研](research.md)。

## 3. 拟议方案

### 3.1 目录与归属

| 包 | 放什么 | 不放什么 |
| --- | --- | --- |
| `subsystems/<name>/` | `Name`（实现 `Mechanism`）+ `NameConfig` + `NameAssembly` + `NameIO*`；基础动作工厂返回 `Command` | 上层流程、跨机构顺序、按钮绑定 |
| `commands/<module>/` | 复杂可复用单机构算法，仍经 `Name` 工厂暴露 | 两行转发包装、跨机构协调 |
| `frc/robot/superstructure/` | 唯一上层 `StateMachine` 定义、`Superstructure` 依赖持有者、请求缓冲 | 机构 IO、按钮读取 |
| `opmode/{auto,teleop,utility}/` | 注册并调度根图、按钮绑定到业务请求 | 图定义、机构控制逻辑 |
| `controls/` | 手柄输入记录与 `Trigger` 绑定 | 控制决策 |

`superstructure` 是目标新增包，不是 main 已有待移动包。

### 3.2 架构

```mermaid
flowchart TB
    Op[OpMode auto/teleop] -->|start| Sched[Scheduler.getDefault]
    Sched -->|schedule 根图| SM[Superstructure 唯一 StateMachine]
    Sched -->|schedule 轨迹| Traj[底盘轨迹 Command 占 Drive]
    SM --> S1[dispatch 无 requirement]
    SM --> S2[act 状态 Command 占对应机构]
    S1 -->|whenComplete 动态 switchTo| S2
    S2 -->|whenComplete| S1
    S2 --> Cmd[Name.java 基础 Command]
    Cmd --> Mech[Mechanism: Slide/Elevator 等]
    Traj --> Drive[Drive Mechanism]
    Mech --> IO[Config/Assembly/IO A/B/Sim/Replay]
    Drive --> IO
```

### 3.3 边界规则

- **机构层**：`Name` 实现 `Mechanism`，不 extends Subsystem。
  - 硬件访问只在 IO；基础动作（extend/retract/moveTo/hold）由 `Name` 返回 `Command`。
  - `Mechanism` 是资源身份，不替代 IO，也不要求纯观测模块实现它。
- **唯一上层图**：生产上层流程只有一份根图定义，同一时刻一个运行实例。
  - 请求进入不新建图；可在 `superstructure` 内拆状态/连线定义，但不是新状态机。
  - 图自身 `requirements()` 为空，资源由状态绑定的 Command 声明；图不能作为某机构默认命令。
  - 状态内 `sequence/parallel/coroutine` 是状态动作实现，不自建 Stage，不复制第二份状态迁移器。
  - 测试或官方示例的 `StateMachine` 构造不算违规。
- **OpMode 生命周期与作用域**：`Superstructure` 长期持有依赖与业务上下文。
  - `OpMode.start` 调 `buildRootGraph()` 构造根图并交 `Scheduler.getDefault()` 调度。
  - `end` 显式 `cancel(本根)` 是本项目选择，不写成官方唯一做法。
  - 底盘轨迹命令与上层根图同在 `Scheduler.getDefault()` 调度，分别声明 Drive 与上层机构 Mechanism。
  - 多个 Scheduler 不用于隔离共享硬件的资源冲突。
- **资源冲突与图语义**：根图孩子被同/更高优先级外部命令抢占会取消根组合，不承诺自动恢复。
  - 运行中请求走图内转移/排队/拒绝，不直接另调同资源动作抢根。
  - 已有目标/物料/故障上下文可持久，但不复制第二份 FSM。
  - `onEnter`/`whenCompleteAnd`/`when` 等运行时语义见 [实施计划](plan.md) 与 [调研](research.md)。
- **输入/IO/日志与默认命令**：一次读输入→定位→调度→输出顺序不变。
  - `Constants.MODE` 启动定设备，REPLAY 不建设备由 Logger 恢复输入；厂商仿真与 REPLAY 同一路控制代码。
  - 全局默认命令在 Robot/模块构造阶段安装；不在根图 Command 内设默认命令。
  - 局部 hold/stop 是最低优先级默认命令，停止还是保持按机构需要定义。

### 3.4 迁移方案

**依赖**：把 `vendordeps/CommandsV2.json` 换成官方离线的 `CommandsV3.json`（`org.wpilib:commandsv3-java`，2027.0.0-alpha-8）。两者互相声明冲突，GradleRIO 在应用插件时就拒绝并存，所以迁移是一次性切换，全部代码改完后才能编译。

**电梯**：现在写在 `subsystems/elevator/` 里的逻辑，迁移后各自归位。

| 现在在 `subsystems/elevator/` 里的东西 | 迁移后的归属 |
| --- | --- |
| 内部状态机 IDLE、MOVING、HOLDING、TIMEOUT | 删除。流程状态只在根图里，根图在 `superstructure/` |
| `ElevatorDefault`，以及每周期在 Java 里按 `kG + kP` 算电压 | 删除。闭环由 TalonFX 完成，增益配置在真实 IO 里 |
| `RequestElevatorGoal` 加请求序号 | 删除。请求入口是 `Superstructure.requestUpper()`、`requestLower()` |
| `ElevatorIOSim` 模拟整个电机，`setVoltage` 直接写电压 | 重写。`ElevatorIOSim` 继承真实 IO，只模拟机构物理 |
| `Elevator` 作为资源身份 | 改为实现 `Mechanism`，提供 `moveTo(meters)`、`stop()` |
| `ElevatorConfig` | 改为设备 ID、闭环增益、运动规划参数和物理参数 |

电梯的 IO 按[子系统 AGENTS 的仿真边界](../../src/main/java/frc/robot/subsystems/AGENTS.md)重写：

- **先实现真实 IO** `ElevatorIOPhoenix`。它创建 leader 和 follower 两台 TalonFX，用 Motion Magic 做位置闭环，带重力前馈和 FOC。米和机构转数的换算在 IO 边界完成。实车模式直接创建真实设备。
- **Sim IO 继承真实 IO**。`ElevatorIOSim` 读取两台设备 `TalonFXSimState` 的输出电压，用它驱动机构物理模型，再把位置和速度回填给设备。机构物理模型只描述负载、卷筒和重力。
- **REPLAY 不创建设备**，由 Logger 恢复输入，与现在一致。

这样做的结果是：仿真里运行的是和实车相同的配置、请求和反馈读取，闭环逻辑由 CTRE 的仿真执行。Java 里不再有电压计算。

电梯不再需要默认命令。`moveTo` 结束后，控制器继续保持在目标位置。

`ElevatorConfig` 的参数沿用 1778 worktree 里电梯实现的取值，包括设备 ID 13 和 14、增益、Motion Magic 的速度和加速度、电流限制。这些是演示值，没有在实车上验证过。

电梯的行为与现在一致：

- 遥控使能中且手柄已连接时，按下十字键上、下，电梯移动到上、下设定点并保持。
- 移动中再按键，立即改为新的目标。
- 移动超过 `timeoutSeconds` 仍未到位时停止输出，收到新请求后恢复。
- 机器人禁用时输出零电压，日志保持连续。
- 重新使能时目标回到当前位置，禁用前的请求作废。

日志随重写有三处变化：`Elevator/State` 改为记录根图状态 `Superstructure/State`；`Elevator/RequestSequence` 删除；`Elevator/Inputs` 增加电流和 follower 的字段。其余 `Elevator/*` 字段不变。

**上层状态机**：`superstructure/Superstructure` 持有电梯依赖和请求队列，在 `buildRootGraph()` 里定义唯一的根图。

```mermaid
flowchart LR
    D[dispatch：等请求] -->|队首是上升| U[MoveToUpper]
    D -->|队首是下降| L[MoveToLower]
    U -->|到位| D
    L -->|到位| D
    U -->|移动中有新请求| D
    L -->|移动中有新请求| D
    U -->|超时且无待处理请求| S[Stopped：零电压]
    L -->|超时且无待处理请求| S
    S -->|有新请求| D
```

**调度、日志与 OpMode**：

- `Robot` 每周期执行 `Scheduler.getDefault().run()`。
- 调度事件改由 `Scheduler.addEventListener` 获取，映射到现有的日志键，含义不变：`Scheduler/Command`、`Scheduler/Event`、`Scheduler/Requirements`、`Scheduler/Interruptor`、`Scheduler/Events`。一次中断只记一条事件。
- `RobotOpMode` 在 `start` 里调 `buildRootGraph()` 并调度，在 `end` 里取消这张根图，不再调用 `cancelAll()`。自动 OpMode 另外调度底盘轨迹命令。
- 手柄绑定改用 v3 的 `Trigger`。电梯的两个请求由十字键触发，触发条件包含遥控使能中且手柄已连接。

**其余模块**：

- `Drive` 改为实现 `Mechanism`。默认驾驶命令依赖手柄输入，在 `RobotContainer` 装配时安装。七个底盘命令文件和自动工厂按 v3 的写法重写，行为不变。
- `Lights`、`Vision` 不再继承 `SubsystemBase`。它们本来就不被命令占用，周期入口仍在 `RobotContainer`。
- `WithLights` 按 v3 重写，语义不变：灯效租期跟随被包装命令，保留被包装命令占用的机构。
- 三个现有测试改用 v3 调度器，并新增根图行为测试。

详细设计与通用循环示例见 [实施计划](plan.md)。

## 4. 需求与验收

| ID | 需求 | 可判定验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | 受调度控制的机构保留 Config/Assembly/IO，`Name` 实现 `Mechanism` | 受调度机构无 `SubsystemBase` 继承；`Name` 以 `Mechanism` 被引用；纯观测模块不计为缺 Mechanism | test-plan 文档审读 |
| FR-002 | 基础动作由 `Name` 返回 `Command`，不拆两行转发包装 | 基础动作工厂（extend/retract/moveTo/hold 等）返回 `org.wpilib.command3.Command`；查询/输入/关闭方法不受此限 | test-plan 示例 API 验证 |
| FR-003 | 生产上层流程仅一份根图定义；请求进入不新建图；不自建 Stage 或第二份状态迁移器 | 审读 `superstructure/` 图定义；请求入口仅入队/标记，不构造新图 | 文档审读；迁移后核对代码 |
| FR-004 | OpMode.start 构造根图并交 `getDefault()` 调度；`end` 显式取消本根（本项目选择） | 子类不调 `cancelAll`；持根引用并在 `end` 取消 | 文档审读；迁移后核对代码 |
| FR-005 | 自动与遥控复用图定义，业务请求驱动 | `buildRootGraph()` 被 auto/teleop 共用 | test-plan 文档审读 |
| FR-006 | 输入/IO/日志边界与模式创建不变 | 周期顺序与 v2 一致；REPLAY 不建设备 | 迁移后用仿真与回放验证 |
| FR-007 | 状态 Command 声明真实 Mechanism；局部默认命令按机构定义 | 审读图定义与 `setDefaultCommand` 调用 | 文档审读；迁移后核对代码 |
| FR-008 | 规范不预设赛题状态/碰撞表/队列协议/物料模型 | spec/plan 不含赛季具体状态名或物料字段 | test-plan 文档审读 |
| FR-009 | 依赖切到 v3 | `vendordeps` 里只有 `CommandsV3.json`；`src` 中 `org.wpilib.command2` 无命中 | `./gradlew build` |
| FR-010 | 电梯按目标结构重写 | 没有 `SubsystemBase`、内部状态枚举、默认命令和 Java 里的电压计算；`moveTo`、`stop` 返回 `Command` | 代码审读、测试 |
| FR-011 | 电梯遥控行为 | 十字键上、下到达对应设定点并保持；移动中再按键立即改目标；超时后停止输出，新请求能恢复 | 仿真、根图测试 |
| FR-012 | 禁用与重新使能 | 禁用时输出零电压且日志连续；重新使能后根图和默认命令恢复，目标回到当前位置 | 仿真、回放 |
| FR-013 | 底盘行为不变 | 默认驾驶、锁轮、朝向辅助、对位、方向重置、straight 与 arc 自动，与迁移前一致 | 迁移后的测试、仿真 |
| FR-014 | 调度日志契约不变 | 五个 `Scheduler/*` 日志键保留，事件含义不变，一次中断只记一条事件 | 日志对照 |
| FR-015 | 回放一致 | 用迁移后的仿真日志回放，控制输出重算一致 | REPLAY |
| FR-016 | 可按需扩展 | 新增机构要改的只有四处：机构包、`RobotContainer` 的装配与输入读取、根图的状态与请求、按钮绑定 | 代码审读 |
| FR-017 | 文档同步 | 现状说明从 v2 改为 v3 的十份文档全部更新 | 文档审读 |
| FR-018 | 电梯 IO 按仿真边界实现 | `ElevatorIOSim` 继承 `ElevatorIOPhoenix`；实车模式直接创建真实设备；位置闭环用 TalonFX 的 Motion Magic；Java 里没有软件 PID | 代码审读、仿真 |

## 5. 实施与未决问题

r1 的规范与导航已经落地。r2 的代码迁移已按本 spec 实施，结果见 [验收报告](report.md)。main 目前仍是 Commands v2，迁移代码在任务分支上等待验收。

r2 批准时确认的五项取值，都已按批准实现：

1. 电梯日志：`Elevator/State` 改为 `Superstructure/State`，`Elevator/RequestSequence` 删除，`Elevator/Inputs` 增加电流和 follower 的字段。
2. 超时后的行为保持现状：停止输出，等待新请求。
3. 电梯不再有默认命令，保持目标由 TalonFX 的闭环完成。
4. 电梯真实 IO 的设备 ID 沿用 1778 的 13 和 14，增益等参数也沿用。这些是演示值，实车的取值需要另行确认。
5. 分支：迁移在当前 worktree 的 `docs/commands-v3-architecture` 分支上进行，规范文档和代码都没有提交。

实施时与 r2 文本不同的地方有两处：

- 依赖不能分批切换。GradleRIO 在应用插件时就拒绝两份 vendordep 并存，所以是全部代码迁移完成后一次性切换，没有「分批编译」的检查点。
- 复杂的底盘算法保留在 `commands/drive/`，由绑定、OpMode 和自动工厂直接构造，没有在 `Drive` 上增加只做转发的工厂。r1 规范里「仍通过 `Name` 的工厂暴露」这一句已按实际做法改写。

风险：

- ChoreoLib、PathPlannerLib 中引用 v2 的类如果被加载，会报 `NoClassDefFoundError`。出现时停止并上报，不打补丁。
- v3 的调度语义与 v2 有差别，现有测试里依赖 v2 行为的断言要按新语义调整，每一处调整都会单独说明。
- 电梯的真实 IO 只能在仿真里验收。实车行为要等上真车时另行验证。
- API 基线是 alpha-8，后续版本变化时同步更新代码。

任务与验证见 [任务清单](tasks.md)、[测试计划](test-plan.md)，复核记录见 [评审](review.md)。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版及交付前修正：统一上层图、完整示例、作用域与来源核对；范围为目标规范与导航 | spec、plan、research、tasks、test-plan、review | 2026-12-09：「可以开始实现」 |
| r2 | 增加代码迁移：依赖切换、电梯重写、根图落地、调度日志、测试与文档同步 | 全部文档 | 2026-12-09：「好的，按这个方案开始迁移」 |
