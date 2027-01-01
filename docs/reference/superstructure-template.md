# 上层流程模板

上层流程把业务语义和实际动作分开：机构回答“怎么动”，状态机回答“现在在做哪件事、做完没有、下一步是什么”。两者都不属于的内容单独存放：几个机构之间的运动学关系、机器人相对场地的位置判断。

上层流程直接使用 WPILib 的状态机，不为状态另建枚举或映射表。文件由哪些角色组成是约束，见[上层流程规则](../../src/main/java/frc/robot/superstructure/AGENTS.md)。本文从电梯示例说明如何接入新流程。

## 动作配电

由 `Superstructure.powerIntent()` 查询当前已执行请求。以电梯为例，根图有效、已使能、复位完成、无故障且 `current()` 是 RUNNING 的 UPPER 时返回 ELEVATOR_UP。待处理请求、按键、瞬时速度及日志文本均不代表当前动作。完成、撤回、替换、取消或禁用后按当前请求重新判断。保护档由 PowerManager 覆盖，根图不持有限额或执行器。

## 代码模板

按一次电梯请求，从入口读到动作退出。新增流程只需要沿用职责分工，目标、反馈和互锁按新机构确定。

| 修改位置 | 参考实现 | 先看这里 |
| --- | --- | --- |
| 根图 `Superstructure.java` | [Superstructure](../../src/main/java/frc/robot/superstructure/Superstructure.java) | `request` 接收请求，`buildRootGraph` 创建故障停止状态并装配流程 |
| 请求上下文 `XxxContext.java` | [ElevatorContext](../../src/main/java/frc/robot/superstructure/ElevatorContext.java) | `submit`、`commit`、`leaveMove` 和 `withdraw` 如何区分当前请求与待执行请求 |
| 流程 `XxxGraph.java` | [ElevatorGraph](../../src/main/java/frc/robot/superstructure/ElevatorGraph.java) | `addTo` 声明状态和转移，`leaveMove` 处理动作交接 |
| 动作数值 `XxxConstants.java` | [SuperstructureConstants](../../src/main/java/frc/robot/superstructure/SuperstructureConstants.java) | 上下工位的目标高度，详见[常量放在哪里](#常量放在哪里) |

## 怎么写

**流程文件**（`XxxGraph`）直接使用 WPILib 的状态机，从上到下分三步：

1. **状态**：`machine.addState(命令)`，每个状态一个命令。能直接用机构基础命令的就直接用，例如 `machine.addState(elevator.moveTo(目标))`；需要附加条件的，用 WPILib 自带的组合，例如 `elevator.hold().until(context::hasPending).named(...)`。
2. **故障转移**：每条流程写一条，`machine.switchFromAny(这条流程的全部状态).to(stopped).when(机构::inFault)`，`stopped` 由根图提供。
3. **业务转移**：紧跟在状态后面声明，`state.switchTo(目标).whenComplete()` 表示状态完成时转走，`.when(条件)` 表示条件成立时转走。目标可以是一个到转移时才读取的 `Supplier<State>`。

`addTo(...)` 返回流程的入口状态，根图把它设为状态机的初始状态。请求只保存在上下文里，转移条件读取上下文。

框架会重复读取 `until(...)` 和 `when(...)`。条件只做判断，请求交接放在 `onExit`，这时框架还没选择下一个状态。

以电梯为例，等待状态退出时提交请求。动作退出时先看这次动作的结果。

- 自然到位时，先记本次成功。同拍到来的新请求留给 IDLE 处理。
- 运动中改目标时才直接替换。撤回只取消自己的请求。
- 故障时进入停止状态，由根图清理当前和待执行请求。

对照 [SuperstructureTest](../../src/test/java/frc/robot/superstructure/SuperstructureTest.java) 中的 `requestsAroundSettleAreNeverLost`、`withdrawnMoveDoesNotConsumeNewRequest` 和 `faultDuringRetargetCannotCompleteEitherRequest`。

请求入口只把请求记进上下文。有限行程的机构在复位完成前收到的请求直接丢弃，复位完成后要重新按键，复位期间按的键不会补执行；故障锁定期间只有新的手动请求可尝试恢复，自动请求拒绝。当前电梯的自动入口返回单次请求句柄，稳定完成、是否仍然就绪和阻塞原因分开查询。

**根图**（`Superstructure.buildRootGraph()`）只做装配：创建停止状态，逐条调用流程的 `addTo(...)`，设初始状态，最后返回一个不占用机构的外层命令等待状态机，在 `whenExited` 里清理请求并让机构零输出。

每周期怎么动写在机构的基础命令里（写法见[机构模板](module-template.md)）：推进复位、检查断连和超时、下发目标、判断到位。检测到故障时，机构的命令自己零输出并停下，流程用 `when(机构::inFault)` 转入停止状态。流程文件不写每周期的逻辑。

## 机构向流程提供什么

机构向流程提供两类东西，流程只组装和读取，不替机构算：

| 提供 | 内容 | 举例（电梯） |
| --- | --- | --- |
| 基础命令 | 用 `Mechanism.run(...)` 创建的原子命令，声明占用本机构；每周期怎么动、何时结束、何时出故障都写在命令里 | `moveTo(米)`、`hold()`、`stop()` |
| 状态查询 | 只提供流程要读的状态；带时间的判断写在机构里，用 WPILib 现成的 `Debouncer` 和 `Timer`，不自己计时 | `inFault()`、`isInitialized()`、`positionMeters()` |

以电梯为例：`moveTo(米)` 每个周期推进复位，复位完成后下发目标，电梯停在目标上并稳定一段时间后结束；一直没到位、可运动时间用完就是运动超时。断连、复位超时、运动超时都会让命令零输出并停下，流程读 `inFault()` 得知故障。容差、稳定时间和时限在 `ElevatorConfig` 里。见 [Elevator.moveTo](../../src/main/java/frc/robot/subsystems/elevator/Elevator.java)。

## 有限行程机构的复位

行程两端有硬限位、又没有绝对位置可读的机构，上电后先复位，位置读数才可信。复位由机构的基础命令每个周期推进，流程不需要参与，只通过故障转移处理复位超时。

复位有几种常见做法，工程把它们做成了现成的类，计时、去抖、读取电流和速度、写入零点的逻辑只写一次，并且不依赖电机厂商。机构按实际设计选一种，由真实 IO 接入：

| 方式 | 类 | 适用 |
| --- | --- | --- |
| 堵转复位 | `lib/hardware/reset/LimitReset` | 有硬限位，没有绝对编码器 |
| 绝对编码器复位 | `lib/hardware/reset/AbsoluteEncoderReset` | 有绝对编码器 |

真实 IO 实现复位需要的设备能力 `PositionReset.Device`（五个一行的方法），持有一个复位对象，并提供推进、中止、读取结果的方法；机构的基础命令每个周期推进复位。电机怎么接线（例如主从跟随）留在 IO 里。参考 [ElevatorIOPhoenix](../../src/main/java/frc/robot/subsystems/elevator/ElevatorIOPhoenix.java)。

Sim IO 继承真实 IO，复用复位逻辑。模型在 [simulation](../../simulation/README.md) 里设置行程硬限位和转子初始偏置。优先使用 WPILib 模型自带的限位，没有时可用 [HardStopSim](../../simulation/core/src/main/java/org/frcsim/physics/HardStopSim.java)。堵转电流由厂商模拟产生。

## 常量放在哪里

按这个数描述的是谁来定：

| 描述什么 | 放哪里 | 举例 |
| --- | --- | --- |
| 机构自己的特性 | 机构的 Config | 设备编号、增益、电流限制、行程上下限、到位容差、复位参数 |
| 几个机构怎么组合成一个姿态，以及机构之间的互锁 | `XxxConstants` | “收纳”时电梯的高度和手臂的角度；手臂没抬到指定角度以上时，电梯不能降到指定高度以下 |
| 场地和赛题 | `field/`，或赛题自己的常量 | 得分点的高度、站点位置 |

- 机构不知道赛题：它只接受“去某个位置”，不知道为什么要去。
- 姿态是唯一把多个机构绑在一起的地方，改姿态只改一处。
- 互锁要同时看多个机构，写在流程这一层；机构自己的行程限制由机构执行。

## 新赛题的接入步骤

1. 机构提供基础命令和流程要读的状态查询；有限行程的机构按设计选一种复位，由基础命令推进。
2. 写请求上下文和数值。
3. 每条业务流程写一个流程文件，并在 `buildRootGraph()` 里加一行 `addTo(...)`。
4. 按新机器人的结构决定是否需要机构运动学和场地几何文件。
5. 走读一次[动作交接](../guidance/tuning.md#动作为什么接不上)。能否从调用方、转移条件和已有日志分清这次请求是否被接受、何时完成、当前能否继续、下一动作实际何时开始？多个机构参与时，注明需要同时满足还是允许先后完成，能否查到具体阻塞原因。缺少的证据按动作指出，不强求每个机构实现电梯的接口。
6. 用仿真验证，本工程的场景见[标准场景](verification-scenarios.md)；机构目标、到位和超时规则不变的重构，用回放对照确认行为不变。

`Superstructure` 持有当前机器人的机构；换成其他机构时，改它持有的机构，以及各条流程文件里的状态和转移。
