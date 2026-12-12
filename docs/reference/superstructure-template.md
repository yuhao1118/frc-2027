# 上层流程模板

上层流程把业务语义和实际动作分开：机构回答“怎么动”，状态机回答“现在在做哪件事、做完没有、下一步是什么”。两者都不属于的内容单独存放：几个机构之间的运动学关系、机器人相对场地的位置判断。

文件由哪些角色组成、每个角色有几个文件是约束，见[上层流程规则](../../src/main/java/frc/robot/superstructure/AGENTS.md)。本文说明三份代码模板怎么用，以及机构要向上层流程提供什么。

## 三份代码模板

| 模板 | 用途 |
| --- | --- |
| [Mechanism.java.template](templates/Mechanism.java.template) | 新机构：按 Config、IO、真实 IO、仿真 IO、Assembly、机构类分节；末尾是有限行程机构的复位 |
| [StateTable.java.template](templates/StateTable.java.template) | 新赛题的状态表：有哪些状态，每个状态让机构做什么 |
| [Flow.java.template](templates/Flow.java.template) | 新赛题的一条流程：先是状态登记，一行一个状态；然后每个状态的转移和完成条件 |

现成的例子是 `superstructure/` 里的电梯流程：宿主类 `Superstructure`，状态表 `SuperstructureState`，流程 `ElevatorGraph`，上下文 `ElevatorContext`，数值 `SuperstructureConstants`。

## 机构的标准能力

每个机构在写入目标之外提供固定的查询。规则和计时都在机构里，上层流程只读结果。

| 查询 | 方法 | 规则 |
| --- | --- | --- |
| 写入目标 | `applyGoal(...)` | 上层流程每个周期结束时调用一次 |
| 进入新的一步 | `startMotion()` | 计时清零 |
| 到位 | `atTarget(目标)` | 位置在容差内、速度低于稳定阈值，并保持一段时间 |
| 可运动时间 | `tickMotion(被限制)` | 每个周期调用一次，被限制住的机构不累计 |
| 运动超时 | `motionTimedOut(目标)` | 没有停在指定位置，并且可运动时间超过本机构的时限 |
| 持有物料 | `hasPiece()` | 只有持有物料的机构提供 |
| 物料离开 | `pieceCleared()` | 同上 |
| 送料超时 | `feedTimedOut()` | 同上；持续送料超过时限，物料状态还没有变化 |

容差、稳定时间和时限放在各机构的 Config 里。机构共用 `lib/motion/MotionTimer` 计时。

`atTarget` 的稳定时间只在调用时推进，所以上层流程每个周期都要调用一次。

## 有限行程机构的复位

行程有两端硬限位的机构，上电后先复位，位置读数才可信。机构按实际设计选一种复位方式，IO 接口继承对应的接口：

| 方式 | 接口 | 适用 | 仿真 IO 补的物理事实 |
| --- | --- | --- | --- |
| 堵转复位 | `lib/hardware/io/LimitReset` | 有硬限位，没有绝对编码器 | 行程两端的硬限位，上电时转子读数的零位偏置 |
| 绝对编码器复位 | `lib/hardware/io/AbsoluteEncoderReset` | 有绝对编码器 | 按物理真值回填编码器读数 |

两种方式对机构来说完全一样，机构提供 `resetPosition()`、`isInitialized()`、`isResetTimedOut()`。代码见 [Mechanism.java.template](templates/Mechanism.java.template) 的末尾，堵转复位的参考实现是 `ElevatorIOPhoenix`。

仿真行程限位的做法：有对应 WPILib 模型的直接用模型自带的限位；没有的用 `lib/hardware/simulation/HardStopSim`。

## 一个状态的定义写在哪里

| 内容 | 位置 |
| --- | --- |
| 状态的名字 | 状态表里的枚举 |
| 让机构做什么 | 状态表 |
| 角色、完成条件 | 流程文件的状态登记部分，一行一个状态 |
| 转移 | 流程文件里这个状态的一小块 |
| 数值 | `XxxConstants`，或机构自己的 Config |

## 流程怎么使用宿主类

流程通过登记使用宿主类，不在宿主类里写业务状态名。

- `host.stage(状态机, 状态, 角色, 完成条件)` 登记一个状态。角色的两种取值是 `IDLE`（等待请求）和 `ACTION`（机构动作）。
- `host.stageState(状态)` 取这个状态的节点，用 `switchTo(...).when(...)` 声明转移。
- `host.idleState()` 按上下文里正在执行的请求选出等待状态或动作状态，在转移发生时才读取。

## 新赛题的接入步骤

1. 机构按模板提供标准能力；有限行程的机构按设计选一种复位。
2. 写状态表：枚举、每个状态的目标。
3. 每条业务流程写一个流程文件，并在 `Superstructure.buildRootGraph()` 里登记。
4. 写赛题上下文和数值。
5. 按新机器人的结构决定是否需要机构运动学和场地几何文件。
6. 用[标准场景](verification-scenarios.md)验证；机构目标、到位和超时规则不变的重构，用回放对照确认行为不变。

宿主类 `Superstructure` 提供状态命令的模板、停止状态、故障转移、复位和日志，新赛题时不需要修改。
