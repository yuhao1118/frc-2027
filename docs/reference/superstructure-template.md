# 上层流程模板

上层流程把业务语义和实际动作分开：机构回答“怎么动”，状态机回答“现在在做哪件事、做完没有、下一步是什么”。两者都不属于的内容单独存放：几个机构之间的运动学关系、机器人相对场地的位置判断。

文件由哪些角色组成、每个角色有几个文件是约束，见[上层流程规则](../../src/main/java/frc/robot/superstructure/AGENTS.md)。本文说明三份代码模板怎么用，以及机构要向上层流程提供什么。

## 三份代码模板

| 模板 | 用途 |
| --- | --- |
| [Mechanism.java.template](templates/Mechanism.java.template) | 新机构：按 Config、IO、真实 IO、仿真 IO、Assembly、机构类分节；末尾是带时间的查询示例和可选的复位 |
| [StateTable.java.template](templates/StateTable.java.template) | 新赛题的状态表：有哪些状态，每个状态让机构做什么 |
| [Flow.java.template](templates/Flow.java.template) | 新赛题的一条流程：先是状态登记，一行一个状态；然后每个状态的转移和完成条件 |

模板只约束结构：文件怎么分工、谁读谁、每个周期按什么顺序做。方法名、查询项和数值按当前机器人和赛题来定，模板里的名字只是示例。现成的例子在 `subsystems/elevator/`（机构）和 `superstructure/`（电梯流程）。

## 机构向流程提供什么

流程需要三类信息，都由机构自己计算，流程只读结果：

| 信息 | 内容 |
| --- | --- |
| 写入目标 | 流程每个周期把这一步的目标写进机构 |
| 是否完成 | 例如停在目标上、物料已经送出 |
| 是否异常 | 例如运动超时、设备断连、位置读数不可信 |

带时间的判断写在机构里，用 WPILib 现成的 `Debouncer` 和 `Timer`，不自己计时。流程每个周期读取一次这类查询。

以电梯为例：`applyGoal` 写目标，`atTarget` 判断到位（位置在容差内、速度足够低，并保持一段时间），`motionTimedOut` 判断运动超时（可运动时间达到时限仍未到位）；容差、稳定时间和时限在 `ElevatorConfig` 里。写法见 [Mechanism.java.template](templates/Mechanism.java.template)。

## 有限行程机构的复位

行程两端有硬限位、又没有绝对位置可读的机构，上电后先复位，位置读数才可信。流程只关心位置读数是否可信、复位是否超时。

复位有几种常见做法，工程把它们做成了现成的类，计时、去抖、读取电流和速度、写入零点的逻辑只写一次，并且不依赖电机厂商。机构按实际设计选一种，由真实 IO 接入：

| 方式 | 类 | 适用 |
| --- | --- | --- |
| 堵转复位 | `lib/hardware/reset/LimitReset` | 有硬限位，没有绝对编码器 |
| 绝对编码器复位 | `lib/hardware/reset/AbsoluteEncoderReset` | 有绝对编码器 |

真实 IO 实现复位需要的设备能力 `PositionReset.Device`（五个一行的方法），持有一个复位对象，并推进、中止、读取结果。电机怎么接线（例如主从跟随）留在 IO 里。写法见 [Mechanism.java.template](templates/Mechanism.java.template) 的末尾，参考实现在 `subsystems/elevator/`。

仿真 IO 继承真实 IO，复位逻辑照常执行，只补物理事实：行程两端的硬限位（有 WPILib 模型的用模型自带的限位，没有的用 `lib/hardware/simulation/HardStopSim`），以及上电时位置读数的零位偏置。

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

1. 机构按需要提供写入目标和状态查询；有限行程的机构按设计选一种复位。
2. 写状态表：枚举、每个状态的目标。
3. 每条业务流程写一个流程文件，并在 `Superstructure.buildRootGraph()` 里登记。
4. 写赛题上下文和数值。
5. 按新机器人的结构决定是否需要机构运动学和场地几何文件。
6. 用仿真验证，本工程的场景见[标准场景](verification-scenarios.md)；机构目标、到位和超时规则不变的重构，用回放对照确认行为不变。

宿主类 `Superstructure` 提供状态命令的模板、停止状态、故障转移和日志，并持有当前机器人的机构；换成其他机构时，改它持有的机构和读取的查询。
