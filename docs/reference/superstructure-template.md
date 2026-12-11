# 上层流程模板

上层流程把业务语义和实际动作分开：机构回答“怎么动”，状态机回答“现在在做哪件事、做完没有、下一步是什么”。两者都不属于的内容单独存放：几个机构之间的运动学关系、机器人相对场地的位置判断。

文件由哪些角色组成、每个角色有几个文件是约束，见[上层流程规则](../../src/main/java/frc/robot/superstructure/AGENTS.md)。本文说明三份代码模板怎么用，以及机构要向上层流程提供什么。

## 三份代码模板

| 模板 | 用途 |
| --- | --- |
| [Mechanism.java.template](templates/Mechanism.java.template) | 新机构：按 Config、IO、真实 IO、仿真 IO、Assembly、机构类分节。仿真 IO 继承真实 IO；机构用 `applyGoal` 写目标，并向上层流程提供查询 |
| [StateTable.java.template](templates/StateTable.java.template) | 新赛题的状态表：有哪些状态，每个状态让三个机构做什么、手臂滚筒何时转动 |
| [Flow.java.template](templates/Flow.java.template) | 新赛题的一条流程：先是状态表，一行一个状态；然后每个状态一小块，把转移和完成条件写在一起 |

2025 赛题的现成例子是 `superstructure/` 里的七个文件：宿主类 `Superstructure`，状态表 `SuperstructureState`，流程 `CoralGraph` 和 `AlgaeGraph`，赛题上下文 `GameContext`，数值 `SuperstructureConstants`，机构运动学 `MechanismKinematics`。

## 机构的标准能力

每个机构在写入目标之外提供固定的查询。规则和计时都在机构里，上层流程只读结果。

| 查询 | 方法 | 规则 |
| --- | --- | --- |
| 写入目标 | `applyGoal(...)` | 上层流程每个周期结束时调用一次 |
| 进入新的一步 | `startMotion()` | 计时清零；持有物料的机构同时清零送料和清空计时 |
| 到位 | `atTarget(目标)` | 位置在容差内、速度低于稳定阈值，并保持一段时间 |
| 可运动时间 | `tickMotion(被限制)` | 每个周期调用一次，被限制住的机构不累计 |
| 运动超时 | `motionTimedOut(目标)` | 没有停在指定位置，并且可运动时间超过本机构的时限 |
| 持有物料 | `hasPiece()` | 只有持有物料的机构提供 |
| 物料离开 | `pieceCleared()` | 同上 |
| 送料超时 | `feedTimedOut()` | 同上；持续送料超过时限，物料状态还没有变化 |

容差、稳定时间和时限放在各机构的 Config 里。三个机构共用 `subsystems/MotionTimer` 计时。

`atTarget` 的稳定时间只在调用时推进，所以上层流程每个周期都要对三个机构各调用一次。合并结果时先各自取值再相与；写成一条 `&&` 会让后面的机构在前面的机构没到位时不被查询，稳定时间因此推迟。

## 一个状态的定义写在哪里

| 内容 | 位置 |
| --- | --- |
| 状态的名字 | 状态表里的枚举 |
| 让三个机构做什么、手臂滚筒何时转动 | 状态表 |
| 角色、动作键、完成条件 | 流程文件的状态表部分，一行一个状态 |
| 转移 | 流程文件里这个状态的一小块 |
| 数值 | `XxxConstants`，或机构自己的 Config |

## 流程怎么使用宿主类

流程通过登记使用宿主类，不在宿主类里写业务状态名。

- `host.stage(图, 状态, 角色, 动作键, 完成条件)` 登记一个状态。角色的三种取值是 `IDLE`（等待请求）、`ACTION`（机构动作）、`SAFE`（在安全姿态之间过渡）。
- 目标不用状态表里的状态，在登记后追加 `targetsFrom`；目标变化时调 `host.lockStageTarget()` 重新锁定并重新计时。
- 一条流程里有对全部状态生效的条件时，用 `onStageEnter`、`beforeOutputs`、`freezeWhile`、`limitArmBy`、`reefSideFor`、`recordExtras` 登记一次。
- 流程可用的查询和转入动作列在 [Flow.java.template](templates/Flow.java.template) 的末尾。

## 新赛题的接入步骤

1. 机构按模板提供标准能力。
2. 写状态表：枚举、每个状态的目标、出料时机。
3. 每条业务流程写一个流程文件，并在 `Superstructure.buildRootGraph()` 里登记。
4. 写赛题上下文和数值。
5. 按新机器人的结构决定机构运动学和场地几何文件是否需要。
6. 用[标准场景](verification-scenarios.md)验证；机构目标、到位和超时规则不变的重构，用回放对照确认行为不变。

宿主类 `Superstructure` 提供状态命令的模板、停止和取消两个状态、全局转移、请求入口和日志，新赛题时不需要修改。
