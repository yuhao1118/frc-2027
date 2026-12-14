# 上层流程规则

本文件是 `superstructure/` 的模块规则：上层流程由哪些文件组成、每个角色有几个文件、每周期怎么运行、新赛题怎么接。机构的规则见[子系统 AGENTS](../subsystems/AGENTS.md)，写法见三份代码模板（[机构](../../../../../../docs/reference/templates/Mechanism.java.template) · [状态表](../../../../../../docs/reference/templates/StateTable.java.template) · [流程](../../../../../../docs/reference/templates/Flow.java.template)）。

## 组件表

上层流程由固定角色的文件组成，磁盘上放在同一个包里。数量是约束：不在这个表里的角色不新增文件；确需新增角色时，先修改本表和[上层流程模板说明](../../../../../../docs/reference/superstructure-template.md)，写明它的职责和数量。

| 角色 | 文件 | 数量 | 职责 |
| --- | --- | --- | --- |
| 根图宿主 | `Superstructure.java` | 1，必选 | 持有机构和赛题上下文；登记状态；状态命令的模板、停止状态、故障转移、复位和日志。里面不出现具体的业务状态名 |
| 状态表 | `XxxState.java` | 1，必选 | 有哪些状态，每个状态让机构做什么。不写转移 |
| 流程 | `XxxGraph.java` | 每条业务流程 1 个，必选 | 登记状态、声明转移、写完成条件。不直接写机构 |
| 赛题上下文 | `XxxContext.java` | 1，必选 | 长期存在的请求和正在执行的动作 |
| 数值 | `XxxConstants.java` | 1，必选 | 只放数据 |
| 模块规则 | `AGENTS.md` | 1，必选 | 本文件 |

当前机器人对应的文件：

| 角色 | 文件 | 说明 |
| --- | --- | --- |
| 根图宿主 | [Superstructure.java](Superstructure.java) | 骨架；目前直接持有电梯 |
| 状态表 | [SuperstructureState.java](SuperstructureState.java) | 四个状态和它们的电梯目标 |
| 流程 | [ElevatorGraph.java](ElevatorGraph.java) | 电梯去上位或下位 |
| 赛题上下文 | [ElevatorContext.java](ElevatorContext.java) | 待处理的请求和正在执行的请求 |
| 数值 | [SuperstructureConstants.java](SuperstructureConstants.java) | 电梯上位、下位的高度 |

新赛题时重写状态表、流程、赛题上下文和数值。换成其他机构时，改宿主类里持有的机构和读取的查询。

## 命名

| 后缀 | 含义 |
| --- | --- |
| `Superstructure` | 根图宿主，整个工程只有一个 |
| `XxxState` | 状态表和每个状态的机构目标 |
| `XxxGraph` | 一条流程 |
| `XxxContext` | 长期存在的赛题上下文 |
| `XxxConstants` | 数值 |

不使用 `Action`、`Strategy`、`Coordinator`、`Monitor` 这类后缀：`Action` 容易和机构层的 `Command` 混淆，另外三个是设计模式的名字，看不出类具体关心什么。每个文件开头用两三行中文说明它做什么，以及在状态机里起什么作用。

## 分工

- **机构回答“怎么动”**：闭环、限位、设备配置、复位，以及“我是否停在指定位置”“是否运动超时”“位置读数是否可信”。这些由机构自己计算，上层只读结果。
- **状态机回答“现在在做哪件事、做完没有、下一步是什么”**：每个周期给机构目标，读机构的反馈判断这一步是否完成，按条件转到下一步。它不计算电机输出。

状态机只做两类判断：按机构的反馈判断这一步是否完成；机构报异常时，整个流程转入停止状态。

## 每个周期

每个状态命令做同一件事，顺序固定：

1. 进入状态时：记录状态；需要复位的机构复位后，锁定这一步的目标，并把计时清零。
2. 测量：读机构的状态查询；机构报断连、复位超时或运动超时，任一成立即故障并零输出。
3. 判断本状态的完成条件。
4. 写目标：把目标写入机构，记录日志。

要点：

- 等待请求的状态不检查运动超时。
- 需要复位的机构：请求在复位完成后才被接受，复位期间收到的请求保留；复位超时按故障处理。
- 进入停止状态时清掉待处理的请求，新的请求到来后从等待状态重新开始。

## 怎么改

| 要做的事 | 改哪里 |
| --- | --- |
| 加一个状态 | 状态表加枚举值和目标；流程文件加一行登记和对应的转移 |
| 加一条流程 | 新增一个 `XxxGraph.java`，在 `Superstructure.buildRootGraph()` 里登记 |
| 改某个状态的机构目标 | 只改状态表 |
| 改某个状态的转移或完成条件 | 只改流程文件里对应的那一小块 |
| 加一个数值 | 按它描述的对象放：机构自己的参数进机构的 Config，姿态和互锁进 `XxxConstants`，场地和赛题的进 `field/` 或赛题常量，见[上层流程模板](../../../../../../docs/reference/superstructure-template.md)的“常量放在哪里” |

## 验证

- 普通测试：`./gradlew spotlessCheck build`。
- 行为不变的重构：用同一批源日志回放，`scripts/wpilog_query.py replay-compare` 的结果与重构前相同。
- 改了流程：跑[标准场景](../../../../../../docs/reference/verification-scenarios.md)，核对状态序列和机构的位置。
