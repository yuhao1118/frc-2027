# 上层流程规则

本文件是 `superstructure/` 的模块规则：上层流程由哪些文件组成、每个角色有几个文件、每周期怎么运行、新赛题怎么接。机构的规则见[子系统 AGENTS](../subsystems/AGENTS.md)，写法见三份代码模板（[机构](../../../../../../docs/reference/templates/Mechanism.java.template) · [状态表](../../../../../../docs/reference/templates/StateTable.java.template) · [流程](../../../../../../docs/reference/templates/Flow.java.template)）。

## 组件表

上层流程由固定角色的文件组成，磁盘上放在同一个包里。数量是约束：不在这个表里的角色不新增文件；确需新增角色时，先修改本表和[上层流程模板说明](../../../../../../docs/reference/superstructure-template.md)，写明它的职责和数量。

| 角色 | 文件 | 数量 | 职责 |
| --- | --- | --- | --- |
| 根图宿主 | `Superstructure.java` | 1，必选 | 持有机构、手柄和赛题上下文；提供状态命令的模板、停止和取消两个状态、全局转移、请求入口和日志。里面不出现具体的业务状态名 |
| 状态表 | `XxxState.java` | 1，必选 | 有哪些状态，每个状态让三个机构做什么、手臂滚筒何时转动。不写转移 |
| 流程 | `XxxGraph.java` | 每条业务流程 1 个，必选 | 登记状态、声明转移、写完成条件。不直接写机构 |
| 赛题上下文 | `XxxContext.java` | 1，必选 | 长期存在的选择、持料归属和排队的请求 |
| 数值 | `XxxConstants.java` | 1，必选 | 只放数据 |
| 机构运动学 | `XxxKinematics.java` | 0 或 1，可选 | 几个机构的运动会互相干涉时才有：进入状态时算出数值目标，每周期按实测位置限制目标。不含赛题规则 |
| 场地几何 | `field/XxxGeometry.java` | 0 个或多个，可选 | 按机器人在场地上的位置做判断的纯函数，和 `FieldGeometry` 并列放在 `field/` |
| 模块规则 | `AGENTS.md` | 1，必选 | 本文件 |

动作键 `ActionKey` 和状态角色 `StageKind` 是宿主类里的两个小枚举，不单独成文件。

2025 赛题对应的文件：

| 角色 | 文件 | 说明 |
| --- | --- | --- |
| 根图宿主 | [Superstructure.java](Superstructure.java) | 骨架，新赛题时不用改 |
| 状态表 | [SuperstructureState.java](SuperstructureState.java) | 30 个状态的目标和出料时机 |
| 流程 | [CoralGraph.java](CoralGraph.java) · [AlgaeGraph.java](AlgaeGraph.java) | Coral 与 Algae 两条流程；切换手臂侧和 reef 侧的锁定在 Coral 流程里 |
| 赛题上下文 | [GameContext.java](GameContext.java) | 模式、档位、手臂侧、持料归属、排队的请求 |
| 数值 | [SuperstructureConstants.java](SuperstructureConstants.java) | 状态表用的电梯高度 |
| 机构运动学 | [MechanismKinematics.java](MechanismKinematics.java) | 手臂、电梯、intake 的互锁：手臂自由度与电梯高度的对应表 |
| 场地几何 | [ReefGeometry.java](../field/ReefGeometry.java) | reef 近侧、距离门、手臂能否朝 reef 转 |

新赛题时重写状态表、流程、赛题上下文和数值；宿主类不变；运动学和场地几何按新机器人的结构决定保留、修改或删除。

## 命名

| 后缀 | 含义 |
| --- | --- |
| `Superstructure` | 根图宿主，整个工程只有一个 |
| `XxxState` | 状态表和每个状态的机构目标 |
| `XxxGraph` | 一条流程 |
| `XxxContext` | 长期存在的赛题上下文 |
| `XxxKinematics` | 机构之间的运动学关系 |
| `XxxGeometry` | 场地的几何判断，放在 `field/` |
| `XxxConstants` | 数值 |

不使用 `Action`、`Strategy`、`Coordinator`、`Monitor` 这类后缀：`Action` 容易和机构层的 `Command` 混淆，另外三个是设计模式的名字，看不出类具体关心什么。每个文件开头用两三行中文说明它做什么，以及在状态机里起什么作用。

## 分工

- **机构回答“怎么动”**：闭环、限位、设备配置，以及“我是否停在指定位置”“是否运动超时”“是否持有物料、物料是否离开、送料是否超时”。这些由机构自己计算，上层只读结果。
- **状态机回答“现在在做哪件事、做完没有、下一步是什么”**：每个周期给三个机构目标，读机构的反馈判断这一步是否完成，按条件转到下一步。它不计算电机输出。
- **两者都不属于的两类内容单独放**：几个机构之间的运动学关系放 `XxxKinematics`；机器人相对场地的位置判断放 `field/XxxGeometry`。

状态机保留的判断只有两条，都是跨机构的：三个机构都到位，这一步才算到位；任何一个机构报超时，整个流程转入停止状态。

## 每个周期

每个状态命令做同一件事，顺序固定：

1. 进入状态时：记录状态和动作键，调用流程登记的进入动作，锁定这一步的数值目标，三个机构的计时清零。
2. 测量：读三个机构的到位结果，推进物料计时，推进可运动时间（被限制住的机构不累计），检查超时。
3. 判断本状态的完成条件。
4. 写目标：调用流程登记的写出前动作，按状态表和限制算出有效目标，写入三个机构，记录日志。

要点：

- 到位查询每个周期都要对三个机构各调用一次，稳定时间只在调用时推进；先各自取值再合并，不要用 `&&` 的短路写法。
- 等待请求的状态和停止状态不检查运动超时。
- 进入状态后的第一个周期不接受按键转移，这样进入前就按住的键不会被当成新按键。
- 请求只排队，等待请求的状态当周期提交；动作中先安全回收，回收完成时再提交。
- 日志字段名保持不变（见[日志契约](../../../../../../docs/reference/logging.md)）。`Superstructure/Reef/*` 由 Coral 流程记录，其余由宿主类记录。

## 怎么改

| 要做的事 | 改哪里 |
| --- | --- |
| 加一个状态 | 状态表加枚举值和目标；流程文件加一行登记和一小块转移、完成条件 |
| 加一条流程 | 新增一个 `XxxGraph.java`，在 `Superstructure.buildRootGraph()` 里登记 |
| 改某个状态的机构目标 | 只改状态表 |
| 改某个状态的转移或完成条件 | 只改流程文件里对应的那一小块 |
| 一个状态的目标随内部阶段变化 | 在登记后用 `targetsFrom` 指定目标来源，目标变化时调 `lockStageTarget()` |
| 一条流程里有跨全部状态的条件 | 用流程登记的六个方法之一登记一次，不要逐个状态登记 |
| 加一个数值 | 放进 `XxxConstants`；机构自己的阈值放进机构的 Config |

## 验证

- 普通测试：`./gradlew spotlessCheck build`。
- 行为不变的重构：用同一批源日志回放，`scripts/wpilog_query.py replay-compare` 的结果与重构前相同。
- 改了流程：跑[标准场景](../../../../../../docs/reference/verification-scenarios.md)，核对状态序列和持料变化。
