# 上层流程骨架与赛题组织 Full Spec

日期：2026-12-10；Revision：r5；状态：implemented，等待验收。
用户确认：r4 已确认（2026-12-11，「可以，开始执行」）。r5 是实施中的修正，随验收报告提交确认。此前 r1 到 r3 的答复见第 6 节。
关联 spec：[Commands v3 迁移与道具可视化](../20261210-superstructure-commands-v3-and-game-pieces/spec.md)，本任务重组它交付的 `superstructure/`；[Commands v3 目标架构](../../docs/reference/commands-v3-architecture.md)，根图与机构的分层规则沿用。自动转运的调整排在本任务验收之后。

## 1. 背景与目标

**状态机的核心目的。** 上层状态机把业务语义和实际动作分开：

- 机构回答“怎么动”：闭环、限位、设备配置。
- 状态机回答“现在在做哪件事、做完没有、下一步是什么”。它不计算电机输出，每个周期只做三件事：给三个机构目标，读机构反馈判断这一步是否完成，按条件转到下一步。
- 有两类内容两边都不属于。一是这台机器人几个机构之间的运动学关系，例如手臂转到某个角度之前电梯必须先高于某个高度；二是机器人相对场地的位置，例如离 reef 多远。它们分别由机器人结构和场地决定，和具体流程无关。

**现状的问题。** `superstructure/` 有 14 个 Java 文件、2926 行：

- 名字看不出在状态机里的作用。五个文件名读起来互不相干，实际只对应两件事：判断这一步是否完成，以及按运动学关系把目标下发给三个机构。
- 状态机管了机构的事。到位判断、运动超时、物料确认的计算写在状态机这一侧，而这些都是单个机构自己的状态。
- 没有分组。骨架、机器人结构和 2025 赛题的代码平铺在一起。
- 宿主类混合了两类代码。`Superstructure.java` 有 974 行，其中 reef 感知、切换手臂侧、出料时机是 2025 赛题的内容。
- 一个状态的定义分散在四处。
- 没有约束文件怎么增加，也没有代码模板。机构有 `docs/reference/templates/Mechanism.java.template`，上层流程没有；而且机构模板和实际代码有出入，见第 2 节。

**目标。**

1. 模板明确规定上层流程由哪些文件组成，每个角色有几个文件，哪些是必选、哪些是可选。
2. 到位、超时、物料确认由机构自己计算，状态机只读取结果。规则和现在完全相同。
3. reef 的几何判断放进 `field/` 包，状态机只使用它的结果。
4. 文件按角色命名并合并，赛题代码移出宿主类。
5. 提供代码模板：机构的标准能力、状态表、流程文件。
6. 机器人行为不变。

**不做的事。**

- 不设赛题接口，不加检查依赖方向的测试。
- 不改日志字段、请求方式、手柄键位和任何判断规则。
- 不改上层流程的业务规则。intake 有料后自动转运的调整在本任务验收后单独进行。

## 2. 现状与调研

`superstructure/` 现在有 14 个 Java 文件。下面按实际职责分组展示；磁盘上它们混排在一个包里，以“│”开头带文字的行是分组说明。

```text
superstructure/
│
│  骨架：运行根图
├── Superstructure.java          974 行  根图宿主。混进了 reef 感知、切换手臂侧和出料时机
├── CoordinatorGraph.java         73 行  停止、取消和全局转移。混进了切换手臂侧
├── ActionKey.java                16 行  动作键的身份
│
│  判断这一步是否完成，现在写在状态机这一侧
├── StageTiming.java             153 行  到位判定、运动计时、超时
├── MaterialConfirmation.java    104 行  物料计时和确认
│
│  机器人结构：手臂、电梯、intake 之间的运动学关系
├── StageTargetResolver.java     110 行  进入状态时算出数值目标
├── MotionConstrainer.java       109 行  每周期按实测位置限制目标
├── ArmElevatorTables.java        94 行  手臂角度和电梯高度的对应表
│
│  赛题：2025 的业务语义
├── SuperstructureState.java    417 行  30 个状态和每个状态的机构目标
├── CoralGraph.java              281 行  Coral 流程
├── AlgaeGraph.java              204 行  Algae 流程
├── SelectionState.java          197 行  选择、持料归属、排队的请求
├── HeldPiece.java                11 行  持料归属的枚举
└── ReefStrategy.java           183 行  reef 近侧、净空、距离门
```

**机构已经自带一部分判断。** 电梯每周期比较自己的位置和下发的目标，结果记录为 `Elevator/AtGoal`；手臂用电流判断是否持有物料，intake 用对射传感器判断是否有 Coral。状态机这一侧的到位、超时、物料确认，是在这些结果之上又写了一遍。

**现有的机构模板和实际代码有三处不同。** [Mechanism.java.template](../../docs/reference/templates/Mechanism.java.template) 写于 Commands v3 迁移时：

- 模板里的仿真 IO 直接实现接口，是一个简单的示意；实际的 `ArmIOSim`、`IntakeIOSim`、`ElevatorIOSim` 继承各自的 Phoenix IO，只模拟机构物理。
- 模板用返回 `Command` 的工厂方法提供动作；实际的手臂和 intake 提供的是写入目标的 `applyGoal`，因为它们的目标要和电梯一起决定。
- 模板没有到位、超时、物料这几项查询，实际代码里也没有。

强队都用很少的几类文件组织上层流程，调研细节见 [调研记录](research.md)。

## 3. 拟议方案

### 3.1 必选和可选的组件

上层流程由固定角色的文件组成。角色的数量是约束，不在这个表里的角色不新增文件。

| 角色 | 文件 | 数量 | 什么时候需要 |
| --- | --- | --- | --- |
| 根图宿主 | `Superstructure.java` | 1，必选 | 总是 |
| 状态表 | `XxxState.java` | 1，必选 | 总是 |
| 流程 | `XxxGraph.java` | 1 个或多个，必选 | 每条业务流程一个 |
| 赛题上下文 | `XxxContext.java` | 1，必选 | 总是 |
| 数值 | `XxxConstants.java` | 1，必选 | 总是 |
| 机构运动学 | `XxxKinematics.java` | 0 或 1，可选 | 机构的运动会互相干涉时 |
| 场地几何 | `field/XxxGeometry.java` | 0 个或多个，可选 | 需要按机器人在场地上的位置做判断时 |
| 模块规则 | `AGENTS.md` | 1，必选 | 总是 |

动作键和状态角色这两个小枚举写在 `Superstructure.java` 里，不单独成文件。需要新的角色时，先修改本节的表和模块规则，说明它的职责和数量，再新增文件。

### 3.2 目录与职责

```text
superstructure/                       上层流程，6 个必选文件加 1 个可选文件
│
│  骨架：运行根图。新赛题时不用改
├── AGENTS.md                      模块规则：组件表、命名规范、新增赛题的做法
├── Superstructure.java            根图宿主：状态命令的模板、停止和取消两个状态、全局转移、请求入口、日志
│
│  机器人结构：可选。这台机器人的手臂、电梯、intake 会互相干涉，所以有
├── MechanismKinematics.java       进入状态时算出数值目标，每周期按实测位置限制目标
│
│  赛题：2025 的业务语义。新赛题时重写这一组
├── SuperstructureState.java        状态表：30 个状态、每个状态的机构目标、出料时机
├── CoralGraph.java                Coral 流程，含切换手臂侧和 reef 侧的锁定
├── AlgaeGraph.java                Algae 流程
├── GameContext.java               选择、持料归属、排队的请求
└── SuperstructureConstants.java   全部数值

field/
└── ReefGeometry.java              可选：reef 的几何判断，纯函数
```

磁盘上 `superstructure/` 仍然是一个包，分组只用于说明职责。

现有代码的去向：

| 现在 | 改动后 |
| --- | --- |
| `StageTiming` 的到位判定 | 机构：三个机构各自判断是否停在指定位置 |
| `StageTiming` 的运动计时和超时 | 机构负责计时和比较，规则不变；宿主类提供目标和“是否被限制住” |
| `MaterialConfirmation` | 机构：手臂和 intake 各自判断物料 |
| `StageTargetResolver`、`MotionConstrainer`、`ArmElevatorTables` | 合并为 `MechanismKinematics` |
| `ReefStrategy` 的几何计算 | `field/ReefGeometry` |
| 宿主类里的 reef 感知 | `CoralGraph` |
| `SelectionState`、`HeldPiece` | 合并为 `GameContext` |
| `ActionKey`；`CoordinatorGraph` 的停止、取消和全局转移 | 并入 `Superstructure` |
| `CoordinatorGraph` 和 `Superstructure` 的切换手臂侧 | `CoralGraph` |
| `Superstructure` 的出料滚筒规则 | 状态表里的“出料时机”一列 |
| 散落在各类里的数值 | `SuperstructureConstants` |

### 3.3 机构负责到位、超时和物料的计算

每个机构在写入目标之外提供固定的查询：

| 查询 | 回答的问题 | 规则 |
| --- | --- | --- |
| 到位 | 我是否停在指定位置 | 位置在容差内、速度低于稳定阈值，并保持 0.15 秒 |
| 运动超时 | 我是否没有到位，并且可运动时间超过时限 | 和现在相同：电梯 4 秒、手臂 3 秒、intake 2 秒；被限制住的机构不累计时间 |
| 持有物料 | 是否确认手里有物料 | 和现在相同 |
| 物料离开 | 是否确认物料已经离开 | 和现在相同 |
| 送料超时 | 持续送料是否超过时限，物料状态还没有变化 | 和现在相同：2 秒，清障不计 |

运动超时需要两样机构自己不知道的信息，仍然由宿主类提供：这一步的目标，以及机构当前是否被限制住。被限制住的原因有两种，都来自对目标的限制：等待定位时三个机构都被限制；手臂的目标被场地限制改变时，手臂以及因此到不了目标高度的电梯被限制。

状态机保留的判断只有两条，都是跨机构的：三个机构都到位，这一步才算到位；任何一个机构报超时，整个流程转入停止状态。等待请求的状态和停止状态不检查超时，和现在相同。

### 3.4 状态的定义和代码模板

每个流程文件固定为两部分：先是状态表，一行一个状态；然后每个状态一小块，把转移和完成条件写在一起。

一条流程里对全部状态生效的条件，由流程登记一次，不逐个状态登记：进入状态时做什么、每周期写目标之前做什么、什么情况下等待、对手臂目标的限制、锁定目标时使用场地的哪一侧、要额外记录的日志。单个状态的目标不用状态表里的值时，在登记后指定目标来源。

模板有三份，和机构的 `Mechanism.java.template` 并列，放在 `docs/reference/templates/`：

| 模板 | 用途 |
| --- | --- |
| `Mechanism.java.template`（更新） | 和实际代码对齐：仿真 IO 继承真实 IO、用 `applyGoal` 写目标、加上到位、超时和物料的查询 |
| `StateTable.java.template` | 新赛题的状态表怎么写 |
| `Flow.java.template` | 新赛题的一条流程怎么写 |

模板内容见 [实施计划](plan.md) 第 3 到 6 节。

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | 文件按 3.1 节的组件表组成 | `superstructure/` 有 6 个必选 Java 文件、1 个 `MechanismKinematics.java` 和 `AGENTS.md`；`field/` 多一个 `ReefGeometry.java` | test-plan 第 1 节 |
| FR-002 | 机构负责到位、超时和物料的计算 | 三个机构都有到位和运动超时的查询，手臂和 intake 有三项物料查询；`Superstructure.java` 里没有这些计算，也没有 `SystemState.CORAL_`、`SystemState.ALGAE_` 开头的业务状态名 | test-plan 第 1、2 节 |
| FR-003 | 状态的定义集中 | 每个流程文件都是状态表加逐状态的小块；机构目标只出现在 `SuperstructureState` | test-plan 第 1 节 |
| FR-004 | 行为不变 | 根图的全部用例断言不变并通过；六个源日志回放后与源日志一致的对数和重构前相同；六个仿真场景的状态序列不变 | test-plan 第 2 到 4 节 |
| FR-005 | 代码模板和文档 | 三份模板存在，机构模板和实际代码一致；组件表和新增文件的约束写进模块规则；根 `AGENTS.md`、`README`、`ARCHITECTURE` 和机构模板说明同步 | test-plan 第 1 节 |

## 5. 实施与未决问题

按 [任务清单](tasks.md) 和 [测试计划](test-plan.md) 实施。r4 已确认，没有未决问题。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版：用 `Season` 接口隔离骨架和赛题 | spec、plan、research、tasks、test-plan | 两个选择题已答复：不设接口，不加依赖检查 |
| r2 | 不设接口，仍然是一个包 | spec、plan、tasks、test-plan | 三条评论：到位判定为什么不在机构；“机器人协调”看不懂；Strategy 和 Coordinator 的命名不清晰 |
| r3 | 到位、超时、物料确认移到机构；改名 `MechanismKinematics` 和 `ReefGeometry`；增加三份代码模板；机构模板和实际代码对齐 | spec、plan、research、tasks、test-plan | 三条评论：`MechanismKinematics` 应为可选；运动超时遵循原来的规则；模板要标明必选组件并约束新增文件 |
| r4 | 按评论修订：增加必选和可选的组件表；运动超时保持原来的规则，由机构计时和比较、宿主类提供目标和是否被限制；不再有行为差别 | spec、plan、tasks、test-plan | 已确认（2026-12-11，「可以，开始执行」） |
| r5 | 实施修正：跨状态的条件改为由流程登记一次（原计划逐状态声明三项），并允许单个状态指定目标来源。原因见 plan 第 6 节 | spec、plan | 实施修正，等待验收确认 |
