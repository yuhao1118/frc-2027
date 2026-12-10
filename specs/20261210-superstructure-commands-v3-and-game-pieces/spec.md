# 1778 上层流程迁移到 Commands v3 与道具可视化 Full Spec

日期：2026-12-10；Revision：r1；状态：approved。
用户确认：r1 已获批准，原话“好的，按这个方案开始实施”。第 5 节列出的四项取舍此前已在对话中确定。
关联：沿用 main 上两份已完成 spec 的结论，[Commands v3 架构](../20261209-commands-v3-architecture/spec.md) 与 [道具可视化](../20261207-game-piece-visualizer/spec.md)。被迁移的流程逻辑来自 [reef 感知得分](../20261208-reef-aware-coral-and-arm-wheels/spec.md)，其 r2 已获批准。

## 1. 背景与目标

任务分支 `feature/1778-2025-superstructure` 有完整的 1778 上层流程：Coral 与 Algae 共 30 个状态，含 reef 感知选侧、净空钳制、物料确认和故障恢复。它的宿主仍是 Commands v2，比 `main` 落后 8 个提交。`main` 已迁到 Commands v3，重写了电梯，并加入了 `GamePieceVisualizer`。

本任务做三件事：

1. 把分支的两个提交变基到 `main`。
2. 在控制逻辑不变的前提下，把上层流程、机构层和 OpMode 改写到 Commands v3 的结构。
3. 接入道具可视化，示意取 Coral、转运和吐 Coral 等交互。

控制逻辑不变指以下各项与迁移前一致：状态及迁移条件与判定顺序、阶段目标、到位与超时判定、物料确认、reef 钳制、取消与故障恢复。

明确不做：

- 不改手柄键位。这个 worktree 只跟踪 `main`，不打算合入，键位沿用现有布局。
- 不为 `main` 上的保向、对位和车体坐标切换安排按键。
- 不做道具的物理、计分和场地拾取。道具释放后直接消失。
- 不做实车验收。

## 2. 现状与调研

两边各自都能编译，但合在一起不能：`CommandsV2.json` 与 `CommandsV3.json` 互相冲突，变基后必须一次切到 v3。

| 方面 | 任务分支 | main |
| --- | --- | --- |
| 调度框架 | `org.wpilib.command2`，30 个文件引用 | 只用 `org.wpilib.command3`，依赖里只保留 `CommandsV3.json` |
| 上层流程 | `subsystems/superstructure/`，每周期调用 `update()` 推进 30 个状态 | `superstructure/Superstructure.java`，电梯上、下请求的演示根图 |
| 宿主 | `TeleopSuperstructureCommand` 占用三个机构并调用 `update()` | OpMode 调用 `buildRootGraph()`，由调度器执行根图 |
| 机构 | 电梯、手臂、intake 继承 `SubsystemBase`，流程末尾调用各机构的 `updateControl()` | 电梯实现 `Mechanism`，`moveTo`、`stop` 返回 `Command` |
| 手柄输入 | `DriverControls` 每周期生成 17 个布尔的快照，流程直接读取 | `DriverControls` 提供布尔查询，绑定写成 `Trigger` |
| 道具可视化 | 无 | `GamePieceVisualizer` 已有，未注册任何来源 |
| 机器人可视化 | 9 项组件随手臂和 intake 的角度转动 | 9 项组件，手臂和 intake 固定在收起位 |

试合并有 19 个冲突文件。清单、官方文档依据和框架行为见[调研](research.md)。

## 3. 拟议方案

### 3.1 变基

分支的两个提交变基到 `main` 的当前提交。冲突按“公共结构取 `main`，流程内容取分支”处理。

| 冲突部分 | 取舍 |
| --- | --- |
| 电梯的 6 个文件 | 用 `main` 重写后的电梯，补回流程需要的 20 个高度常量 |
| `RobotContainer`、`DriverControls`、`DriverIOGamepad` | 用 `main` 的组合根和联盟入口，加入分支的机构装配和机构按键字段 |
| `RobotVisualizer` 及其测试 | 用 `main` 的装配基准，保留分支中随角度转动的计算 |
| `FakeElevatorIO`、`RobotContainerTest`、已删除的 `ElevatorStateMachineTest` | 跟随 `main` 的电梯接口 |
| 5 份文档 | 以 `main` 的结构为底，保留分支里仍然成立的内容 |

变基后的两个提交单独取出时不能编译，因为它们带着 v2 代码，却只有 v3 依赖。迁移提交紧随其后，恢复构建。

### 3.2 分层

| 层 | 迁移后的职责 | 位置 |
| --- | --- | --- |
| 机构 | 资源身份；读输入并记录；提供只读查询和目标写入；禁用时停车 | `subsystems/elevator`、`arm`、`intake` |
| 上层流程 | 持有依赖和长期上下文；在 `buildRootGraph()` 里定义 30 个状态和全部转移 | `superstructure/` |
| 输入 | 每周期记录一次手柄快照，提供各按键的 `Trigger` | `controls/` |
| 绑定 | 默认驾驶，以及带取值的请求按键的绑定 | `controls/ControlBindings` |
| OpMode | 调度根图，`end` 时取消本次的根图 | `opmode/RobotOpMode` 及其子类 |

### 3.3 根图与转移

上层流程只有一张根图。原来的 30 个 `SystemState` 各对应根图的一个状态。状态绑定的命令占用电梯、手臂和 intake，执行该状态的持续动作：解析阶段目标、每周期的净空钳制、滚筒输出、计时与物料更新、日志。

转移全部声明在根图里，分三类：

- **按键转移**：手柄按键作为转移条件，例如松开动作键回 Idle、按住 LT 时再按 RB 进入得分。
- **完成转移**：到位、物料确认等条件成立时，状态的命令结束，根图在那一刻选择下一状态。转入时要做的动作写在命令结束之前，例如设置物料归属。
- **全局转移**：取消、切换模式、切换手臂侧和故障从所有动作状态出发，用 `switchFromAny()` 声明。

判定顺序与迁移前一致：取消、切换模式、切侧在前，松键其次，推进条件最后。官方规定同一周期内多条转移同时成立时先声明的生效，根图因此按这个顺序声明。

30 个状态的出口逐一列在[实施计划](plan.md)的对照表里，它是核对“控制逻辑不变”的依据。

### 3.4 输入模型

手柄输入按 Commands v3 官方教程的做法，通过 `Trigger` 进入根图。上层流程不再逐周期读取一个输入快照。

| 输入 | 进入流程的方式 |
| --- | --- |
| 动作键 RT、A、Y、LT、RB 的按下、松开和按住 | 直接作为根图的转移条件 |
| B 取消 | 全局转移，从所有动作状态到取消状态 |
| X 切换模式、方向键选档位或目标 | 用 `Trigger.onTrue` 绑定调用 `Superstructure` 的请求方法；流程在 Idle 中让它立即生效，或在取消回收后提交 |

`Trigger` 读取的仍是每周期记录一次的手柄快照，回放时按同一份输入重算。

### 3.5 机构层

三个机构实现 `Mechanism`，不再继承 `SubsystemBase`。硬件访问只在 IO 里。手臂和 intake 的仿真 IO 继续继承真实 IO，只模拟物理。

电梯以 `main` 的重写版本为基础，去掉演示根图专用的请求入口。三个机构每周期的目标是联合决定的，净空钳制同时约束三个轴，因此上层流程的状态命令同时占用三个机构，并在每周期结束时写入三机构的目标。机构为此提供目标写入方法。

### 3.6 禁用、故障与重新使能

- **禁用**：框架取消根图，机构在 `modeChanged` 中停车，输出为零。
- **重新使能**：根图从停止状态开始。三机构零输出，等所有动作键松开并出现新请求后回到 Idle，与迁移前的故障恢复一致。
- **自动模式**：根图停在停止状态，不响应请求，与迁移前机构在自动模式下没有控制输出一致。
- **首次使能**：待机时手臂保持竖直向上，第一次机构动作后清除。
- **状态交接**：相邻状态交接时三机构的目标连续，不停输出；只有根图整体被取消才停车。

### 3.7 道具交互

道具显示由物料归属决定，挂点由已记录的机构角度和电梯高度算出。

| 时机 | 归属 | 显示 |
| --- | --- | --- |
| 地面取料或源站取料确认 | `CORAL_INTAKE` | Coral 夹在 intake 的两个滚筒之间，随 intake 翻转 |
| 转运确认 | `CORAL_ARM` | Coral 从 intake 转到手臂两组轮子之间，随后随手臂摆动和电梯升降 |
| 臂源站取料确认 | `CORAL_ARM` | Coral 直接出现在手臂两组轮子之间 |
| 得分或 L1 吐料确认无料 | `NONE` | Coral 直接消失 |
| Algae 取料确认 | `ALGAE_ARM` | Algae 出现在手臂两组轮子之间 |
| Algae 得分确认无料 | `NONE` | Algae 直接消失 |

取消和故障不单独处理：归属保留时道具继续跟随，归属清空时消失。

发布两组字段 `GamePieces/Coral` 和 `GamePieces/Algae`，无道具时发空数组。SIM 与 REPLAY 走同一条计算路径。`GamePieceVisualizer` 本身不改。

### 3.8 日志与配置

- `Superstructure/*` 的字段集合不变，包括 `SystemState`、`HeldPiece`、`StageTarget/*` 和 `Reef/*`。`main` 演示根图的 `Superstructure/State` 随演示一起删除。
- 新增 `GamePieces/Coral` 和 `GamePieces/Algae`。
- `Robot/Components` 仍为 9 项，随手臂和 intake 的角度转动。
- 手柄键位与当前 README 的键位表一致。

### 3.9 不变的部分

定位、视觉、灯效、底盘命令、自动路线和 REPLAY 管线不变。电梯、手臂、intake 的 Config、Assembly 和 IO 结构不变，只有电梯的实现改为以 `main` 的版本为基础。依赖以 `main` 为准。

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | 变基到 `main` | 分支的两个提交位于 `main` 当前提交之上；依赖里只有 `CommandsV3.json`；`src` 中没有 `org.wpilib.command2` | `git log`、`grep`、`./gradlew build` |
| FR-002 | 机构层 | 电梯、手臂、intake 实现 `Mechanism`，没有 `SubsystemBase`；手臂和 intake 的仿真 IO 仍继承真实 IO | 代码审读、`./gradlew build` |
| FR-003 | 唯一根图 | 上层流程只在 `Superstructure.buildRootGraph()` 定义；`TeleopSuperstructureCommand`、`CoralStageMachine`、`AlgaeStageMachine` 已删除 | 代码审读 |
| FR-004 | 控制逻辑不变 | `SuperstructureTest` 现有的 37 个场景迁移后全部通过；30 个状态的出口与对照表一致 | test-plan 的根图行为测试 |
| FR-005 | 输入模型 | 按键只通过 `Trigger` 和请求方法进入流程；流程中没有逐周期读取的输入快照 | 代码审读、行为测试 |
| FR-006 | OpMode 生命周期 | 遥控和自动都经 `RobotOpMode` 调度根图；`end` 只取消本次的根图 | 代码审读、禁用恢复测试 |
| FR-007 | 禁用与重新使能 | 禁用时三机构零输出；重新使能后，按键全部松开并出现新请求之前保持零输出；首次使能的手臂待机规则不变 | 行为测试、仿真、回放 |
| FR-008 | 状态交接 | 相邻状态交接时电梯和手臂的目标连续，没有零输出的周期 | 行为测试 |
| FR-009 | 日志契约 | `Superstructure/*` 的字段集合不变；源日志与回放日志的同名字段一致 | 日志对照、REPLAY |
| FR-010 | 道具交互 | 按 3.7 的六个时机出现、转移和消失；无道具时发空数组 | 单元测试、仿真、回放 |
| FR-011 | 手柄键位 | 机构按键与 README 键位表一致；`main` 演示根图的方向键绑定已移除 | 代码审读、仿真场景 |
| FR-012 | 文档同步 | README、ARCHITECTURE、AGENTS 和 `docs/reference` 下的三份文档描述迁移后的结构 | 文档审读 |

## 5. 实施与未决问题

用户已确定的四项取舍：

| 事项 | 用户决定 | 落点 |
| --- | --- | --- |
| 得分后道具的去向 | 直接消失 | 3.7 |
| 合并方式 | 分支的两个提交变基到 `main` | 3.1 |
| 输入模型 | 按 Commands v3 官方推荐的做法 | 3.4 |
| 手柄键位 | 沿用当前 worktree 的键位。这个 worktree 只跟踪 `main`，允许与 `main` 有差异 | 3.8 |

以下两点是本 spec 提出的设计，与 `main` 现有做法不同，review 时请重点看：

- **机构层提供每周期的目标写入方法**，而不是为每个动作提供返回 `Command` 的工厂方法。三个轴的目标每周期联合决定，按动作拆成单个机构的命令做不到这一点。
- **上层流程按模式拆成 Coral、Algae、协调三组文件**，共同组成一张根图。根图有 30 个状态和上百条转移，写在一个文件里不便阅读。

实施时要确认的一项框架行为：状态转移后，新状态的命令从哪个周期开始执行。它决定相邻状态的交接是否隔着一个周期。

一项来自框架源码的约束：`when` 条件的上升沿记忆在离开状态后不会复位，所以每条按键转移的条件在进入状态时都必须为假。处理办法写在实施计划里，并由故障恢复的场景验证。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版 | spec、plan、research、tasks、test-plan | 用户批准 r1，原话“好的，按这个方案开始实施” |

目标、范围、行为、验收或关键方案变化时，先更新并 review 修订版。完成后把最终行为和实际验收写入[报告](report.md)。
