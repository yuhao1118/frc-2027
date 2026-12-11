# 验收报告

本 spec 把 `superstructure/` 从 14 个平铺的文件重组为“骨架加赛题”的结构：到位、超时和物料的判断移到机构里，宿主类不再包含具体的业务状态，reef 的几何判断放进 `field/`，并提供三份代码模板。机器人行为、日志字段和手柄键位都没有变化。r4 已实施完成，等待用户验收。

分支：`feature/1778-2025-superstructure`（任务 worktree，只跟踪 `main`，不合入）。基线：`main` 的 `39cc5b6`，任务分支在 `a908a46` 之上继续提交。spec revision：r5。r4 由用户批准；r5 是实施中的修正，见第 3 节，等待确认。

提交：

| 提交 | 内容 |
| --- | --- |
| `2402661` | 已批准的 spec r4 |
| `9235cae` | 机构提供到位、运动超时和物料查询；宿主类改为读取结果，删除 `StageTiming` 和 `MaterialConfirmation` |
| `7cf1b31` | 骨架重组：宿主类不含业务状态，赛题逻辑移到流程、状态表和赛题上下文；合并与改名 |
| `2d5efd0` | 宿主类登记部分的收尾整理 |
| `f3cd6fb` | 三份代码模板、模块规则，以及入口文档的同步 |
| 最后一个提交 | 本报告 |

## 1. 交付内容

| 范围 | 文件 | 改动 |
| --- | --- | --- |
| 机构 | `Elevator`、`Arm`、`Intake` 及各自的 Config | 新增 `atTarget`、`startMotion`、`tickMotion`、`motionTimedOut`；手臂和 intake 另有 `hasPiece`、`pieceCleared`、`feedTimedOut`。阈值放进 Config。电梯和 intake 的构造函数增加时钟参数，和手臂一致 |
| 共用计时 | `subsystems/MotionTimer`（新增） | 三个机构共用的稳定时间和可运动时间计时 |
| 宿主类 | `Superstructure` | 从 974 行的混合类变为根图宿主：状态命令的模板、停止和取消两个状态、全局转移、请求入口和日志。里面没有 `SystemState.CORAL_`、`SystemState.ALGAE_` 开头的业务状态名 |
| 状态表 | `SuperstructureState` | 30 个状态、每个状态的机构目标，新增“出料时机”一列 |
| 流程 | `CoralGraph`、`AlgaeGraph` | 固定为两部分：先是状态表，再是每个状态一小块。reef 侧的锁定、净空限制、定位等待和切换手臂侧从宿主类移到 `CoralGraph` |
| 赛题上下文 | `GameContext`（原 `SelectionState` 和 `HeldPiece`） | 并入选择枚举和方向键请求的映射 |
| 数值 | `SuperstructureConstants`（新增） | 状态表使用的电梯高度，原来放在 `ElevatorConfig` |
| 机构运动学 | `MechanismKinematics`（原 `StageTargetResolver`、`MotionConstrainer`、`ArmElevatorTables`） | 不再包含 reef 的限制 |
| 场地几何 | `field/ReefGeometry`（原 `ReefStrategy`） | reef 近侧、距离门、手臂的转动方向和近距离限制 |
| 删除 | `CoordinatorGraph`、`ActionKey` | 并入 `Superstructure` |
| 调用方 | `RobotContainer`、`ControlBindings`、`HeldGamePieces`、`MaterialSimulation` | 只改构造参数和类型的引用 |
| 测试 | `MechanismKinematicsTest`、`ReefGeometryTest`、三个机构的查询测试 | 两个运动学测试合并，原有用例全部保留；新增 12 个机构查询的用例 |
| 模板与文档 | 三份 `.java.template`、`superstructure/AGENTS.md`、`superstructure-template.md` | 组件表、命名和新增赛题的做法；根 `AGENTS.md`、`README`、`ARCHITECTURE`、`module-template`、`commands-v3-architecture`、子系统 `AGENTS` 同步 |

## 2. 需求对应

| 需求 | 落点 | 结果 |
| --- | --- | --- |
| FR-001 | `superstructure/` 有 6 个必选 Java 文件、可选的 `MechanismKinematics.java` 和 `AGENTS.md`；`field/` 多了 `ReefGeometry.java`。每个类名都能在命名表里找到 | 通过 |
| FR-002 | 三个机构都有到位和运动计时的查询，手臂和 intake 有三项物料查询。`grep -n -E "SystemState\.(CORAL\|ALGAE)_" Superstructure.java` 无输出 | 通过 |
| FR-003 | `CoralGraph`、`AlgaeGraph` 都是状态表加逐状态的小块；机构目标只出现在 `SuperstructureState` | 通过 |
| FR-004 | 51 个根图用例的断言不变并通过；六份源日志回放的结果与重构前相同；六个仿真场景的状态序列相同 | 通过，见第 4 节 |
| FR-005 | 三份模板存在；机构模板与实际的 `ElevatorIOSim`、`ArmIOSim`、`IntakeIOSim` 的写法一致；组件表写进模块规则；入口文档已同步 | 通过 |

## 3. 实施修正（r5，等待确认）

实施中相对 r4 做了下面的修正。前两条改变了 plan 第 6 节的写法，请重点确认。

1. **跨状态的条件由流程登记一次，不逐个状态登记。** r4 计划给每个状态声明三项：进入时做什么、何时等待、对手臂的限制。实施时发现净空限制和定位等待会一直持续到得分链以外的状态，直到安全回收结束；进入状态时的动作在每个状态进入时都要执行，因为离开得分链时要清除 reef 侧的锁定。逐个状态登记要在近三十个状态上重复同一个条件，所以改为流程登记一次：`onStageEnter`、`beforeOutputs`、`freezeWhile`、`limitArmBy`，另有 `reefSideFor`（锁定目标时用哪一侧选手臂的转动方向）和 `recordExtras`（流程记录自己的 `Superstructure/Reef/*` 日志字段）。
2. **单个状态可以指定目标来源。** 登记状态后用 `targetsFrom` 指定，用于两个目标随内部情况变化的状态：启动待机时的空闲状态，以及分三个子阶段的切换手臂侧。
3. **`GameContext` 的范围扩大。** 除了原 `SelectionState` 和 `HeldPiece`，模式、档位、手臂侧这些选择枚举和方向键请求的映射也并入，状态表文件只留状态和目标。`ControlBindings` 因此改用 `GameContext.Dpad`。
4. **电梯设定点移到 `SuperstructureConstants`。** 状态表使用的 19 个电梯高度原来放在 `ElevatorConfig`，注释写明是“上层流程使用的高度”。原来的 20 个里，`PRE_SCORE` 没有任何地方使用，没有保留。
5. **新增一个共用类 `MotionTimer`。** 三个机构的到位和超时计时完全相同，放在 `subsystems/` 下共用，已写进子系统规则的文件表。
6. **intake 到位容差的一个数值差别。** 旧代码的到位容差是字面量 0.122 rad，intake 判断“放下并停稳”用的是配置里的 7°（0.12217 rad）。现在两处统一用配置的 7°，相差 0.00017 rad。这是本次唯一的数值差别；测试、回放和仿真场景都没有出现差异。如果需要严格保留 0.122，可以把它加回 `IntakeConfig`。
7. **机构模板改为分节形式。** 一个模板文件按 Config、IO、真实 IO、仿真 IO、Assembly、机构类分节，对应实际的六类文件。

行数与 plan 的估计有出入：宿主类 833 行（估计约 520），`CoralGraph` 630 行（估计约 360）。原因是登记方法的说明和供测试观测的访问器各占约 150 行。`superstructure/` 合计 2628 行，原来是 2926 行；逻辑没有减少，变化的是组织方式。

## 4. 验证结果

### 4.1 普通测试（macOS）

- `./gradlew spotlessCheck build` 通过，235 个测试全部通过（重构前 223 个，新增 12 个机构查询的用例）。
- `SuperstructureTest` 的 51 个用例只改了类名和类型的引用，断言没有改。
- `MechanismKinematicsTest` 保留了原来两个测试文件的 25 个用例；其中两个 reef 相关的用例改为验证“限制之后的手臂目标原样进入车内限制”，reef 限制本身的用例在 `ReefGeometryTest` 里。

### 4.2 回放

用重构前的六份源日志回放，结果在 `.trae/verification/superstructure-skeleton/`。

| 源日志 | 比较的输出对数 | 一致 | 有分歧的输出 |
| --- | --- | --- | --- |
| 远场 L4 得分 | 145 | 143 | `Console`、`Scheduler/Events` |
| 近 reef L3 得分 | 145 | 143 | 同上 |
| 准备中取消 | 145 | 143 | 同上 |
| 动作中禁用再使能 | 145 | 143 | 同上 |
| 地面取料并转运 | 145 | 143 | 同上 |
| Algae 取料并得分 | 145 | 143 | 同上 |

与重构前的回放结果相同。`Scheduler/Events` 的差别只是 JSON 键的顺序：按 JSON 解析后，六份日志在全部相同的时间戳上事件完全相同。`MaterialFeedSinceSec` 和 `ClearSinceSec` 两个计时的数值与重构前的回放逐样本相同。明细见 `replay-compare.txt` 和 `replay-extra-compare.txt`。

### 4.3 仿真

用重构前的六个场景重新运行，日志和状态序列在 `.trae/verification/superstructure-skeleton/`。六个场景都通过，状态与持料归属的变化序列与重构前的同名日志逐项相同，见 `sim-sequence-compare.txt`。

| 场景 | 状态与持料的变化次数 | 与重构前 |
| --- | --- | --- |
| 远场 L4 得分 | 10 | 相同 |
| 近 reef L3 得分 | 10 | 相同 |
| 准备中取消 | 7 | 相同 |
| 动作中禁用再使能 | 9 | 相同 |
| 地面取料并转运 | 12 | 相同 |
| Algae 取料并得分 | 10 | 相同 |

AdvantageScope 的截图在 `screenshots/`，取自“地面取料并转运”的新日志：

| 截图 | 内容 |
| --- | --- |
| `handoff-coral_in_intake.png` | 3033241.6 秒，Coral 夹在 intake 的两根滚筒之间，与滚筒平行 |
| `handoff-coral_on_arm.png` | 3033243.2 秒，Coral 在手臂的两组滚筒之间 |
| `handoff-coral_scored.png` | 3033246.9 秒，得分后 `GamePieces/Coral` 没有值 |
| `handoff-state-timeline.png` | `SystemState` 和 `HeldPiece` 的时间线 |

## 5. 未验证项

- 实车、Windows 和 Linux。
- 新赛题下的实际接入。模板和模块规则只用 2025 赛题验证过。
- 实施修正第 6 条的容差差别只在测试、回放和仿真场景里没有出现差异，没有做过专门的临界测试。

## 6. 证据位置

`.trae/verification/superstructure-skeleton/`（不入 Git）：

- `v3-*.wpilog` 是六份源日志的副本，`v3-*_replayed.wpilog` 是重构后的回放日志。
- `skel-*.wpilog` 是六个仿真场景的新日志，`skel-*-events.json` 是场景脚本记录的事件。
- `stage-a-replay-compare.txt` 是机构查询这一步单独的回放结果，其余对照结果见第 4 节列出的文件。
- `screenshots/` 是 AdvantageScope 的四张截图。
