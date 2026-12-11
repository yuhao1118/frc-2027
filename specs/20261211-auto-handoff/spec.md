# 自动转运 Lite Spec

日期：2026-12-11；Revision：r1；状态：已实施，待用户验收。
用户确认：用户在骨架验收后指示「可以，把 handoff 做完」，同意按此前说明的方案实施；本版文档写完后直接实施，结果见第 5 节。
关联 spec：[上层流程骨架](../20261210-superstructure-skeleton/spec.md)（转运链所在的文件结构）。

## 1. 需求与边界

**问题**：intake 确认有料之后，转运链仍然要求动作键一直按住。松开 RT（或源站取料的 Y）会把状态打回等待状态，Coral 留在 intake 上，要再按一次 LT 才继续转运。

**目标**：intake 确认有料后自动完成转运，Coral 到手臂上再回到等待状态。动作键只在取料这一步需要按住。

**不做**：不改机构和状态表里的目标；不改臂源站取料（A 键）、L1 的反转转运、得分链和 Algae 流程；不改日志字段名。

## 2. 现状与方案

### 现状

转运链在 [CoralGraph.java](../../src/main/java/frc/robot/superstructure/CoralGraph.java)，状态和目标在 [SuperstructureState.java](../../src/main/java/frc/robot/superstructure/SuperstructureState.java)。

| 状态 | 动作键 | 完成条件 | 松键出口 |
| --- | --- | --- | --- |
| `CORAL_GROUND_INTAKE` | RT | RT 按住、intake 放稳、确认有料 | 松开 RT 回等待状态 |
| `CORAL_SOURCE_INTAKE` | Y | Y 按住、确认有料 | 松开 Y 回等待状态 |
| `CORAL_PRE_HANDOFF` | RT | RT 按住并且到位 | 松开 RT 回等待状态 |
| `CORAL_PRE_TRANSFER` | 沿用进入前的键 | 键按住并且到位 | 松键回等待状态 |
| `CORAL_HANDOFF` | 沿用进入前的键 | 键按住、到位、手臂确认有料 | 松键回等待状态 |

### 1778 的做法

仓库 <https://github.com/FIRST1778/2025-Robot-Code-Public>，commit `217cfdb6589dd6054423131d7f218d7c9b74bc71`，文件 `src/main/java/org/chillout1778/subsystems/`：

| 位置 | 规则 |
| --- | --- |
| `Superstructure.kt` 第 215 行 | `SourceIntake → Rest`：松开按键**或** `Intake.hasCoral` |
| `Superstructure.kt` 第 231 行 | `Rest → PreHandoff`：`Intake.hasCoral`，与按键无关 |
| `Superstructure.kt` 第 235、236 行 | `PreHandoff → Handoff` 看到位；`Handoff → Rest` 看 `Arm.hasObject` |
| `Intake.kt` 第 37–48 行 | intake 有料就抬起，没有料才看是否还要取料 |

采纳：转运由“intake 确认有料”触发，之后不再看动作键。本工程比 1778 多一个显式的地面取料状态，所以保留现有状态序列 `GROUND_INTAKE → PRE_HANDOFF → HANDOFF → 等待状态`，只去掉转运链对按键的依赖。

### 方案

只改 `CoralGraph.java` 里取料和转运这五个状态：

| 状态 | 动作键 | 完成条件 | 松键出口 |
| --- | --- | --- | --- |
| `CORAL_GROUND_INTAKE` | RT（不变） | intake 放稳、确认有料 | 松开 RT **并且** intake 没有检测到 Coral |
| `CORAL_SOURCE_INTAKE` | Y（不变） | 确认有料 | 松开 Y **并且** intake 没有检测到 Coral |
| `CORAL_PRE_HANDOFF` | 无 | 到位 | 无 |
| `CORAL_PRE_TRANSFER` | 无 | 到位 | 无 |
| `CORAL_HANDOFF` | 无 | 到位、手臂确认有料 | 无 |

三点说明：

- 松键出口加上“intake 没有检测到 Coral”。松键时 intake 可能已经检测到 Coral、但还没有放稳确认，这时留在取料状态，放稳确认后自动转运，不会因为早松了一下键就丢掉这次取料。intake 有料却一直放不稳时，流程停在取料状态，直到放稳或运动超时。
- 转运途中要停下来用取消键（B）或切换请求（X、方向键），它们照旧先安全回收；Coral 留在 intake 上时，按 LT 仍从 `PRE_TRANSFER` 续转运。
- `CORAL_HANDOFF` 完成后的去向不变：按住 LT 且档位不是 L1 时去 `PREPARE_SCORE`，其余回等待状态。

转运链不再沿用动作键之后，宿主类里的 `ActionKey.CARRIED` 没有使用者，一并删除。

**影响**：公共接口没有变化。日志字段名不变；转运链三个状态的 `Superstructure/ActiveHoldKey` 值由 `RT` 或 `LT` 变为 `NONE`。运行模式和设备边界不变。

| ID | 要改变的行为 | 可判定的验收标准 |
| --- | --- | --- |
| FR-001 | 确认有料后自动转运 | 确认有料后松开 RT 或 Y，不按任何键，仍依次经过 `PRE_HANDOFF` 或 `PRE_TRANSFER`、`HANDOFF`，`HeldPiece` 变为 `CORAL_ARM` 后回到 `CORAL_IDLE` |
| FR-002 | 取料状态的松键出口只在 intake 没有检测到 Coral 时生效 | 松键时 intake 没有检测到 Coral：回 `CORAL_IDLE`，持料归属不变。松键时已经检测到 Coral、intake 还没有放稳：留在 `CORAL_GROUND_INTAKE`，放稳确认后进入转运链 |
| FR-003 | 转运完成后可以接着准备得分 | `HANDOFF` 完成时按住 LT 且档位不是 L1：进入 `PREPARE_SCORE`；其余回 `CORAL_IDLE` |
| FR-004 | 一直按住动作键的做法照常可用 | 全程按住 RT 或 Y 时，状态序列与改动前相同；臂源站取料（A）的行为不变 |

## 3. 实施与验证

按 [任务清单](tasks.md) 实施，按 [测试计划](test-plan.md) 验证：

- 普通测试：`./gradlew spotlessCheck build`。
- 仿真：地面取料场景改为“intake 确认有料后松开 J”，核对状态序列和持料变化。
- 回放：新场景的源日志回放后与源日志对照；不经过转运链的五个旧场景，结果与改动前相同。

## 4. 修订记录

| Revision | 改变了什么 | 更新了哪些文档 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版：转运链不看动作键，取料的松键出口加“intake 没有检测到 Coral” | spec、tasks、test-plan | 用户指示「可以，把 handoff 做完」 |

## 5. 最终结果

最终行为与第 2 节的方案一致。分支 `feature/1778-2025-superstructure`，任务 worktree，改动前的顶端是 `33ff0fb`；没有合入，也没有推送。

| 文件 | 改动 |
| --- | --- |
| `CoralGraph.java` | 取料和转运五个状态的动作键、完成条件、松键出口 |
| `Superstructure.java` | 删除 `ActionKey.CARRIED` |
| `SuperstructureTest.java` | 三个用例按新行为改写，其中一个是新增的 |
| `docs/reference/templates/Flow.java.template` | 取料状态的松键出口和完成条件的示例 |
| `README.md`、`docs/reference/verification-scenarios.md` | 操作说明；新增“地面取料自动转运”仿真场景 |

实施中确认了一点：状态命令完成的那个周期按完成转移，所以“检测到 Coral 和松键落在同一个周期”不需要额外处理。松键出口的条件用在另一种情况：松键时已经检测到 Coral，intake 还没有放稳。

**验证结果**（macOS）：

- 普通测试：`./gradlew spotlessCheck build` 通过，236 个测试全部通过，改动前是 235 个。把松键出口临时改回“只看松键”后，`releaseRTWithCoralDetectedStillTransfers` 失败，状态回到等待状态。
- 仿真：地面取料场景在确认有料后松开 J，转运自动完成。

| 时刻（秒） | 事件 |
| --- | --- |
| 3070159.814 – 3070160.404 | J（RT）按住，状态是 `CORAL_GROUND_INTAKE` |
| 3070160.364 | 进入 `CORAL_PRE_HANDOFF`，`HeldPiece=CORAL_INTAKE` |
| 3070160.404 | 松开 J |
| 3070161.104 – 3070161.774 | `CORAL_HANDOFF`，这段时间没有按任何动作键 |
| 3070161.774 | `HeldPiece=CORAL_ARM`，回到 `CORAL_IDLE` |

`ActiveHoldKey` 只在 `CORAL_GROUND_INTAKE` 期间是 `RT`，转运期间是 `NONE`。

- 回放：

| 源日志 | `replay-compare` | 按时间逐段对照 |
| --- | --- | --- |
| 这次新录的地面取料日志 | 145 对中 143 对一致 | 不同的只有 `Console` 和 `Scheduler/Events` |
| 改动前的地面取料日志（全程按住 J） | 145 对中 143 对一致 | 另有 `ActiveHoldKey` 在 1.419 秒内取值不同：源日志是 `RT`，回放是 `NONE` |
| 改动前的另外五份日志 | 四份 143 对一致，近 reef L3 那份 144 对一致 | 相同 |

`Scheduler/Events` 的不同只是 JSON 键的顺序，解析后没有差别。改动前地面取料日志的状态和持料序列，在回放里没有变化。

`replay-compare` 只比较时间戳相同的样本，变化时刻不同的字段不会被标出，所以另外用临时脚本按时间逐段比较了全部字段，结果在证据目录的 `replay-step-compare.txt`。

- AdvantageScope 截图在 `screenshots/`。截图的时间轴是相对时间，日志起点是 3070156.30 秒。

| 截图 | 时刻（秒） | 内容 |
| --- | --- | --- |
| `handoff-timeline.png` | 约 3070159.3 – 3070162.5 | `Driver/Rt`、`SystemState`、`HeldPiece` 三条时间线。光标在 3070161.4 秒：`CORAL_HANDOFF`、`CORAL_INTAKE`，RT 没有按住 |
| `handoff-coral_in_intake.png` | 3070160.40 | Coral 在 intake 的滚筒之间，J 仍按住 |
| `handoff-coral_in_handoff.png` | 3070161.40 | 转运中：手臂转到 intake 上方，Coral 仍显示在 intake 上 |
| `handoff-coral_on_arm.png` | 3070162.37 | Coral 在手臂的滚筒之间，已回到等待状态 |
| `handoff-joysticks.png` | 3070161.40 | 手柄视图，没有任何按键 |
| `handoff-joysticks-rt-held.png` | 3070160.30 | 对照：RT 按住 |

**未验证**：

- 实车、Windows 和 Linux。
- 源站取料（I）的自动转运只在普通测试里验证，没有单独跑仿真。
- intake 有料却一直放不稳时松键：只验证了松键后留在取料状态，没有验证之后的运动超时。

**证据位置**：`.trae/verification/auto-handoff/`（不入 Git）。`handoff.wpilog` 是新录的仿真日志，`old-*.wpilog` 是改动前六份源日志的副本，`*_replayed.wpilog` 是回放日志，三份 `replay-*.txt` 是对照结果。
