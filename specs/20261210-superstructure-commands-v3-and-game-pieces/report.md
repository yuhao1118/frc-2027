# 验收报告

本 spec 把任务分支的两个提交变基到 `main`，把 1778 上层流程迁到 Commands v3 根图，并接入持料道具的可视化。r1 已实施完成，等待用户验收。

分支：`feature/1778-2025-superstructure`（任务 worktree，只跟踪 `main`，不合入）。基线：`main` 的 `ad37a76`。spec revision：r1。

提交：

| 提交 | 内容 |
| --- | --- |
| `797fa97`、`1fe45cc` | 变基后的原有两个提交。单独取出时不能编译，原因见 plan 3.1 |
| `0bc54c7` | 迁移：机构层、输入层、根图、测试与文档 |
| `7d875aa` | 持料道具可视化 |
| 最后一个提交 | 验收补充的两条测试、测试改名与本报告 |

## 1. 交付内容

| 范围 | 文件 | 改动 |
| --- | --- | --- |
| 机构 | `Elevator`、`Arm`、`Intake` | 实现 `Mechanism`，去掉 `SubsystemBase`；用 `applyGoal` 一次写入目标，替代“写请求再调 `updateControl()`” |
| 上层流程 | `superstructure/Superstructure`、`CoralGraph`、`AlgaeGraph`、`CoordinatorGraph` | `buildRootGraph()` 定义 30 个状态和全部转移；纯逻辑类移到 `superstructure/`，逻辑不变 |
| 输入 | `DriverControls`、`ControlBindings` | 机构按键提供布尔查询；动作键、B 和 Back 作为根图的转移条件；X 和方向键的绑定只提交请求 |
| 删除 | `TeleopSuperstructureCommand`、`CoralStageMachine`、`AlgaeStageMachine`、`StageContext`、`SuperstructureInputs`、`main` 的电梯演示根图 | 由根图取代 |
| 道具 | `visualization/HeldGamePieces`（新增）、`RobotContainer` | 三个 `GamePieceVisualizer.Source`：intake 上的 Coral、手臂上的 Coral、手臂上的 Algae |
| 测试 | `SuperstructureTest`、`HeldGamePiecesTest`、`RobotContainerTest`、`DriverIOGamepadTest`、测试替身 | 37 个场景迁到真实调度器，补 14 个场景；容器与手柄测试按 worktree 的键位和根图生命周期调整 |
| 文档 | `README`、`ARCHITECTURE`、根 `AGENTS`、子系统 `AGENTS`、`commands-v3-architecture`、`module-template`、`logging`、`coordinates-config`、`verification-scenarios` | 描述迁移后的结构、请求入口、停止状态和道具来源 |

## 2. 需求对应

| 需求 | 落点 | 结果 |
| --- | --- | --- |
| FR-001 | 分支位于 `main` 的 `ad37a76` 之上；`vendordeps` 只有 `CommandsV3.json` | 通过 |
| FR-002 | 三机构实现 `Mechanism`；三个 Sim IO 都继承对应的 Phoenix IO | 通过 |
| FR-003 | 上层流程只在 `buildRootGraph()` 定义；旧宿主、阶段机和输入快照已删除 | 通过 |
| FR-004 | 51 个根图用例通过；转移对照表的每一行都有用例 | 通过，覆盖情况见 3.1 |
| FR-005 | 按键只通过 `Trigger` 和请求方法进入流程 | 通过 |
| FR-006 | 遥控和自动都经 `RobotOpMode` 调度根图，`end` 只取消本次的根图 | 通过 |
| FR-007 | 禁用时零输出；重新使能后等按键松开并出现新请求；首次使能手臂竖直向上 | 通过，见 3.2 |
| FR-008 | 状态交接时三机构的目标连续，没有零输出的周期 | 通过，见 3.2 |
| FR-009 | `Superstructure/*` 的字段集合不变；六个源日志回放后 142 或 143 对输出一致 | 通过，见 3.3 |
| FR-010 | 六个时机的归属与道具数量符合 spec 3.7 | 通过，见 3.4；Algae 只有日志和单元测试，没有截图 |
| FR-011 | 机构按键与 README 键位表一致；电梯演示绑定已移除 | 通过 |
| FR-012 | 四份文档和 `docs/reference` 描述迁移后的结构 | 通过 |

## 3. 验证记录

验证环境：macOS，Java 25，WPILib 2027.0.0-alpha-8。全部是普通测试、桌面仿真和回放，没有实车验证。证据在 worktree 的 `.trae/verification/commands-v3/`，不进 Git。

### 3.1 测试

`./gradlew spotlessCheck build` 成功，JUnit 共 218 个测试，没有失败。其中 `SuperstructureTest` 51 个：迁移前的 37 个场景全部保留，另有 14 个补充场景。

| 对照表里的出口 | 覆盖的用例 |
| --- | --- |
| Idle 入口：RT、A、Y，持料时 LT 的五个去向 | 地面取料、臂源站取料、源站取料、松 RT 后 LT 续转运、L1 反转转运、L4 准备六个用例 |
| 四个取料状态和准备状态松开动作键回 Idle | `releasingActionKeyReturnsToIdleFromIntakeAndPrepare` |
| 转运的两个去向：回 Idle，按住 LT 时去准备 | 地面取料完整路径，松 RT 后 LT 续转运 |
| L1 链：反转转运、槽位准备、按 RB 吐料、清空回 Idle | `coralL1ReverseHandoffFromCoralArm`、`l1PreTroughPlusRbEntersTrough`、`troughClearsCoralThenIdles` |
| 得分链：准备、启动、放置、回收；松 RB 回 Idle | 五个 L2 到 L4 用例，`releasingRbReturnsToIdleFromScoringChain` |
| Algae 的 reef 取料、松 Y 的两种结果、地面取料、清障、两种得分 | 五个 Algae 用例 |
| 取消、切侧、停止状态的出口 | `bRisingCancelsToIdle`、`backRisingStartsSideChange`、`manualSideOverrideConsumedOnScoringStart` 和故障恢复用例 |
| 全局转移：B、X 与方向键请求、Back、故障 | `modeToggleDuringActionCancelsThenCommits`、`dpadReselectDuringL4PrepareTriggersCancelThenL2`、断连和超时用例 |
| 交接时目标连续 | `stateHandoffsKeepTargetsContinuous` |
| 故障恢复时请求键仍按住 | `recoveredIdleAcceptsHeldRequestKeyOnNextCycle` |

### 3.2 仿真

机器人程序是官方 SIM，按键经官方 HALSim WebSocket 输入，物料由生产环境的 `MaterialSimulation` 产生。

| 场景 | 状态序列 | 结果 |
| --- | --- | --- |
| 远场 L4 得分 | ARM_SOURCE → IDLE → PREPARE_SCORE → START_SCORE → PLACE_SCORE → AFTER_SCORE → IDLE | 通过。下压到位后 0.36 s 确认无料，迁移前是 0.33 s |
| 近 reef L3 得分并退远 | 同上，PLACE_SCORE 停留到车退远 | 通过。0.37 s 确认无料，迁移前是 0.37 s；等待距离期间没有超时，滚筒 OFF |
| 准备中取消 | PREPARE_SCORE → CANCEL → IDLE | 通过。LT 仍按住时没有重新开始准备 |
| 动作中禁用再使能 | PREPARE_SCORE → FAULT_LATCHED → IDLE | 通过。使能时 LT 仍按住，保持零输出；松键后按一次动作键恢复 |
| 地面取料并转运 | GROUND_INTAKE → PRE_HANDOFF → HANDOFF → IDLE | 通过 |
| Algae 取料并得分 | PRE_GET → GET → POST_GET → REST → PRE_BARGE → SCORE_BARGE → IDLE | 通过 |

远场和近场两个场景的状态序列与迁移前的基线日志逐个状态一致，基线是 `.trae/verification/score-release-latency/` 下的 `score-final-l4-v2.wpilog` 和 `score-final-l3.wpilog`。

### 3.3 回放

六个源日志各用 `AKIT_LOG_PATH` 回放一次，用 `scripts/wpilog_query.py replay-compare` 比较：

- 每个日志比较 144 对输出，其中 142 对一致；取消场景多一对一致，因为那次调度事件的键顺序恰好相同。`Superstructure/*`、三机构的请求和 `GamePieces/*` 都在一致的输出里。
- 有差异的是 `Console` 和 `Scheduler/Events`。`Scheduler/Events` 只有 JSON 的键顺序不同，按 JSON 解析后，六个日志的调度事件和时间戳与源日志完全相同。

### 3.4 道具

| 时机 | 日志里的结果 |
| --- | --- |
| 地面取料确认 | `HeldPiece` 变为 `CORAL_INTAKE` 的同一周期，`GamePieces/Coral` 出现一个道具 |
| 转运确认 | `HeldPiece` 变为 `CORAL_ARM` 时，道具改到手臂的挂点 |
| 臂源站取料确认 | `HeldPiece` 变为 `CORAL_ARM` 时出现道具 |
| 得分确认无料 | `HeldPiece` 变为 `NONE` 后发空数组 |
| Algae 取料确认 | `HeldPiece` 变为 `ALGAE_ARM` 时，`GamePieces/Algae` 出现一个道具 |
| Algae 得分确认无料 | `HeldPiece` 变为 `NONE` 后发空数组 |

AdvantageScope 的三张真实截图在 `.trae/verification/commands-v3/screenshots/`，取自地面取料并转运的日志，场地是 2025 Field (Welded)：

| 截图 | 画面 |
| --- | --- |
| `handoff-coral_in_intake.png` | Coral 夹在 intake 的两个滚筒之间，管子和滚筒平行；手臂的两组轮子之间没有道具 |
| `handoff-coral_on_arm.png` | Coral 在手臂两组轮子之间，管子和两组轮子的轴平行 |
| `handoff-coral_scored.png` | 得分确认后没有道具 |

`HeldGamePiecesTest` 的 5 个用例通过，覆盖有无道具、两个日志键、管子与滚筒平行，以及挂点随三个机构变化。

第一版的管子横在两组轮子之间，和滚筒垂直。用户指出这样夹不住，改为绕挂点的竖直轴转 90°。第二版在 intake 上和滚筒同轴，等于套在滚筒上；用户指出 Coral 应该夹在两个滚筒之间，于是把 intake 的挂点改到滚筒和居中滚筒的中点，重新跑了仿真并截图。

## 4. 未验证

- 实车：机构未装配，真实硬件上的时序、电流和断连没有验证。
- Algae 道具和近 reef 得分时的道具没有 AdvantageScope 截图，只有日志和单元测试。
- Windows 和 Linux 上的构建与仿真。
- 用真实手柄操作遥控流程。

## 5. 需要你知道的几点

实施过程中做出的取舍，与批准的文本不完全相同：

1. **道具来源是三个，不是两个。** 手臂要发 `Coral` 和 `Algae` 两个日志键，而一个来源只有一个键，所以 `HeldGamePieces` 提供 intake 上的 Coral、手臂上的 Coral、手臂上的 Algae 三个来源。
2. **`applyGoal` 多带一个请求姿态参数。** plan 里写的是 `applyGoal(弧度, 滚筒状态)`。为了保留 `Arm/PivotRequested` 和 `Intake/PivotRequested` 两个日志字段，写入目标时一并传入请求姿态。
3. **电梯不再有 `moveTo`、`stop`、`atGoal`。** 它们只服务于 `main` 的演示根图。电梯和 intake 不再用时钟，它们的 Assembly 也去掉了时钟参数。
4. **电梯的日志字段随 `main` 的电梯。** 现在是 `Goal`、`Position`、`Velocity`、`Volts`、`AtGoal`，不是分支旧电梯的 `RequestedGoal`、`ControlMode` 等字段。
5. **状态命令每周期的顺序是测量、判断完成、写输出。** 这样清空归属后，同一周期的滚筒状态就会更新。完成转移不隔周期：状态命令运行超过一个周期后完成时，状态机在同一周期启动下一状态的命令。
6. **进入状态后的第一个周期不接受按键转移。** 框架的 `when` 按上升沿触发，离开状态后不复位，所以每条按键转移的条件都带上这个限制。故障恢复时请求键仍按住，下一个周期触发对应的入口，与迁移前一致。
7. **有一处行为与迁移前不同。** 停止状态下按住 B 恢复时，恢复后 B 仍按住会再触发一次取消：`FAULT_LATCHED → CORAL_IDLE → CANCEL → CORAL_IDLE`，多一次约 1.5 s 的安全回收。迁移前 B 只在按下瞬间生效，恢复后直接停在 Idle。用其他动作键恢复时没有这个现象。仿真里的禁用场景用了 B 来恢复，所以能看到这个序列。
8. **自动模式下根图停在停止状态**，三机构零输出，`Superstructure/*` 每周期照常记录。迁移前自动模式没有上层流程的输出。
9. **机构断连且没有按键时，`FaultLatched` 当周期就解除。** 迁移前是下一个周期解除。状态保持停止，直到出现新请求。
10. **无界面仿真需要选中 OpMode。** 根图由 OpMode 的 `start` 注册，而 HALSim WebSocket 的驱动站数据不带 OpMode 选项。本次验证用项目外的临时启动入口选中 `Teleop`，并把 NetworkTables 放到 5811 端口。用 FIRST DS 或 Sim GUI 操作时不受影响，做法已写进 `verification-scenarios.md`。
11. **`Scheduler/Events` 的文本每次运行不同。** `Robot` 用 `Map.of` 生成事件 JSON，键的顺序由 JVM 决定。回放比较时这一项会显示差异，内容是一致的。这是 `main` 已有的行为，本次没有改。
12. **两处测试按 worktree 的现状调整。** `DriverIOGamepadTest` 改为验证 worktree 的键位；`RobotContainerTest` 去掉对位用例，因为这个 worktree 没有对位绑定。
