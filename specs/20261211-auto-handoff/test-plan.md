# 测试计划

范围：Coral 流程里地面取料、源站取料和转运链的转移与完成条件。平台是 macOS 上的普通测试、SIM 和 REPLAY；实车、Windows、Linux 不在这次验证里。

## 普通测试

命令：`./gradlew spotlessCheck build`。根图用例的变化如下，其余用例不涉及转运链。

| 需求 | 用例 | 预期结果 |
| --- | --- | --- |
| FR-002 | `releaseRTWithCoralDetectedStillTransfers`（新增） | 检测到 Coral、intake 还没有放稳时松开 RT：留在 `CORAL_GROUND_INTAKE`；放稳后进入 `CORAL_PRE_HANDOFF`，`HeldPiece=CORAL_INTAKE`；之后不按键，到 `CORAL_HANDOFF`，手臂确认后 `HeldPiece=CORAL_ARM`、回到 `CORAL_IDLE`，动作完成标记立即清除 |
| FR-001 | `coralGroundIntakeToHandoffToIdleCompletePath` | 断言不变：按住 RT 走完 `GROUND_INTAKE → PRE_HANDOFF → HANDOFF → IDLE` |
| FR-001、FR-003 | `cancelDuringTransferKeepsCoralInIntakeAndLtContinuesTransfer`（原 `releaseRTThenLTContinuesTransfer`） | 转运途中按 B 取消：回 `CORAL_IDLE`，`HeldPiece=CORAL_INTAKE`；按 LT 进入 `PRE_TRANSFER`，中途松开 LT，仍到 `CORAL_HANDOFF` 并以 `CORAL_ARM` 回到 `CORAL_IDLE` |
| FR-001 | `releaseYWithCoralDetectedStillTransfers`（原 `yHeldReachesPreTransferAndHandoff`） | 源站取料检测到 Coral 时松开 Y：经过 `PRE_TRANSFER`、`HANDOFF`，`HeldPiece=CORAL_ARM` 后回到 `CORAL_IDLE` |
| FR-002 | `releasingActionKeyReturnsToIdleFromIntakeAndPrepare` | 断言不变：没有料时松开 RT、Y 都回 `CORAL_IDLE` |
| FR-004 | `stateHandoffsKeepTargetsContinuous` | 断言不变：按住 RT 时从 `GROUND_INTAKE` 到 `HANDOFF` 的交接中三个机构始终有目标 |
| FR-004 | `coralArmSourceTakesCoralThenWaitsForKeysReleased` | 断言不变：臂源站取料仍要求 A 按住到确认 |

| 用例 | 改动前 | 改动后 |
| --- | --- | --- |
| `releaseRTThenLTContinuesTransfer` | 松开 RT 回 `CORAL_IDLE`，按住 LT 转运到 `PREPARE_SCORE` | 改为 `cancelDuringTransferKeepsCoralInIntakeAndLtContinuesTransfer`：松键不再让转运链回等待状态，改用取消键验证“Coral 留在 intake 后续转运” |
| `yHeldReachesPreTransferAndHandoff` | 全程按住 Y | 改为 `releaseYWithCoralDetectedStillTransfers`：检测到 Coral 时松开 Y |

反例核对：把两个取料状态的松键出口临时改回“只看松键”，`releaseRTWithCoralDetectedStillTransfers` 应当失败。`releaseYWithCoralDetectedStillTransfers` 仍然通过，因为源站取料的完成条件就是检测到 Coral，完成的那个周期按完成转移。

## 仿真

命令：用 HALSIM WebSocket 驱动 `Teleop` 的地面取料场景，脚本在确认有料后松开 J，其余时间不按动作键。

| 需求 | 操作 | 预期结果 |
| --- | --- | --- |
| FR-001 | 按住 J 到 `HeldPiece=CORAL_INTAKE` 后松开 J | `SystemState` 依次为 `CORAL_GROUND_INTAKE → CORAL_PRE_HANDOFF → CORAL_HANDOFF → CORAL_IDLE`，`HeldPiece` 依次为 `NONE → CORAL_INTAKE → CORAL_ARM`；期间 Driver 的 RT 为松开 |

## 回放

命令：`/tmp/frc-skeleton-observe-env/bin/python -I scripts/wpilog_query.py replay-compare <日志>`。

| 需求 | 源日志 | 预期结果 |
| --- | --- | --- |
| FR-001 | 上面仿真场景的新日志 | 145 对输出中 143 对一致，不同的只有 `Console` 和 `Scheduler/Events` |
| FR-004 | 改动前“地面取料并转运”的日志（全程按住 J） | 除 `ActiveHoldKey` 外与改动前的结果相同：状态与持料序列不变 |
| 回归 | 改动前另外五个场景的日志（不经过转运链） | 与改动前相同：145 对中 143 对一致，不同的只有 `Console` 和 `Scheduler/Events` |

暂不验证：实车、Windows、Linux；intake 有料但一直放不稳时松键的情况（流程会停在取料状态，直到放稳或超时）。

执行结果（2026-12-12，macOS）：

| 项目 | 结果 |
| --- | --- |
| 普通测试 | `./gradlew spotlessCheck build` 通过，236 个测试全部通过 |
| 反例核对 | 与上面的预期一致 |
| 仿真 | 场景通过：`CORAL_GROUND_INTAKE → CORAL_PRE_HANDOFF → CORAL_HANDOFF → CORAL_IDLE`，`HeldPiece` 依次为 `NONE → CORAL_INTAKE → CORAL_ARM`；`Driver/Rt` 在 3070160.404 秒松开，`CORAL_HANDOFF` 从 3070161.104 秒到 3070161.774 秒，期间没有按键 |
| 回放：新日志 | 145 对中 143 对一致，不同的是 `Console` 和 `Scheduler/Events` |
| 回放：改动前的地面取料日志 | 145 对中 143 对一致；逐段对照另有 `ActiveHoldKey` 在 1.419 秒内取值不同，其余相同 |
| 回放：改动前的另外五份日志 | 与改动前相同：四份 143 对一致，近 reef L3 那份 144 对一致（`Scheduler/Events` 的键顺序碰巧相同） |
