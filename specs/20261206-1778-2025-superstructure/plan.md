# 实施计划

> 与 spec r7 同步。r6 由用户授权自行同步 spec 并完成实现/验收；r7 由用户 2026-12-07 授权自行同步 spec 并实现，Trae 做运行验收。r7 SIM/REPLAY 验收完成，待用户最终验收：142 项 JUnit 全通过（新增 MaterialSimulationTest 7 项）、4 段 SIM 场景全通过（coral/algae/interruptions/manual，request-audit failure_count=0）、原生 REPLAY 3029 共同时间戳/105 字段无不一致/Robot/Components 3028 共同样本误差 0、7 张 r7 AS 截图覆盖 Coral 四档与 Algae 两种得分。r7 新增 `simulation/MaterialSimulation`（仅 SIM 装配，按 SystemState + 上周期实际 roller 连续送料 0.5s 后经 SimDeviceSim 写既有 blocked/clear，automatic 默认 true 可切手动），不改公开 IO 接口和 Assembly 签名，REAL/REPLAY 不创建。

## 技术设计

### 模块结构

```
src/main/java/frc/robot/
├── subsystems/
│   ├── elevator/           (改)
│   │   ├── ElevatorConfig.java
│   │   ├── Elevator.java
│   │   ├── ElevatorIO.java
│   │   ├── ElevatorIOPhoenix.java   (新：leader+follower TalonFX，MotionMagicVoltage Slot0)
│   │   ├── ElevatorIOSim.java       (新：两台 TalonFXSimState + ElevatorSim)
│   │   ├── ElevatorAssembly.java
│   │   ├── ElevatorDefault.java        (删)
│   │   └── RequestElevatorGoal.java    (删)
│   ├── arm/                (新)
│   │   ├── ArmConfig.java
│   │   ├── Arm.java
│   │   ├── ArmIO.java
│   │   ├── ArmIOPhoenix.java  (pivot MotionMagicVoltage + roller DutyCycleOut + CANcoder 校准)
│   │   ├── ArmIOSim.java     (TalonFXSimState + SingleJointedArmSim + DCMotorSim + CANcoderSimState)
│   │   ├── TimedDebouncer.java
│   │   └── ArmAssembly.java
│   ├── intake/             (新)
│   │   ├── IntakeConfig.java
│   │   ├── Intake.java
│   │   ├── IntakeIO.java
│   │   ├── IntakeIOPhoenix.java  (pivot MotionMagicVoltage + roller/centering VoltageOut + linebreak DIO)
│   │   ├── IntakeIOSim.java     (TalonFXSimState + SingleJointedArmSim + DCMotorSim + DIOSim)
│   │   └── IntakeAssembly.java
│   └── superstructure/     (新)
│       ├── Superstructure.java
│       ├── SuperstructureInputs.java
│       ├── StageTargetResolver.java   (新：resolveStageTarget 阶段进入一次)
│       ├── MotionConstrainer.java     (新：constrainMotion 每周期)
│       ├── HeldPiece.java             (新：NONE/CORAL_ARM/CORAL_INTAKE/ALGAE_ARM)
│       └── SuperstructureState.java
├── commands/superstructure/ (新)
│   └── TeleopSuperstructureCommand.java
├── controls/               (改)
│   ├── DriverControls.java
│   ├── DriverIO.java
│   └── DriverIOGamepad.java
├── visualization/          (改)
│   └── RobotVisualizer.java
├── RobotContainer.java     (改)
└── Robot.java              (改)

dashboards/advantagescope/assets/Robot_1778_2025/
├── config.json             (改：5→8 components)
├── model_5.glb             (新：arm roller marker)
├── model_6.glb             (新：intake roller marker)
└── model_7.glb             (新：intake centering marker)
dashboards/advantagescope/
└── README.md               (改：8 组件/9 GLB、Custom Assets Folder、FusedPose base)

src/test/java/frc/robot/
├── subsystems/superstructure/  (新)
│   ├── SuperstructureTest.java
│   ├── StageTargetResolverTest.java
│   └── MotionConstrainerTest.java
├── RobotContainerTest.java     (改)
└── support/                    (改)
    ├── FakeArmIO.java          (新)
    ├── FakeIntakeIO.java       (新)
    └── FakeElevatorIO.java     (改：加 current)

docs/
├── reference/coordinates-config.md  (改：组件表 5→8)
└── reference/logging.md             (改：Robot/Components + 新 Inputs)
```

### 类职责

**Elevator**（改）：状态机保留 IDLE/MOVING/HOLDING/TIMEOUT。`setRequestedGoal(double)` 由 Superstructure 调；`setEffectiveGoal(double)` 由 `MotionConstrainer` 调；`updateControl()` 把 effectiveGoal 交给 Phoenix IO（MotionMagicVoltage），不做自行计算位置 PID。位置控制归 Phoenix IO：kP 从 70 V/m 换算到 V/mechRot（× metersPerMechRotation = 8.3786），kG=0.37 Elevator_Static。电流限制为 SIM 假设（1778 原码未设，stator 60A/supply 40A）。装配期 apply StatusCode 检查，healthy 反映装配结果。删 `RequestElevatorGoal` + `ElevatorDefault` + Dpad 绑定；目标改由 Superstructure 写。`clampGoal` 保留行程钳制。

**Arm**（新）：状态 `pivotState` + `rollerState`。`setRequestedPivot(PivotState, Side)` + `setRequestedRoller(RollerState)` 由 Superstructure 调；`MotionConstrainer` 算 effectivePivotRad；`updateControl` 把 effective 目标交给 Phoenix IO（MotionMagicVoltage + native Arm_Cosine 重力）。重力前馈用 Slot0 Arm_Cosine（kG=0.33、GravityArmPositionOffset=-0.25 rot），native 按实际 position 计算 sin(θ)，不需外部 withFeedForward。readInputs 读 positionRad、velocityRadS、rollerStatorCurrentAmps（料件检测）、rollerAppliedVolts、rollerAngleRad、connected。`hasObject` 经两个 Debouncer（coral 0.15 s / algae 0.25 s）按上一周期实际 roller 模式选阈值（Idle/SlowIdle 10 A，其余 20 A）；`ObservationValid` 由 Superstructure 判定。CANcoder20 仅启动校准（motor.setPosition），SIM 先回填 raw rotor/CANcoder 再校准。

**Intake**（新）：状态 `pivotState` + `rollerState`。`setRequestedPivot(PivotState)` + `setRequestedRoller(RollerState)`。`MotionConstrainer` 算 effectivePivotRad。`updateControl` 把 effective 目标交给 Phoenix IO（MotionMagicVoltage），roller/centering 用 VoltageOut。readInputs 读 positionRad、velocityRadS、linebreak（DIOSim 回填）、rollerVolts、centeringVolts、rollerAngleRad、centeringAngleRad、connected。`hasCoral = !linebreak`。`isDownAndStable` = positionRad 在 Down 容差内且 |velocity|<0.1 rad/s。

**Superstructure**（新）：纯协调器，**构造注入 Elevator/Arm/Intake 三个 Subsystem 引用**（不是 CAN IO），不持 requirement。`update(SuperstructureInputs inputs, MechanismSnapshot snapshot)`：handleStateTransitions → applyStates（写 requested）→ 阶段进入时 `resolveStageTarget` 配对 stageTarget → 每周期 `constrainMotion` 写 effective → 各 mechanism.updateControl。持 mode/side/coralLevel/algaePickupHeight/algaeScoreTarget + `HeldPiece`（NONE/CORAL_ARM/CORAL_INTAKE/ALGAE_ARM）。`ObservationValid` = connected 且上一周期 roller 驱动可用于料件检测；ObservationValid=false 时实时 Debouncer 继续反映真实输入，HeldPiece 保留，协调器仅用有效观测确认物料变化。`handleDisabled()`：零电压 + WantedState=STOW + FAULT_LATCHED 锁存。`stopAll()`：各 mechanism.stop() + 动作失效/重新武装。物料超时 2 s → FAULT_LATCHED（不是 CANCEL）；运动超时 4/3/2 s；阶段 timeout 在阶段开始时重置一次，物料计时从送料实际启用开始一次。**clearSince 清空确认**：送料实际启用时清空 `clearSince`，只有 connected/enabled、上一周期实际 roller 已 Out/SlowOut 且当前原始电流低于阈值的有效样本累计清空时间，高电流或无效样本重置；连续低电流达 .15s 且实时 HasObject=false 时确认归属 NONE，intake L1 用有效 linebreak 清空；25A 卡料始终阻止清空，2s→FAULT_LATCHED。原始电流和两个实时 Debouncer 正常计算，HeldPiece 保留最后确认事实。**状态表入口按 Mode+HeldPiece 判定**：Coral 持 CORAL_ARM 才 Prepare/Score，持 CORAL_INTAKE 按 L2/L3/L4 续转运（PRE_TRANSFER→HANDOFF→PREPARE_SCORE）或 L1 直接 PRE_TROUGH，无料只取料；Algae 持 ALGAE_ARM 才 Prepare/Score，无料才 Reef/Ground/Descore。**释放后继续转运**：CORAL_INTAKE 持料松 RT 后按 LT（L2/L3/L4）继续 PRE_TRANSFER→HANDOFF→PREPARE_SCORE；动作完成后须松键再新按。**Idle 保持姿态按归属**：ALGAE_ARM→AlgaeRest/AlgaeIdle，CORAL_ARM/CORAL_INTAKE→CoralIdle，NONE→当前Mode空载Idle。X只改操作Mode不改归属。

**StageTargetResolver / MotionConstrainer**（新，替代 r2 的 MechanismSafety）：两个纯函数。`resolveStageTarget(requestedGoals, side, armBranch)` 阶段进入时一次配对；`constrainMotion(stageTarget, measuredSnapshot)` 每周期按实测 clamp。内部持 `armElevatorPairs` 20 点 + `armInterpolationIntakeDown` 7 点，各 forward + inverse 两个 `InterpolatingDoubleTreeMap`。

**TeleopSuperstructureCommand**（新）：持 elevator+arm+intake requirement。execute 调 `superstructure.update(inputs, snapshot)`。end 调 `superstructure.stopAll()`（含动作失效/重新武装）。isFinished 恒 false。

**RobotVisualizer**（改）：读 elevator.positionMeters + arm.positionRad + arm.rollerAngleRad + intake.positionRad + intake.rollerAngleRad + intake.centeringAngleRad，算 `Pose3d[8]`。rollerAngleRad 由对应 rollerSim 的 `getAngularPosition()` 报告（非 pivot sim velocity）。

**DriverControls**（改）：**不持 mode/side/scoringLevel**；加机构 button suppliers（lt, rb, rt, a, b, x, y, back, dpadLeft, dpadRight，均返回已记录原始按钮值）。`superstructureInputs()` 返回纯 record `SuperstructureInputs`（不加 `@AutoLog`）；X/Back/B 上升沿由 DriverControls 用已记录值生成。

### 数据流

```mermaid
flowchart LR
    D[DriverIO] --> DC[DriverControls]
    DC --> SC[SuperstructureInputs]
    EIO[ElevatorIO] --> E[Elevator]
    AIO[ArmIO] --> A[Arm]
    IIO[IntakeIO] --> I[Intake]
    E --> SS[Superstructure]
    A --> SS
    I --> SS
    SS --> E
    SS --> A
    SS --> I
    E --> RV[RobotVisualizer]
    A --> RV
    I --> RV
```

- `beforeScheduler`：DC.update + E.readInputs + A.readInputs + I.readInputs（写 `Logger.processInputs`）。
- `scheduler.run`：TeleopSuperstructureCommand.execute → SS.update（读快照、推进状态、写 requested/effective、调各 mechanism.updateControl 输出电压）。
- `afterScheduler`：RV.update（读快照、算 Pose3d[8]、`Logger.recordOutput`）。

### 状态声明表

SystemState 持 elevator.state + arm.pivot + arm.roller + intake.pivot + intake.roller。L2/L3/L4 共用同一组参数化 stage（按 coralLevel 选 goal 表），不复制每个 level 全独立 State。Algae 高/低由 algaePickupHeight 选。简化说明：1778 `atSafeReefDistance`/`atGoodScoringDistance`/`atSafeBargeDistance`/`atSafeProcessorDistance` 不搬，Start→Place 的距离门控去掉。

| SystemState | elevator | arm.pivot | arm.roller | intake.pivot | intake.roller | 转移条件（next） |
| --- | --- | --- | --- | --- | --- | --- |
| CORAL_IDLE（无料/持料） | PreHandoff | Down | Idle | Up | Off | RT→GROUND_INTAKE；A→ARM_SOURCE；Y→SOURCE_INTAKE；Back→SIDE_CHANGE；LT+HeldPiece=CORAL_ARM+L2/L3/L4→PREPARE_SCORE；LT+HeldPiece=CORAL_INTAKE+L2/L3/L4→PRE_TRANSFER；LT+L1+HeldPiece=CORAL_INTAKE→PRE_TROUGH；LT+L1+HeldPiece=CORAL_ARM→REVERSE_HANDOFF |
| CORAL_GROUND_INTAKE | PreHandoff | Down | Idle | Down | In | intake.hasCoral && isDownAndStable→PRE_HANDOFF |
| CORAL_PRE_HANDOFF | Handoff | Down | Idle | Up | Off | StageReady(all)→HANDOFF |
| CORAL_HANDOFF | Handoff | Down | In | Up | Out | arm.hasObject && LT held && L2/L3/L4→CORAL_PREPARE_SCORE；arm.hasObject && (!LT \|\| L1)→CORAL_IDLE |
| CORAL_ARM_SOURCE（A） | Down | Up | In | Up | Off | !A \|\| arm.hasObject→CORAL_IDLE |
| CORAL_SOURCE_INTAKE（Y） | SourceIntake | Down | Idle | Up | In | intake.hasCoral(linebreak)→PRE_TRANSFER |
| CORAL_PRE_TRANSFER | Handoff | Down | Idle | Up | Off | StageReady(all)→HANDOFF |
| CORAL_REVERSE_HANDOFF（L1） | PreHandoff | Down | Out | Up | In | intake.hasCoral→PRE_TROUGH |
| CORAL_PRE_TROUGH（L1） | Trough | Down | Idle | Trough | Off | StageReady + RB→TROUGH |
| CORAL_TROUGH（L1 score） | Trough | Down | Idle | Trough | TroughOut | !RB \|\| 有效linebreak清空(clearSince)→CORAL_IDLE |
| CORAL_PREPARE_SCORE（L2/L3/L4） | {L2 .381 / L3 .7841 / L4 1.381125} | AboveScoreCoral 160° | Idle | Up | Off | StageReady + RB→START_SCORE |
| CORAL_START_SCORE（L2/L3/L4） | {L2 / L3 / L4} | {ScoreCoral 130° / L4 135°} | SlowIdle | Up | Off | StageReady→PLACE_SCORE |
| CORAL_PLACE_SCORE（L2/L3/L4） | {ScoreL2 .2921 / ScoreL3 .6952 / ScoreL4 1.355725} | {FinishScoreCoral 105° / L4 100°} | {L2 SlowOut(到点后启用) / L3 Off / L4 Off} | Up | Off | StageReady→AFTER_SCORE |
| CORAL_AFTER_SCORE（L2/L3/L4） | {PostL2 .2921 / PostL3 .2286 / L4 PreHandoff .9144} | {L2 Up / L3 Up / L4 Down} | 到点后启用 | Up | Off | 相关机构StageReady→实际开启roller→clearSince有效清空→CORAL_IDLE |
| SIDE_CHANGE | PreHandoff | 当前侧SafeInsideRobotAngle→最近Up（±π等价角）→新侧SafeInsideRobotAngle | Off | Up | Off | StageReady(new side)→CORAL_IDLE/ALGAE_IDLE（跨侧段不穿越Down0，起点可来自Idle Down、完成后可回Idle Down） |
| ALGAE_IDLE（无料/持料） | AlgaeRest | AlgaeUp | AlgaeIdle | Up | Off | RT→PRE_GROUND；A(无料)→DESCORE；Y→PRE_GET；LT+Dpad(持ALGAE_ARM)→PRE_BARGE/PRE_PROCESSOR |
| ALGAE_PRE_GET（Y reef） | {HighAlgae .96825054 / LowAlgae .56515} | SafeInsideRobotAngle | In | Up | Off | StageReady→GET |
| ALGAE_GET（Y reef） | {LowAlgae .56515 / HighAlgae .96825054} | GetAlgae 100° | In | Up | Off | arm.hasObject→POST_GET |
| ALGAE_POST_GET | {LowAlgae .56515 / HighAlgae .96825054} | PostAlgae 110° | AlgaeIdle | Up | Off | StageReady→ALGAE_REST |
| ALGAE_REST | AlgaeRest | AlgaeUp | AlgaeIdle | Up | Off | HeldPiece=NONE→ALGAE_IDLE；LT+Dpad(持ALGAE_ARM)→PRE_BARGE/PRE_PROCESSOR |
| ALGAE_PRE_GROUND（RT） | PreHandoff | AlgaeGroundPickup -78° | Off | Down | Off | intake.isDownAndStable→GROUND |
| ALGAE_GROUND（RT） | GroundAlgaeIntake .14 | AlgaeGroundPickup -78° | In | Down | Off | !RT \|\| arm.hasObject→EXIT_GROUND |
| ALGAE_EXIT_GROUND | PreHandoff | ExitAlgaeGroundPickup -95° | AlgaeIdle | Down | Off | StageReady→ALGAE_REST |
| ALGAE_DESCORE（A，无料起点） | {LowAlgae .56515 / HighAlgae .96825054 手选} | DescoreAlgae 110° | Descore .8 | Up | Off | HeldPiece=NONE prerequisite；!A→ALGAE_REST/ALGAE_IDLE |
| ALGAE_PRE_BARGE（LT+DpadRight） | Barge 1.393825 | PreBarge 160° | AlgaeIdle | Up | Off | StageReady+RB→SCORE_BARGE |
| ALGAE_SCORE_BARGE（RB） | Barge | BargeScore 160° | Out | Up | Off | clearSince有效清空→HeldPiece=NONE→ALGAE_IDLE；松RB未确认清空→保留HeldPiece→ALGAE_REST |
| ALGAE_PRE_PROCESSOR（LT+DpadLeft） | Processor .508 | Processor 70° | AlgaeIdle | Up | Off | StageReady+RB→SCORE_PROCESSOR |
| ALGAE_SCORE_PROCESSOR（RB） | Processor | Processor 70° | SlowOut | Up | Off | clearSince有效清空→HeldPiece=NONE→ALGAE_IDLE；松RB未确认清空→保留HeldPiece→ALGAE_REST |
| CANCEL | PreHandoff | SafeInsideRobotAngle→Up | Off | Up | Off | StageReady→IDLE（仅健康 enabled B 触发） |
| FAULT_LATCHED | — | — | Off | — | Off | 键全松+enabled+新请求→IDLE（断连/运动或物料超时/禁用进入） |

回收顺序（CANCEL = 健康 enabled 下 B；故障 = 断连/运动或物料超时/禁用 → FAULT_LATCHED）：arm 先收内角/Up → 电梯降 → intake 收 Up；Algae ground 阶段回收须等 intake 真正 Down 再降电梯（已在 EXIT_GROUND 声明）。纯 clamp 死锁（如 HANDOFF 后 intake 被夹无法收回）通过 PRE_HANDOFF 显式中转，不直接 STOW 结束。HeldPiece 在有效摄入/转运确认时更新、有效放料确认清空后置 NONE；模式切换保留归属。

**Idle 保持姿态/roller 按归属**：ALGAE_ARM→AlgaeRest/AlgaeIdle；CORAL_ARM或CORAL_INTAKE→CoralIdle（PreHandoff/Down/Up）并由对应机构保持；NONE→当前Mode的空载Idle。X只改操作Mode不改归属；Mode与持料不匹配时回保持Idle。状态表入口按Mode+HeldPiece判定：Coral持CORAL_ARM才Prepare/Score，持CORAL_INTAKE按L2/L3/L4续转运或L1直接PRE_TROUGH，无料只取料；Algae持ALGAE_ARM才Prepare/Score，无料才Reef/Ground/Descore。S4的Y取高和A Descore为两个无料起点操作，持ALGAE_ARM时须先通过processor/barge吐料确认清空再新按A。

### 阶段终点配对与每周期运动约束算法

两个纯函数，输入 immutable snapshot + requested/stageTarget，输出 stageTarget/effective。constrainMotion 的插值用实测；resolveStageTarget 的插值用目标几何。

**resolveStageTarget**（阶段进入一次，终点配对使用目标几何）：

1. **armTarget**：在 ±350° 物理范围内，选择体现指定 side 的最近连续等价角。给定目标 PivotState 的 rawAngle 与 side 镜像符号，在当前连续分支上找最近等价角（如 LEFT -160° 在 RIGHT 分支 +π 上可用 +200° 等价）。
2. **选终点 forward 表**：按**最终 intake 姿态**（requested）选——Down 用 7 点 `armInterpolationIntakeDown`，Up/Trough 用 20 点 `armElevatorPairs`。
3. **targetFreedom** = `π - |angleModulus(armTarget)|`。
4. **elevatorMin** = `forwardFinalTable(targetFreedom) + 0.0127`（0.5 in margin，加一次）。
5. **finalElevator** = `clamp(max(requestedElevator, elevatorMin), 0, MAX_EXTENSION)`。
6. **finalIntake** = `requestedIntakeAngle`。
7. 结果锁定到阶段完成或动作结束，不每周期重算。

**constrainMotion**（每周期，约束使用测量值）：

1. **选表**：intake 实测 Down+稳定（`isDownAndStable`）时 forward/inverse 都用 7 点表；否则用 20 点表。
2. **电梯 effective**：`armFreedomFromMeasuredArm = π - |angleModulus(arm.measuredPos)|`；`elevatorMin = fwdTable(armFreedomFromMeasuredArm) + 0.0127`；`effElevator = clamp(stageTarget.elevator, elevatorMin, MAX_EXTENSION)`。
3. **手臂 effective**：`armFreedomFromElev = invTable(elevator.measuredHeight)`；`center = arm.measuredPos ≥ 0 ? +π : -π`。
   - **满自由**（`limit ≈ π`，误差 .0001）：直接放行 stageTarget.armRad，仅受 ±350° 物理限制。
   - **部分自由**：`effArm = clamp(stageTarget.armRad, center - armFreedomFromElev, center + armFreedomFromElev)`，与物理行程取交集。
4. **intake 收起许可**（始终查 Up inverse 20 点表，不看 intake 实测姿态选表）：`upFreedom = elevToArm(elevator.measuredHeight)`；reqIntake=Up 且 `|angleModulus(arm.measuredPos)| < π - upFreedom` 时，`effIntake = Down`（留在 Down 不收起）；否则 `effIntake = stageTarget.intakeRad`。

**arm 目标连续角等价规则**（resolveStageTarget 与 constrainMotion 共用，对应原队 `positionFromAngle`）：
- `limit ≈ π`（误差 .0001）时直接放行目标 p（满自由），仅受 ±350° 物理限制。
- 满自由时在物理 ±350° 内选体现指定 side 的合法最近等价目标。
- 部分自由时按当前实测连续分支 center±limit 与物理行程的交集限制。
- 例：elevator=.9144/arm0，LEFT -160° 可执行；低位 +140°→-140° 换侧通过 Up。

**实例核对**：
- L4 从 arm=0/elevator=.9144 进入 Prepare：armTarget=160°（RIGHT 2.792 rad），targetFreedom=20°，20 点表原 forward 为非零值，安全下限低于 1.381125，`max(1.381125, elevatorMin)`=1.381125，finalElevator=1.381125。
- L2 Place arm=105°，最终 intake Up 用 20 点表：targetFreedom=75°，原 forward≈.284884 m，加一次 .0127 m margin 后≈.297584 m，`max(.2921, .297584)`→finalElevator≈.297584（raw .2921 被升）。
- arm=-78°/elevator=.14m：实际 freedom≈102°，Up inverse 允许 44.7907°，Down inverse 允许 105.8458°。可地面取料；收 intake 前须先升到约 .42772047m 或先收 arm。

**StageReady 判据**：比较 measured 与**锁定 stageTarget** 的位置及速度，`|measured - stageTarget| < tolerance`（电梯 0.01 m 严格/0.03 m 宽松；arm 0.1 rad；intake 0.122 rad）且速度低于稳定阈值（电梯 0.05 m/s、arm 0.1 rad/s、intake 0.1 rad/s）持续 0.15 s。LocalAtEffective（`|measured - effective| < tolerance`）仅用于本地闭环诊断。阶段 timeout 在阶段开始时重置一次；物料超时 2 s → FAULT_LATCHED，计时从送料实际启用开始一次；运动超时 4/3/2 s，从进入阶段开始一次。清空确认（clearSince）从送料实际启用开始计时，只用 connected/enabled + 上一周期实际 roller Out/SlowOut + 当前原始电流低于阈值的有效样本累计，高电流/无效样本重置，连续低电流达 .15s 且实时 HasObject=false 确认 NONE；intake L1 用有效 linebreak。25A 卡料始终阻止清空，2s→FAULT_LATCHED。原始电流和两个实时 Debouncer 正常计算，HeldPiece 保留最后确认事实。

### SimIO 细节

API 已从 alpha-8 sources.jar 核对（见 research.md §5），无未决。

**ElevatorIOSim**（改）：`ElevatorSim(KrakenX60Foc×2, gearing=4, mass=10kg, spoolRadius=0.01905, min=0, max=1.397, gravity=true, start=0)`。继承 ElevatorIOPhoenix 同一 MotionMagicVoltage 请求路径。两台 TalonFXSimState chassis-frame 输出电压平均值驱动同一 ElevatorSim，物理真值回填两台 rotor；statorCurrentAmps 由 Phoenix SimState 的 StatorCurrent 信号提供（不用 ElevatorSim.getCurrentDraw）。

**ArmIOSim**（新）：pivot 用 `SingleJointedArmSim(KrakenX60Foc×1, gearing=67.5, j=0.1 /*SIM assumption, not measured*/, armLength=0.2413, minAngle=-350°-π/2, maxAngle=350°-π/2, gravity=true, startAngle=π/2 /*q=θ-π/2 → θ=π 竖直向上*/)`。q 的 min/max 各减 π/2。roller 用 `DCMotorSim(Models.singleJointedArmFromPhysicalConstants(KrakenX60Foc×1, 0.0001 /*J 结构估算非 1778 实测*/, 1.0 /*reduction*/), KrakenX60Foc×1)`。继承 ArmIOPhoenix 同一 MotionMagicVoltage + native Arm_Cosine 请求路径。SimDevice `sim:arm:rollerBlocked` 布尔冻结结构模型让 Phoenix 算电流。`positionRad(θ) = sim.getAngle() + π/2`（转回 θ 从下 0 起算）。`rollerAngleRad = rollerSim.getAngularPosition()`。

**IntakeIOSim**（新）：pivot 简化竖直收起模型 `SingleJointedArmSim(KrakenX60Foc×1, gearing=75.72, j=0.02 /*SIM assumption, not measured*/, armLength=0.3, minAngle=π/2-126°, maxAngle=π/2, gravity=true, startAngle=π/2)`，`q = π/2 - intakeAngle`（intakeAngle 向下正），Sim voltage=-Vcontroller，`sensorAngle(θ) = π/2 - q`，`velocity = -qdot`。3D 仍用真实原几何 intakeAngle。roller/centering 各一 `DCMotorSim(Models.singleJointedArmFromPhysicalConstants(KrakenX60Foc×1, 0.002 /*J SIM assumption, not measured*/, 1.0), KrakenX60Foc×1)`。SimDevice `sim:intake:linebreak` boolean（true=通/无料，false=挡/有料）（roller/centering 用 DCMotorSim，blocked 布尔冻结）。`rollerAngleRad = rollerSim.getAngularPosition()`；`centeringAngleRad = centeringSim.getAngularPosition()`。

### Visualizer 细节

**Pose3d 合成数学**（不用 `Transform3d.rotateBy(double)`，该 API 不存在）：

每个子组件的 Pose3d 由父组件位姿 + 本地偏移/旋转合成：
- **位置** = parent 位置 + parent 旋转作用于 localOffset（`parentTranslation + parentRotation.apply(localOffset)`）。
- **旋转** = parent 旋转 × local 轴旋转（`parentRotation.rotateBy(localAxisRotation)`，其中 localAxisRotation 是绕指定轴的 `Rotation3d`）。

8 组件表（实测来源：elevator.positionMeters、arm.positionRad、arm.rollerAngleRad、intake.positionRad、intake.rollerAngleRad、intake.centeringAngleRad，均由对应 `rollerSim.getAngularPosition()` 或 IO readInputs 报告）：

| index | 部件 | 位置 | 旋转 | 驱动来源 |
| --- | --- | --- | --- | --- |
| 0 | BaseStage | 固定 | 固定 | — |
| 1 | FirstStage | z = h/2 | 固定 | h |
| 2 | Carriage | z = h | 固定 | h |
| 3 | Arm pivot | arm mount (0.0889, 0, 0.22225+h) | roll = π - armRad | armRad |
| 4 | Intake pivot | intake mount (0.3302, 0, 0.17145) | pitch = intakeRad | intakeRad |
| 5 | Arm roller | armPivot 位置 + armPivot 旋转作用于 rollerLocalOffset | armPivot 旋转 × localX(armRollerRad) | armRollerRad |
| 6 | Intake roller | intakePivot 位置 + intakePivot 旋转作用于 rollerLocalOffset | intakePivot 旋转 × localY(intakeRollerRad) | intakeRollerRad |
| 7 | Intake centering | intakePivot 位置 + intakePivot 旋转作用于 centeringLocalOffset | intakePivot 旋转 × localY(intakeCenteringRad) | intakeCenteringRad |

- arm mount = `robot(0.0889, 0, 0.22225 + h)`；`Rotation3d` roll = `π - armRad`（θ=π 竖直向上）。
- intake mount = `robot(0.3302, 0, 0.17145)`；`Rotation3d` pitch = `intakeRad`（正 = 向下翻）。
- intake 两个筒体轴中心从 GLB 实测（Part5 中心(-.1632,0,.2555)、Part4 中心(-.0146,0,.2358)，均 localY 轴）。原 model_4 去掉被拆出的筒体避免双重重叠；model_6/7 沿 localY 转，哪个对应 roller/centering 标展示映射假设。
- arm roller marker（index 5）低多边形自制 GLB，localX 轴，选明确 local offset 与 arm 几何相符；查 `assets/geometry-study.png`（原 GLB 轴与 mount 已核对，标注非 AS/非运行验收）。
- `rollerAngleRad` 由对应 `rollerSim.getAngularPosition()` 报告。
- 移除旧 `ELEVATOR_MOUNT=(-.18,0,.10)`、`SIDE_MECHANISM=-.3302`；assets 共 9 GLB；同步 `dashboards/advantagescope/README.md`（8 组件/9 GLB、Custom Assets Folder 指向本 worktree 资源、FusedPose base 与 Components 绑定）。

### 改动对应

| 需求 | 涉及文件 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | elevator/, arm/, intake/, controls/, RobotContainer | 三机构 Config+Assembly+IO+Sim；DriverControls 新键位映射（LB=slow/RB=score/A=armSource或descore/Y=source或reef/X=mode/LeftStick=xLock，robotRelative=false，Start 移除 alignPose/holdHeading 门控）；RobotContainer 装配+绑定 | S2-S5 |
| FR-002 | superstructure/Superstructure.java | handleStateTransitions 用 StageReady + hasObject + HeldPiece + clearSince 清空确认 + 释放后继续转运 + Mode+HeldPiece 入口资格 | S3, S6 |
| FR-003 | superstructure/StageTargetResolver, MotionConstrainer | resolveStageTarget + constrainMotion 纯函数 + InterpolatingDoubleTreeMap | U2 |
| FR-004 | Arm.java, Intake.java, ArmIOSim, IntakeIOSim, Superstructure.java | 双 debouncer + ObservationValid + HeldPiece + linebreak + SimDevice + clearSince 有效样本清空 | U3, S9 |
| FR-005 | Arm.java, Superstructure.java, StageTargetResolver, MotionConstrainer | 连续角度 + positionFromAngle 等价规则 + side 切换 | S5 |
| FR-006 | Elevator/Arm/Intake.updateControl, Superstructure.handleDisabled | enabled 检查 + 物料超时→FAULT_LATCHED + 运动超时 + cancel | S6-S8 |
| FR-007 | RobotVisualizer.java, assets/config.json, model_5/6/7.glb, README.md | 8 项 Pose3d[] + 滚轮 marker + 9 GLB + README 同步 | S10 |
| FR-008 | 所有 IO + Superstructure + Visualizer | processInputs + 重算；共同周期离散一致/数值≤1e-6 | S9 |
| FR-009 | RobotContainer.configureBindings | `teleopConnected.whileTrue(TeleopSuperstructureCommand)` 三资源命令（非 default command）；复用 autoCommand("Hold") + DriverStationSim 测试 | U4 |
| FR-010 | ElevatorAssembly, ArmAssembly, IntakeAssembly | SIM→IOSim/REPLAY→空/COMBAT_A/B→commissioned=false 空 IO | U1 |
| FR-011 | report.md（验收后） | 嵌入截图 | S10 |

### 实施顺序

1. 删 `RequestElevatorGoal` + `ElevatorDefault`；改 `ElevatorConfig` 加 1778 全 setpoint；改 `ElevatorIO` 加 current；改 `ElevatorIOSim` 加 1778 gains + current；改 `ElevatorAssembly`（SIM→IOSim/REPLAY→空/COMBAT→commissioned 才 IOPhoenix）。
2. 新 `arm/` 包（Config+IO+Sim+Assembly+Subsystem）。
3. 新 `intake/` 包（Config+IO+Sim+Assembly+Subsystem）。
4. 新 `superstructure/` 包（State 枚举 + Inputs + StageTargetResolver + MotionConstrainer + Superstructure + HeldPiece）。
5. 新 `TeleopSuperstructureCommand`。
6. 改 `DriverControls` + `DriverIO` + `DriverIOGamepad` 新键位映射（LB=slow/RB=score/A=armSource或descore/Y=source或reef/X=mode/LeftStick=xLock，robotRelative=false，Start 移除 alignPose/holdHeading 门控）。
7. 改 `RobotContainer` 装配 + 绑定 + beforeScheduler/afterScheduler。
8. 改 `RobotVisualizer` + `assets/config.json` + 新 `model_5/6/7.glb`（9 GLB）+ `dashboards/advantagescope/README.md`。
9. 改 `Robot.java` configsFor 加 arm/intake configs。
10. 改测试：`RobotContainerTest` + 新 `SuperstructureTest` + `StageTargetResolver`/`MotionConstrainer` 单元测试 + `FakeArmIO`/`FakeIntakeIO`/`FakeElevatorIO`；维护 `ElevatorStateMachineTest`。
11. 跑 `build` + `spotlessApply`；跑 SIM 场景 S1-S10；REPLAY S9；截图 S10。
12. 写 `report.md`。

### 风险

- **SimIO 惯量假设**：arm J=0.1、intake J=0.02、arm roller J=0.0001、intake roller/centering J=0.002 均非实测，标 `// SIM assumption, not measured`；r6 验收 7 段 SIM 场景稳定到位（电梯 max error ≤0.001m、arm max error ≤0.0224rad、intake max error=0），0.33·sin FF 配 arm J=0.1 在 0.1 rad 静态误差内。
- **AS assets config 改 8 项后旧日志重打开**：旧 5 项日志在新 config 下显示不全；REPLAY 不受影响（重算 8 项）。不维护旧契约兼容层。
- **滚轮 marker GLB 生成**：model_5/6/7 由 Trae 用 primitive 工具生成。r6 已修正为索引三角网格（解决 AS mergeGeometries 因 indexed/non-indexed 混用丢弃 model_6/7），config.disableSimplification=true 保留小尺寸标记；AS GLTFLoader + optimizeGeometries 验证三个 roller 各 1 个正常网格；9 张截图覆盖三个滚轮各前后两点。
- **HALSIM GUI Keyboard0 配置**：r6 已配置完整 Xbox 映射（axes 0/1/2/3/4/5 + 全按钮 + 松键回中）；只改任务 worktree 本机输入配置，不触碰 main 未提交文件。本机实体 USB Xbox 未连接，SIM 用官方 HALSIM WebSocket 设置 DS/手柄输入。
