# 调研记录

> 与 spec r7 同步。r6 由用户授权自行同步 spec 并完成实现/验收，验收结果见 [report.md](report.md)。r7 在 r6 之上加 SIM 默认乐观物料事件（`simulation/MaterialSimulation`，仅 SIM 装配，按 SystemState + 上周期实际 roller 连续送料 0.5s 后经 SimDeviceSim 写既有 blocked/clear，automatic 默认 true 可切手动），REAL/REPLAY 不创建，IO 原始日志契约不变。r7 SIM/REPLAY 验收完成，待用户最终验收：142 项 JUnit 全通过、4 段 SIM 场景全通过、原生 REPLAY 3029 共同时间戳/105 字段无不一致、7 张 r7 AS 截图。

规则见 [调研指南](../../docs/guidance/research.md)。本任务调研 1778 一手源码 + 2910/254 模式 + 本工程现状 + 官方 alpha-8 API。

## 1. 1778 2025 一手源码

仓库：https://github.com/FIRST1778/2025-Robot-Code-Public
commit：`217cfdb6589dd6054423131d7f218d7c9b74bc71`
本机路径：`/tmp/frc-1778-2025-reference`

### 1.1 Constants.kt

- `CanIds`：Elevator 13/14，ArmPivot 15、ArmRoller 16、IntakePivot 17、Roller 18、Centering 19、ArmCANcoder 20；DIO1 intake linebreak（低有效）；DIO0 arm absolute encoder 常量存在但 `Arm.kt` 实际用 CANcoder20，不照搬废弃 DIO 声明。
- `armElevatorPairs`（20 项，armFreedom rad → elevatorHeight m，**源码常量，原队实测插值点**）：(7°,0)、(18.78°,0.0445)、(26.24°,0.0681)、(34.90°,0.1006)、(44.17°,0.1373)、(55.04°,0.1841)、(68.56°,0.2537)、(83.12°,0.3241)、(92.79°,0.3713)、(97.58°,0.3961)、(108.15°,0.4413)、(111.06°,0.4832)、(114.00°,0.5212)、(115.84°,0.5583)、(117.94°,0.6194)、(121.71°,0.6546)、(124.58°,0.6759)、(132.54°,0.7247)、(139.41°,0.7768)、(180°,SAFE_HEIGHT=0.8272)。最后一项是 arm down elevator up。
- `armInterpolationIntakeDown`（7 项，仅 intake 实际到 Down 时用）：(88°,0)、(103.30°,0.12)、(113.75°,0.202)、(117.77°,0.333)、(131.77°,0.456)、(137.59°,0.533)、(180°,0.660)。
- `Arm.PIVOT_CONFIG`：kP=80 V/rot, kV=0.1 V/(rot/s), kG=0（外部 FF），MotionMagic cruise 2 rps, accel 4.5 rps/s, jerk 9999, stator 70 A, supply 50 A。
- `Arm.PIVOT_GEAR_RATIO` = (12/60)·(20/60)·(12/54) = 1/67.5 = 0.01481。**源码常量 67.5**（二手 dashboard 称 64.5 与源码不符，本任务用 67.5）。
- `Arm.PIVOT_ENCODER_RATIO` = (36/18)·(36/18)·(60/24)·(12/54) = 2.2222；offset 0.7209 encoder rotations。
- `Arm.POSITION_DEPENDENT_KG` = 0.33 V（外部 FF = 0.33·sin(θ)）。
- `Arm.PIVOT_CONFIG` kV = 0.1 V/(rot/s)。单位换算：1 rot = 2π rad，故 kV = 0.1/(2π) ≈ 0.0159 V/(rad/s)。r3 把换算留本处，Config 只保持实际用到的字段。
- `Arm.ALLOWED_OPERATING_RANGE` = ±350°。
- `Arm.SETPOINT_THRESHOLD` = 0.1 rad。
- `Arm.CURRENT_DRAW` = 20 A, `IDLE_CURRENT_DRAW` = 10 A。
- `Elevator.SPOOL_RADIUS` = 0.75 in = 0.01905 m；`GEAR_RATIO` = 4；`MAX_EXTENSION` = 55 in = 1.397 m；`SAFE_HEIGHT` = 0.837198 - 0.01 = 0.827198 m。
- `Elevator.MOTOR_CONFIG`：SensorToMechanismRatio = 4/(0.01905·2π)（position 直接是米）；kP=70 V/m, kG=0.37 V, kS/kV/kA=0；MotionMagic accel 14 m/s², cruise 3 m/s。
- `Elevator.SETPOINT_THRESHOLD` = 0.01 m, `LAZIER` = 0.03 m。
- `Intake.GEAR_RATIO` = 1/((12/40)·(18/46)·(18/60)·(12/32)) = 75.7202。
- `Intake.PIVOT_CONFIG`：kP=160 V/rot, kG=0, MotionMagic cruise 2 rps, accel 200 rps/s, jerk 2000。
- `Intake.SETPOINT_THRESHOLD` = 7° = 0.122 rad。

### 1.2 Elevator.kt

- `Elevator.State` 枚举 rawExtension（米）：Down 0、PreHandoff 0.9144、Handoff 0.84455、SourceIntake 1.3462、PreScore 0.508、Trough 0.9652、L2 0.381、L3 0.78410054、L4 1.381125、Barge 1.393825、ScoreL4 1.355725、ScoreL3 0.69520054、ScoreL2 0.2921、PostL3 0.2286（TODO tune）、PostL2 0.2921（TODO tune）、AutoAlgae 0.55245（原 raw，high 时加 highOffset=.40310054 m，即 0.95555054 m；与 LowAlgae 0.56515 m 是不同 preset）、LowAlgae 0.56515、HighAlgae 0.96825054（=LowAlgae+highOffset=.56515+.40310054）、Processor 0.508、AlgaeRest 0.381、GroundAlgaeIntake 0.14、PopsiclePickup 0.065。r3 本任务 Get/Descore 手选 LowAlgae/HighAlgae 两个 preset，不用 AutoAlgae 自动选高。
- `clampSetpoint`：用 `InterpolatingDoubleTreeMap`（armToElevator 或 armToElevatorWhenIntakeDown），每项 +0.5 in = 0.0127 m margin；clamp 到 [table.get(armFreedom), MAX_EXTENSION]。
- `atSetpoint` = `|height - state.extension| < 0.01`（用 raw extension，**这是 1778 的 bug**：Down0 被夹到 0.0127 时 atSetpoint=false。本任务用 effectiveGoal 比较，不复刻）。
- `periodic`：`MotionMagicVoltage(clampSetpoint(state.extension))`。

### 1.3 Arm.kt

- `PivotState`（rawAngle, MirrorType）：Up/AlgaeUp π (FixedAngle)、Down 0 (ActuallyFixedAngle)、ScoreCoral 130° (ClosestToReef)、FinishScoreCoral 105° (ClosestToReef)、AboveScoreCoral 160° (ClosestToReef)、L4ScoreCoral 135° (ClosestToReef)、L4FinishScoreCoral 100° (ClosestToReef)、GetAlgae 100° (ClosestToReef)、PostAlgae 110° (ClosestToReef)、DescoreAlgae 110° (ClosestToReef)、**SafeInsideRobotAngle π-40°=140° (ClosestToReef)**——r1 错称 FixedAngle 不镜像，r2 修正为 ClosestToReef 按 side 镜像、PreBarge/BargeScore 160° (AlgaeScore)、Processor 70° (ProcessorScore)、AlgaeGroundPickup -78° (ActuallyFixedAngle，左侧固定)、ExitAlgaeGroundPickup -95° (ActuallyFixedAngle，左侧固定)、PopsiclePickup -80°。
- `RollerState`（duty cycle）：Off 0、SlowIdle -0.035、FastIdle -0.1、Idle -0.035、AlgaeIdle -0.225、In -1.0、SlowOut 0.075、Out 1.0、Descore 0.8。
- `hasObject`：**两个 Debouncer 持续计算**（coral 0.15 s `kBoth`、algae 0.25 s `kBoth`）。`undebouncedHasObject` 按上一周期实际 roller 模式选阈值：`Idle`/`SlowIdle` → statorCurrent > 10 A（`IDLE_CURRENT_DRAW`），其余 > 20 A（`CURRENT_DRAW`）。`hasObject = atStartOfAuto || (rollerState == AlgaeIdle ? debouncedAlgae : debouncedCoral)`。auto 开头假 hasObject=true（`atStartOfAuto`）**不采纳**。本任务保留双 debouncer + 按 roller 模式选阈值，不按操作 mode 笼统切换。
- `positionFromAngle`：**用实测 `Elevator.height`**（不是目标/effective）选 `elevatorToArm` / `elevatorToArmWhenIntakeDown`；Down 表仅当 `Intake.effectivePivotState == Down && Intake.atSetpoint` 时用。clamp center 按当前 `position` 符号（`< 0 → -π`，否则 `+π`），不由想要的 side 切分支。r3 核对细节：`limit ≈ π`（误差 .0001）时直接放行目标 p（满自由）；满自由时在物理 ±350° 内选合法最近等价目标；部分自由时按当前实测连续分支 center±limit 与物理行程的交集限制。实例：elevator=.9144/arm0，LEFT -160° 可执行；arm=-78°/elevator=.14m 时实际 freedom≈102°，Up inverse 允许 44.7907°，Down inverse 允许 105.8458°（可地面取料，收 intake 前须先升到约 .42772047m 或先收 arm）。本任务 `StageTargetResolver`/`MotionConstrainer` 等价但读同一快照、不读子系统、不读场地。
- `periodic`：`rollerMotor.set(rollerState.dutyCycle)`；`armPivotMotor.setControl(MotionMagicVoltage((positionSetpoint - armOffset)/(2π)).withFeedForward(0.33·sin(position)))`。

### 1.4 Intake.kt

- `PivotState`：Down 126° = 2.199 rad、Trough 25.639507° = 0.4477 rad、Up 0、OperatorControl 0。
- `RollerState`（rollerVolts, centeringVolts）：In(-6,-8)、SlowIn(-2,-3)、TroughOut(3.25,0)、Out(8,0)、Off(0,0)、AlgaeModeIdle(0,0)、OperatorControl(0,0)。
- `effectivePivotState`/`effectiveRollerState`：OperatorControl 时按 hasCoral/wantGroundIntake 推断。本任务不用 OperatorControl，由 Superstructure 直接写 real state。
- `hasCoral` = `!linebreak.get() || touchpadButton`（operator）。**本任务去掉 touchpad**（单 Xbox），保留 linebreak。
- `unsafeToGoUp` = `|angleModulus(arm.position)| < π - elevatorToArm.get(elevator.height)`。
- `periodic`：`pivotMotor.setControl(MotionMagicVoltage(angleSetpoint/2π))`；`rollerMotor.setVoltage(rollingVolts)`；`centeringMotor.setVoltage(centeringVoltage)`。

### 1.5 Superstructure.kt

- `State` 枚举 30+ 项，每项声明 elevator+armPivot+armRoller+intakePivot+intakeRoller。关键路径原队值（本任务保留）：
  - `ArmSourceIntake` = Down + Up + In（A 直接进 arm）
  - `SourceIntake` = SourceIntake + Down + Idle + Up + In（Y 进 intake，linebreak 结束）
  - `PreHandoff` = Handoff + Down + In + Up + In；`Handoff` = Handoff + Down + In + Up + Out
  - `ReverseHandoff` = PreHandoff + Down + Out + Up + In（arm→intake，L1 路径）
  - `PreTrough` = Trough + Down + Idle + Trough + Off；`Trough` = Trough + Down + Idle + Trough + TroughOut
  - L4: `PrepareL4`=L4+AboveScoreCoral+Idle；`StartL4`=L4+L4ScoreCoral135°+SlowIdle；`PlaceL4`=ScoreL4+L4FinishScoreCoral100°+**Off**；`AfterL4`=**PreHandoff+Down+SlowOut**（**不用 PostL3 近似**——r1 错，r2 修正）
  - L3: `PrepareL3`=L3+AboveScoreCoral+Idle；`StartL3`=L3+ScoreCoral130°+SlowIdle；`PlaceL3`=ScoreL3+FinishScoreCoral105°+**Off**；`AfterL3`=PostL3+Up+SlowOut
  - L2: `PrepareL2`=L2+AboveScoreCoral+Idle；`StartL2`=L2+ScoreCoral130°+SlowIdle；`PlaceL2`=ScoreL2+FinishScoreCoral105°+**SlowOut**；`AfterL2`=PostL2+Up+Out
  - Algae: `PreGetAlgae`=HighAlgae+SafeInsideRobotAngle+In；`GetAlgae`=AutoAlgae+GetAlgae+In；`PostGetAlgae`=AutoAlgae+PostAlgae+AlgaeIdle；`AlgaeRest`=AlgaeRest+AlgaeUp+AlgaeIdle；`AlgaeDescore`=AutoAlgae+DescoreAlgae+Descore（**不要求 ALGAE_REST 持料**，从 Rest 直接进）；`PreAlgaeGroundIntake`=Rest+AlgaeGroundPickup+Off+Down+Off；`AlgaeGroundIntake`=GroundAlgaeIntake+AlgaeGroundPickup+In+Down+Off；`ExitAlgaeGroundIntake`=PreHandoff+ExitAlgaeGroundPickup+AlgaeIdle+Down+Off
- `Transition` 列表 + `scoringTransitions` 工厂。本任务用 `handleStateTransitions` switch 重写，逻辑等价但更可读；**场地距离门控**（`atSafeReefDistance`/`atGoodScoringDistance`/`atSafeBargeDistance`/`atSafeProcessorDistance`/`atSafePlacementDistance`）不搬，Start→Place 转移去掉距离条件只保留 StageReady+物料。
- `stateTimer`：状态变更时 restart。本任务保留用于运动/物料超时。
- `setStates`：`Arm.setState` + `Elevator.state =` + `Intake.setState`。本任务用 `applyStates` 写 requested，`MechanismSafety.clamp` 写 effective。

### 1.6 Controls.kt

- 双手柄（driver port 0, operator PS5 port 1）。**本任务单 Xbox port 0**。
- `superstructureInputs`：wantExtend(L2)、wantScore(R3/driver axis4)、wantGroundIntake(R2)、wantArmSourceIntake(cross=A)、wantGetAlgae(R1=RB)、wantDescoreAlgae(triangle=Y)、wantResetSuperstructure(options)、wantSourceIntake(square=X)、wantScoreProcessor(circle=B)、wantAlgaeGroundIntake(L1=LB)。**本任务重新映射到单 Xbox**，键位见 spec §3.4。

## 2. 2910 2025 Superstructure 模式

仓库：https://github.com/FRCTeam2910/2025CompetitionRobot-Public
commit：`1b9e161c7719da0522ec826e2a48d2afb63232a5`
路径：`/Users/yuhao1118/frc-workspace/research/repos/2910-2025`

- `Superstructure.java`（1701 行）：`WantedSuperState` + `CurrentSuperState` 双枚举 + `handleStateTransitions` + `applyStates`。**采纳** WantedState/SystemState 分离（重命名为 SystemState 避免歧义）；**不搬** 1701 行容器。
- `ArmSubsystem.java`（376 行）：WantedState/SystemState 模式 + `SubsystemDataProcessor` 多线程采样。**不搬** SubsystemDataProcessor（与本工程主线程单周期读取冲突，见根 AGENTS §3）；保留 WantedState/SystemState 概念。
- `IntakeSubsystem.java`（349 行）：同上。

## 3. 254 2025 可视化

仓库：https://github.com/Team254/FRC-2025-Public
commit：`ae1aa582b1cadb8462e6cb90718880d11a8f42b1`
路径：`/Users/yuhao1118/frc-workspace/research/repos/254-2025`

- `RobotViz.java`：用实测输入（elevator height, arm angle, wrist angle）算 component `Pose3d[]`，不是用 goal 播动画。**采纳**：RobotVisualizer 只读 measured position，不读 goal。
- `SuperstructureStateMachine.java` + `StateTransition.java`：通用状态图框架。**不搬** AStarSolver/通用图；用 switch `handleStateTransitions` 更可读。

### 4. 本工程现状

- `subsystems/elevator/`：演示用，Config 持 mock 参数（0.20/1.10 setpoint, kP=70, kG=0.37）；Elevator 持 IDLE/MOVING/HOLDING/TIMEOUT 状态机；`ElevatorDefault` + `RequestElevatorGoal` + Dpad 两档绑定。**本任务改** Config 为 1778 全 setpoint，改 Elevator 加 requested/effective goal 区分，删 `RequestElevatorGoal` + `ElevatorDefault` + Dpad 绑定。删除职责原因：旧 `RequestElevatorGoal` 持 requirement 自管 goal，与新 Superstructure 统一写 requested 冲突；`ElevatorDefault` 每周期算电压的职责改由 `TeleopSuperstructureCommand.execute` 调 `elevator.updateControl()` 承担。下限/上限演示参数随新请求契约一起替换，不保持兼容。
- `ElevatorStateMachineTest`：用 fake clock 验证 goal 钳制/超时/稳定/禁用，依赖 `config.upperSetpointMeters()`/`lowerSetpointMeters()`/`clampGoal`。**本任务维护该测试**：把 `upperSetpointMeters()`/`lowerSetpointMeters()` 调用改为新表中的高/低值常量（L4 1.381125 / Down 0.0），测试逻辑不变。r1 漏了维护该测试，r2 补上。
- `RobotVisualizer`：5 项 `Pose3d[]`，arm/intake 固定；旧偏移 `ELEVATOR_MOUNT=(-.18,0,.10)`、`SIDE_MECHANISM=-.3302`。**本任务改** 8 项 + 移除旧偏移 + 加滚轮 marker。
- `RobotContainer`：装配 Drive+Vision+Lights+Elevator；`beforeScheduler` 读 drive/elevator/vision/lights；`afterScheduler` 灯效+visualizer。**本任务加** arm/intake 读入 + superstructure 调用。现有 `autoCommand(String name)` 存在（"Hold" 锁轮，其余轨迹跟随），原生 2027 OpMode 测试 API 用 `DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS)` + `setMode` + `tick()`（见 `RobotContainerTest`）。
- `controls/`：DriverControls 持 dpadUp/dpadDown + xLock/holdHeading/alignPose/resetForward，现有驾驶映射 LB=robotRelative/RB=slow/A=xLock/Y=holdHeading/X=alignPose。**本任务改** 为 LB=slow/RB=score/A=armSource或descore/Y=source或reef/X=mode/LeftStick(L3)=xLock，`robotRelative` 固定 false，Start 移除 alignPose/holdHeading 门控（命令类保留）。DriverControls **不持** mode/side/scoringLevel（归 Superstructure）。
- `dashboards/advantagescope/assets/Robot_1778_2025/`：6 GLB + config.json（5 components）。**本任务改** config.json 8 components + 加 3 marker GLB（共 9 GLB）+ 同步 `dashboards/advantagescope/README.md`（8 组件/9 GLB、Custom Assets Folder、FusedPose base）。原 model_4（intake pivot）含 4 mesh 节点，两个筒体（Part5/Part4）可按 mesh 拆分为独立活动滚轮；筒体轴中心已从 GLB 实测：Part5 中心(-.1632,0,.2555)、Part4 中心(-.0146,0,.2358)，均 localY 轴。原 model_4 去掉被拆出的筒体避免双重重叠；model_6/7 沿 localY 转，哪个对应 roller/centering 标展示映射假设（原 mesh 通用 Part 名不证明电机映射）。
- `dashboards/advantagescope/assets/Robot_1778_2025/config.json`：整体 `Rz90·Rx90`，component `zeroedRotations(x90,z90)`、`zeroedPosition` 全 0。8 项沿用同样 zeroed 设置。
- **几何核对（r5）**：用户要求电梯在底盘中心、与 intake 平行。Trae 读取官方 2025 Sub Zero 照片（https://www.chillout1778.org/copy-of-robots-1 的 2025 部分）并核对原 GLB：底盘 XY 范围 ±0.4572 m；门架 X[-0.0508, 0]、Y[-0.1778, 0.1778]，基准 X=0/Y=0，厚度向后延伸；intake 安装 X=+0.3302 m，滚轮与门架横梁同沿 Y。原 GLB 装配坐标保持；原 geometry-study 图投影与遮挡排序不一致，已更正三维相机排序、补入真实官方照片及俯视图。

## 5. 官方 API 核对（已从 alpha-8 sources.jar 确认，无未决）

来源：
- wpimath：`/Users/yuhao1118/.gradle/caches/modules-2/files-2.1/org.wpilib.wpimath/wpimath-java/2027.0.0-alpha-8/9420b00fe3bb6bab9f6ceb3aeeb247e767c2fd9b/wpimath-java-2027.0.0-alpha-8-sources.jar`
- wpilibj：`/Users/yuhao1118/.gradle/caches/modules-2/files-2.1/org.wpilib.wpilibj/wpilibj-java/2027.0.0-alpha-8/8b7fe51323c67a561a6e7deb2d4bf54fdebd39e/wpilibj-java-2027.0.0-alpha-8-sources.jar`

已确认事实（删 "实施时核对/旧 API 回退"）：

- `org.wpilib.math.system.Models.singleJointedArmFromPhysicalConstants(DCMotor motor, double J, double gearing)` → `LinearSystem<N2,N1,N2>`，无重力的 angle/velocity/voltage 模型，状态 [angle, angular velocity]、输入 [voltage]，直接供 DCMotorSim 做 rollers。**无** `LinearSystemId.createDCMotorSystem` 旧 API，**无** `Models.createDCMotorSystem`/`dcMotorFromPhysicalConstants`。
- `SingleJointedArmSim` 构造 `(DCMotor, double gearing, double j, double armLength, double minAngleRads, double maxAngleRads, boolean simulateGravity, double startingAngleRads, double... measurementStdDevs)`；方法 `getAngle()`/`getVelocity()`/`getCurrentDraw()`/`setInputVoltage()`。角度 0 为水平，gravity 按 cos(q)。
- `DCMotorSim` 构造 `(LinearSystem<N2,N1,N2>, DCMotor, double... measurementStdDevs)`；`getAngularPosition()`/`getAngularVelocity()`/`getCurrentDraw()`/`setInputVoltage()`（非旧 `getAngularPositionRad`）。
- `ElevatorSim` current 方法 `getCurrentDraw()`（非 `getCurrentDrawAmps`）。
- `SimDevice` 位于 `org.wpilib.hardware.hal.SimDevice`；`Direction` 为 `INPUT`/`OUTPUT`/`BIDIR`（非旧 `kInput`/`kOutput`）；`createEnum(String, Direction, String[], int)`、`createBoolean(String, Direction, boolean)`。使用 SimDevice 的模块须关闭其资源，只 SIM 创建。
- arm q=θ-π/2 是坐标事实（θ 从下 0 起算，q 0=水平），不是 SIM 假设；q 的 min/max 各减 π/2。
- `InterpolatingDoubleTreeMap`：WPILib 提供，1778 已用。本任务 MechanismSafety 用此。

## 6. 采纳 / 不采纳汇总

**采纳**：
- 1778 setpoint、PID、减速比、互锁插值表（forward + inverse 双向、resolveStageTarget forward 表按最终 intake 选、constrainMotion 按实测 intake 选）、roller duty cycle、hasObject 双 debouncer 按 roller 模式选阈值、linebreak（源码常量）。HeldPiece 是**本方案简化归属记录**，不是 1778 源码常量。
- 1778 状态路径关键值：ArmSource/SourceIntake/PreHandoff/Handoff/ReverseHandoff/PreTrough/Trough；L2-L4 Prepare/Start/Place/After 原队值（AfterL4=PreHandoff+Down+SlowOut）；Algae 全路径。
- 2910 WantedState/SystemState/handleStateTransitions/applyStates 分离（Superstructure 持三 Subsystem 引用，命令持 requirement）。
- 254 实测输入驱动 Pose3d[]；roller pose = Rparent * RlocalAxis(angle)。
- 本工程 Config+Assembly+IO 模式 + 主线程单周期读取。

**不采纳**：
- 1778 双手柄（driver + operator PS5）→ 单 Xbox。
- 1778 `MirrorType`/`sideCloserToReef` 自动读场地/底盘 → 手动 Side LEFT/RIGHT；`SafeInsideRobotAngle` 按 side 镜像（源码 `ClosestToReef`）。
- 1778 `AutoAlgae` 自动选 high/low → 手动 Dpad 选 LowAlgae=.56515 / HighAlgae=.96825054 两个 preset（highOffset=.40310054 m）。
- 1778 场地距离门控（`atSafeReefDistance`/`atGoodScoringDistance`/`atSafeBargeDistance`/`atSafeProcessorDistance`/`atSafePlacementDistance`）→ 不搬，Start→Place 转移去掉距离条件。
- 1778 PopsiclePickup/PrePopsiclePickup → 未接键，不强制新增。
- 1778 auto 开头假 hasObject=true → 不采纳。
- 1778 `atSetpoint` 用 rawGoal 比较 → 不复刻 bug，用 effectiveGoal + StageReady。
- 1778 `positionFromAngle` 用 `Elevator.height`（实测）→ 保留用实测；r3 拆为 `resolveStageTarget`（forward 表按最终 intake 选）+ `constrainMotion`（每周期按实测选 forward/inverse），intake 收起许可始终查 Up inverse。
- 2910 `SubsystemDataProcessor` 多线程采样 → 与本工程主线程冲突。
- 254 `AStarSolver`/通用状态图框架 → 过重，用 switch 更可读。
- 二手 dashboard arm reduction 64.5 → 与源码 67.5 不符，用源码值。

## 7. 缺口

- **1778 电机型号**：源码 `TalonFX` 不足以证明是 Kraken 还是 Falcon。本任务 SIM 假设 `KrakenX60Foc`（与现有 ElevatorIOSim 一致），标 `// SIM assumption`。
- **SimIO 惯量**：1778 源码无 j 值。本任务 SIM 假设 arm J=0.1 kg·m²、intake J=0.02 kg·m²（均非实测），标 `// SIM assumption, not measured`。r1 的 arm J=2.0/intake J=0.5 会使 SingleJointedArmSim 重力所需电压远超 0.33·sin，明显超 0.1 rad 静态误差，r2 修正为合理初值。arm roller J 旧值 0.002 使 MM 整机空载 IN 电流持续 >20 A 约 0.65 s，超过 1778 的 0.15 s coral 去抖而误确认料件；改为结构估算 0.0001（0.2 kg·r 0.03 m 实心滚筒 J≈½·0.2·0.03²=0.00009，非 1778 实测），空载电流在去抖窗口内回落。intake roller/centering J 保持 0.002 不变（无 coral 去抖，不影响料件检测）。控制阈值（Idle 10 A / Active 20 A）和 Phoenix 官方电流读取不变。
- **滚轮 marker GLB**：1778 原资产不含独立活动滚轮组件。本任务新增 `model_5/6/7.glb`，由 Trae 用 primitive 工具生成，记录工具与来源。r6 已修正为索引三角网格（解决 AS mergeGeometries 因 indexed/non-indexed 混用丢弃 model_6/7），config.disableSimplification=true 保留小尺寸标记；AS GLTFLoader + optimizeGeometries 验证三个 roller 各 1 个正常网格。
- **HALSIM GUI Keyboard0**：本 worktree 旧 simgui-ds 只有 3axes/4buttons，r6 已配置完整 Xbox 映射（axes 0/1/2/3/4/5 + 全按钮 + 松键回中）；只改任务 worktree 本机输入配置，不混入 robot 逻辑，不触碰 main 未提交文件。本机实体 USB Xbox 未连接，不写已实测。
- **基线**：创建基线 e57e574（62 tests），当前实施基线 e32b36b（82 tests，`git rebase main` 后 `./gradlew build` 成功，0 failures/0 errors/0 skipped，Spotless 通过）。main 新改动为摄像头 constrained PnP/连接状态，共同文档 logging.md 保留新增 Connected/CONSTRAINED 说明。r6 验收完成：135 项全通过，7 段 SIM 场景全通过，原生 REPLAY 105 字段无不一致。

## 8. r3 作者首轮与 Trae 复核记录

简短记录 r3 相对 r2 的修正（作者首轮提出），以及 Trae 复核 r3 的发现：

1. **安全算法拆为两函数**：r2 的单 `MechanismSafety.clamp` 每周期对 requested 做 clamp，stageTarget 概念混在 StageReady 判据里。r3 拆为 `resolveStageTarget`（阶段进入一次，forward 表按**最终 intake 姿态**选：Down 7 点 / Up·Trough 20 点）+ `constrainMotion`（每周期按实测选 forward/inverse 表）。StageReady 比较 measured 与**锁定 stageTarget**，不是每周期 effective。
2. **intake 收起许可查 Up inverse**：r2 的 `unsafeToGoUp` 用 constrainMotion 同一选表（intake 实测 Down 时用 Down inverse）。r3 修正为**始终查 Up inverse**（20 点表），因为收起是向 Up 运动，约束应以 Up 配置为准。实例 arm=-78°/elevator=.14m：Up 允许 44.7907°，Down 允许 105.8458°——若误用 Down inverse 会放过不安全姿态。
3. **positionFromAngle limit≈π 细节**：r2 只写 center 按分支。r3 补 limit≈π 直接放行、满自由 ±350° 最近等价、部分自由 center±limit∩物理行程三规则与实例。
4. **HeldPiece + ObservationValid**：r2 只有 hasObject/hasCoral 实时观测。r3 加 `HeldPiece` 枚举（NONE/CORAL_ARM/CORAL_INTAKE/ALGAE_ARM）保存最后确认归属，`ObservationValid` 区分有效观测；Off/disabled/故障保持实际观测值，协调器仅用有效观测确认物料变化。
5. **物料超时 → FAULT_LATCHED**：r2 物料超时 → CANCEL。r3 修正为 → FAULT_LATCHED（卡料是故障，不是正常取消），计时从送料实际启用开始一次。
6. **L2 SlowOut 到点后启用**：r3 明确 L2 Place 的 SlowOut 在 Place 到点后启用（与 L3/L4 Off 并列时不立即转）。
7. **驾驶映射**：r2 写"LB 慢速/L3 锁轮"但未说明从现有代码库映射的变更。r3 明确 LB=robotRelative→slow 等 6 键变更，robotRelative 固定 false，Start 移除 alignPose/holdHeading 门控。
8. **Algae preset**：r2 状态表用 AutoAlgae。r3 改为手选 LowAlgae=.56515 / HighAlgae=.96825054，记录 highOffset=.40310054 m。
9. **kV 换算**：r2 spec 写 kV=0.0159 V/(rad/s) 未给来源。r3 把换算（0.1 V/(rot/s) ÷ 2π）移至本文件 §1.1。
10. **9 GLB + README**：r3 明确 assets 共 9 GLB，同步 `dashboards/advantagescope/README.md`。

Trae 复核 r3 发现表/图/例子未同步（Place→After 条件、Algae score 出口、Java 占位 API、L2 Place intake 表/margin 重复加、resolve 用实测应为目标几何、center 满自由例外、日志键不统一、AutoAlgae raw 与 LowAlgae 混淆、HeldPiece 非源码常量），r4 按本反馈修正；新功能尚未实施。

9. **r5 独立评审修正**：独立评审发现上述三处，r5 修正；新功能待实施：
   - **释放后继续 Coral 转运**：intake 已有 Coral、arm 未确认持料时松 RT，LT 按 L2/L3/L4 → PRE_TRANSFER→HANDOFF→PREPARE_SCORE，L1 直接 PRE_TROUGH；CORAL_ARM 持 L1 时 LT→REVERSE_HANDOFF→PRE_TROUGH。Dpad 只改选择，LT 才执行准备。宏动作所属按住键：取料 RT/A/Y、准备 LT、得分 RB（RB 优先于仍按住的 LT）。正常按住动作释放后停止送料并安全回到对应 Idle，已确认归属保留，内部回收阶段走到稳定完成；当前动作完成也结束旧请求，须松键再新按。
   - **HeldPiece 资格与 S4 一致**：状态表入口按 Mode+HeldPiece 判定；Idle 保持姿态/roller 按归属；X 只改操作 Mode 不改归属；S4 的 Y 取高和 A Descore 是无料起点操作，持 ALGAE_ARM 须先吐料清空再新按 A，不再写"持 Algae 后可直接 Descore"。
   - **清空确认只用实际吐料后的新有效样本**：反例是 Off 期间电流 0 让实时 HasObject=false，After 启动后电流 25A 但旧 Debouncer 前 .15s 仍 false。修正：送料实际启用时清空 clearSince，只有 connected/enabled、上一周期实际 roller 已 Out/SlowOut 且当前原始电流低于阈值的有效样本累计清空时间，高电流或无效样本重置，连续低电流达 .15s 且实时 HasObject=false 确认归属 NONE；25A 卡料始终阻止清空，2s→FAULT_LATCHED。原始电流和两个实时 Debouncer 正常计算，HeldPiece 保留最后确认事实。
