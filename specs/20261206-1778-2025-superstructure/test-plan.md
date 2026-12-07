# 测试计划

> 与 spec r7 同步。r6 由用户授权自行同步 spec 并完成实现/验收；r7 由用户 2026-12-07 授权自行同步 spec 并实现，Trae 做运行验收。

范围：SIM（macOS 本机）+ 普通测试 + REPLAY。实车/Windows/Linux 不在本轮。r7 SIM/REPLAY 验收完成，待用户最终验收：`./gradlew spotlessApply build` BUILD SUCCESSFUL，142 项 JUnit 全通过（0 failures/0 errors/0 skipped；新增 MaterialSimulationTest 7 项，旧 135 项保留）；r7 4 段 SIM 场景（coral/algae/interruptions/manual）全部 request-audit failure_count=0，三轴 max_request_goal_error=0.0，8 组件恒定；原生 REPLAY 3029 共同时间戳/105 字段无不一致/Robot/Components 3028 共同样本误差 0。r7 SIM 输入分两类：coral/algae/interruptions 三段经官方 HALSIM WebSocket 注入 DriverStation/Joystick 按钮，NT 只读，脚本不写任何 SimDevice；manual 单独关闭 `sim:material/automatic` 并手动改变 `blocked`/`clear` 验证空载与卡料。两类均为仿真注入，非实体 DS/Xbox 实测。r6 历史验收（135 测试/7 段 SIM/2650 共同周期/9 张截图）为历史计数：`./gradlew build` BUILD SUCCESSFUL，135 项 JUnit 全通过（SuperstructureTest 23、MotionConstrainerTest 12、StageTargetResolverTest 11、ArmIOSimNoLoadCurrentTest 1，其余含 ElevatorStateMachineTest/RobotContainerTest/RobotVisualizerTest 等）；7 段 SIM 场景（full/jam/source/trough/pending/arm-source/algae-extra）全部 request-audit failure_count=0；原生 REPLAY 2650 共同时间戳/105 字段无不一致/Robot/Components 2649 共同样本误差 0。旧 134 并非全是 PositionVoltage 近似测试——仅相关 4 项 Phoenix SIM 测试改成 resumeTiming+Timer.delay(10ms)，另新增空载/blocked 测试。r6 SIM 闭环测试（resumeTiming+Timer.delay(10ms) 推进真实 Timer 与官方 CAN 时序）：三机构同一 MotionMagicVoltage 请求路径；校准未完成不推进物理、有效反馈断言初始π、CORAL_GROUND_INTAKE 稳定.15s 不故障、空载 RT 物料超时 FAULT、follower 停止验证移 elevator 同包（只断言位置差异，200 周期×10ms=2s）。

## 1. 普通测试

| 需求 | 场景 | 命令/操作 | 预期结果 |
| --- | --- | --- | --- |
| FR-010 | U1 构建通过 | `./gradlew compileJava` `./gradlew compileTestJava` `./gradlew spotlessCheck` | 编译/格式通过；CombatA/B Assembly：SIM→IOSim/REPLAY→空/COMBAT_A/B→commissioned=false 返回空 IO |
| FR-003 | U2 StageTargetResolver/MotionConstrainer 单元 | `./gradlew test --tests frc.robot.subsystems.superstructure.StageTargetResolverTest --tests frc.robot.subsystems.superstructure.MotionConstrainerTest` | resolveStageTarget forward 表按最终 intake 选（Down 7 点/Up·Trough 20 点）；constrainMotion 20 点+7 点 forward/inverse 双向全覆盖；intake 收起许可始终查 Up inverse；intake 未 Down 时 inverse 用 20 点表；side 切换 center 按当前分支；positionFromAngle limit≈π/满自由/部分自由；arm=-78°/elevator=.14m 实例（Up 44.7907°/Down 105.8458°）；armFreedom→elevatorMin 单调 |
| FR-004 | U3 hasObject/HeldPiece 单元 | `./gradlew test --tests frc.robot.subsystems.superstructure.SuperstructureTest` | FakeArmIO current=25A + roller 模式非 Idle 持续 0.15s → hasObject=true；AlgaeIdle 模式 0.25s；Idle/SlowIdle 阈值 10A 其余 20A；ObservationValid 在 Off/disabled/故障保持实际观测；HeldPiece 摄入/转运/放料确认更新；FakeIntakeIO linebreak=false → hasCoral=true；REPLAY 输入恢复一致；**Off0→After25A 反例**：Off 期间电流 0 使实时 HasObject=false，After 启动后电流 25A，clearSince 不累计（高电流重置），2s→FAULT_LATCHED；只有 After roller 实际启用后连续低电流 .15s 才确认清空 |
| FR-009 | U4 自动 infra 保留 | `./gradlew test --tests frc.robot.RobotContainerTest` | `DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS)` + `container.autoCommand("Hold")` 调度中 TeleopSuperstructureCommand 不 scheduled；Utility/disabled 同理；auto 只 require Drive |
| — | U5 电梯状态机维护 | `./gradlew test --tests frc.robot.subsystems.elevator.ElevatorStateMachineTest` | goal 钳制/超时/稳定/禁用仍通过（upper/lower 换新表常量） |
| FR-002 | U6 Phoenix IO 闭环 SIM | `./gradlew test --tests frc.robot.subsystems.superstructure.SuperstructureTest.simIOCalibratesToPiThenGroundIntakeStableNoFault --tests frc.robot.subsystems.superstructure.SuperstructureTest.simIOGroundIntakeNoLoadTimesOutAsMaterialTimeout --tests frc.robot.subsystems.elevator.ElevatorIOSimFollowerStopTest --tests frc.robot.subsystems.superstructure.SuperstructureTest.simIOWrongKpMovesElevatorWrongDirection` | resumeTiming+Timer.delay(10ms) 推进真实 Timer 与官方 CAN 时序；三机构同一 MotionMagicVoltage 请求路径；校准未完成不推进物理、有效反馈断言初始π；CORAL_GROUND_INTAKE 按 spec 容差稳定.15s 不故障；空载 RT 物料超时→FAULT_LATCHED(MATERIAL_TIMEOUT)；follower 停止用同包 protected follower + VoltageOut(0)，只断言位置差异（200周期×10ms=2s）；负kP 反例不达目标；设备 finally close。全通过。 |
| FR-012 | U7 MaterialSimulation 模型 | `./gradlew test --tests frc.robot.simulation.MaterialSimulationTest` | 自定义时钟 + SimDevice/SimDeviceSim 验证：连续送料 0.4s 不触发、0.6s 触发 clear=false；未送料（IDLE/GROUND_INTAKE+OFF）不触发；停止送料重置计时（0.3s+停止+0.3s 不触发）；手动模式取消计时保留状态（切回自动后 0.6s 触发）；转运事件完成后在 IDLE 保持 blocked=true+clear=true；AFTER_SCORE 不在 arm Off 期间计出料（仅 arm SLOW_OUT 后触发 blocked=false）；ALGAE_PRE_GET 不自动抓料、ALGAE_GET 触发 blocked=true。已有 r6 测试不改成乐观假反馈。**r7 全通过（7 项）。** |

## 2. SIM 仿真场景

起点 `2,2,0`；HALSIM GUI Keyboard0 完整 Xbox 映射（axes 0/1/2/3/4/5 + 全按钮 + 松键回中，本 worktree 配置）。`./gradlew run` 是持续进程，代码变化后先停旧再重启。本机实体 USB Xbox 未连接，不写已实测。

**r7 自动物料**：SIM 默认 `sim:material/automatic=true`，取料/转运/得分连续送料 0.5s 后自动写入 blocked/clear，只需 Xbox 动作键无需每步切 GUI。`automatic=false` 恢复手动 GUI 物料（S2-S3 步骤 3/4/8 的手动设值仍可用于卡料/空载/超时测试）。

| 需求 | 场景 | 命令/操作 | 预期结果 |
| --- | --- | --- | --- |
| FR-001 | S1 SIM 启动 | `./gradlew build`；`HALSIM_EXTENSIONS=$PWD/build/jni/release/libhalsim_gui.dylib ./gradlew run -Dfrc.sim.pose=2,2,0`；DS 使能 teleop | SIM 启动；AS 3D 显示 8 组件；SystemState=CORAL_IDLE。**注意**：disabled 初态电梯在 0（Down），使能 teleop 后 CORAL_IDLE 声明 PreHandoff 0.9144 m，电梯会升到 PreHandoff——这不是"机构无运动"，是正常收起。区分 disabled 低位初态和 enabled 收起后。 |
| FR-001 | S2 Coral 地面摄入+转运 | S1 + 按住 RT + SIM GUI 设 `sim:intake:linebreak`=false（有料）；HANDOFF 阶段设 `sim:arm:rollerBlocked/blocked`=true | intake.pivot 到 Down（AS 可见）；intake.roller=In；hasCoral=true、HeldPiece=CORAL_INTAKE → **CORAL_PRE_HANDOFF**（先到 Handoff 高度/ArmDown/IntakeUp 稳定）→ **CORAL_HANDOFF**（arm In/intake Out，设 blocked=true 让 Phoenix 算 stall 电流）→ arm.hasObject、HeldPiece=CORAL_ARM → CORAL_IDLE。转运后设 linebreak=true 并释放 RT 后才允许重新摄入。linebreak：true=通/无料，false=挡/有料。 |
| FR-001, FR-002 | S3 Coral L4 得分 | S2 转运完成 + 释放 RT + Dpad Up + 按住 LT + StageReady 后按住 RB；After 到点且 roller 实际启用后 SIM GUI 设 `sim:arm:rollerBlocked/blocked`=false | PREPARE_SCORE(L4)→START_SCORE→PLACE_SCORE(roller Off)→StageReady→AFTER_SCORE(PreHandoff+Down+SlowOut，到点后启用)→After到点+roller启用→设0A→clearSince有效清空、HeldPiece=NONE→CORAL_IDLE。L2/L3 同流程参数化（Start 130°/L4 135°，Place 105°/L4 100°，L3 Place Off/L2 SlowOut 到点后启用）。 |
| FR-001 | S4 Algae Y reef 取 + A descore | S1 + X 切 ALGAE + Dpad Up + 按住 **Y**（reef 取高）+ SIM GUI 设 `sim:arm:rollerBlocked/blocked`=true | ALGAE_PRE_GET→ALGAE_GET→arm.hasObject、HeldPiece=ALGAE_ARM→ALGAE_POST_GET→ALGAE_REST。**A descore 是无料起点操作**：持 ALGAE_ARM 时按 A 不进 Descore，须先通过 processor/barge 吐料确认清空（HeldPiece→NONE）后松键再新按 A 才进 ALGAE_DESCORE→!A→ALGAE_REST/ALGAE_IDLE。S4 是 Y 取（无料起点）、A descore（无料起点）。 |
| FR-005 | S5 臂侧切换（SIDE_CHANGE） | S3 中按 Back | arm 先到当前侧 SafeInsideRobotAngle 140° → 最近 Up（±π 等价角）→ 翻 side → 新侧等价角（如 +220°）→ 新侧 IDLE。`Arm/Inputs/PositionRad` 连续无 wrap、**SIDE_CHANGE 跨侧段不穿越 Down0**（起点可来自 Idle Down、完成后可回 Idle Down）。**换侧完成后松旧键、再按 LT**，展示 LEFT 实际倾斜。 |
| FR-006 | S6 disable 中断 | S3 SCORE 中 DS disable | 机构电压=0；FAULT_LATCHED；恢复 enabled 后**键全松**才解除，不自动进 SCORE。 |
| FR-006 | S7 正常取消 | S3 中按 B | CANCEL → arm 收内/Up → 电梯降 → intake Up → CORAL_IDLE；rollers Off。 |
| FR-006 | S8 卡料物料超时 | S3 中按住 RB，After 到点且 roller 实际启用后保持 `sim:arm:rollerBlocked/blocked`=true 不设 false（Phoenix 原生电流识别堵转） | **物料超时 2s → FAULT_LATCHED**（不是 CANCEL，不是运动超时）；计时从 After roller 实际启用开始一次。**Off0→After25A 反例**（Fake IO 单测）：Off 期间电流 0 使实时 HasObject=false，After 启动后 Fake IO 电流 25A，clearSince 不累计，2s→FAULT_LATCHED——不因旧 Debouncer false 而误判清空。 |
| FR-008 | S9 REPLAY | `AKIT_LOG_PATH=<本次覆盖操作/改选/禁用/恢复的源日志> ./gradlew run`（先停 SIM） | 比较共同记录周期：Driver/IO、阶段/目标/HasObject、8 组件；离散值一致，数值误差≤1e-6；时间采样差异说明实际原因，采用现有 SDK 读取方式。`/ReplayOutputs/Robot/Components` 重算 8 项。**r7 实测：r7-coral.wpilog→r7-coral_replayed.wpilog，3029 共同时间戳/105 字段 0 不一致/无缺字段，Robot/Components 3028 共同样本误差 0.0。** |
| FR-007, FR-011 | S10 AS 截图（前后配对） | S2/S3/S4/S5 各截运动前后 | report.md 嵌入 ≥4 张截图，覆盖每个自由度前后两点：电梯低/高、arm 左/右、intake 上/下、arm roller/intake roller/centering 各有两时间点角度可见，roller 用前后两个时间点截图和角度日志证明。每张标注操作、SystemState、日志时间戳、`.wpilog` 文件名。图路径放 worktree `.trae/verification/1778-2025-superstructure/`。**r7 实测：7 张 r7 截图（ground_handoff_feeding、l4/l3/l2/l1_prepare、algae_processor/barge_prepare）覆盖 Coral 四档与 Algae 两种得分；r6 历史 9 张截图覆盖全部自由度前后配对，保留标记为 r6 历史结果。** |

补充覆盖（可并入上述连续 SIM 操作，不单独堆测试）：
- **L1 reverse handoff（CORAL_ARM→CORAL_INTAKE）**：S2 转运后持 Coral（HeldPiece=CORAL_ARM），Dpad Right 选 L1 → CORAL_REVERSE_HANDOFF（arm Out/intake In，linebreak 确认 intake.hasCoral）→ CORAL_PRE_TROUGH → RB → CORAL_TROUGH（TroughOut）→ !RB 或有效 linebreak 清空 → CORAL_IDLE。**持 CORAL_INTAKE 选 L1 时直接 PRE_TROUGH**（不经 REVERSE_HANDOFF）。
- **释放后继续 Coral 转运**：S2 地面摄入后持 CORAL_INTAKE（intake.hasCoral、arm 未确认持料），**松 RT** 后按住 **LT**（Dpad 选 L2/L3/L4）→ CORAL_PRE_TRANSFER→CORAL_HANDOFF（转运成功 HeldPiece=CORAL_ARM），LT 仍按住则继续 CORAL_PREPARE_SCORE，RB 得分。若选 L1 则 LT 直接 CORAL_PRE_TROUGH（不经转运）。持 CORAL_ARM 选 L1 时 LT 启动 CORAL_REVERSE_HANDOFF→PRE_TROUGH。Dpad 只改选择，LT 才执行准备。正常按住动作释放后停止送料并安全回到对应 Idle，已确认归属保留；当前动作完成后须松键再新按。
- **Coral 直接 ArmSource（A）**：S1 + 按住 A → CORAL_ARM_SOURCE（Down 电梯+Up arm+In roller）+ SIM GUI 设 `sim:arm:rollerBlocked/blocked`=true → arm.hasObject、HeldPiece=CORAL_ARM → CORAL_IDLE。
- **Coral SourceIntake（Y）**：S1 + 按住 Y → CORAL_SOURCE_INTAKE + SIM GUI 设 `sim:intake:linebreak`=false → hasCoral、HeldPiece=CORAL_INTAKE → CORAL_PRE_TRANSFER → HANDOFF → HeldPiece=CORAL_ARM → CORAL_IDLE。
- **Algae 地面/processor/barge**：S4 ALGAE 模式 + RT 地面取 → ALGAE_PRE_GROUND→ALGAE_GROUND→EXIT_GROUND→ALGAE_REST；持 ALGAE_ARM 时 LT+DpadLeft processor → PRE_PROCESSOR → RB → SCORE_PROCESSOR；LT+DpadRight barge → PRE_BARGE → RB → SCORE_BARGE。持 ALGAE_ARM 时按 A 不进 Descore，须先通过 processor/barge 吐料确认清空后再新按 A。
- **模式与手柄/机构断连恢复**：S3 中 X 切模式保留 HeldPiece（持 Algae 时回 AlgaeRest 保持 Idle，不回 CoralIdle）；Mode 与持料不匹配时回保持 Idle，选择匹配 Mode 后再操作；手柄断连 → FAULT_LATCHED；恢复连接+enabled+键全松+新请求 → IDLE。

## 3. SIM 输入场景（官方 SIM GUI 验证入料/转运/吐料/卡料）

S2-S3 的 SIM GUI 操作序列（验证物料输入不能凭控制按钮伪造）。linebreak：**true=通/无料，false=挡/有料**。

| 步骤 | SIM GUI 操作 | 控制层观察 | 预期 SystemState |
| --- | --- | --- | --- |
| 1 | 不改 SimDevice | intake.linebreak=true（默认通，无料） | CORAL_IDLE |
| 2 | 按住 RT | intake.pivot→Down，roller=In | CORAL_GROUND_INTAKE |
| 3 | 设 `sim:intake:linebreak`=false（料到位） | intake.hasCoral=true | CORAL_PRE_HANDOFF → CORAL_HANDOFF |
| 4 | 设 `sim:arm:rollerBlocked/blocked`=true（料到 arm，roller 模式非 Idle） | arm.hasObject=true（0.15s debounce）；HeldPiece→CORAL_ARM | CORAL_IDLE |
| 5 | 转运后设 `sim:intake:linebreak`=true 并释放 RT | （RT 释放后才允许重新摄入） | CORAL_IDLE |
| 6 | 按住 LT + Dpad Up | elevator→L4, arm→AboveScoreCoral | CORAL_PREPARE_SCORE |
| 7 | 按住 RB | arm→L4ScoreCoral 135°→L4FinishScoreCoral 100°, roller Off(L4) | CORAL_START_SCORE → CORAL_PLACE_SCORE |
| 8 | **先等 After 到点且 roller 实际启用**，再设 `sim:arm:rollerBlocked/blocked`=false（料吐出） | arm.hasObject=false（After roller 启用后判清空，clearSince 从送料实际启用计时，连续低电流 .15s 确认）；HeldPiece→NONE | CORAL_PLACE_SCORE→StageReady→CORAL_AFTER_SCORE→clearSince有效清空→CORAL_IDLE |
| 9 | 卡料场景：重复 1-7，步骤 8 在 After roller 启用后保持 `sim:arm:rollerBlocked/blocked`=true 不设 false（Phoenix 原生电流识别堵转）。**Off0→After25A 反例**（Fake IO 单测）：Off 期间电流 0 使实时 HasObject=false，After 启动后 Fake IO 电流 25A，clearSince 不累计（高电流重置） | arm.hasObject 保持 true（blocked 阻止清空），**物料超时 2s → FAULT_LATCHED**（计时从 After roller 实际启用开始）；不因旧 Debouncer false 误判清空 | FAULT_LATCHED（非 CANCEL） |

## 4. 未验证项

- **实车 COMBAT_A/B**：commissioned=false，Phoenix IO 类已存在而未实车 commissioning；实车精度/CAN/固件不在本轮。
- **Windows/Linux**：仅 macOS 本机验证；设计仍跨平台。
- **MotionMagic 整机 SIM**：三机构 REAL/SIM 同一 MotionMagicVoltage 请求路径（删除 PositionVoltage 近似）；`./gradlew build` 142 项全通过（r7，新增 MaterialSimulationTest 7 项）；r7 4 段 SIM 场景（coral/algae/interruptions/manual）全部 request-audit failure_count=0，三机构 max_request_goal_error=0.0；所有场景 component_counts 恒为 8（8 组件 Pose3d[] 全帧输出），ControlMode 非故障帧全为 MotionMagicVoltage。r6 历史 7 段 SIM 场景（full/jam/source/trough/pending/arm-source/algae-extra）同为历史结果。4 项 Phoenix SIM 测试用 resumeTiming+Timer.delay(10ms) 推进真实 Timer——本轮 r7 整机 SIM 场景已取证（r7-*.wpilog + request-audit）。
- **1778 电机型号**：源码 TalonFX 不足以证明 Kraken/Falcon；SIM 假设 KrakenX60Foc。
- **实体手柄**：r7 SIM 输入分两类——coral/algae/interruptions 三段经官方 HALSIM WebSocket 注入 DriverStation/Joystick 按钮，NT 只读，脚本不写任何 SimDevice；manual 单独关闭 `sim:material/automatic` 并手动改变 `blocked`/`clear` 验证空载与卡料。两类均为仿真注入，非实体 DS/Xbox 实测；本机未接实体 USB Xbox。

## 5. 真实硬件操作

本轮无。commissioned=false；不部署、不归零、不动电压。实车部署与硬件操作需用户单独授权，不在本 spec 范围。

## 6. 截图与报告要求

`report.md`（验收后填写，之前不创建）必须：
- 嵌入 ≥4 张本次运行的真实 AdvantageScope 截图（不是 CAD 预览、不是 AI 生图、不是旧日志）。
- 运动用**前后配对**（≥4 只是数量下限）；每个自由度（电梯、arm 左右、intake 上下、arm roller/intake roller/centering）必须实际可见运动，roller 用前后两个时间点截图和角度日志证明，至少有相应两时间点角度与截图。
- 每张截图标注：操作（如 "S3 Coral L4 PLACE_SCORE，RB 按住"）、SystemState、日志时间戳、`.wpilog` 文件名。
- 图路径放 worktree `.trae/verification/1778-2025-superstructure/`（git-workflow 截图忽略目录），由 report 相对链接嵌入，保留 wpilog 和时间。
- 静态 CAD/几何预览不能代替验收；缺模型/截图则 FR-007/FR-011 未完成，不写"部分通过"，不用占位文本代替最终图。

## 7. main 同步复验

2026-12-07 rebase 到 main 1baadee 后，GLM 补底盘测试创建设备前恢复 HAL 时钟，避免前序机构测试暂停时钟影响 native Notifier/CAN 采样；生产代码与测试断言不变。标准 build 142 项全通过，coral/algae/interruptions/manual 四段 SIM 全通过、请求核对零错误，8 组件持续输出；新 Coral 日志原生回放 2983 共同周期/105 字段一致，组件 2982 共同样本误差 0。日志与测量见 report.md 第 8 节；前文截图仍为 rebase 前 r7 验收证据。
