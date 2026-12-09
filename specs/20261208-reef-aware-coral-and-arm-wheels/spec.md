# Reef 感知 Coral 得分 + 9 组件可视化 Full Spec

日期：2026-12-08；Revision：r2；状态：approved。
用户确认：对话方案授权（用户明确"切换到2025就行了""你可以开始实现"，此前"spec自己更新我不看，我只看最终验收"）。
关联 spec：`specs/20261206-1778-2025-superstructure`（已完成，不追改）。本任务在其基础上增加 reef 感知与场地切换。

## 1. 背景与目标

当前 Superstructure 的 Coral L2–L4 得分链不感知 reef 位置：arm 等价角只选最近分支，抬起和收回时可能直接穿过 reef 结构。场地仍用 2026 Rebuilt welded 布局。RobotVisualizer 只发布 8 项组件，缺少远 X 轮组。

本任务达到的行为：

- 场地切换到 2025 Reefscape welded，视觉与纯 field 策略共享现有 Field，不增定位器。
- Coral L2–L4 根据 Localization 本周期蓝方坐标位姿 + 已记录联盟自动选就近得分侧，按 1778 算法抬起时背离 reef 绕行。动作开始锁定 side/连续角分支，动作中姿态抖动不重选；净空每周期最新 pose。L1/Algae 原行为保留。
- reef 近时限制回收路径；L2/L3 放料后等车退远才继续 After 阶段。等待期间按实际限制暂停对应机构运动计时（非"mechanisms 已就绪所以不超时"）：定位/联盟/无侧等待三机构固定快照、roller OFF、ready false，三轴计时一并暂停；reef 钳制确实改变 arm 目标时暂停 arm 计时；arm 受限经车内约束抬高电梯 effective、使电梯无法达到 stage 目标时电梯也暂停；intake 不受 reef 限制继续计时。限制解除后继续累计，真正超时仍 fault。定位不可信/联盟未知不能猜侧或放行场地净空：等待期间日志说明等待原因。取消/禁用原语义保持，取消时仍安全等待场地净空，不直接穿过 reef。
- P/Back 手动侧覆盖与自动关系简单清楚：Idle 切侧作为下一次得分动作的一次覆盖，在得分动作实际启动时消费；side-change 完成和非得分取料不消费。动作中不改已锁定 plan；保留现有安全取消/切侧流程。
- 启动+首次使能、尚未执行机构动作时 arm 保持 UP（Elevator.DOWN + Arm.UP + Intake.UP），与仿真初始姿态一致。禁用/使能不清 startup。第一次有效机构动作后继续原状态机，不把每次 Idle 都强制 Up。
- reef 净空钳制范围限本次 Coral L2–L4 动作及其安全回收；L1/Algae/普通取料不受 live reefContext 钳制。active reef 动作中定位失效/联盟未知保持机构并等待，不因 ReefContext.invalid 放行。无手动覆盖且 side=NEITHER 时不锁定默认侧执行得分，待侧可判定再一次锁定。
- 回收包括松开 LT/RB 直接进 Idle、CANCEL 到点后进 Idle、动作完成进 Idle；不在 enterIdle 瞬间清 plan 并解除 field 净空导致 Idle.DOWN 穿 reef。保留到安全回收完成或明确已远离，计划寿命由协调器表达。禁用/故障恢复同样保留尚未完成安全回收的上下文。
- RobotVisualizer 从 8 组件改 9 组件，新增远 X 轮组。

明确不做的事：

- 不改 Arm 物理 J、电流阈值或设备链。
- 不改 Phoenix IO、底盘 IO 或视觉 IO。
- 不增定位器、不自建 reef 几何查询（reef 中心常量源 1778，归 FieldConstants/FieldGeometry）。
- 不改 simgui-ds.json。
- GLB/config/SOURCE 资产由 Trae 处理（已拆原 16 个黑 primitive 到组件 5/8、静态支架 14 primitive，两轴偏移来自模型；资产校验已通过，几何零角变换误差 5.55e−17m；AS 原生截图已采集，详见 report）。

## 2. 现状与调研

现有数据流：`beforeScheduler` 读输入 → `drive.updateLocalization()` 融合位姿 → 调度 → `afterScheduler` 输出 + 可视化。Superstructure 持 Elevator/Arm/Intake 三引用，阶段机纯状态转换，`StageTargetResolver` 阶段进入一次配对 stageTarget，`MotionConstrainer` 每周期 clamp effective。

`StageTargetResolver.resolveContinuousArmTarget` 只选最近等价角（±350° 行程内 raw+2kπ 最近者）。`MotionConstrainer` 只有车内互锁（elevator-arm forward/inverse 表），无 reef 感知。`Localization.current().pose()` 返回蓝方坐标位姿，`healthy()`/`precise()` 判断质量。联盟来自 `DriverIOInputs`（disabled 时记录，适用于 Replay）。

1778 参考算法（commit 217cfdb）：
- `sideCloserToReef`：reef 中心方向与 robot-right 方向夹角，70°..110° deadzone = Neither；<90° Right；>90° Left。
- `positionFromAngle`：±350° 等价角二选一。reef 右且 arm<90° 选负分支（向左绕）；reef 左且 arm>-90° 选正分支；Neither 选最近。
- reef 近时钳制：arm>90° 且目标<90° 且 reef 右且太近 → 钳到 π-SAFE_INSIDE；左对称。
- L2/L3 Place→After 门要求 `atSafePlacementDistance`（60in=1.524m）；L4 无此门。
- `BLUE_REEF_CENTER=(4.48945,4.0259)`，`SAFE_DISTANCE_FROM_REEF_CENTER=70in=1.778m`，红联盟只镜像 reef 中心 X。
- 详细调研见 [调研](research.md)。

## 3. 拟议方案

### 新增 `ReefStrategy` 纯策略类

纯函数，不读子系统/场地布局对象。输入蓝方位姿 + 联盟 + reefCenter，输出 `ReefContext`（reef 近侧 + 净空 + 有效性）。同时提供 reef 感知等价角选择和 reef 近距离 arm 钳制，供 `StageTargetResolver` 和 `MotionConstrainer` 调用。

### `StageTargetResolver` 改动

`resolveContinuousArmTarget` 新增 `ReefSide` 参数：reef-aware 状态用 1778 分支选择，非 reef-aware（L1/Algae/Idle）用原最近等价角。`resolveStageTarget` 透传 `ReefSide`。分支在动作开始锁定，动作中不重选。

### `MotionConstrainer` 改动

`constrainMotion` 新增 `ReefContext` 参数：先做 reef 近距离 arm 钳制（arm 抬起中背离 reef），再做车内互锁做最终解算（reef 先于车内，避免车内 clamp 把危险 target 变到 reef 条件不再成立的区间而放行）。净空每周期最新 pose。

### `Superstructure` 改动

构造器新增 pose/allianceKnown/precise/reefCenter 供应者（reef 中心由 FieldGeometry.reefCenter 供应，已按联盟镜像，不再需要 redAlliance/fieldLength）。每周期计算 `ReefContext`。reef-aware 状态（Coral L2–L4 scoring）进入时：
- 若无手动覆盖且定位可信：按 reef 近侧自动选 arm side。
- 锁定 reefSide 供分支选择，锁定持续整个动作链（PREPARE→START→PLACE→AFTER）。
- 非 reef-aware 状态重置 reefSide 锁定（用 NEITHER），但不立即清除 reefClampActive 或安全回收上下文（reefClampActive 释放见下）。

L2/L3 Place→After 门要求 `atSafePlacementDistance`；等待期间按实际限制暂停对应机构运动计时（详见 §3 StageTiming），非 mechanisms 已就绪而免超时。

### `SelectionState` 改动

新增 `manualSideOverride` 标志：SIDE_CHANGE 完成时置 true，`markActionCompleted` 时清除。reef-aware 动作启动时若标志为 false 则自动选侧。

### `CoralStageMachine` 改动

`handlePlaceScore`：L2/L3 额外要求 `ctx.atSafePlacementDistance()` 才转 AFTER_SCORE。L4/L1 原行为。

### `MaterialSimulation` 改动

新增 `CORAL_PLACE_SCORE` 与 `CORAL_AFTER_SCORE` 共用实际 OUT/SLOW_OUT 连续 0.5 秒自动清料；L3/L4 PLACE OFF 不会触发清料；`automatic=false` 不自动解除真实卡料。物料确认清空后 `material.resetFeed()`，防 PLACE 等待净空误超时。不改历史 20261206 spec。

### `RobotVisualizer` 改动

8→9 组件。组件 5（近 X 轮组）local offset 改 (0.0597035382,0,0.5334)，绕 arm-local Y 转。新增组件 8（远 X 轮组）offset (0.2451235382,0,0.5334)，同绕 arm-local Y 转，使用同一 `arm.rollerAngleRad()` 反向映射。6/7 intake 原样。

### `FieldConstants` 改动

`LAYOUT` 从 `FRC_2026_REBUILT_WELDED` 改 `FRC_2025_REEFSCAPE_WELDED`。新增 `BLUE_REEF_CENTER` 常量（源 1778，4.48945, 4.0259）。

### `RobotContainer` 改动

注入 `() -> drive.localization().current().pose()`、`controls::allianceKnown`、`() -> drive.localization().precise()` 和 `() -> FieldGeometry.reefCenter(field, controls.redAlliance())` 到 Superstructure。组合根只做依赖连接。

### 不变化的

Phoenix IO、底盘 IO、视觉 IO、Arm 物理 J/电流阈值/设备链、主周期顺序、线程边界、回放路径。

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | 场地切换 2025 Reefscape welded | `FieldConstants.LAYOUT` 为 2025 枚举；FieldTest 通过；视觉与 field 策略共享同一 Field | test-plan T1 |
| FR-002 | Coral L2–L4 reef 感知分支选择 | reef 右且 arm<90° 选负分支；reef 左且 arm>-90° 选正分支；Neither 选最近；L1/Algae 原行为 | test-plan T2 |
| FR-003 | 动作开始锁定 side/分支 | 整个动作链（PREPARE→PLACE→AFTER）使用同一 lockedReefSide；pose 抖动不重选 | test-plan T3 |
| FR-004 | reef 近距离 arm 钳制 | arm>90° 且目标<90° 且 reef 右且太近 → 钳到 ≥π-40°；左对称；安全距离外不钳 | test-plan T4 |
| FR-005 | L2/L3 放料后等车退远 | Place→After 要求 atSafePlacementDistance（L2/L3 only）；L4 无门；合法等待不算运动超时 | test-plan T5 |
| FR-006 | 定位不可信/联盟未知 | 不猜侧（NEITHER）、不放行净空（false）；日志说明等待原因 | test-plan T6 |
| FR-007 | 取消/禁用语义保持 | 取消时仍受 reef 钳制（定位可信时）；不直接穿过 reef；禁用零输出 | test-plan T7 |
| FR-008 | 手动侧覆盖 | Idle Back 切侧 → 下次 reef-aware 动作用手动侧；动作中 Back 走 SIDE_CHANGE 安全流程；完成后清除覆盖 | test-plan T8 |
| FR-009 | RobotVisualizer 9 组件 | 数组长度 9；组件 5 offset (0.0597035382,0,0.5334) 绕 Y；组件 8 offset (0.2451235382,0,0.5334) 绕 Y 反向；6/7 原样 | test-plan T9 |
| FR-010 | 回放可重算 | ReefContext 从记录输入（pose/alliance）重算；算法不直接访问 CAN/NT | test-plan T10 |
| FR-011 | 文档同步 | README/ARCHITECTURE/AS README/coordinates-config 同步 2025 场地与 9 组件 | 阅读检查 |

## 5. 实施与未决问题

按 [任务清单](tasks.md) 和 [测试计划](test-plan.md) 实施。

未决问题与假设：

- `Fields.FRC_2025_REEFSCAPE_WELDED` 枚举已从 WPILib alpha8 `org/wpilib/fields/Fields.java` 确认存在，原生场长 17.548m/场宽 8.052m。
- reef 中心常量 (4.48945, 4.0259) 源 1778 Constants.kt L74（176.75in, 158.5in），适用于 2025 Reefscape welded。
- `precise()` 作为 reef 感知质量门槛（位姿足够精确判侧与净空）；SIM 无视觉时 SEeded/ODOMETRY 下 precise 仍成立（SIM 有已知初始位姿）。
- 组件 8 远辊组反向映射 `-armRollerRad` 是展示映射假设（两组辊筒视觉反向），原代码未确认物理转向/传动比；SOURCE 记录此为显示假设。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版：reef 感知 coral L2-L4 + 2025 场地 + 9 组件 | spec、plan、research、tasks、test-plan | 对话方案授权 |
| r2 | 修正：启动待机 arm UP；reef 钳制范围限 L2-L4 及回收；reef 先于车内 clamp；manualSideOverride 消费时机；side=NEITHER 等待；物料清空结束送料计时；reef 中心归 FieldConstants/FieldGeometry；枚举已确认；组件 8 展示映射措辞；资产处理记录修正 | 同步更新 | 用户已批准修正 |
