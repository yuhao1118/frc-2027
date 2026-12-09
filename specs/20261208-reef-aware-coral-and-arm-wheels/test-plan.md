# 测试计划

范围：纯策略单元测试 + 现有测试适配 + SIM 交互 + REPLAY。单元测试随全量 build 运行通过（181 tests / 0 fail / 0 skip），不单独筛选执行。

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 | 实际结果 |
| --- | --- | --- | --- | --- |
| T1/FR-001 | 2025 布局装配 | 随全量 build 运行 FieldTest | 布局序列化/反序列化一致，几何边界通过 | 通过 |
| T2/FR-002 | reef 右侧分支选择 | ReefStrategyTest：pose 面向 reef 右侧，arm=0°，raw=130° | 选负分支（-230°），向左绕 | 通过 |
| T2/FR-002 | reef 左侧分支选择 | ReefStrategyTest：pose 面向 reef 左侧，arm=0°，raw=-130° | 选正分支（+230°），向右绕 | 通过 |
| T2/FR-002 | Neither 选最近 | ReefStrategyTest：pose 正对 reef，arm=0°，raw=130° | 选最近等价角 | 通过 |
| T2/FR-002 | L1/Algae 非 reef-aware | StageTargetResolverTest：reefSide=NEITHER 时原行为不变 | 最近等价角 | 通过 |
| T3/FR-003 | 分支锁定跨阶段 | SuperstructureTest：reef-aware 动作链（PREPARE→PLACE→AFTER）中 pose 抖动不重选 lockedReefSide | 协调器场景锁定值保持 | 通过；SIM blue-lock-v2 转底盘约 150° 后 live 近侧变 LEFT，锁定 RIGHT 不变 |
| T4/FR-004 | reef 近距离钳制 | ReefStrategyTest：arm=100°, target=80°, reefRight, !safeReef | 钳到 ≥π-40° | 通过 |
| T4/FR-004 | 安全距离外不钳 | ReefStrategyTest：safeReef=true | 目标不变 | 通过 |
| T5/FR-005 | L2/L3 放置距离门 | CoralStageMachine 逻辑检查：L2 Place ready 但 !safePlacement | 不转 AFTER | 通过；SIM blue-l2 PLACE 距离门等待 3.4s 无 fault |
| T5/FR-005 | L4 无门 | CoralStageMachine 逻辑检查：L4 Place ready | 转 AFTER | 通过；SIM blue-lock-v2 L4 无距离门直接进 AFTER |
| T6/FR-006 | 定位不可信 | ReefStrategyTest：!precise（allianceKnown=true） | side=NEITHER, safeReef=false, safePlace=false, localizationValid=false, allianceKnown=true | 通过 |
| T6/FR-006 | 联盟未知 | ReefStrategyTest：!allianceKnown（precise=true） | side=NEITHER, safeReef=false, safePlace=false, localizationValid=true, allianceKnown=false | 通过 |
| T7/FR-007 | 取消时 reef 钳制 | MotionConstrainer 测试：CANCEL 状态仍受 reef 钳制 | arm 钳制生效 | 通过；SIM blue-cancel 取消后 reefClampActive 保持，arm 约 +140.4° 等待 3.4s 无 fault |
| T8/FR-008 | 手动覆盖一次 | SuperstructureTest：Back 切侧→commitSide 置 override；得分动作启动消费后 false；SIDE_CHANGE 完成不消费 | 协调器场景标志正确 | 通过 |
| T8/FR-008 | 覆盖跨 SIDE_CHANGE 到 PREPARE | SuperstructureTest：Back→SIDE_CHANGE 完成（不消费）→PREPARE_SCORE 启动时消费覆盖；markActionCompleted 不清 | 协调测试 | 通过 |
| T9/FR-009 | 9 组件零位 | RobotVisualizerTest：computeComponents(0,π,0,0,0,0) | 长度 9，组件 5/8 位置正确 | 通过 |
| T9/FR-009 | arm roller 绕 Y | RobotVisualizerTest：armRad=0 → 组件 5 在 arm 下方 | Y 轴旋转 | 通过 |
| T9/FR-009 | 远辊组反向 | RobotVisualizerTest：组件 8 旋转 = -armRollerRad | 反向映射 | 通过 |
| T10/FR-010 | 回放可重算 | 纯策略类只接受传入依赖，不访问 CAN/NT | 代码审查 | 通过；REPLAY blue-l2/blue-lock-v2 mismatched_fields=[] |
| T11 | 1778 角度路径 | ReefStrategyTest：startup π→160° 就近；DOWN 0→160° 走 -200°；LEFT -160°→+200° | 等价角正确 | 通过 |
| T12 | reef 先于车内 clamp | MotionConstrainerTest：stage target 0° + arm 100° + reef 右近 → reef 先钳到 140° | 顺序正确 | 通过 |
| T13 | 启动待机 arm UP | SuperstructureTest：首次 tick arm 目标=π，首次动作后清除 | 协调测试 | 通过；SIM 实测 startup_arm_rad=3.13699≈179.74° |
| T14 | reef 钳制范围 | SuperstructureTest：L1/Algae reefClampActive=false | 协调测试 | 通过 |
| T15 | reef 净空等待不误超时 | SuperstructureTest + SIM：reef 等待期间按实际限制暂停对应机构计时，限制解除继续累计，真正超时仍 fault | 受限机构不误报超时 | 通过；SIM blue-l2/blue-lock-v2/blue-cancel 等待 3.4s 无 fault |
| T16 | reef 钳制不可信 hold | ReefStrategyTest：reefClampActive=true + invalid → 返回 armMeasured | 纯函数 | 通过 |

计时暂停按实际限制区分（T15 对应实现）：定位/联盟/无侧等待时三机构固定快照、roller OFF、ready false，三轴运动计时一并暂停；reef 钳制确实改变 arm 目标时暂停 arm 计时；arm 受限经车内约束抬高电梯 effective、使电梯无法达到 stage 目标时电梯也暂停；intake 不受 reef 限制继续计时。限制解除后继续累计可运动时间，真正超时仍 fault。非"距离近一律免超时"，也非"电梯永不暂停"。

SIM 交互（4 场景全通过，Trae 完成，详见 report）：reef 近时 arm 背离绕行、Place 等待退远、取消安全回收、启动待机 arm UP、L4 lock 转底盘不重选、取消后保留料可再发动作。通过官方 HALSIM DS/joystick，机构由官方 Phoenix SIM 驱动，未注入位姿/机构/物料传感器。

REPLAY（2 段通过，Trae 完成）：blue-l2（1607 共同时间点）、blue-lock-v2（2224 共同时间点），mismatched_fields=[]。红 L3 与 cancel 未单独 REPLAY。

未验证项：

- 实车（commissioned=false，不运行）；真实物理碰撞未验，不宣称防撞安全已被实机证明。
- 未跑 Windows/Linux 桌面构建。
- 手柄最终手感由用户自行最终手柄验收。
