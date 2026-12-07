# 1778-2025 Superstructure Spec（简短评审版）

日期：2026-12-06；Revision：r7；状态：r7 SIM/REPLAY 验收完成，待用户最终验收。r6 历史验收：135 项 JUnit 全通过、7 段 SIM 场景全通过、原生 REPLAY 105 字段无不一致、9 张 AS 截图覆盖全部自由度（r6 历史计数，详见 [report.md](report.md) 第 7 节）。r7 在 r6 之上补 SIM 默认乐观物料事件，让真实 DS + Xbox 直接走取料/转运/得分，不再要求每步切 GUI；r7 验收：142 项 JUnit 全通过（新增 MaterialSimulationTest 7 项）、4 段 SIM 场景全通过（coral/algae/interruptions/manual）、原生 REPLAY 3029 共同时间戳/105 字段无不一致/Robot/Components 3028 共同样本误差 0、7 张 r7 AS 截图覆盖 Coral 四档与 Algae 两种得分。
本任务在 main 之上新建，不替代历史 spec，不接入自动。参数全表、逐行状态表、互锁公式、单位转换、IO 字段映射、去抖时间等实现细节已存配套文档，主文档只交代设计原则与边界，供决定目标、范围、架构方向与验收。

![1778原GLB装配参考](assets/geometry-study.png)

图注：1778实车照片、原GLB装配与俯视对照；电梯基准在底盘中心，横梁与intake滚轮平行。装配参考图，运行验收使用AdvantageScope截图。

## 1. 目标与范围

在当前 Config+Assembly+IO 架构内复刻 1778 2025 手动机构控制：电梯 + 左右摆动手臂 + 翻转 intake + 滚轮，单 Xbox 同时操作驾驶与机构，AdvantageScope 仿真验收。1778 只参考机构、测量点、setpoint、PID、键位与模型，不搬其架构与场地距离门控。

不做：自动路径/对位/比赛流程；底盘参数迁移；实车部署/归零/动电压；新队号或新模式；PopsiclePickup；holdHeading/alignPose 绑键（命令类保留）。自动基础设施保留不动，新机构不接入自动。

## 2. 设计

三机构各为唯一资源子系统（elevator 改、arm/intake 新），Superstructure 是纯协调器：持三 Subsystem 引用，做 WantedState→SystemState 转换与 applyStates 输出分离，不直接读 IO/按钮/场地、不持 requirement。命令持三资源 requirement，每周期调 `superstructure.update`。`resolveStageTarget`/`constrainMotion` 是纯函数——阶段进入一次配对 stageTarget，每周期按实测 clamp effective，再 `updateControl` 输出电压。设计原则：目标/阶段终点/每周期实际目标/实测四层分离，到点判据用锁定 stageTarget 比 measured，不用 rawGoal。

mode/side/coralLevel/algaePickupHeight/algaeScoreTarget 五选择 + HeldPiece 由 Superstructure 唯一持有（后两者互不覆盖）；DriverControls 只供原始按钮，不持选择。原始输入每周期在 Driver 与各机构 Inputs 各 `Logger.processInputs` 一次，Superstructure 不重复。固定 10 ms 周期：`beforeScheduler` 读输入 → `scheduler.run` 推进+输出 → `afterScheduler` 算 Pose3d[8]，线程不决策。

实车 COMBAT_A/B `commissioned=false`：Phoenix IO 类（`ElevatorIOPhoenix`/`ArmIOPhoenix`/`IntakeIOPhoenix`）已存在而未实车 commissioning，Assembly 在 COMBAT_A/B 模式只有 `commissioned=true` 时才选 IOPhoenix，否则空 IO。SIM 用 IOSim、REPLAY 用空 IO。SIM 用官方 ElevatorSim/SingleJointedArmSim/DCMotorSim + 官方 TalonFXSimState/CANcoderSimState/DIOSim。三机构 REAL/SIM 同一 MotionMagicVoltage 请求与读取路径（FOC 显式 true）：电梯 kP 从 70 V/m 换算到 V/mechRot（× metersPerMechanismRotation = 8.3786），arm 用 native Arm_Cosine 重力（kG=0.33、GravityArmPositionOffset=-0.25，native 按实际 position 计算 sin(θ)，不需外部 withFeedForward）。IO 边界检查 `refreshAll`/`setControl` 返回的 StatusCode，失败反映到 `connected`/请求健康；装配健康与请求结果分开，零输出成功后恢复请求健康，只有请求被接受才更新去重缓存。Arm/Intake MM 参数与电流限值由 Config 持有、IO 应用。电梯两电机用官方 Follower(leader, Opposed)，SIM 连接两台 TalonFXSimState（Orientation 按机械安装固定：leader=CW、follower=CCW），两台 chassis-frame 输出共同驱动同一 ElevatorSim。rollerBlocked 布尔让结构模型冻结位置/速度，Phoenix 计算电流。linebreak 用官方 DIOSim 回填共用 DigitalInput 读取。REPLAY 所有 IO 空，`Logger.processInputs` 恢复 Inputs（仅设备反馈），三 Subsystem 与 Superstructure 重算控制模式/请求与 Visualizer。

## 3. 操作

单 Xbox 键位（按住=whileTrue，注明 onTrue 除外）：

| 键 | Coral 模式 | Algae 模式 |
| --- | --- | --- |
| Dpad Up/Left/Down/Right | L4/L3/L2/L1(Trough) | High algae/Processor/Low algae/Barge |
| X（onTrue） | 切 Coral/Algae | 同 |
| Back（onTrue） | 切 Left/Right 臂侧 | 同 |
| LT（按住） | PREPARE（按 HeldPiece+coralLevel 分支） | PREPARE_BARGE/PROCESSOR |
| RB（按住） | SCORE | SCORE_BARGE/PROCESSOR |
| RT（按住） | 地面摄入 Coral | 地面摄入 Algae |
| A（按住） | Arm source intake | Descore（无料起点） |
| Y（按住） | Source station intake | Reef 取 algae（无料起点） |
| B（onTrue） | CANCEL + 安全收起 | 同 |

驾驶：LB=slow / RB 机构得分 / A=armSource或descore / Y=source或reef / X=mode / LeftStick(L3)=xLock；`robotRelative` 固定 false；Start 重置前向；旧 alignPose/holdHeading 不绑键（命令保留）。输入优先级每周期按 B/X/Back 上升沿 → RT/A/Y 按住 → RB（且 LT 或已在 PREPARE 持料）→ LT → 空闲 取首个匹配，组合解析非逐键。Dpad 只改选择，LT 才执行准备。

Coral：RT/A/Y 取料 →（intake 持料时）LT 经 PRE_TRANSFER→HANDOFF 转运到 arm → LT 续 PREPARE_SCORE → RB SCORE。Algae：RT/Y/A 取料 → LT PREPARE → RB SCORE。**LT 可续转运**：CORAL_INTAKE 持料松 RT 后按 LT 选 L2/L3/L4 即继续转运，选 L1 直接 PRE_TROUGH；CORAL_ARM 持 L1 时 LT 启动 REVERSE_HANDOFF。完整状态声明表与分支资格见 plan.md。

## 4. 关键行为

- **到点才转运/吐料**：HANDOFF/SCORE 转移以各机构 StageReady（measured 比锁定 stageTarget 在容差内且稳定）+ 物料观测为准，不以定时器；StageReady ≠ LocalAtEffective（被 clamp 到当前位置时本地闭环真但阶段终点未达）。
- **持料事实与实时观测分开**：HeldPiece（NONE/CORAL_ARM/CORAL_INTAKE/ALGAE_ARM）保存最后确认归属，hasObject/hasCoral 是实时双 Debouncer 观测；协调器仅用 ObservationValid 的有效观测确认物料变化，Off/disabled/故障时 Debouncer 继续反映真实输入但归属保留。
- **释放/取消/改选安全回收**：正常按住动作释放即停止送料并安全回对应 Idle，归属保留，内部回收走完到 StageReady；取消（B）沿安全路径回收；改选先结束当前动作再提交 pending。
- **故障停止**：断连/运动或物料超时/DS 禁用当周期 roller 零、受影响机构控制停止，进 FAULT_LATCHED，不自动恢复旧 SCORE。
- **松键后新请求**：当前动作完成后不因仍按住的 LT/RB 自动重启，须松开再按；故障恢复需键全松 + enabled + 新请求；command end/modeChanged 统一 stopAll + 重新武装，传感器事实不清零。

## 5. 验收

| ID | 需求 | 验证方式 |
| --- | --- | --- |
| FR-001 | 三机构在 SIM 响应单 Xbox 并在 AS 3D 可见运动 | test-plan S2-S5 |
| FR-002 | 状态机以实测 StageReady + hasObject 推进，PRE_HANDOFF 先到点再 HANDOFF | S3, S6 |
| FR-003 | 互锁纯函数：resolve 按最终 intake 选 forward 表、constrain 按实测选表、收起许可查 Up inverse；强行按 LT 不越界 | U2 |
| FR-004 | hasObject 双 debouncer 按 roller 模式 + ObservationValid + HeldPiece + clearSince 清空只用实际吐料后有效样本 | U3, S9 |
| FR-005 | SIDE_CHANGE 按当前侧 safe→最近 Up（±π 等价角）→新侧 safe，跨侧段不穿越 Down0，起点可来自 Idle Down、完成后可回 Idle Down | S5 |
| FR-006 | 故障/禁用/取消当周期停 roller，物料超时进 FAULT_LATCHED，恢复需键全松+新请求 | S6-S8 |
| FR-007 | 3D 可视化 8 项 Pose3d[] 含三 roller marker，每自由度前后可见 | S10 |
| FR-008 | REPLAY 从源日志重算 Superstructure + Visualizer，离散一致数值≤1e-6 | S9 |
| FR-009 | 不接入自动；自动 infra 保留；新机构 teleopConnected.whileTrue 绑定 | U4 |
| FR-010 | 实车 commissioned=false（Phoenix IO 类已存在，未实车 commissioning），SIM→IOSim/REPLAY→空/COMBAT_A/B→commissioned 才 IOPhoenix；构建通过 | U1 |
| FR-011 | 验收报告附 AS 真实截图 ≥4 张，运动前后配对，覆盖电梯/臂左右/intake/三 roller | S10 |

普通构建通过（142 项 JUnit 全通过，0 failures/0 errors/0 skipped；新增 MaterialSimulationTest 7 项，旧 135 项保留）；r7 4 段 SIM 场景（coral/algae/interruptions/manual）全部 request-audit failure_count=0，三轴 max_request_goal_error=0.0；原生 REPLAY 3029 共同时间戳/105 字段无不一致/Robot/Components 3028 共同样本误差 0；7 张 r7 AS 截图覆盖 Coral L4/L3/L2/L1 与 Algae processor/barge 准备态。r7 SIM 输入分两类：coral/algae/interruptions 三段经官方 HALSIM WebSocket 注入 DriverStation/Joystick 按钮输入，NT 只读，脚本不写任何 SimDevice；manual 单独关闭 `sim:material/automatic` 并手动改变 `blocked`/`clear` 验证空载与卡料。两类均为仿真注入，非实体 DS/Xbox 实测。实车 commissioned=false、实体手柄、Windows/Linux 由用户另行验收。r6 历史验收（135 测试/7 段 SIM/2650 共同周期/9 张截图）为历史计数，详见 [report.md](report.md)。

## 6. r7：SIM 默认乐观物料事件

r6 验收时 SIM 取料/转运/得分每步需手动在 GUI 设 `sim:arm:rollerBlocked/blocked` 和 `sim:intake:linebreak/clear`，无法用真实 DS + Xbox 连续操作。r7 在 `simulation/` 新建 `MaterialSimulation` 环境模型，仅 SIM 装配，按当前 SystemState + 上周期实际 roller 输出，连续送料约 0.5 秒后自动写入物料事件。REAL/REPLAY 不创建，REPLAY 用原始传感器输入重算，IO 原始日志契约不变。

**事件映射**（blocked=true 是滚轮结构被阻挡，Phoenix 自己算电流；clear=false 是有料挡光、true 是无料通光）：

| SystemState | 实际送料条件 | 物料事件 |
| --- | --- | --- |
| CORAL_GROUND_INTAKE / CORAL_SOURCE_INTAKE | intake IN | clear=false |
| CORAL_HANDOFF | arm IN + intake OUT | blocked=true, clear=true |
| CORAL_ARM_SOURCE | arm IN | blocked=true |
| CORAL_REVERSE_HANDOFF | arm OUT + intake IN | blocked=false, clear=false |
| CORAL_TROUGH | intake TROUGH_OUT | clear=true |
| CORAL_AFTER_SCORE | arm OUT/SLOW_OUT | blocked=false |
| ALGAE_GET / ALGAE_GROUND | arm IN | blocked=true |
| ALGAE_SCORE_BARGE / ALGAE_SCORE_PROCESSOR | arm OUT/SLOW_OUT | blocked=false |
| 其余（IDLE/PRE_*/PLACE_SCORE/DESCORE/SIDE_CHANGE/CANCEL/FAULT 等） | — | 无自动事件 |

**计时与取消**：定时器针对当前动作；取消、松键、disable 或送料停止取消未完成事件。动作完成后物料状态保持，不在 Idle 随意清空。GUI 开关 `sim:material/automatic` 默认 true；关闭后恢复手动 blocked/clear，切到手动取消自动计时但保留已有物料状态。

**实现边界**：`MaterialSimulation` 在 `RobotContainer.beforeScheduler` 机构输入读取之前推进，用 `superstructure.state()` + `arm.lastRoller()`（上周期实际模式）+ `intake.requestedRoller()`（Superstructure 最终写入模式）作为输入。通过 `SimDeviceSim` 按名称取得既有 IOSim 的 SimDevice 输入句柄写入，不改公开 IO 接口和 Assembly 签名。HeldPiece/HasObject/Current 仍走现有读取与算法，机构运动仍由共享 Phoenix MM 控制及物理模型完成。测试构造不装配自动模型。

## 7. 实施与 review

r6 实施：Phoenix IO 层修复 kP 换算（×而非÷）、电流限制入 Config（SIM 假设）、apply StatusCode 检查与健康反映、两台 TalonFXSimState + Orientation + 12V 供电、rollerBlocked 冻结位置、DIOSim 回填 linebreak、native Arm_Cosine 重力、CANcoder 校准顺序修正（等待条件放共同校准入口）。控制模式/请求移出 Inputs 由三 Subsystem 维护并 recordOutput，REPLAY 重算。三机构 REAL/SIM 同一 MotionMagicVoltage 请求与读取路径（删除 SimIO PositionVoltage 近似与 kD 阻尼）。IO 边界检查 refreshAll/setControl StatusCode，装配健康与请求结果分开，零输出成功恢复请求健康，只有请求被接受才更新去重缓存。Arm/Intake MM 参数与电流限值移入 Config 由 IO 应用。Dpad 动作中改不同目标触发 CANCEL 安全回收；observationValid 改为核查上一周期实际送料模式（isFeeding），HANDOFF 需 stageReady 再确认转运。SIM 测试用 resumeTiming+Timer.delay(10ms) 推进真实 Timer 与官方 CAN 时序。r6 验收完成：135 项 JUnit 全通过、7 段 SIM 场景全通过（request-audit failure_count=0）、原生 REPLAY 105 字段无不一致、9 张 AS 截图覆盖全部自由度。实施顺序、完整状态声明表、互锁算法、SIM 物理参数、API 核对、测试场景分别见：

- [plan.md](plan.md) — 技术设计、状态声明表、阶段配对与运动约束算法
- [research.md](research.md) — 1778/2910/254 调研证据、单位转换、API 核对
- [tasks.md](tasks.md) — 逐项实施任务
- [test-plan.md](test-plan.md) — U/S 测试场景

修订记录：r1 初版；r2 安全算法用实测+Down 表双向、StageReady 区分 LocalAtEffective、SIDE_CHANGE 独立阶段、hasObject 双 debouncer、故障键全松恢复；r3 拆 resolve/constrain、HeldPiece+ObservationValid、物料超时→FAULT、驾驶映射重定义；r4 Place→After→有效清空→Idle、resolve 用目标几何 constrain 用实测、统一日志键；r5（用户 2026-12-06 批准）释放后续转运、HeldPiece 资格与 S4 一致、清空确认只用实际吐料后有效样本；r6 用户授权自行同步 spec 并完成验收：位置控制归 Phoenix IO（native Arm_Cosine 重力、kP 正确换算 × metersPerMechanismRotation）、三机构 REAL/SIM 同一 MotionMagicVoltage 请求与读取路径（删除 SimIO PositionVoltage 近似与 kD 阻尼）、IO 边界检查 refreshAll/setControl StatusCode（装配健康与请求结果分开，零输出成功恢复请求健康，只有请求被接受才更新去重缓存）、Arm/Intake MM 参数与电流限值移入 Config、Assembly SIM→IOSim/REPLAY→空/COMBAT_A/B→commissioned 才 IOPhoenix、两台 TalonFXSimState + 固定 Orientation + follower 验收证据、rollerBlocked 冻结位置/Phoenix 算电流、DIOSim 回填 linebreak、apply StatusCode 检查、SIM 测试用 resumeTiming+Timer.delay(10ms) 推进官方 CAN 时序按 spec 容差验证。r6 验收完成：135 项 JUnit 全通过、7 段 SIM 场景全通过（request-audit failure_count=0）、原生 REPLAY 105 字段无不一致（Robot/Components 2649 共同样本误差 0）、9 张 AS 截图覆盖全部自由度，详见 report.md。r7（用户 2026-12-07 授权自行同步 spec 并实现）：SIM 默认乐观物料事件——`simulation/MaterialSimulation` 环境模型仅 SIM 装配，按 SystemState + 上周期实际 roller 连续送料 0.5s 后自动写入 `sim:arm:rollerBlocked/blocked` 与 `sim:intake:linebreak/clear`，取消/松键/禁用/送料停止/切手动取消计时，动作完成后物料状态保持，GUI `sim:material/automatic` 默认 true 可切手动。通过 SimDeviceSim 按名称取得既有 IOSim 输入句柄，不改公开 IO 接口和 Assembly 签名。REAL/REPLAY 不创建，IO 原始日志契约不变。r7 SIM/REPLAY 验收完成，待用户最终验收：142 项 JUnit 全通过（新增 MaterialSimulationTest 7 项）、4 段 SIM 场景全通过（coral 3005/algae 1522/interruptions 1607/manual 1291 完整请求帧，request-audit failure_count=0，三轴 max_request_goal_error=0.0，8 组件恒定）、原生 REPLAY 3029 共同时间戳/105 字段无不一致/Robot/Components 3028 共同样本误差 0、7 张 r7 AS 截图覆盖 Coral 四档与 Algae 两种得分。r7 SIM 输入分两类：coral/algae/interruptions 三段经官方 HALSIM WebSocket 注入 DriverStation/Joystick 按钮，NT 只读，脚本不写任何 SimDevice；manual 单独关闭 `sim:material/automatic` 并手动改变 `blocked`/`clear` 验证空载与卡料。两类均为仿真注入，非实体 DS/Xbox 实测。目标/范围/行为/验收/关键方案变化时先更新并 review 修订版；完成后真实行为与验收写入 report.md（嵌入 AS 真实截图，静态 CAD 不代替验收），不改写已完成历史 spec。
