# 1778 同步主线 · 定向验证

**1778 定向验证通过，main 目前不用改。** 在独立工作区将 [main #34](https://github.com/yuhao1118/frc-2027/commit/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2) 和 [1778 已提交版本](https://github.com/yuhao1118/frc-2027/commit/6ee8a5bf39da36ad83e770ff24b0eb740e6744ab) 放在一起验证。60 个冲突路径全部解决。交付目标为原分支 `feature/1778-2025-superstructure`。保留原 1778 的第一父提交历史，主线与原工作区保持不变。

两车在同一张 2025 图上运行。仅指定 `-Pworld=2025` 时驾驶默认车。另加 `-PsimRobot=subzero-2025` 才装配赛题机构和四机视觉。两车按联盟确定前方，Start 只记输入。默认车用 Back 寻路、RB 慢速、A 锁轮。SubZero 用 Back 换侧、LB 慢速、左摇杆按下锁轮。

## 从一次地面取料看分工

1. [DriverIOGamepad](../../src/main/java/frc/robot/controls/DriverIOGamepad.java) 读手柄。[DriverControls](../../src/main/java/frc/robot/controls/DriverControls.java#L234-L244) 用已记录的快照把 RT 解释为 `GROUND_PICKUP`。换取料键只动输入层。
2. [ControlBindings](../../src/main/java/frc/robot/controls/ControlBindings.java#L49-L76) 在 X 和方向键按下时提交选择。[RobotContainer](../../src/main/java/frc/robot/RobotContainer.java#L189-L200) 将输入查询接到 [GameContext](../../src/main/java/frc/robot/superstructure/GameContext.java#L67-L106)。后者持有模式、目标、持料状态和待提交的选择。
3. [CoralGraph](../../src/main/java/frc/robot/superstructure/CoralGraph.java#L238-L258) 按当前阶段决定松开是否退出。无料时松开就回空闲。有料且进料机构放稳，进入交接准备，后续转移看机构反馈。[AlgaeGraph](../../src/main/java/frc/robot/superstructure/AlgaeGraph.java#L182-L220) 用同一种意图表达自己的取料与得分规则。两张图都不依赖手柄类型或按钮名。
4. [Superstructure](../../src/main/java/frc/robot/superstructure/Superstructure.java#L334-L447) 将流程接到同一张根图，统一处理故障、回收和替换。按住 B 维持回收，松开且三机构都就绪才能退出。改避让算法看 `MechanismKinematics`，改传感器判断看对应机构。

**主线为什么可以保持原样？** [主线绑定和电梯图](research.md#同步依据)已经按请求划分职责。当前 [DriverTeleop](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/main/java/frc/robot/opmode/teleop/DriverTeleop.java#L1-L14) 没有独立的多步赛题任务。等具体任务出现，由任务持有本次命令或动作，等待结束后核对结果和当前就绪条件，再决定下一步。原有 OpMode 管生命周期，根图持续协调机构。无需提前引入 `DriveAssists`、新的 Teleop 框架或第二个调度器。

## SIM 结果

2026-12-29，macOS 27.3 arm64，Java 25、WPILib 2027 alpha-8、MuJoCo 3.11.0。运行命令和检查项见[测试计划](test-plan.md)。使用场景提供的驾驶站输入、默认起点、种子 6766、标称电池，关闭相机视频流。下文时间相对每份源日志的首拍。两次最终试验的输入会话均完成，`RobotBehaviorTest.verifyCurrentRun` 均通过，活动期间物理与电池有效，丢时和溢出均为零。

### 1778 在松开后完成交接

`subzero-handoff-33e641db-a7ea-44b9-87d7-e1a1a0b27c39`。蓝方运行 +2.702 至 +22.731 秒，红方运行 +23.452 至 +29.912 秒。

| 时刻（秒） | 预期和实测 |
| --- | --- |
| +4.792 至 +5.841 | 第一次未取到料就按 B，进入 `CANCEL` 后回到空闲，持料仍为空 |
| +7.052 至 +7.601 | 第二次按 RT。+7.562 挡光，+7.582 确认 `CORAL_INTAKE`。+7.601 松键 |
| +8.372 至 +9.062 | 继续交接。持料转为 `CORAL_ARM`，回到 `CORAL_IDLE`，距松键约 1.46 秒 |
| +9.482 至 +12.392 | LT 准备并锁定左侧，+10.651 按 RB 开始得分动作，随后持料清空 |
| +13.312 至 +21.352 | 切到 Algae，取高位料、走 Barge 出料，再切回 Coral 从手臂接料 |
| +23.932 至 +26.862 | 红方重启保留持料，准备时锁定右侧，确认后清空 |
| +28.752、+29.642 | 一次无挡光时松开 RT 回到空闲。再次取料时手柄断开，同拍锁定 `DRIVER_DISCONNECTED` 并停止送料 |

![AdvantageScope 中 RT 释放后继续交接，持料由进料机构转至手臂](assets/handoff.png)

图中 +9.07 秒，RT 已松开，光束已恢复畅通，持料归手臂。电梯目标 0.84455 m，实测 0.84584 m。光束低电平表示挡光。这里验证的是设备反馈和持料归属，不能推断实际投放命中。

### 默认车按住 Back 只寻路一次

`pathfind-teleop-e82408ab-89bd-46eb-8590-e3ecc200a087`。蓝方运行 +3.104 至 +9.377 秒。+3.172 按下 Back，从 (2.25, 4.05) m 出发，+8.318 报告成功，+9.057 才松开，期间没有二次启动。

![AdvantageScope 中默认车的 Back 仍按住，寻路已经完成](assets/back.png)

图中 +8.33 秒，目标 (15.2, 4.0) m，仿真真值 (15.206434, 4.008380) m。全程 5.146 秒，最小真值净距 0.1314 m，最大跟随误差 0.0808 m。停车观察窗内真值最大偏差 10.6 mm、0.007°，符合[停车后 30 mm、1.5° 的判据](../../docs/reference/verification-scenarios.md#自动路线如何判定停车)。515 个运行周期中有 1 个超过 10 ms，最长 15.228 ms。

SubZero 的 Back 由[装配测试](../../src/test/java/frc/robot/RobotContainerTest.java#L1008-L1038)单独验证。用模拟手柄按 Back 和 Start，手臂进入 `SIDE_CHANGE`，寻路提交次数为零，底盘仍由 `TeleopDrive` 控制。按住 X 只切换一次，再按方向下和 Y，低位取料目标为 0.56515 m。

## 回放和图形检查

对两份最终源日志分别设置 `AKIT_LOG_PATH` 启动原生回放，未传入场地或车型。均恢复 `FRC_2025_REEFSCAPE_WELDED` 和对应车型，地图可用。

| 源日志 | SubZero | 默认车 |
| --- | --- | --- |
| 源与回放时间戳数 | 2815 / 2814 | 799 / 798 |
| 源与回放末拍（秒） | 1188702.280982 / 1188702.269937 | 1188722.231587 / 1188722.222294 |
| 最后调度事件（秒） | 1188701.590947 | 1188721.541627 |
| 原始配对字段通过数 | 139 / 141 | 121 / 122 |
| 逐条解析的调度事件 | 88 / 88 一致 | 16 / 16 一致 |
| 业务结果 | 36 条状态、8 条持料记录、模式、朝向、故障一致 | 寻路结果、朝向、调度和退出一致 |

两份回放都少最后一个停用周期，关键事件均在共同时间段。控制台有文件名及启动输出差异。SubZero 的 76 组事件中有 38 组 JSON 对象键排列不同。对照源日志、回放中的原输出和重算输出，逐条解析后字段值、事件顺序及时间戳相同。按[日志契约](../../docs/reference/logging.md#回放与数据边界)，仿真物理等单侧字段不参与回放判定。未配对的 240 / 224 项中分别有 229 / 213 项仿真输出，另各有 8 项提示、2 项日志器计时和 1 项地图文件路径。

原 [SubZero 布局](https://github.com/yuhao1118/frc-2027/blob/6ee8a5bf39da36ad83e770ff24b0eb740e6744ab/dashboards/advantagescope/subzero.json) 为 alpha-6，当前桌面端拒绝导入。保留原四页的绑定，用 AdvantageScope 27.0.0-beta-2 重新导出[布局](../../dashboards/advantagescope/subzero.json)。重新载入后在 +10.60 秒逐页读到数据，无缺失字段。两页 3D 都使用 2025 Welded 场地和 `1778-2025-demo`。上面两张图用独立会话临时添加折线图截取。

**复测对照。** 车型包迁移前的两次定向试跑和回放也完成。交接试次 `83c80bb2` 在启动前累计溢出 995 个物理子步，两个活动区间内未增加。默认车试次 `bf5e8a30` 用时 4.972 秒，停车后真值位置最大偏差 8.7 mm。最终数据和截图来自迁移后重跑，两次数据不能用于推断性能变化。

## 复核与未覆盖项

| 维度 | 结论与依据 |
| --- | --- |
| 需求完整性 | FR-1 两端同步、FR-2 键位与动作、FR-3 仿真和回放的定向检查完成。共列出 33 个场景，其中 5 个为 1778 专项 |
| 范围控制 | 未带入原工作区未提交的 Reef、Barge 碰撞扩展或额外场景。未改厂商依赖、实车标定、寻路代码、OpMode、场地图和部署资源 |
| 设计合理性 | 换键从 [controls](../../src/main/java/frc/robot/controls/) 找。松开后是否继续由赛题图结合反馈决定。更换车型参数从 [subzero](../../simulation/robots/subzero-2025/java/subzero/) 找，通用物理库不识别赛题 |
| 行为正确性 | 两个整车场景和两次同版回放通过上述行为检查。Spotless、Java、整车测试源码和原生物理库编译通过。定向 JUnit 共 21 个类、188 项通过，主工程 181 项、物理库 7 项，零跳过 |
| 边界与回归 | 同场换车、交接前后松键、按住回收、换目标、故障恢复、根图取消与自动请求替换有测试。2025 本地 JAR 只有所选场地图，不含桌面服务或仿真车型类 |
| 一致性 | [驾驶入口](../../dashboards/advantagescope/README.md#subzero-2025)、[场景表](../../docs/reference/verification-scenarios.md#subzero-2025)、[日志契约](../../docs/reference/logging.md)和[流程规则](../../src/main/java/frc/robot/superstructure/AGENTS.md)按两种装配更新。真手柄流程仅走读。保留一个 SimHardware 服务，模型与测试的短包路径一致 |
| 交付可信度 | 源日志、回放和 JUnit 明细保存在独立工作区，未入库。截图随报告收录。两个场景各自退出，已关闭本次观测会话。两端差异检查通过，无未解决冲突 |

按本轮范围，未执行全量构建测试、其余整车场景（含 1778 的负载、视觉、长时运行与碰撞）、跨版本历史回放、其他平台、真手柄或实车。四机混接有定向测试，未据此判定整车视觉精度。未开 PR 或合入主线。

## 目录差异

下表相对 main #34，包含从 1778 接入的已有实现。代码、配置、测试和使用文档共 117 个文件，新增 9,728 行、删除 418 行。另有 44 个 1778 历史文件与该分支逐一比对相同。本次[方案](spec.md)、报告和截图共 8 个文件。

- **相对原 1778**，[superstructure](../../src/main/java/frc/robot/superstructure/) 有 7 个文件变化（+320 / −174），含主线电梯流程与格式适配。原有 Coral、Algae 和 GameContext 三个文件合计 +157 / −116，主要是用业务意图替换按钮查询和改用目标选择。联动解算与赛题常量和原分支相同。
- **相对 main**，[combat-a](../../simulation/robots/combat-a/java/combata/) 有 13 个文件变化（+478 / −68）。两车共用入口、世界创建、设备接线、配电和时钟。这个目录也有专供 SubZero 使用的 `MaterialSimulation` 和 `MechanismLog`，分别接传感器模拟与关节真值。1778 的连杆和质量参数留在独立车型包。保留现有服务和目录结构有一个取舍，查物料开关或机构观测仍需进入公共装配所在的 `combat-a` 目录。

```text
~ src/main/java/frc/robot/                    37 个  +3894 −111
  ~ Robot.java、RobotContainer.java                  场地、设备、周期、关闭
  + RobotVariant.java、field/ReefGeometry.java       车型身份和 Reef 侧别
  ~ controls/                                 5 个   +122 −26   手柄布局、意图与触发
  ~ superstructure/                           7 个  +1868 −18   唯一根图与两套赛题流程
  ~ robotstate/、subsystems/                 21 个  +1560 −44   反馈、显示、三机构、四机
~ simulation/                                36 个  +1976 −202  多刚体、设备、整车装配
  + robots/subzero-2025/java/subzero/                上装与传动，同包测试在 src/test/java/subzero/
~ src/test/                                  22 个  +2613 −30   装配与模块验证
~ src/simtest/                               11 个   +784 −26   五个专项和现有场景适配
~ 根文档、docs/、gradle/、dashboards/         11 个   +461 −49   入口、日志、布局和构建
+ specs/20261229-1778-main-sync/              8 个              本次方案和两张图
```

<details>
<summary>逐文件行数（相对 main，排除 specs）</summary>

```text
新增    删除    文件
5	5	AGENTS.md
20	16	ARCHITECTURE.md
1	0	README.md
14	4	dashboards/advantagescope/README.md
351	0	dashboards/advantagescope/subzero.json
2	0	docs/guidance/acceptance.md
8	4	docs/reference/coordinates-config.md
25	13	docs/reference/logging.md
2	0	docs/reference/superstructure-template.md
25	4	docs/reference/verification-scenarios.md
8	3	gradle/simtest.gradle
12	4	simulation/README.md
5	0	simulation/core/src/main/c/contact.c
1	1	simulation/core/src/main/c/mujoco_jni.c
138	42	simulation/core/src/main/c/vehicle.c
7	1	simulation/core/src/main/c/world.h
155	0	simulation/core/src/main/java/org/frcsim/physics/BodySpec.java
62	0	simulation/core/src/main/java/org/frcsim/physics/JointSpec.java
81	7	simulation/core/src/main/java/org/frcsim/physics/Mjcf.java
60	8	simulation/core/src/main/java/org/frcsim/physics/Mujoco.java
31	5	simulation/core/src/main/java/org/frcsim/physics/MujocoWorld.java
120	9	simulation/core/src/main/java/org/frcsim/physics/SwerveChassis.java
24	0	simulation/core/src/main/java/org/frcsim/physics/Vector3.java
176	4	simulation/core/src/main/java/org/frcsim/swerve/ChassisSpec.java
218	0	simulation/core/src/test/java/org/frcsim/physics/ArticulatedBodyTest.java
52	0	simulation/devices/ctre/PhoenixJointMotor.java
32	0	simulation/devices/ctre/PhoenixRoller.java
5	53	simulation/devices/ctre/PhoenixSwerve.java
30	22	simulation/robots/combat-a/java/combata/CombatASimulation.java
7	5	simulation/robots/combat-a/java/combata/installation/InstalledCameras.java
108	0	simulation/robots/combat-a/java/combata/installation/MaterialSimulation.java
141	0	simulation/robots/combat-a/java/combata/installation/MotorWiring.java
15	11	simulation/robots/combat-a/java/combata/installation/OnboardPower.java
1	0	simulation/robots/combat-a/java/combata/logging/CameraLog.java
4	3	simulation/robots/combat-a/java/combata/logging/ChassisLog.java
69	0	simulation/robots/combat-a/java/combata/logging/MechanismLog.java
5	1	simulation/robots/combat-a/java/combata/logging/PowerLog.java
14	3	simulation/robots/combat-a/java/combata/logging/WorldLog.java
33	11	simulation/robots/combat-a/java/combata/world/PhysicsLoop.java
17	7	simulation/robots/combat-a/java/combata/world/WorldAssembly.java
34	5	simulation/robots/combat-a/java/combata/world/WorldOptions.java
40	0	simulation/robots/subzero-2025/README.md
61	0	simulation/robots/subzero-2025/java/subzero/ArmModel.java
63	0	simulation/robots/subzero-2025/java/subzero/ChassisModel.java
81	0	simulation/robots/subzero-2025/java/subzero/ElevatorModel.java
55	0	simulation/robots/subzero-2025/java/subzero/IntakeModel.java
19	0	simulation/robots/subzero-2025/java/subzero/SubzeroModel.java
9	1	src/main/java/frc/robot/Robot.java
150	22	src/main/java/frc/robot/RobotContainer.java
92	0	src/main/java/frc/robot/RobotVariant.java
48	11	src/main/java/frc/robot/controls/ControlBindings.java
6	4	src/main/java/frc/robot/controls/ControlsAssembly.java
23	0	src/main/java/frc/robot/controls/DriverControls.java
11	1	src/main/java/frc/robot/controls/DriverIO.java
34	10	src/main/java/frc/robot/controls/DriverIOGamepad.java
93	0	src/main/java/frc/robot/field/ReefGeometry.java
5	5	src/main/java/frc/robot/robotstate/AGENTS.md
4	5	src/main/java/frc/robot/robotstate/HealthState.java
96	29	src/main/java/frc/robot/robotstate/RobotComponentState.java
4	2	src/main/java/frc/robot/subsystems/AGENTS.md
309	0	src/main/java/frc/robot/subsystems/arm/Arm.java
35	0	src/main/java/frc/robot/subsystems/arm/ArmAssembly.java
58	0	src/main/java/frc/robot/subsystems/arm/ArmConfig.java
47	0	src/main/java/frc/robot/subsystems/arm/ArmIO.java
255	0	src/main/java/frc/robot/subsystems/arm/ArmIOPhoenix.java
20	0	src/main/java/frc/robot/subsystems/arm/ArmIOSim.java
1	1	src/main/java/frc/robot/subsystems/drive/AGENTS.md
61	0	src/main/java/frc/robot/subsystems/elevator/Elevator.java
7	1	src/main/java/frc/robot/subsystems/elevator/ElevatorConfig.java
248	0	src/main/java/frc/robot/subsystems/intake/Intake.java
35	0	src/main/java/frc/robot/subsystems/intake/IntakeAssembly.java
62	0	src/main/java/frc/robot/subsystems/intake/IntakeConfig.java
52	0	src/main/java/frc/robot/subsystems/intake/IntakeIO.java
212	0	src/main/java/frc/robot/subsystems/intake/IntakeIOPhoenix.java
24	0	src/main/java/frc/robot/subsystems/intake/IntakeIOSim.java
1	1	src/main/java/frc/robot/subsystems/vision/AGENTS.md
24	0	src/main/java/frc/robot/subsystems/vision/VisionConfig.java
5	0	src/main/java/frc/robot/superstructure/AGENTS.md
252	0	src/main/java/frc/robot/superstructure/AlgaeGraph.java
481	0	src/main/java/frc/robot/superstructure/CoralGraph.java
307	0	src/main/java/frc/robot/superstructure/GameContext.java
267	0	src/main/java/frc/robot/superstructure/MechanismKinematics.java
527	16	src/main/java/frc/robot/superstructure/Superstructure.java
29	2	src/main/java/frc/robot/superstructure/SuperstructureConstants.java
33	1	src/simtest/java/frc/robot/SimScenario.java
13	6	src/simtest/java/frc/robot/drive/ArenaChecks.java
10	0	src/simtest/java/frc/robot/drive/ArenaScenario.java
131	3	src/simtest/java/frc/robot/drive/DriveChecks.java
33	2	src/simtest/java/frc/robot/drive/DriveScenario.java
30	0	src/simtest/java/frc/robot/drive/SideImpactChecks.java
48	13	src/simtest/java/frc/robot/power/BatteryChecks.java
182	0	src/simtest/java/frc/robot/superstructure/SuperstructureChecks.java
135	0	src/simtest/java/frc/robot/superstructure/SuperstructureScenario.java
15	1	src/simtest/java/frc/robot/support/SimSession.java
154	0	src/simtest/java/frc/robot/vision/VisionChecks.java
91	0	src/test/java/combata/installation/MaterialSimulationTest.java
35	0	src/test/java/combata/world/ImpactCarTest.java
32	0	src/test/java/combata/world/WorldOptionsTest.java
5	9	src/test/java/ctre/MotorDirectionTest.java
11	1	src/test/java/ctre/PhoenixSwerveTest.java
78	3	src/test/java/frc/robot/RobotContainerTest.java
26	15	src/test/java/frc/robot/SimHardwareTest.java
77	0	src/test/java/frc/robot/controls/DriverIOGamepadTest.java
110	0	src/test/java/frc/robot/field/ReefGeometryTest.java
28	0	src/test/java/frc/robot/robotstate/GamePieceStateTest.java
19	1	src/test/java/frc/robot/robotstate/RobotComponentStateTest.java
124	0	src/test/java/frc/robot/subsystems/arm/ArmQueriesTest.java
136	1	src/test/java/frc/robot/subsystems/elevator/ElevatorResetTest.java
56	0	src/test/java/frc/robot/subsystems/intake/IntakeQueriesTest.java
59	0	src/test/java/frc/robot/subsystems/power/PowerDistributionSimTest.java
38	0	src/test/java/frc/robot/subsystems/power/PowerManagerTest.java
168	0	src/test/java/frc/robot/subsystems/vision/MixedVisionTest.java
479	0	src/test/java/frc/robot/superstructure/MechanismKinematicsTest.java
420	0	src/test/java/frc/robot/superstructure/SuperstructureTest.java
56	0	src/test/java/frc/robot/support/FakeArmIO.java
62	0	src/test/java/frc/robot/support/FakeIntakeIO.java
503	0	src/test/java/subzero/SubzeroModelTest.java
```

</details>
