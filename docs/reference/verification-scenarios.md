# 仿真验证场景

以现有 Sim IO 和官方仿真入口为中心：真实控制代码在 SIM 中经调度器驱动 Sim IO 获得传感器输入并执行输出，先在仿真中看实际行为、取日志数据，再判断结果。普通测试辅助，不能用编译通过替代仿真行为。

旧版场景起点统一 `2,2,0`（与 straight/arc 练习轨迹的起点一致）。命令从当前任务工作区执行；Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。

## 物理训练场

用 `./gradlew simAcceptance -Pscenario=arena-contact` 检查顶墙和退离。完整场景名以 `simScenarios` 为准。训练默认蓝方。物理步长 2.5 ms，活动期间丢时和事件溢出均判无效。接触记录、真值和计时只作观察。

| 场景 | 要回答的问题 |
| --- | --- |
| arena-drive、arena-grip | 能否转舵、前进、停车与断连退出。后者带 `-Pcondition=nominal`，另试 slick、heavy、worn 对照起步、刹停与轮程 |
| arena-contact、arena-field | 顶住中央障碍能否退开，车能否通过红方窄门并撞到末柱 |
| arena-optics | 原装、左前实装横移 20 mm、单镜头遮挡、延迟抖动下，三台镜头是否分别拍摄和交付，哪些帧被接纳 |
| arena-vision | 只调整左前相机的平移标准差系数，自动直线的定位、停车和精定位许可会怎样变化 |
| arena-passage | 在 2024 穿过 Stage 支柱，在 2025 从 Barge 中心支撑南边穿过，在 2026 沿南侧 Trench 通过 |
| arena-power | 同时加速升梯或延迟升梯，记录三米线、电梯上位、压降、恢复与限流实际确认 |
| arena-power-cycle | 自动中途禁用，再开手动。按周期复算支路与全车电量，检查停机待机与连续耗电 |
| arena-ramp | [比较快慢与方向](#冲坡回中和托底)，验证真腾空、空中撤销动力、不同梁高的受阻情况和两条北绕线 |
| arena-north | 从北柱外侧无碰撞通过，四轮在三个截面的抓地上限与本车平地值相同 |
| arena-tour、arena-obstacle | 同一局能否从蓝方桩区开到红方再回来。四个练习项目能否一起预览，自动能否绕中央障碍、穿窄门、绕末柱、停进框 |
| arena-straight、arena-blocked | 同一条直线在空地上停准，在受阻时如实退出 |
| arena-restart | 取消 arc 后车留在原地，重新启动时核对程序和真实终点。已观察到误报成功，详见[报告](../../specs/20261221-frc-simulation/report.md) |

### 换轮胎与梁高

在桌面端给一局指定车况。只改本车，地图、陪练车和程序里的标称轮径、控制增益不变。每次重启重新取值。

| 可选参数 | 含义与范围 |
| --- | --- |
| `-PwheelGrip=0.8` | 全场抓地上限乘 0.8。倍率大于 0 且不超过 1，默认 1 |
| `-PwheelWearMm=1` | 轮子**半径**减少 1 mm，允许 0–5 mm，默认 0。量到直径少了 2 mm 就填 1 |
| `-PframeClearanceMm=69.85` | 仅综合训练场。新轮平地时梁底的离地高度，默认 100 mm。必须大于磨损量。仅改变四梁下沿，轮轴与模组底板跟随车身，可做[托底对照](#冲坡回中和托底) |

```sh
./gradlew run -PsimInput=gui -PwheelWearMm=1 -PwheelGrip=0.8
./gradlew simAcceptance -Pscenario=arena-grip -PwheelGrip=0.8
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=sprint -PwheelWearMm=1
```

两项轮胎参数可分别或同时用于训练世界，包括历年地图。只给参数不接驾驶站时没有指令输入。显式指定原厂模型、原八个场景、回放和练习构建都不接受。`arena-grip` 与 `course-auto` 的旧条件 `slick`（倍率 0.5）和 `worn`（半径减 2%）仍可用，不能与任一显式轮胎参数叠加。`heavy`、`weak` 等保留各自原有适用范围。用相同档位、初态和输入配对，先看实际抓地上限、滑速、转过的圈数和停车距离，再看纯里程与融合位置分别差多少。

### 冲坡、回中和托底

坡就在原训练场北边。开 [SimGUI 或 DS](../guidance/acceptance.md#人辅助验收) 后从 (8.50, 7.15) 朝东可直接驶上去，走 y=5.90 可绕开。启动时车角不能压坡。无需开启某个考题。用 [AdvantageScope 视图](../../dashboards/advantagescope/README.md) 分别看展示车、底部承重、轮速和真值变化。

```bash
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=fast
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=clearance -PframeClearanceMm=44.45
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=over -Dfrc.sim.seed=6766
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=around -Dfrc.sim.seed=6766
```

| `-Pcondition` | 怎么开、怎么看 |
| --- | --- |
| `slow`（默认）、`reverse`、`edge` | 慢速正向、倒车、左轮压坡。看第一只承重轮、俯仰和侧倾，要求过坡后回平停稳。倒车从东侧起步，不移动镜头 |
| `fast` | 全推且按住右肩慢速键，到程序估计 x>10.60 m 时松开慢速键。继续全推至估计 x>13.20 m 后回中。至少一次完整腾空 20 ms，落地后回平停稳。超过模型范围的试次作废 |
| `brake`、`disable` | 同样助跑，松慢速键后约 0.245 s 回中或停用。验实际变化是否落在空中、车身是否继续按惯性和重力运动。停用组落地后再启动 |
| `clearance` | 推杆 0.415 持续 9.20 s，回中 0.75 s，倒退 1.05 s。可对照 44.45、69.85、100 mm。验收成功表示完成测量，是否托底、通过和脱困分别看日志。保持相同轮胎、电池、种子和驾驶输入 |
| `over`、`around` | 从 (5,4) 绕中央障碍北侧，分别过坡或从南侧平路绕坡，绕末柱进绿框。看 `Simulation/Drill` 的耗时、柱距及实际停车误差，原自动路线不变 |

判断离地要把轮子和车底一起看。四轮和车底净距都大于 1 mm、无承重或碰撞并连续 20 ms 才算完整腾空。持续要求前进、动力正常、无外部阻挡时，半秒内车心任两点相距不超过 50 mm，且坡面或脊顶支撑车底平均达到车重的 30%，判持续托底。它与最后能否滑过去可以同时成立。详见[过坡验收](../../specs/20261221-frc-simulation/test-plan.md#r6-新增验收)。

### 双车对抗与侧撞

```sh
./gradlew simAcceptance -Pscenario=arena-contact -Pcondition=still
./gradlew simAcceptance -Pscenario=arena-contact -Pcondition=side
./gradlew simAcceptance -Pscenario=arena-defense -Pdefender=off
./gradlew simAcceptance -Pscenario=arena-defense -Pdefender=guard
./gradlew simAcceptance -Pscenario=arena-defense -Pdefender=press
```

- 静止和侧撞都先在禁用时建立视觉历史再启动。侧撞车从 (6.2,1.6) 固定等 1.5 s 避开电梯复位电流，再向北加速 1.1 s，随后制动。观察碰前两车各自的电流、横移、轮程和碰后融合误差。没有 `-Pcondition` 时仍为原来顶中央障碍后退的测试。
- 防守对照从 (5,4) 起步，绕中央障碍南侧，在门前切回中路。前半程以相同位置触发转弯，过中线后按相同手柄时序开，不读取防守车决定下一步。检查有无接触、回中停下的位置、接触时长和退让。只走到窄门，不要求到红方停框。
- 追加 `-Pcondition=north` 或 `-Pcondition=south` 对照假动作，搭配 guard。看见至少 150 ms 前的位置和速度，每 100 ms 决定一次，最多外推 0.4 s。另用 `-PsimWorld=2024`、`2025` 或 `2026` 验各年守门起点和横移。
- 训练中可在驾驶站自行变线。看 `Simulation/Defender/Action`、`ObservedAt`、`Target`、`TouchSeconds` 和 `Simulation/Drill/*`。自动脚本只证明试过这组动作，哪种路线有效还要换打法验证。

### 历年场地

```sh
./gradlew simAcceptance -Pscenario=arena-field -PsimWorld=2025
./gradlew simAcceptance -Pscenario=arena-passage -PsimWorld=2025
```

把年份换成 2024 或 2026 即可重跑。第一条要求车撞到图纸上的固定实体，最大前进位置距手算车心 ≤25 mm，并能退离。第二条从开口前向 +X 直行，要求越过远侧截面、全程不碰、松杆后停稳。两条都核对当年的原生标签和内框。换年度不重用训练路线。具体尺寸和近似见[地面结构](../../specs/20261221-frc-simulation/research.md#历年地面结构如何复核)。

### 相机装偏与短时失视

```sh
# 只遮住左前镜头，另外两台正常
./gradlew simAcceptance -Pscenario=arena-optics -Pcondition=blind -Dfrc.sim.vision.streams=false

# 实装向左偏 20 mm，仍按图纸安装位置解算，试用较低权重
./gradlew simAcceptance -Pscenario=arena-vision -Pcondition=offset -Ptrial=high -Dfrc.sim.seed=6766 -Dfrc.sim.vision.streams=false
```

静止试验的 `-Pcondition` 可选 nominal、offset、blind、jitter。依次为原装、左前向左偏 20 mm、启动后 0.50–1.20 s 左前失视、各镜头延迟标准差 8 ms。核对 `Simulation/Optics/<相机名>/ProjectedAt` 与 `ReportedAt`，前者决定遮挡，后者来自原生帧。沿 `Sequence` 核对 `Vision/Frames`、`Vision/Decisions` 和 `Drive/Vision`。遮挡时镜头在线，照常交付空帧。

移动试验禁用等待 2.5 s，待保护回到 NORMAL、定位就绪后沿原 straight 开 2 m。只用 nominal、offset、reverse（向右偏 20 mm），与 `-Ptrial=low|base|high` 搭配。左前平移标准差系数依次为 0.025、0.05、0.10 m，越大越不信任该镜头。比较时用相同种子重开整车，同时看真值停车、沿途误差、误许精定位的秒数和保护状态。试验不会改实车参数。完整成对试验见[训练场记录](../../specs/20261221-frc-simulation/report.md)。

### 电池和升梯先后顺序

```sh
./gradlew simAcceptance -Pscenario=arena-power -Pbattery=agm -Pcondition=weak -PloadTiming=together
./gradlew simAcceptance -Pscenario=arena-power -Pbattery=agm -Pcondition=weak -PloadTiming=stagger
```

两次都等冷启动和回压，再沿 y=1 全推 1 s。十字键上按 0.12 s，第一条和底盘同时，第二条晚 1 s。看 3 m 到线、到达上位和两者都完成的用时。原车会随动作和供电改变限流，先核对实际负载重叠、电压、确认写入和恢复，再比较耗电。明显重叠按行走与升梯同时超过 5 A 计。制动后最终行程不同，不能直接把能量较少称为节电。

训练场默认 `agm`。用 `nominal`、`weak`、`partial` 分别代表满电、高内阻、半电。物理初值是[试验假设](../../specs/20261221-frc-simulation/plan.md#电池计算和初值)。年度 WPILib 默认函数用 `-Pbattery=wpilib -Pcondition=nominal`，没有剩余电量。批量跑可加 `-Dfrc.sim.vision.streams=false`，保留相机投影和原生帧。对比前查 `Simulation/Battery/RunValid` 和物理丢时。失效样本与任务失败分开记录。

### 同一场地的绕桩与长边折返

按[摆场单](../../simulation/courses/practice-v3/README.md)选择项目。使用 `./gradlew simAcceptance -Pscenario=course-auto -Pcourse=double-eight -Ppace=standard`。选 `course-cancel` 在第一次回家时禁用。选 `course-blocked -Pcourse=sprint` 检查受阻。用 `course-select -Pcourse=sprint` 检查选错、红方拒绝、未知联盟和恢复。用 `course-drive` 配 `-Pcourse=double-eight` 做抄近路反例，改 `sprint` 看压线抖动、倒穿，改 `slalom` 看持续压桩、再次触碰和越界。长路线单步预算按官方时长加每门 2 s 和额外 3 s，整次 JVM 上限 120 s。其他场景仍是 12 / 60 s。

## 1. Sim IO 能力

| 组件 | 怎样让真实控制代码在 SIM 获得输入并执行输出 |
| --- | --- |
| `DriveIOSim` | 继承 `DriveIOPhoenix` 复用请求与反馈，按[仿真轮组的耦合比](../guidance/ctre-integration.md#仿真轮组的耦合比)装配，5 ms Notifier 在 phoenix 路径推进官方 `SimSwerveDrivetrain.update` 并用 WPILib SE(2) 几何记录位姿快照；`updateInputs` 记录 `Simulation/GroundTruth`（独立真值）、`TrueVelocity`。`setModuleTargets` 把控制请求经 shared `ModuleRequest` 交给官方物理执行。`frc.sim.pose` 在装配时设置模型初始位姿；`resetPose` 把模型摆到重置的位姿，陀螺仪读数保持连续。训练场改用独占的桌面模型，从电机扭矩求轮地力、车身姿态、托底与碰撞，回填设备并记录 `GroundTruth3d`。重置估计不搬车。 |
| `VisionIOPhotonVisionSim` | 生产端每周期向官方 `VisionSystemSim.update` 提供当前模型位姿（`DriveIOSim.modelPose3d()`），官方处理曝光、投影、NT 和延迟，默认 60 ms，[光学试验](#相机装偏与短时失视)可单独扰动。读取端复用实车 `VisionIOPhotonVision` + 共用 `PhotonFrameAdapter`。`frc.sim.seed` 设置相机随机种子。`-Dfrc.sim.vision.streams` 控制相机流（默认开）。 |
| `VisionIOLimelightSim` | 可选相机。官方 LimelightSim 使用相同模型位姿和场地，开启角点输出并发布完整帧，复用 `VisionIOLimelight` 和 `LimelightFrameAdapter`。单路首次确认与混接见 `MixedVisionTest`，关闭角点的对照见 `LimelightFrameAdapterTest`，原有整车场景仍用原三台 PhotonVision。 |
| `LightsIOSim` | 复用逻辑渲染器，记录动画槽切换与重连失效；不接 CAN。 |
| `ElevatorIOSim` | 继承 `ElevatorIOPhoenix` 复用配置、请求和复位逻辑；`ElevatorSim` 自带行程限位，电梯从行程中部开始，转子读数带 0.3 m 零位偏置。顶住底部限位时模型速度为 0，CTRE 官方仿真算出堵转电流，复位经真实 IO 完成。 |
| [PowerIOSim](../../src/main/java/frc/robot/subsystems/power/PowerIOSim.java) | 原厂 `BatterySim` 根据本周期十台 TalonFX 的有效正向供电电流合计生成配电遥测，不改物理模型和全局电压。 |
| [TrainingPower](../../src/desktop/java/frc/robot/sim/TrainingPower.java) | 训练场和历年场地用独立的设备采样、常驻负载和电池累计量更新主控及设备电压。生产保护仍按已记录的输入决策。 |
| [RobotContainer.create](../../src/main/java/frc/robot/RobotContainer.java) | 各模块 Assembly 按 SIM 选择 IO，再由唯一构造器接线，运行相同控制逻辑。`AutoFactory` 预热轨迹缓存，联盟取自容器统一入口（框架 `MatchState`）。 |

按[开发入门](../guidance/development.md#sim-io-实现与仿真验收)判断是否同步 Sim IO。改物理模型或 Sim IO 行为后跑定位/视觉测试。

## 2. 启动与输入

从[验收操作](../guidance/acceptance.md)选择输入，自动执行用 `./gradlew simAcceptance -Pscenario=名称`。每个场景各起一个进程，`restart` 在同一进程里启动两次自动模式。按[日志契约](logging.md)确认本次日志、驾驶站连接、联盟、模式与选项。

[整车检查](../../src/simtest/java/frc/robot/RobotBehaviorTest.java)逐次比对 `DriverStation/Enabled` 和 `SuperstructureRoot`。启动的第一帧应出现 `INITIALIZE`，停止的第一帧应出现 `INTERRUPT`，避免回放提前或滞后一轮。最后确认底盘 Idle 和驾驶站断开。缺少新输入或相应事件即失败。

默认蓝方 1 号站。机器人统一通过 `MatchState` 读联盟，红方使用换边轨迹，未知保持未知。蓝方练习路线的预期终点由 [AutoChecks](../../src/simtest/java/frc/robot/auto/AutoChecks.java) 独立给出。终点相同的不同路线还需单独检查沿途形状。

### 自动路线如何判定停车

完成段包括 `straight`、`arc` 和 `restart` 重新启动后的弧线。取消段检查运动、取消与停车，无需到达终点。

1. **到位并减速**。按独立预期核对 `Auto/TargetPose`。从轨迹进度到达终点开始，成功前连续至少 100 ms 保持 `Drive/Request=Velocity` 且请求的线速度与角速度均为零。估计位置、最短朝向差、轮程线速度和角速度在这段时间到成功帧都要满足[停车条件](../../src/main/java/frc/robot/pathplanning/TrajectoryConstants.java)。最终核对同帧的 `SUCCESS` 与 `FINISH`。
2. **交还底盘**。成功后继续运行约 0.35 s，底盘全程保持 Idle。停止自动模式前最后 100 ms 内，`Drive/State/Velocity` 和 `RealOutputs/Simulation/TrueVelocity` 两组线速度、角速度均须在原限值内。缺少完整观测或超过限值就失败。
3. **停车后的偏差**。从成功帧到停止自动模式前，分别报告融合估计和模型真值相对预期终点的首末误差与峰值。任一帧超出 3 cm 或 1.5°，记录首次越界时刻并判整车验收失败。保留控制程序本身的完成结果，方便区分到位失败和停车后偏移。

## 3. 可执行场景

| 名称 | 要怎样操作 | 本次必须看到什么 |
| --- | --- | --- |
| `example` | 选 example，预览 straight，等待整个往返 | 去程在 (4, 2) 停稳，电梯到达 1.10 m 后启动 back，回到 (2, 2) 停车，Auto/Example 为 SUCCESS |
| `example-cancel` | 选 example，在等电梯时禁用 | ExampleAuto 取消，Auto/Example 为 INCOMPLETE，不启动返程 |
| `straight` | 启动前选 straight，等预览和定位就绪再开启自动模式 | FollowTrajectory 初始化，Phase 从零推进，Drive 下发速度且模型运动，在 (4 m, 2 m, 0 rad) 停稳，SUCCESS 和 FINISH 后保持 Idle |
| `arc` | 同上，改选 arc | 同样检查初始化、运动和退出，在 (4 m, 3 m, 1 rad) 停稳。即使控制报 SUCCESS，走到直线终点也必须失败 |
| `disable` | straight 运行中禁用 | 已实际运动，禁用引发 INTERRUPT 与 CANCELLED，Drive 持续 Idle，模型速度降到停车阈值内，无自行重启 |
| `restart` | arc 行驶中停止自动模式，确认取消后再启动 | 第一段同禁用停车。第二段重新 INITIALIZE，Phase 从零推进，独立检查 arc 成功条件。重启这条路线时模型会回到起点 |
| `teleop` | Teleop 下前推左杆、回中，按右主键进入侧向对齐，拨右杆接管，继续按住、松开重按、断开手柄 | 端口 0 已连接，Forward、速度请求和模型运动对应。接管为 MANUAL_OVERRIDE，持续按住不重启，重按产生新初始化，断连后 CANCELLED 和 Idle |
| `elevator` | Teleop 冷启动复位，按上并松开，成功后再按下并松开 | Initialized 由假变真，复位在零位。两次 D-pad 上升沿对应 MOVE_UPPER / MOVE_LOWER，观察运动、目标、停稳、请求 SUCCESS 和状态回到 IDLE。禁用后请求 IDLE |

以下是额外诊断或手动扩展项。按任务选择，标准场景通过不能推出下列项目都已验收。

### 自动失败与交接

- 运行中若 `RobotState/Pose/Healthy` 变假，核对同拍 `Auto/Reason=POSE_UNHEALTHY`、`Auto/Result=FAULT` 和 `Drive/Request=Idle`。恢复后不可自行启动。
- 通过 [AutoFactoryTest](../../src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java) 的原生协程示例检查两个门各触发一次、重启可重新触发、红蓝换边与首段重置一次。机构已就绪但首段超时、等待中抢占底盘或请求被替换时，续段不能启动。计划不连续或实际位置偏离时，续段应在发出运动请求前报 DISCONTINUITY，不能重置消除偏差。替换和不连续等反例由调度测试覆盖，正常往返和等电梯时取消另由整车场景验证。
- 在相同禁用 SIM 场景用一个 NT 客户端依次订阅摘要和全部 AdvantageKit 键。统一订阅周期，跳过初次同步后统计接收字节增量。恢复时核对 Issues 发空数组。

## 4. 补充检查

### 电梯复位

| 场景 | 输入 | 观测字段 | 结束判据 |
| --- | --- | --- | --- |
| 上电复位 | 启动 SIM，开启遥控模式，不按键 | `Elevator/Initialized`、`Elevator/Position`、`Elevator/Inputs/StatorCurrentAmps`、`Superstructure/State` | 电梯下降到 0 m；到底后定子电流升高；`Initialized` 由假变真，此时 `Position` 为 0 m；`State` 为 `IDLE` |
| 复位后请求 | 接上一场景，按十字键上 | `Superstructure/State`、`Elevator/Position`、`Elevator/Goal` | 状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`；`Position` 到达 1.10 m |

### 配电保护

| 场景 | 输入 | 观测字段 | 结束判据 |
| --- | --- | --- | --- |
| 配电 | 本机 DS 遥控使能，等电梯复位后按十字键上，再等到位或改下行 | RobotState/Power、Drive/Power、Elevator/Power 和各台 LimitStatus、LimitConfirmedAmps | 上行中仅行走变为每台 40 A，无保护时到位或改下行恢复。节电时行走 40 A，危机时 30 A。核对逻辑目标和硬件确认 |
| 保护和回放 | 普通测试注入 10.1 V 后恢复健康，另用 SIM 日志跑 REPLAY | Profile、Reason、ValidMotors、MissingInputs 和 CapAmps | 当周期进入危机，连续健康 2 秒退节电，再 2 秒解除。新日志重算一致，旧日志标缺失。禁止用实车人为拉低电压 |

### 驾驶辅助

主按钮按手柄右侧四个键的位置命名。下表从上到下为同时按住时的优先顺序，详见[按键映射](../../src/main/java/frc/robot/controls/DriverIOGamepad.java)和[优先级判断](../../src/main/java/frc/robot/controls/DriverControls.java)。

| 按住 | 行为 |
| --- | --- |
| 下 | X 形锁轮 |
| 左 | 完整对位。先到接近点，再到目标点。已经接近时直接去目标点 |
| 右 | 侧向对齐。驾驶员控制进退，程序校正侧偏和朝向 |
| 上 | 保持按下时的车头朝向，驾驶员控制平移 |

锁轮、接管、失效或高优先级辅助退出后，松开所有辅助键再重按。没有按住辅助键或锁轮键时，按 Start 重置驾驶参考。蓝方[练习目标](../../src/main/java/frc/robot/field/FieldConstants.java)为 (3 m, 3 m, 0°)，红方按场地换边。仅在已确认净空的区域使用。详见[对位目标和接管条件](coordinates-config.md#驾驶辅助的目标坐标)。

在桌面 SIM 选已知联盟。蓝方从 (2 m, 2 m, 0°) 开始，红方使用对应的换边起点。对位需要 `PoseState.precise()`。观察 `Assist/Stage`、`TargetPose`、`Result`、`OnLine`、`AtGoal`、底盘请求和灯效任务。

1. 按住右侧主按钮，先松杆等待到线，再沿目标轴进退。到线可以持续为真，AtGoal 保持假。横向拨杆超过 0.25 应交还底盘并释放辅助灯效。继续按住不得自动重启。
2. 全部松开后按住左侧主按钮。观察接近点、最终点只切换一次，进入最终容差并稳定后才有到位灯。到位后重新按下不会退向接近点。
3. 同按左右、叠加锁轮，分别松开高优先级按键。确认低优先级没有自行接管。断连、禁用和定位不足也要验证松开重按。未知联盟时按住对位应保持停车。

## 5. 误差记录

记录各场景的起点、种子、启动与停止时刻、结果和日志路径。有轨迹目标时分别记录 GroundTruth 和 FusedPose 在结束与停车观察期末对独立预期终点的位置和朝向误差。原始日志和过程素材放被忽略的 `logs/` 或 `.trae/`。报告使用的 AdvantageScope 截图按[带图验收报告](../guidance/acceptance.md#带图验收报告)入库。临时分析脚本放项目外用 `-I` 运行。
