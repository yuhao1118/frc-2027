# 怎样证明电梯和手臂真的影响整车

[需求](spec.md) · [设计](plan.md) · [任务](tasks.md)

按用户后续确认在 Mac 本地执行桌面 JNI、SIM 和 REPLAY，结果见[任务报告](report.md)。不操作实车，也未对 1778 原装配做测试。误差阈值用于模型内部一致性，实车精度另需称量、轴线测量和动态对照。

## 验证文件放在哪里

```text
simulation/src/test/java/org/frcsim/physics/
├── MujocoWorldTest.java             = 原有底盘和关闭
├── UnderbodyTest.java               = 原有梁板和支撑
└── ArticulatedBodyTest.java         + 混合车辆、错绑、滑轨、反作用与倾覆
src/test/java/
├── org/frcsim/wpilib/phoenix/PhoenixSwerveTest.java 改 倾斜时机身姿态与 Pigeon
├── org/frcsim/wpilib/phoenix/MotorDirectionTest.java 改 检查提取后的轴换算、反装与回写
└── frc/
    ├── sim/subzero/SubzeroModelTest.java + 车型质量、滑轨受力与碰撞留出点
    ├── sim/combata/WorldOptionsTest.java 改 桌面选项互斥和摆车预检
    ├── sim/combata/ImpactCarTest.java    改 2025 复用 SIDE，错误摆位和默认无撞击车
    ├── sim/combata/MaterialSimulationTest.java ← 迁移事件、手动开关和取消时序
    ├── robot/SimHardwareTest.java        改 唯一服务与端口生命周期
    ├── robot/RobotContainerTest.java     改 适配构造参数，复测默认装配、故障与禁用
    ├── robot/controls/DriverIOGamepadTest.java 改 两种按键布局互斥
    ├── robot/field/ReefGeometryTest.java ← 赛季换边与接近侧
    ├── robot/subsystems/elevator/ElevatorResetTest.java 改 双电机与滑轨反馈、联动回零许可
    ├── robot/subsystems/arm/ArmQueriesTest.java ← 校准、持料与去抖
    ├── robot/subsystems/intake/IntakeQueriesTest.java ← 挡光与收放
    ├── robot/subsystems/power/PowerDistributionSimTest.java 改 单支路和满载映射
    ├── robot/subsystems/power/PowerManagerTest.java 改 动作优先级和保护覆盖
    ├── robot/subsystems/drive/           = DriveIOSimTest、DrivePoseEstimatorTest、DriveStatePublishTest、FieldPoseConfirmationTest、VisionConvergenceTest
    ├── robot/subsystems/vision/          = VisionTest、VisionFrameTest 及厂商适配测试
    ├── robot/subsystems/vision/VisionRig.java 改 按逻辑机位保持种子和失效窗口
    ├── robot/subsystems/vision/MixedVisionTest.java 改 四安装位、交换后端和单侧断连对照
    ├── robot/superstructure/SuperstructureTest.java 改 赛题流程和原自动请求
    ├── robot/superstructure/MechanismKinematicsTest.java ← 净空约束与避让
    ├── robot/robotstate/GamePieceStateTest.java 改 挂点与清空，吸收原 HeldGamePiecesTest
    └── robot/robotstate/RobotComponentStateTest.java 改 组件顺序与坐标
src/simtest/java/frc/robot/
├── SimScenario.java                  改 登记整车入口，复用 RobotBehaviorTest
├── support/SimSession.java            改 超时显示实际布尔、数字和文本读数
├── drive/ArenaScenario.java          改 2025 平移旋转和两侧视野交接
├── drive/ArenaChecks.java            改 核对车型、摩擦及两车实际接触
├── drive/SideImpactChecks.java       改 共用 SIDE 路线、供电、接触对与冲量检查
├── drive/DriveScenario.java          改 单车和双车长测的驾驶站输入
├── drive/DriveChecks.java            改 共用时长与批耗时检查，保留原行驶样本要求
├── power/BatteryChecks.java          改 依车型核对设备次序和辅助负载
├── vision/VisionChecks.java          改 在原误差统计旁核对四路有效观测和融合
└── superstructure/
    ├── SuperstructureScenario.java    + 驾驶站输入、联动与取消
    └── SuperstructureChecks.java      + 从本次 source.wpilog 判读动作与受力
```

沿用现有场景输入与判读分工。物理库测试用合成参数，车型测试才认识 SubZero。整车走生产入口，不加验收器单测或校验脚本。ArenaChecks 按独立车型基准核对轮径和摩擦。BatteryChecks 分别列明 10 或 15 台电机及末尾辅助负载，单开臂辊验证分组，反测重接及超容量。不能从实测长度反推期望。

## 逐项判据

| 用例 | 输入与反例 | 通过依据及证据 |
|---|---|---|
| T0 · FR-07 基线 | 默认、只选 2025、显式新车、未知车型、车型与场地错配、回放混入覆盖参数 | 前两者仍装原车与三台 PhotonVision，新车只在匹配选项装配，错误组合启动前失败。部署包无桌面原生库或第二个服务。默认车复跑电梯、自动、驾驶和坡前追撞 |
| T1 · FR-01 几何 | 按冻结的尺寸及坐标参考对齐四轮、前向和两个枢轴。先定尺寸再独立留出门宽、底板、中央空隙、护垫圆角与 135 mm 高度边缘测点 | 保留设计截面和 2 mm 探针对照表。关键通道没有误堵，承力板没有漏碰。尺寸落在简化误差带内的点另列。逐体质量总和与预先冻结的预算差 ≤1%，未知量有范围，不能以网格体积补齐材料 |
| T2 · FR-02 绑定 | 纯底盘与有两个 slide 的车交换创建次序，其中一轴从动。逐轴施力，另造错父体、重名、错驱动、越界、接触溢出和重复关闭 | 逐车核对 qpos、dof、actuator。轴序变化不串车，无接触的另一车不受影响。同车干涉不记成场地碰撞。无效绑定失败后能重建，重复关闭无二次释放 |
| T3 · FR-03 分级载荷 | 力学夹具设置 h=0.20、1.10、1.397 m，姿态选不干涉的收臂及左右等角张臂。按各体质量和变换独立算 Σmᵢrᵢ/Σmᵢ | 稳定 0.5 s 后取下一段 0.5 s 均值。质心各轴差 ≤2 mm，所有支撑竖直合力误差 ≤1% mg，支撑力矩残差 ≤1% mg×轮距。臂摆向一侧该侧总支撑增加。垂直居中升降在水平静止时允许四轮分布不变 |
| T4 · FR-03、04 动态 | 相同起速、轮胎、电池和制动输入对比高低位，重复侧摆及臂急停。再用低抓地与高抓地做压力对照，另做越过支撑边的独立倾覆试验 | 匹配实际减速度后高位前后载荷转移更大。低于离地阈值时用 ΔN≈maΔh/轴距 核数量级。记录轮速、间隙、法向冲量、姿态和支撑部件，连续多步无载且有正间隙才记离地。用四元数和接触区分打滑、抬轮回落及翻倒。1 ms 与 0.5 ms 对照，远离临界点结果类别相同，峰值载荷转移差 ≤5%。不要求真实限流下必翻 |
| T5 · FR-04、05 设备 | 中位带偏置启动，臂在 ±π 校准，主从分测断开和反向。试回零受阻、翻转触地、空转、堵转、上升同时加速 | 未确认净空不盲降，复位后位移连续。超时、断连、取消、禁用核对零输出和原因。正常路径无干涉，越界夹具能定位部件。逐台核 15 路与辅助用电、缺测及保护。臂辊持料只由电流和双向去抖确认 |
| T6 · FR-05、06 赛题 | 对照 feature 的蓝红侧、L4、Algae、感知后松 RT、提前取消、卡料和模式切换。重放 UPPER / LOWER 的成功、替换、撤回和故障 | 只一张根图接管。自动 ready 受当前状态约束，失败有终态。已检测仍交接，提前取消不凭空持料。PLACE → AFTER 不重启清料计时。得分只表示控制完成 |
| T7 · FR-06 显示与回放 | 保存同一时刻的低位、转运、侧伸、转舵、倾斜。用原始输入回放，另查无车型键的主线日志和无场地键的旧 feature 日志 | 同一模型的两组九项按编号匹配。显示挂点与映射后的参考点误差 ≤2 mm、≤1°，估计与传感器前向计算逐项匹配，允许估计滞后。相同输入按时刻比较请求、状态、持料和解析后的 Scheduler/Events，列出未配对项。REPLAY 不加载世界或启动设备写线程，不拿回放证明轮载 |
| T8 · FR-07 实时性与维护 | 单车与带对手各连续活动 60 s，核运行条件、物理进度、批耗时与输入年龄。复核维护路径 | 丢时和溢出增量为零。物理和电池 RunValid 为真，保留 30° 和穿入阈值。双车须有真实接触。减重只进车型，改 L4 只进流程，换同类关节不动 JNI。仅换场地不换车 |
| T9 · FR-08 驾驶与视觉 | 同一手柄序列分别走两种装配。2025 复测左右近侧、未知联盟、定位未确认、短时里程计中断及恢复，高位急刹时查相机与 Pigeon | 一键只触发一个意图。比较曝光、筛选、融合结果、PoseState.precise、Reef 锁侧与等待原因。仅融合不能解锁，确认后才可新锁侧。短时中断不跳边。resetPose 后估计即时发布，实物轨迹连续，重置前曝光不得作为新证据 |
| T10 · FR-09 混合视觉 | 四机固定外参、厂商换侧、单厂商基线、单侧失效及恢复，加入时间冲突和同曝光异议 | 每个安装位在计划可见段均能交付正确来源的合格帧，两厂商均有实际融合证据。无跨机误去重、重复累计或冲突误确认。回放复现决策及许可。缺少任一厂商的有效样本不得判通过 |

**T5、T6 分层取证。** 复位时分别给有效和失效的臂角，并覆盖偏置高度下的危险路径。净空受限时等待超过正常运动时限，不误报完成或超时，断连和复位超时仍生效。允许继续后按原目标及对应的练习或赛题容差完成。排队、正在上升、冻结、到位、取消和禁用逐拍核对 powerIntent，模拟保护档覆盖上升请求。核双向去抖及回放时钟。手动无事件不得成功。普通测试覆盖错接、反装、故障注入和计时边界。整车用驾驶站按键、手动传感器开关、取消、断连和模式切换取证，不从测试直接调用业务命令。

**T9 的边界。** 普通测试构造断样、复核、已知位姿重置与延迟帧。保留练习场 arena-optics 和 arena-vision。SubZero 在 subzero-load 对齐 Pigeon、车身和可得的曝光诊断，在 subzero-handoff 检查锁侧和动作许可。禁止用真值填补缺测。旧格式日志只在对应版本对照。

**T1、T3、T4 的估算检查。** 各组质量和惯量与机械预算独立对账，1% 是账面闭合要求。针对一级与滑架分配、末端配重和电池位置，分别算名义及上下界。固定整车质量时调整已知两组之间的分配，另做总质量变化对照。列出高低位质心差、制动轮载转移、最小轮载和离地判定。若合理范围内发生结论反转，优先实测该参数，只报告趋势成立的条件。

**T10 的对照方法**

1. 扩展 MixedVisionTest。已知车身轨迹按四组固定外参分别跑左 Photon 右 Limelight、左右互换、全 Photon、全 Limelight。保持地图、运动、安装位、各位置噪声假设和可控种子一致。按安装位核对正负号、前后朝向、蓝方坐标和时基。保留已有同位双机测试。
2. 在普通测试里让一侧设备停止交付，核对其余读端、断连诊断和恢复。区分空帧、断连与只看到一侧。构造同批同刻一致与冲突帧、异步到帧、重复、乱序及重置前曝光。未确认时同一曝光最多累计一次，冲突不得初始化或推进确认。普通融合仍可发生。已确认且里程计健康时，短时看不到标签不应被强制撤销许可。
3. subzero-vision 只用左 Photon、右 Limelight。在 2025 Welded 平移、旋转、换侧并经过两侧同时可见段。核对四路 Vision/Frames、Vision/Decisions、Drive/Vision/<name>/Decision 和 RobotState/Pose/Precise。Drive 每机只留本拍最后决策，两家分别找有新帧且归属明确的融合证据，不以总数或残留值替代。批内歧义用普通测试复核。Limelight 不假设有 Photon 的曝光回调。
4. 按相同可见区段和时刻对照独立真值，报告各机有效帧数、延迟、首次确认与恢复耗时、融合平移和最短航向误差的中位数与 P95。若换侧后偏差跟随厂商，查坐标、时间和权重。若跟随位置，查视野与外参。对比单厂商基线报告混合收益或退化，不预设混用必然更准。

**T8 的证据。** 两场都启用四机、驱动和机构动作。单车沿用 DriveChecks.endurance 的 60 s、速度超过 1 m/s 的样本数大于 4000。双车由 WorldOptions.impactTrial() 复用 SIDE。先在 2025 预检本车 (6.2, 4.0, 0°) 和对手 (6.2, 1.6, 90°) 的完整外廓，见[几何依据](research.md#基线和取舍)。若不合适先调整本车摆位。核对对手 1.5–2.6 s 驱动、两车进度、供电和禁用撤力。本车保持静止等待首撞，在前 4.5 s 内须出现两车接触和正法向冲量。随后继续驾驶并完成机构动作。沿用 SideImpactChecks 的物理检查，原地横移和里程计阈值只用于原场景。

两场复用现有 SolveMs、NativeMs 各超过一万批且 P95 小于 5 ms 的检查。PhysicsLoop 从读设备前到写反馈后的同批差值另记 BatchMs，三项分别报 P95 / P99、超预算次数和最大值。TimingMs 的分段峰值不能相加。另报主循环时长与超 10 ms 帧数。

## 怎样减少重复运行

| 这次改了什么 | 最先验证 | 何时启动整车 |
|---|---|---|
| 关节、质量和倍率 | `:simulation:test --tests 'org.frcsim.physics.ArticulatedBodyTest'` 或 `:test --tests 'frc.sim.subzero.SubzeroModelTest'` | 完整车接通后做 subzero-load，检查设备和真值 |
| 联动、按键、复位、配电 | SuperstructureTest、ElevatorResetTest、RobotContainerTest 和对应 IO 测试 | 对应短场景 subzero-handoff 或 subzero-load |
| 外参和融合 | MixedVisionTest 依次换侧、全 Photon、全 Limelight、失效与恢复，保留主线定位测试 | 生产布局跑 subzero-vision |
| 显示和报告 | RobotComponentStateTest，核对当前候选已有日志与布局 | 缺姿态证据或生产逻辑改动时补对应场景 |
| 最终候选 | build、物理库 check、simChecks，按下列清单跑完 | 6 个原场景和 5 个新场景，两个 60 s 场景放最后 |

每轮先跑与改动直接相关的检查。跨层变更补对应场景，不能以局部绿灯代替最终验收。记录实际墙钟时间、重跑原因和覆盖缺口。两段长测本身就需要 120 s 活动时间，不提前承诺节省比例。

- 用 SimSession.waitFor 或 driveUntil 等已记录的实际反馈，保留每步超时。稳定窗口、去抖、超时反例和耐久时间照常等待。力学对照直接推进固定步数。涉及 Phoenix 设备的回零单独用 [ElevatorResetTest](../../src/test/java/frc/robot/subsystems/elevator/ElevatorResetTest.java) 原有桌面时序，不能按力学夹具的速度快进。
- 允许延续车位和持料的动作可在一次 subzero-handoff 中分段。SimSession.select 在禁用时切站位，SimLog.checkMode 传实际站位，run.txt 去掉固定的 alliance=blue。每个启动段对应一个 checks 条目，分别检查新请求、响应、根图退出与停车。禁用不会重置车位、电池或持料。需重新摆车、独立冷启动或无法满足时限时分开运行，并列出追加次数。
- 每个场景独占 5810，串行执行。subzero-load 才为新车打开逐步接触明细。非视频排障可用 `-Dfrc.sim.vision.streams=false` 关闭预览，保留成像计算。正式性能对照保持相同视频配置。
- 同一候选的 subzero-handoff 原日志供 T5、T6、T7、T9 分别判读，subzero-load 补受力和姿态，subzero-vision 补 T10。交接与视觉各从本次源日志回放。真值和显示截图取自原 SIM 日志，回放只对照重算结果。复用的是输入证据，仍须逐项核对。改过行为、场地或运行配置后重采受影响的证据。

## 命令和取证

以下为最终候选清单。构建、驾驶站输入和整车结果分开记。目录变更时用 simScenarios 查看入口，不能把列出场景当成运行通过。

```sh
./gradlew build :simulation:check simChecks
./gradlew simAcceptance -Pscenario=elevator
./gradlew simAcceptance -Pscenario=example
./gradlew simAcceptance -Pscenario=teleop
./gradlew simAcceptance -Pscenario=arena-optics -Pcondition=blind
./gradlew simAcceptance -Pscenario=arena-vision -Pcondition=offset
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=push
```

通过 Gradle、WorldOptions 与 SimScenario 选择专用场景。两段 60 s 测试各设 120 s 运行超时，与现有 endurance 一致。一个进程只选一个场景。

```sh
./gradlew simAcceptance -PsimRobot=subzero-2025 -PsimWorld=2025 -Pscenario=subzero-load
./gradlew simAcceptance -PsimRobot=subzero-2025 -PsimWorld=2025 -Pscenario=subzero-handoff
./gradlew simAcceptance -PsimRobot=subzero-2025 -PsimWorld=2025 -Pscenario=subzero-vision
./gradlew simAcceptance -PsimRobot=subzero-2025 -PsimWorld=2025 -Pscenario=subzero-endurance
./gradlew simAcceptance -PsimRobot=subzero-2025 -PsimWorld=2025 -Pscenario=subzero-impact
```

停止 SIM 后，用 `AKIT_LOG_PATH="/绝对路径/source.wpilog" ./gradlew run`。保留每次独立的 `.trae/acceptance/` 目录，按[日志契约](../../docs/reference/logging.md)对照。按[带图报告要求](../../docs/guidance/acceptance.md#带图验收报告)将 AdvantageScope 截图放进本目录的 `assets/`，标注场景、时刻、预期和实测。无现场数据时，质量、摩擦、机械极限及实车精度单列未核。
