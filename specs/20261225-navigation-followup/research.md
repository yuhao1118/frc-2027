# 需求是在哪一版移走的

## 证据范围

核对了 [PR #24](https://github.com/yuhao1118/frc-2027/pull/24) 五个提交、[修订记录](../20261224-dynamic-pathfinding/spec.md#4-评审与历史)、旧版五份方案、变更前的基线代码，以及本机可见的评审对话和语音转述。PR 讨论时间线为空。语音转述能证明当时交接了什么，不能还原全部原话。r1、r5、r7、r8 没有各自独立的 PR 提交。找不到依据的取舍仍待确认。

| 版本与证据 | 当时的决定、实际结果 | 本次去向 |
| --- | --- | --- |
| r1–4 · [历史报告](../20261224-dynamic-pathfinding/report.md#r4-历史报告--四场动态寻路验收) | 从单图矩形改为标准 navgrid，四场双入口、搜索凸角余量、历年目标改为 x=7.25 m、接管和回放已有桌面证据 | FR-1–8 继续回归。旧坐标和自定义矩形方案已有替代，不恢复 |
| r5–6 · [ecf3c13 需求](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/spec.md)、[任务](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/tasks.md) | 合并底盘验收初稿，加入 FR-9 至 13。r5 被单一构建方案修订，r6 仍是待审草案。该提交带入 r4 代码与 r6 计划 | FR-9 → S，10 → M/U/B，11 → W/T/C，12 → P，13 → H |
| r7–8 · 评审转述与修订表 | 用户扩大到比赛关键点、手动单点和综合调车。r7 把 9–13 留作历史，未逐项确认去向。后续明确单点与三桩都放 Auto，原有 Utility 不动，接入段也可用于辨识 | M 数量有冲突。U 的四项迁移、八个 SysId 合并代码和三项响应须与保留现有 Utility 区分。V 另议 |
| r9 · [2edc962 的交付](../20261224-dynamic-pathfinding/report-r9.md) | FR-14–21 共用规划、Choreo 编辑点、实际过门与动作接口、三桩、直接对位和沿线辅助。保留旧菜单及打包。已有动作测试，练习车未在三桩联动机构 | F、V 继续。沿用原 DS ID，未把单点更名为 practice-navigate-to-goal |
| r10 · [d935910 实测](../20261224-dynamic-pathfinding/report-r10.md) | FR-22/23 撤动态低速档。单目标曾到 5.03 m/s，三桩 3.23 m/s。对照每起点各取一次，不能证明连续极限或满足 r6 的多轮择优。该轮交接明确限制范围 | P 部分完成，R 保留失败。限制当轮改动不能证明用户撤回其他目标 |
| [1cbc655 收尾](../20261224-dynamic-pathfinding/report.md#pr-24-交付复核--实时规划与跟随) → [ddbf8fb 最终版](../20261224-dynamic-pathfinding/report.md) | 收尾报告明确写了从计划和清单移除 r6 操作。FR-24–26 统一驾驶请求、分离几何与规划、简化结构。21 项整车首轮 19 项通过，两项复跑通过。最后提交与合入树 bad5012 一致 | 旧目标只剩历史链接，后续检查没有逐项追回。R 仍未关闭。[原任务](../20261224-dynamic-pathfinding/tasks.md)列有两组未勾选诊断 |

**明确取舍。** 用户要求保留 PathfindToPose、采用 DirectDriveToPose、把 ChoreoPathLoader 放进 pathloader。最终沿线辅助为 AssistDriveAlongLine。没有再建 DriveFeedback、NavigationGrid 或通用生命周期层。具体名称提议、旧地图表达、另加一条综合练习与新增加载器只是备选。备选的目标已有现行实现或明确未来触发条件。移动对手感知、在线写参和自动部署没有列为本次遗漏。

**关键点的能力边界。** [ChoreoPathLoader](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/main/java/frc/robot/pathplanning/pathloader/ChoreoPathLoader.java) 读取固定位置、可选朝向、StopPoint、MaxVelocity 和 MaxAcceleration。后两项表示上限，不能承诺在某一点精确达到非零速度或指定瞬时加速度。动态任务不读取编辑器事件，动作由 OpMode 按实际过门绑定。若 F 需要更强的约束，须明确表达和不可达判据，不能把现有的点序支持当成已实现。

## 为什么能把推杆方向转过近 90°

[旧测试](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/test/java/frc/robot/RobotContainerTest.java) 的 `headingResetChangesOnlyOperatorReferenceAndResumesDefault` 明确要求在车头转过 90° 时，可让驾驶员把那一刻的车头认作前方，车的位置和姿态不变。它适合临时重新定向。未找到必须在比赛中保留此按键的要求。

本次 Mac 本机 SIM 接 USB Xbox，源记录 `akit_26-12-25_21-14-25.wpilog`。用项目的 wpilog_query.py 核对 861433.26–861433.43 s。861433.317086 s 时 ResetForward 为真、RobotRelative 为假，调度出现 RequestResetForward、ResetForward。下一拍 861433.327438 s，ForwardDirection 从 0 变为 −1.64368 rad。只能确认程序收到了按钮事件，无法判断是否有意按下。随后禁用状态的前推、右推，Forward 和 Left 主分量依次为 +1 和 −1。没有交换轴的依据，未在 Windows 对测。

[DriverIOGamepad](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/main/java/frc/robot/controls/DriverIOGamepad.java) 记录两轴与按键。[ControlBindings](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/main/java/frc/robot/controls/ControlBindings.java) 在 Teleop 连接、无锁轮和辅助时响应 Start 上升沿。[DriverControls](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/main/java/frc/robot/controls/DriverControls.java) 将车头减去联盟前方，保留偏移供后续各拍使用。LB 则只在按住时改变 [DriveCommands](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/main/java/frc/robot/commands/drive/DriveCommands.java) 的换算与横向接管判断。

## 三队如何处理

逐份读取下列公开仓库对应提交的生产源码。三队都有场地相对驾驶，重设参考的方式各异。采用联盟视角、保留单一坐标变换。去掉随手改前方的能力是针对本队本次操作的取舍。

| 队伍、版本与入口 | 观察与取舍 |
| --- | --- |
| frc1678/C2026-Public · [0f403dd ControlBoard.configureBindings](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/controlboard/ControlBoard.java#L48-L57) 和 [DriveConstants.teleopRequest](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/DriveConstants.java#L154-L163) | 默认 FieldCentric，Back 可 seedFieldCentric。6766 的 Back 用于寻路，不移植该绑定 |
| FRCTeam2910/2026CompetitionRobot-Public · [921c85b SwerveSubsystem.getChassisSpeedsFromJoysticks](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/drive/SwerveSubsystem.java#L617-L665) 和 [RobotContainer](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/RobotContainer.java#L215) | 按联盟处理平移，转向独立。Back 调 resetRotationBasedOnAlliance，转给 IO。沿用联盟平移语义，避免通过按键修改姿态 |
| Team254/FRC-2025-Public · [ae1aa58 DriveMaintainingHeadingCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/DriveMaintainingHeadingCommand.java#L59-L76) 和 [RobotContainer](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/RobotContainer.java#L313-L328) | 默认驾驶有 FieldCentric 和保向请求。存在重置里程计角度的方法，未据此认定有按键调用。6766 保留 Y 保向，不动估计器 |

## 菜单与其余核查依据

- WPILib `wpilibj-java:2027.0.0-alpha-8` 源码包的 OpModeRobot 构造时扫描并发布，removeOpMode 同时删除工厂，之后要 publishOpModes。DriverStationBackend.addOpMode 用模式和名字计算 ID。改组不能隐藏，改 Utility 会换 ID。要测首次连接和重新连接，不能只数源码文件。
- [打包脚本](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/build.gradle)、[桌面参数](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/gradle/simtest.gradle)与 [FieldAssembly](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/main/java/frc/robot/field/FieldAssembly.java) 分别决定可见类、世界、场地与寻路准入。正式包保留 Hold 和三个示例，练习包保留 Hold 和四个标准，两个包都排除动态 Auto。桌面 [PracticeRoutes](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/main/java/frc/robot/opmode/auto/PracticeRoutes.java) 仍有两档和旧布局恢复。
- [旧计划第 7–10 节](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/plan.md)与[验证 G–M](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/test-plan.md)对照 [SimDriver2027.select](../../scripts/sim/wpilib2027/sim/SimDriver2027.java)、[Utility](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/main/java/frc/robot/opmode/utility/)、[轮径命令](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java)、[现场卡](../../docs/guidance/calibration.md)及原[三队调校、建图和换季调研](../20261224-dynamic-pathfinding/research.md)。已有标定流程和动态路径证据可复用。没有独立实测支持实车制动或模式切换。

## r3 复核依据

2026-12-26 以 [PR #27](https://github.com/yuhao1118/frc-2027/pull/27) 的 `7f3ada4...07e1f9b` 为准，按 `git diff --name-status` 统计新增 23、修改 91、删除 12，合计 +3853/−822。新增中 6 份为本任务 Full 文档、3 张为报告中嵌入的截图，其余 14 个文件逐项见[设计](plan.md#r3-合入前设计复审)。以下位置和行号对应复审时的版本。CI 结果仅说明原检查跑过哪些分支。

### 生产和测试分别用了什么

- [DriveConfig](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java#L71) 的 A、B 均取 `voltage()`。SIM 只覆盖两轴输出名。`git grep 'new CurrentGains' -- '*.java'` 唯一构造点在 [DriveControlTest.fixture](../../src/test/java/frc/robot/subsystems/drive/DriveControlTest.java#L22)。`approved=true` 是合成样本。当前负例包含错车、错轴、错模式和错单位，没有单独翻转批准位或只改标定版本。
- [DriveIOPhoenix](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java#L114) 先比配置和模块输出，再查逐台许可、峰值和 Slot0。输出类型重复检查。两次增益比较的输入不同，分别来自候选和可能被修改的模块副本。若副本写错且设备照收，只比较后两者会放过错误。`DriveModel.proLicensed` 表示请求 FOC，设备许可取 `getIsProLicensed()` 及状态。
- [DriveUtilityFixture](../../src/test/java/frc/robot/commands/drive/DriveUtilityFixture.java#L31) 和 [轮径测试](../../src/test/java/frc/robot/commands/drive/WheelRadiusCalibrationTest.java#L31) 各自包装 `FakeDriveIO`，并重复计时、驾驶站、调度、关闭。前者另填 32 路响应反馈和固定起点，后者另填九路原始采样。两类输入的失效条件不同。
- [试验卡](../../docs/guidance/drive-validation.md) 在本任务以外有 9 个非 spec 文件引用。通用步骤分别已有[标定](../../docs/guidance/calibration.md)、[调参](../../docs/guidance/tuning.md)、[验收](../../docs/guidance/acceptance.md)和[日志](../../docs/reference/logging.md)主文。学生需要同一处的单动作选择、交接示例和逐车外测表。

### 从 r2 原始日志核对新判据

[CalibrationChecks](../../src/simtest/java/frc/robot/drive/CalibrationChecks.java#L37) 检查目标、零轮力及命令终态，跳过 FINISH 拍。若命令提前切步，正确的目标次序仍可通过。直行取 [modelSpeed](../../src/simtest/java/frc/robot/support/SimLog.java#L79) 的模长，反向滑行也可计入稳速。终点带符号能发现最终走反，无法证明中段方向。

复读 [r2 报告的三份 WPILOG](report.md#tc--分轴试验与准入)。按日志时间在每个控制拍取截至该拍的最近记录，定角以目标变更分段，末段含完成拍。轮角按半圈等效，四轮误差均 ≤2°、轮速绝对值均 <0.1 m/s，真值平动 ≤0.05 m/s、转动绝对值 ≤0.08 rad/s。直行按当拍真值车头转到场地坐标，再投影到起步纵轴。在请求满速且同向速度为 0.9–1.1 m/s 时统计最长连续区间。

| 日志 | 只读复算结果 |
| --- | --- |
| 定角 `8146e16d` | 0、15、−15、0、60、0、−60、0° 的步末连续到位约 153.9、150.6、150.5、159.5、150.2、160.3、159.9、160.0 ms |
| 前进 `b9c43144` | 正向连续 1.314 s |
| 后退 `cf40315a` | 反向连续 1.320 s |

旧样本能提供需要的证据。最短一步仅高出 150 ms 约 0.2 ms。实施后用原始时间核对，区分命令的传感器判据与独立真值，保留异常帧，不以四舍五入或累计拍数放宽门槛。这次没有运行新的 SIM、REPLAY 或实车试验。

### PR #29 的交界

[PR #29](https://github.com/yuhao1118/frc-2027/pull/29) 的 `ba57f8e` 以 `07e1f9b` 为基线。两份改动涉及 16 个相同路径。底盘子系统未被 #29 改写。实际交界包括 `Robot` 的菜单过滤和 `CourseTuningSchema`、`RobotContainer` 的装配与关闭、`AutoFactory` 的训练场条件、`FollowTrajectory` 的跟随与日志、`SimScenario` 的五个调参场景以及 `PathfindScenarios` 的三个调参选项。`course_score.py` 与 `tune_course.py` 消费现有速度数据。保留 `Drive/State/Velocity` 和 `ModuleVelocities` 的键、坐标、单位、顺序及采样时机。两份 diff 的路径交集只提示需复核的位置，实际叠加结果见[隔离验收](report.md#与-pr-29-隔离叠加)。

### r3 电机身份

[原车确认记录第 20 行](../20261205-2026-drive-robot-visualization/research.md) 只确认 6766-A 实车行走轴是 Kraken X60。[A 车](../../generation/ctre/swerve.json)和 [B 车](../../generation/ctre/swerve-b.json)的原始输入按轴标识 TalonFX 控制器、安装方式与转速，不能据此识别电机型号。B 车复用同型模型，缺少本车实测。A 转向与 B 两轴的实车型号均未核实，电流请求应表明拒绝原因。SIM [MotorWiring.drive](../../simulation/robots/combat-a/java/combata/installation/MotorWiring.java#L31) 分别给行走和转向端设置 Kraken X60，并核对设置状态。此证据仅限 SIM。即便型号已知，仍无可用的核准安培参数。

## r4 从哪里来的限制

以下依据为 2026-12-26 的 [#27](https://github.com/yuhao1118/frc-2027/pull/27) `28880c8` 与本机依赖源码。只读核查，没有跑新版代码。

### 两种停车要求

1. [PR #24 r6 第 27–37 行和 FR-9](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/spec.md#L27-L37) 曾设想只搭中央岛南边的实车训练区，防止绕入未搭建的一侧。#27 [r2](plan.md#s--训练场短程) 把约 6 × 4 m 的标线、0.10 s 与 3 m/s² 当成 SIM 条件。[r3](plan.md#mbsr--场地制动和同格重按) 保留这组模型。用户现已撤销这组**控制规则**。原实测、围挡和现场授权仍是独立的实车前提。
2. [#27 之前的 RoutePlanner](https://github.com/yuhao1118/frc-2027/blob/7f3ada4ed53e1f36606a481071414cb325c3132d/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L367-L438) 已对所有路线做弯道、过门和到位约束，`stoppingSpeed` 里的时间来自到位稳定窗口，不读短场参数。清除本次专属逻辑不撤销原有通用跟随保护。
3. 读取 [practice-v3 图](../../src/main/navigation/practice-v3/navgrid.json)，16.518 × 8.043 m、0.2 m 栅格。蓝方固定坐标 (6.3, 3.1)、(9.9, 3.1) 与旧假边界反例 (5.7, 3.1) 均为空格，(8.25, 3.1) 被中央岛占用。[物理验收](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/simtest/java/frc/robot/course/PathClearance.java#L110-L122) 另画了短程矩形，现有实体场地没有对应墙体。三桩中心 (2, 5)、(4, 5)、(6, 5) 在公共原图上为空格，只在三桩任务布软桩。不能把它们永久写进整张图。

### 原生库已经做了什么

- 项目[锁定的 PathPlanner](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/vendordeps/PathplannerLib.json#L10) 为 `2027.0.0-alpha-4.1`。本机同版本源码包中 `pathfinding/LocalADStar.java:87–136,156–196,218–239` 从部署目录读唯一的 `pathplanner/navgrid.json`，合并动态障碍，把受阻端点移到邻近空格。读图异常可能继续用默认数据。因此仍要在开局比对布局、图与探针，先拒绝被占起点，再复核曲线、连接段和实际运动。搜索成功本身不能证明真值车身净距。
- `path/PathPlannerPath.java:693–699` 的约束区按沿路径的位置选取。`trajectory/PathPlannerTrajectory.java:84–102,308,454` 前向算加速，按目标末速做反向减速。现有 `GoalEndState(0, …)` 和底盘 `navigationLimits` 已可表达相同终点停车要求。库没有提供给任意实时姿态做 6 × 4 m 标线内制动预测的承诺，本轮也不再要求这个能力。
- 本机 WPILib `fields-java 2027.0.0-alpha-8` 的 `Fields.java` 提供 `season` 和完整布局枚举。旧 `sim-FRC_2025_REEFSCAPE_WELDED` 可通过原生枚举取得 `2025`，再核对定义中的完整布局名。同年不同围栏版不得互用。当前 [Season](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/field/Season.java) 另写三项年份和 2024 换边分支，[构建](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/build.gradle#L14-L38) 与[桌面](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/gradle/simtest.gradle#L115-L132) 各有年份表。
- Phoenix `26.70.0-alpha-2` 的 `TalonFXConfigurator.java:600–607,732–739,1128–1135` 整机与分组刷新各调一次 `getConfigsPrivate`。拆开回读无益。`SwerveModule` 输出类型来自装配，实际模式还得看反馈。`Slot0Configs` 没有与当前 ±0.001 逐项比较等效的对象相等判断。[现有代码](https://github.com/yuhao1118/frc-2027/blob/28880c835316c942b8f18e8772994b4f49ddace3/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java#L117-L223) 中 131–167 行主要是文本拼接。仓库内找不到消费 `ControllerSetup` 文本格式的程序，`SetupVerified`、`ControlFault` 及各路反馈均有独立消费者。仓库外的人工作业可能依赖旧明细，需说明变化。

## r5 终点的视觉覆盖

[整车对照与摄像机视场](report.md#短程偏差)显示，原目标前的出弯滑移与末段无视觉叠加。两张前向标签在岛的另一侧，11 号标签上沿落在后镜画外。后镜在最终车头 −45° 时朝向 135°，从车心到 12 号标签的方位约 130°。[临时对照](report.md#单变量对照)确认确实能看到 12 号。−30° 默认一次也有解，−45° 更接近该标签方向，并补了三个不同起点的观察。保留实际安装、轮胎模型、地图和全场通用约束。本次改变的是短程练习的车头目标。年度任务的入位角须按真实动作确定。

## r6 调用顺序与验证边界

- 本机 WPILib 2027.0.0-alpha-8 的 `OpModeRobot` 在 `robotPeriodic` 前刷新驾驶站数据。项目再按[容器](../../src/main/java/frc/robot/RobotContainer.java)顺序读手柄、仲裁、运行调度器。`Trigger` 轮询读同一拍结果。`Scheduler.java:1062–1078` 在协程正常返回当拍执行 `onExit`，运行中被取消先 `onExit` 再 `onCancel`（732–735、776–806）。未开始执行和未捕获的运行时异常不在上述保证内。
- `RobotBase.java:476–490,604` 捕获构造失败后仍可成功退出。临时移除场景预检并传 `-PsteerOutput=TorqueCurrentFOC`，装配已拒绝缺少转向核准参数，但 `run` 报 `BUILD SUCCESSFUL`。因此[场景入口](../../src/simtest/java/frc/robot/SimMain.java)要在框架外报告显式启动参数错误。普通启动和直接装配仍需同一规则保证建车前拒绝。
- #29 在 `FollowTrajectory.finish` 现有停车和结果记录之后通知调参会话。把这两行一起延后到 `onExit` 会与通知冲突且颠倒顺序。因此保留正常结束路径，取消单独停车，`onExit` 只负责参考速度清零。
