# 换季验收步骤

[r1 实际做过的检查](research.md#本次离线检查) · [决定改哪些文件](plan.md) · [勾选任务](tasks.md)

A、B 可以在其他人运行仿真时执行。C 至 H 是开题后实施的验收计划，下面的历史数据只用来复现已知场地。命令在对应版本的仓库根目录运行，使用 JDK 25 和项目桌面依赖。`--offline` 适用于已备齐依赖的机器。

## r2 接入演练

**已按本节完成，见[实测与完整临时测试改动](report.md)。** 只在[指定的隔离副本](plan.md#r2-演练文件)运行。各阶段保留输入、命令、版本、首错和恢复后的结果。临时用例只在该副本可用，直接在原分支执行不会得到 r2 证据。

### 1　重建 2025 输入

1. 记录 Git 版本和初始状态。移出 `src/main/navigation/2025/`，执行 `./gradlew :stageSimDeploy -PsimWorld=2025`，要求失败原因明确指向缺失的本年原图。重建目录，从[固定来源](research.md#逐项对照历史资产)取回原图，重新填写下列 `practice.properties`。导航目标向西移 0.25 m，便于发现仍在读 r1 资产的情况。
2. 执行 `./gradlew :processResources :stageSimDeploy -PsimWorld=2025`，核对打包前原图、类路径资源和桌面暂存图原文一致。检查 `sim-FRC_2025_REEFSCAPE_WELDED`、17.548 × 8.052 m、标签 1–22 和 18 号位置，逐 ID 对照 WPILib Welded 数据及实际装配姿态。确认新目标、探针、原点与换边。
3. 用下节的测试方法验证。导航点 (7,4.05,0°) 只作装载和拒绝检查。固定路线停车朝向为 30°，独立于导航参数。原年度动态场景仍约定 (7.25,4.05,0°)，仅在恢复原参数后使用。

```properties
layout=REEFSCAPE
nodeMeters=0.3
goal=7.00 4.05 0
open=2.25 4.05 4.50 1.80 7.00 4.05
blocked=4.49 4.03 3.20 4.105
```

### 2　每次只配错一处

| 试次 | 实际输入与入口 | 必须观察到 |
| --- | --- | --- |
| G0 → G1 → G0 | 2025 布局、类路径原图和参数不变。普通测试在自身部署路径先放正确图，再放 2026 图，最后放回 2025。每次重新 `FieldAssembly.loadGrid(Mode.SIM, layout)` | 两次正例 `ready` 且读到新目标。中间一次 `!ready`、`navgrid identity`，真实调度的 `PathfindToPose` 返回 `FAULT / MAP_UNAVAILABLE`，`PathfindingRig.submitted=0`，无位姿重置、底盘停、线速度和角速度请求为零 |
| G2 → G0 | 另一次在 2025 目录误放 2026 原图，重新处理资源，部署也取同一错图。保留 2025 布局与属性。恢复后重建 | 原文相等仍因 `field_size` 拒绝，恢复后可用。不得预置匹配标记，不能用旧版日志解析代替 |
| T0 → T1 → T0 | 2025 世界，每次新建物理世界并调 `WorldAssembly.build`。只将名义 18 号换成 2026 的同号姿态，场名、长宽、22 个 ID 和其余姿态不变 | 两次正例装配成功。错配在建车前抛出含“名义布局与实体场地不符”的异常。先断言仅该姿态有差异，避免用错名拒绝冒充标签拒绝 |

下列方法只在临时副本添加。第二条命令前换错源图并重新暂存，执行后恢复源图、重新暂存并再跑第一条。逐轮核对实际用例数与 XML。

```sh
./gradlew :test --no-build-cache --tests 'frc.robot.commands.drive.PathfindToPoseTest.reefDeploy' \
  --tests 'combata.world.SeasonGeometryTest.reefTags'
./gradlew :test --no-build-cache --tests 'frc.robot.commands.drive.PathfindToPoseTest.reefWrongSource'
```

所有临时图和系统属性随试次恢复。错图只证明动态寻路拒绝，标签错配只证明仿真装配拒绝。两者都不证明实车能识别错误贴标。

### 3　从编辑点到导出文件

沿用本车 `practice-v3-6766-a.chor`，仅改副本 `arc.traj` 的编辑输入。蓝方拟定车心点依次为 (2.25,4.05,0°)、(3.10,1.80,−20°)、(5.95,1.80,20°)、(7.00,4.05,30°)。中间连续通过，首末 StopPoint。保留 1.5 m/s、1.5 m/s²、1 rad/s 的上限。若净距不足，可调整中间点再求解，保留失败版本的读数，不改起终点和通过门槛。

在副本 Choreo 目录用官方 2027.0.0-alpha-3 的 `choreo-cli --chor practice-v3-6766-a.chor --generate --trajectory arc`。记录工具版本、编辑前后各点、求解日志、时长和样本数。确认新快照与编辑值、车型相符，时间递增，首末速度为零，导出与桌面加载文件逐字节相同。不得手改时间样本或轮力。先离线对照图纸实体和车身半径，直连穿 Reef、绕行有余量后才进入整车试验。

### 4　看两侧预览，只跑蓝方

先确认 Tunable 已结束本轮使用，再查 5810 及进程归属。任一仍在用时只做离线工作。禁止停止其他进程、抢占短暂空档或换端口并行。清除回放和输入扩展，只运行一个场景，关闭视频流。运行后确认进程退出、端口释放，再交还时段。

```sh
unset AKIT_LOG_PATH HALSIM_EXTENSIONS
lsof -nP -iTCP:5810 -sTCP:LISTEN
# 确认已交接且没有监听者，再单独执行下一条
./gradlew simAcceptance -Pscenario=reef-arc -PsimWorld=2025 \
  "-Dfrc.sim.pose=2.25,4.05,0" -Dfrc.sim.vision.streams=false --no-build-cache
```

- 禁用时先红后蓝。按 `DriverStation/AllianceStation` 1、4 和各自稳定的禁用帧核对 `arc`、`Auto/TrajectoryName`、非空 `Auto/Trajectory`。蓝方逐点对照导出，红方独立算 (17.548−x, 8.052−y, θ+π)，航向按整圈归一。红方起终点应为 (15.298,4.002,180°) 和 (10.548,4.002,−150°)。核对样本数及每点误差不超过 10⁻⁶ m、10⁻⁶ rad，不调用生产换边函数产生期望。蓝方执行轨迹与最后预览一致，首段重置与真实摆位相符。红方没有启动区间。
- 按实体轮廓逐段量红蓝预览、蓝方 `Auto/TargetPose` 和 `Simulation/GroundTruth`。独立确认直连分别穿过蓝、红 Reef，四条折线均非空且包含起终段。用边界及七个实体，扣除保险杠外接半径约 0.6364 m，最小净距各 ≥ 0.05 m，分别记录最近对象、时刻或样本号。真值零碰撞。净距依据不读取 `navgrid`。
- 沿用 [AutoChecks](../../src/simtest/java/frc/robot/auto/AutoChecks.java) 和[停车阈值](../../src/main/java/frc/robot/pathplanning/TrajectoryConstants.java)。目标从本页约定读取，核对 `SUCCESS` 和 `FollowTrajectory FINISH`。完成前连续 0.10 s 停车，核对零请求、3 cm、1.5°、0.10 m/s、0.12 rad/s。完成时交还底盘，继续观察 0.35 s，核对观察期真值与融合位姿各自误差峰值和末段速度，禁用后仍停稳。
- 保留 `RobotBehaviorTest` 的时间、供电、模式和退出检查。活动期丢时、溢出、缺失证据或 JUnit 失败均不能通过。报告列运行号、场景结果、源日志区间和本次 AdvantageScope 画面。恢复原资源后按 A 回归，确认原分支无部署差异。未运行的动态整车、回放、人工驾驶和实车各自列明。

## 离线检查

### A　现有代码和地图 · FR-1 至 FR-4

本次 main 的定向范围如下。`simScenarios` 只列场景，`stageSimDeploy` 只准备桌面文件。

```sh
unset AKIT_LOG_PATH HALSIM_EXTENSIONS
./gradlew --offline --max-workers=2 :stageSimDeploy -PsimWorld=2025
./gradlew --offline --max-workers=2 :stageSimDeploy -PsimWorld=2026 :jar :simScenarios :test \
  --tests 'frc.robot.field.*' --tests 'combata.world.SeasonGeometryTest' \
  --tests 'combata.world.WorldOptionsTest' --tests 'frc.robot.pathplanning.*' \
  --tests 'frc.robot.opmode.auto.*' --tests 'frc.robot.commands.drive.DriveAssistTest' \
  --tests 'frc.robot.commands.drive.FollowTrajectoryTest' --tests 'frc.robot.commands.drive.PathfindToPoseTest' \
  --tests 'frc.robot.lib.vision.AprilTagGeometryTest' --tests 'frc.robot.robotstate.PoseStateTest' \
  --tests 'frc.robot.subsystems.drive.DrivePoseEstimatorTest' --tests 'frc.robot.subsystems.drive.FieldPoseConfirmationTest' \
  --tests 'frc.robot.subsystems.drive.VisionConvergenceTest' --tests 'frc.robot.subsystems.vision.VisionTest' \
  --tests 'frc.robot.subsystems.vision.VisionFrameTest' --tests 'frc.robot.subsystems.vision.MixedVisionTest' \
  --tests 'frc.robot.subsystems.vision.limelight.LimelightFrameAdapterTest' \
  --tests 'frc.robot.subsystems.vision.photon.PhotonFrameAdapterTest' --tests 'frc.robot.subsystems.vision.photon.VisionTagInputsTest'
```

- [FieldGridTest](../../src/test/java/frc/robot/field/FieldGridTest.java) 复查 `grid[y][x]`、格长、边界封闭、空闲起终点、穿障直线、切角、缺图和同尺寸错图。选错年的图必须不可用。新年份按实测另给目标和可区分地标，保留旧年用例。没有导航图时不得退回旧图或直冲终点。
- [FieldStartupTest](../../src/test/java/frc/robot/field/FieldStartupTest.java) 和 [FieldTest](../../src/test/java/frc/robot/field/FieldTest.java) 覆盖版次、标签往返、换边和关闭后的隔离。新场地在打开布局期间用独立预期检查红蓝预览、轨迹、方向和轮力。两次换边应还原。不要用同一个转换函数生成期望值。
- [SeasonGeometryTest](../../src/test/java/combata/world/SeasonGeometryTest.java) 保留每年各自的边界前后、开口与实体反例。`WorldOptionsTest` 明确区分默认世界、历史摆位和训练场专属动作。扩展具体测试即可，不给验收程序另套测试框架。

### B　候选场地与默认切换 · FR-1、FR-5

仅对 #27 或已采用该选择方式的版本，在独立临时副本按[往返顺序](research.md#本次离线检查)逐轮设置 `src/main/navigation/field.properties`。第一轮默认 2025、桌面 2026。下轮换成表中另一组，保留构建目录。

```sh
./gradlew --offline --max-workers=2 --no-build-cache :jar :stageSimDeploy :test \
  --tests 'frc.robot.field.*' --tests 'frc.robot.opmode.auto.PracticeRoutesTest' \
  --tests 'combata.world.SeasonGeometryTest' -PsimWorld=2026
cmp src/main/navigation/2025/navgrid.json build/deploy/robot/pathplanner/navgrid.json
cmp src/main/navigation/2026/navgrid.json build/sim/2026/src/main/deploy/pathplanner/navgrid.json
unzip -p build/libs/*.jar fields/field.properties
unzip -p build/libs/*.jar backup/src/main/deploy/pathplanner/navgrid.json | cmp src/main/navigation/2025/navgrid.json -
unzip -Z1 build/libs/*.jar | grep -E 'navgrid\.json$|\.traj$'
```

确认当前目录只有本轮目标 JAR。看 JUnit、原图、包内默认值、唯一备份图、轨迹文件名单和回切残留。切换到 practice 时原图目录名为 `practice-v3`。若仍是旧 main，按[两种构建入口](plan.md#1-先看当前分支怎么选场地)查 `build/deploy/2026/`，不要创建 #27 的选择文件。

训练回归的离线反例可在 #27 副本执行 `:processResources :simtestClasses` 后，用桌面类路径在新 JShell 中导入 `combata.world.WorldOptions` 与其 `Exercise`，分别调用 `WorldOptions.read(Exercise.STANDARD)` 和 `WorldOptions.read(Exercise.PATHFIND)`。年度默认只允许后者。执行 `System.setProperty("frc.field", "practice")` 后前者应得到 practice。每次改默认后重开进程。该检查不调用 `SimMain`。

## 整车场景

**先核对端口。** 按[验收操作](../../docs/guidance/acceptance.md)检查 5810、输入扩展和工作区。有人使用时只做离线检查。每条命令单独运行，等上次进程退出。先执行 `./gradlew build simChecks simScenarios`。整车检查必须同时看到 JUnit、场景 SUCCESS 和 Gradle 成功。保留每次运行编号、输入、日志和首次失败，不用重试覆盖。

### C　实体验证 · FR-3

```sh
./gradlew simAcceptance -Pscenario=arena-field -PsimWorld=2025
./gradlew simAcceptance -Pscenario=arena-passage -PsimWorld=2025
```

再换 2026。`arena-field` 从 (2, 场宽/2, 0°) 出发，验证整套标签和边界、接触对象、接触位置及脱离。现有 [ArenaChecks](../../src/simtest/java/frc/robot/drive/ArenaChecks.java) 对照的车心 x 为 BlueReef 3.2076 m、BlueHub 3.5787 m。`arena-passage` 从各年 `PASSAGE` 出发，车心 x 分别越过 10.00 m、5.85 m，横向偏移不超过 0.10 m，零接触且出口速度低于 0.10 m/s。

新赛季另定这些坐标，检查 [ArenaScenario.passage](../../src/simtest/java/frc/robot/drive/ArenaScenario.java) 当前沿 +X 前进 3.65 m 的条件是否合适。同步 `PathClearance` 的实体图层，2025 为 Solid4 / 共 7 个，2026 为 Solid0 / 共 10 个。`checkDetour` 对起点 x > 9 m 有训练柱的假设。新增场景若不满足，按实际必经障碍调整断言。[FieldLog](../../simulation/robots/combat-a/java/combata/logging/FieldLog.java) 目前预留 24 个实体、12 个标记，超出才同步日志、布局和读取范围。

### D　年度 Auto 与手动 Back · FR-2 至 FR-4

```sh
./gradlew simAcceptance -Pscenario=pathfind-season-auto -PsimWorld=2025 "-Dfrc.sim.pose=2.25,4.05,0"
./gradlew simAcceptance -Pscenario=pathfind-season-teleop -PsimWorld=2025 "-Dfrc.sim.pose=2.25,4.05,0"
```

同样跑 2026，回归保留 2024。手动场景使用脚本输入，另做 F 的人工观察。新年份先定独立起点、必绕障碍与目标，再更新 [PathfindChecks.expected](../../src/simtest/java/frc/robot/course/PathfindChecks.java) 和净距断言。不要沿用所有历史年份共用的 (7.25,4.05,0°)。

1. 蓝方，预览和日志布局匹配，`Pathfinding/MapReady` 与 `RobotState/Pose/Precise` 为真。自动选 `practice-pathfind`，遥控在停稳后按住 Back。`Pathfinding/Source` 分别为 AUTO、TELEOP，`StartPose` 等于本拍融合位姿，不发生 `Drive/PoseReset`。
2. 等路停车且等待小于 1 s，单点只执行一次，14 s 内完成。起终点直连确实穿过预定实体。规划线、参考和实际车身逐段核对，扣除保险杠外接半径后净距至少 5 cm。无新增接触，跟随偏差不超过 25 cm。检查 `Simulation/Physics` 丢时、溢出、设备样本及物理和电池有效性。
3. [动态终点](../../src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java)先把估计位置纠到 1 cm 内才开始稳定计时。成功前连续 0.10 s 核对零请求、实测速度和预测位姿。[停车验收](../../src/main/java/frc/robot/pathplanning/TrajectoryConstants.java)的位置、航向、线速度、角速度限值分别为 3 cm、1.5°、0.10 m/s、0.12 rad/s。结果须为 SUCCESS 且调度 FINISH。后续 0.65 s 各自核对真值和估计相对独立终点的峰值。Back 持续按住不得再启动，松开后验证可驾驶。

### E　菜单、拒绝与接管 · FR-4、FR-5

```sh
./gradlew simAcceptance -Pscenario=teleop -PsimWorld=practice
./gradlew simAcceptance -Pscenario=pathfind-reject -PsimWorld=practice "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-blocked-start -PsimWorld=practice "-Dfrc.sim.pose=7.2,4,0"
./gradlew simAcceptance -Pscenario=pathfind-cancel -PsimWorld=practice "-Dfrc.sim.pose=5,4,0"
```

训练场保留[三桩、单点及固定路线回归](../../docs/reference/verification-scenarios.md#动态寻路)。红方和未知联盟、阻塞起点均应拒绝且无运动请求。松键、接管、锁轮、断连、禁用和模式切换后停止本次辅助，交还驾驶权，持续按住不重启。这些是训练场回归。需要年度反例时在 `src/simtest` 补本场摆位与操作，不把 `STANDARD` 场景强行放进年度场。

以下两项仅在 #27 对应版本运行。`pathfind-season-auto` 为测试旧预览会额外加载 straight，不能据此判断日常菜单。

```sh
./gradlew simAcceptance -Pscenario=pathfind-menu -PsimWorld=2025
./gradlew simAcceptance -Pscenario=course-unreviewed -PsimWorld=2025
```

按[菜单差异](plan.md#1-先看当前分支怎么选场地)复查 practice 与年度场。历年 Utility 穿桩应预览 `UNREVIEWED_LAYOUT`，执行 `UNKNOWN_ROUTE`，车辆不动。核对切换、重连和旧 ID。新增策略时更新 `PathfindScenarios.menu` 的本场预期，任何未核准选项都不能产生运动。

### F　人工驾驶与对位 · FR-2、FR-4

用 `./gradlew run -PsimInput=gui -PsimWorld=2026 "-Dfrc.sim.pose=2.25,4.05,0"`，按[驾驶站操作](../../docs/guidance/acceptance.md#用键盘和-simgui)交给驾驶员。用 [AdvantageScope 历年布局](../../dashboards/advantagescope/README.md#历年场地)看蓝方边界、标签、真值与融合。禁用时确认 0 号手柄回中、联盟、起点和目标。分别测试 Auto、Teleop 按住 Back、松开及推杆接管。每次从同一起点比较需重启摆车。结束回中、禁用、确认停稳。

另选净空足够的位置，左右主按钮分别查完整对位和沿线辅助，验证目标冻结、允许的红方换边、未知联盟拒绝与驾驶员接管。对照 `Assist/Result`、`Drive/Request` 和真值。标签可见还要看 `Drive/Vision/<相机>/Decision` 及 `RobotState/Pose/Precise`。实物场地与真手柄单独记结果。

### G　固定自动 · FR-2、FR-3

沿用 [AutoScenarios / AutoChecks](../../src/simtest/java/frc/robot/auto/) 和 [停车判据](../../docs/reference/verification-scenarios.md#自动路线如何判定停车)。以 `./gradlew simAcceptance -Pscenario=example -PsimWorld=practice` 复查去程、等待和返程。年度策略要在 `SimScenario` 另登记适用世界与预期，不把 example 当作赛季路线。核对全程净距、预览和执行同名、首段摆位、续段断点、门顺序、停车后漂移，分别测缺文件、未知联盟、取消和超时。任一段失败不再发下一段或新的机构请求。

### H　日志与回放 · FR-1、FR-4

按[日志契约](../../docs/reference/logging.md#动态寻路)先查源文件。核对 `DriverStation/Enabled` 区间、`OpMode`、输入、地图、候选、调度和停车。对每个入口保留一份有效记录和相关失败样本。`LOG` 取本次源文件绝对路径，`AGENT_VENV` 取[项目外环境](../../docs/guidance/workspace-setup.md)。以下查询不占仿真端口。

```sh
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py events "$LOG"
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py values "$LOG" \
  --field /Field/LayoutId --field /Pathfinding/Map/LayoutId --field /DriverStation/Enabled \
  --field /RealOutputs/Pathfinding/Source --field /RealOutputs/Pathfinding/Result \
  --field /RealOutputs/Simulation/GroundTruth --field /RealOutputs/RobotState/Pose/FusedPose \
  --out "$LOG.poses.csv"
```

只有需要重算且端口空闲时才启动 REPLAY。

```sh
unset HALSIM_EXTENSIONS AKIT_LOG_PATH
AKIT_LOG_PATH="$LOG" ./gradlew run
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py replay-compare "${LOG%.wpilog}_replayed.wpilog"
```

不叠加世界、摆位或驾驶输入。确认实际启动并生成新文件。逐项比较同一目标、候选、事件内容与时刻、终态和停车，单列计时和未配对项。回放不启动搜索或物理世界。固定轨迹须保留对应版本的导出文件。地图版本 1 从日志恢复参数和原图，旧版本 0 仍依赖匹配的历史练习参数。

保留 `Field/Schema` 和 `LayoutId` 原语义。两键都缺的旧记录沿用 2026 Welded，缺一项或未知版应拒绝。Schema 1 保留旧练习选择，2 恢复完整场地，#27 的 3 仅对应练习短程及 `Course`。换年不复用旧 ID，不将默认值套给旧日志。正式验收分别报告普通测试、SIM、REPLAY、人工、实车和平台，附本次 AdvantageScope 证据。
