# 2025 和 2026 换季演练

[方案](plan.md) · [复查方法](test-plan.md) · [开题清单](spec.md)

**同一个目的地能掩盖错图。** 两年从 (2.25, 4.05, 0°) 去 (7.25, 4.05, 0°)，直线都被挡住，但 (3.20, 4.105) 在 2025 禁行、2026 可通行。先比版型、标签和地标，再看路线。

## r2 接入前核对

以下是选取试验方法的依据。[本次报告](report.md)给出 r2 运行结果、已知局限和复现方法。

- [选图](../../build.gradle)由 `stageNavigation` 声明必需的原图输入。[NavigationFixture.load](../../src/test/java/frc/robot/field/NavigationFixture.java) 沿用旧版输入，不能证明现行 SIM 会核对部署原文。改用 [FieldAssembly.loadGrid](../../src/main/java/frc/robot/field/FieldAssembly.java) 的版本 1 路径，让实际文件决定 `matched`。[PathfindToPose](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 在检查起点前拒绝不可用地图。固定跟随没有这项检查。
- [WorldAssembly.build](../../simulation/robots/combat-a/java/combata/world/WorldAssembly.java) 先比场名、长宽，再比标签。整套换成年份不同的场地会在前几项提前退出。`buildLayout` 又跳过了标签比较。因此用表中 18 号做单一变量，保留同名、同尺寸、同 ID 集。若名义与实体同时加载同一错误数据，仍需独立地标检查。
- [本车项目](../../src/main/deploy/README.md#通用练习路线)轮心坐标绝对值 0.301361 m、轮半径 0.0508 m、减速比约 6.12245。[旧项目](../../src/main/deploy/choreo/6766-A.chor) 分别为 0.277275 m、0.049784 m、约 6.02679。沿用 `arc` 的编辑格式和约束，求解时用本车项目。按[工具调查](../20261204-agent-tooling/research.md)核对实际输出，不能只看 CLI 退出码。
- [SimScenario](../../src/simtest/java/frc/robot/SimScenario.java) 的原 `arc` 使用 `STANDARD`。[WorldOptions](../../simulation/robots/combat-a/java/combata/world/WorldOptions.java) 的 `MANUAL` 接受历史场地和明确摆位。[SimSession.select](../../src/simtest/java/frc/robot/support/SimSession.java) 支持禁用切站。[AutoChecks](../../src/simtest/java/frc/robot/auto/AutoChecks.java) 原本要求蓝方终点 (4,3,1 rad)。[PathClearance](../../src/simtest/java/frc/robot/course/PathClearance.java) 以实体而非栅格量净距，`checkDetour` 对 x > 9 m 假设训练柱，红方只能用通用量距和独立红 Reef 直线对照。

## 本次离线检查

以下均为 r1 的历史证据。

2026-12-26，macOS arm64、JDK 25。`codex/season-changeover` 从 [7f3ada4](https://github.com/yuhao1118/frc-2027/tree/7f3ada4ed53e1f36606a481071414cb325c3132d) 起步。针对场地、摆位、规划、固定跟随、驾驶辅助、视觉与定位的 **24 个测试类、217 项普通测试通过**，无失败或跳过。`simScenarios` 列出年度入口。两次 `stageSimDeploy` 的原图与各自源文件逐字节一致，默认机器人 JAR 的备份图与 2026 一致，带 straight、arc、back。复测总数包含首次的 102 项。

用 `git archive` 分别取 #27 的 [55dab4e](https://github.com/yuhao1118/frc-2027/tree/55dab4e6d249cd1b7eee2434615ce337dbef8810) 和 [f378382](https://github.com/yuhao1118/frc-2027/tree/f3783822e2f1a04de2313350caf1d976974d3a19) 到临时目录。后者更新了底盘采样，选图与场景入口未变。只在副本替换 `field.properties` 的 `world` 值。前者开构建缓存，后者关构建缓存，两次都不 clean。按下表顺序重复，29 项定向测试每轮报告均无失败、跳过。缓存命中不累加成独立测试。

| 默认 world | 桌面覆盖 | 机器人静态图和 JAR 备份 | JAR 固定轨迹数 | 桌面图 |
| --- | --- | --- | ---: | --- |
| 2025 | 2026 | 2025 | 0 | 2026 |
| 2026 | 2025 | 2026 | 0 | 2025 |
| 2025 | 2026 | 2025 | 0 | 2026 |
| practice | 2025 | practice-v3 | 4 | 2025 |

逐轮用 `cmp` 比对静态、备份、桌面与各自源文件，用 `unzip` 看 `fields/field.properties`、唯一的备份图和轨迹清单。`-PsimWorld` 不改机器人包。此处验证到文件和场地装配，未启动机器人进程。

### 默认场地和训练回归

[#27 的 CI](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/.github/workflows/ci.yml#L40) 跑 `teleop` 时没有指定训练场。[SimScenario](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/src/simtest/java/frc/robot/SimScenario.java) 将它归为 `STANDARD`。[SimMain](../../src/simtest/java/frc/robot/SimMain.java) 先解析场景，再检查端口。用 JShell 调用副本的 [WorldOptions.read](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/simulation/robots/combat-a/java/combata/world/WorldOptions.java#L94-L111)，没有执行 SimMain。

| 默认值 | `read(STANDARD)` 不覆盖 | `read(PATHFIND)` 不覆盖 | 显式 `frc.field=practice` 后 `read(STANDARD)` |
| --- | --- | --- | --- |
| 2025 | 拒绝 `STANDARD / 2025` | 2025 | practice |
| 2026 | 拒绝 `STANDARD / 2026` | 2026 | practice |

以上是 r1 的本地参数解析反例。[历史 Linux 丢时记录](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/specs/20261225-navigation-followup/report.md)另有运行证据，不能归因于本次反例。

**#27 已修复。** [07e1f9b 的 CI](https://github.com/yuhao1118/frc-2027/blob/07e1f9b167d25f8c49422c47d5665dedfde5ac9c/.github/workflows/ci.yml#L40) 已给 `teleop` 指定 `-PsimWorld=practice`。[该 PR 的报告](https://github.com/yuhao1118/frc-2027/blob/07e1f9b167d25f8c49422c47d5665dedfde5ac9c/specs/20261225-navigation-followup/report.md) 记录了默认 2025 下的训练场复测 `6a23dcfb`。r2 只核实变更，不重复修改 CI。

## 逐项对照历史资产

从项目实际依赖 `org.wpilib.fields:fields-java:2027.0.0-alpha-8` 的 `org/wpilib/fields/frc/` 读取 `2025-reefscape`、`2026-rebuilt` 的 welded 和 andymark JSON。逐年比对 [Season](../../src/main/java/frc/robot/field/Season.java)、[导航目录](../../src/main/navigation/) 与 PathPlanner 发布的 `resources/default_navgrid.json`，两份原图文本与各自上游一致。

| 项目 | 2025 REEFSCAPE | 2026 REBUILT |
| --- | --- | --- |
| WPILib Welded 长 × 宽，m | 17.548 × 8.052 | 16.541 × 8.069 |
| AndyMark 对照，m | 17.548 × 8.042 | 16.518 × 8.043 |
| Welded 标签与 18 号位置，m | 1–22，(3.6576, 4.0259, 0.308102) | 1–32，(4.6256194, 3.4312352, 1.12395) |
| PathPlanner 原图与尺寸，m | [v2025.2.7](https://github.com/mjansen4857/pathplanner/blob/8157052a9e825044dd810c03a76d5d4e8912c972/resources/default_navgrid.json) 17.548 × 8.052 | [v2026.1.2](https://github.com/mjansen4857/pathplanner/blob/e02bbf3176588166e8fe5192ab8dea85f6d62f7a/resources/default_navgrid.json) 16.540 × 8.070 |
| 格长 0.30 m，列 × 行，禁行格 | 59 × 27，530 | 56 × 27，605 |
| 直线必经的实体与通道起点 | 蓝 Reef，(6.7, 2.5, 0°) | 蓝 Hub，(3.1, 0.64, 0°) |
| 绕中心换边例，蓝 (3,3,0°) | 红 (14.548, 5.052, 180°) | 红 (13.541, 5.069, 180°) |

`grid[13][10]` 对应上面的区分点。2026 原图每轴和 Welded 差 1 mm，在现有 2 mm 容差内。改用 AndyMark 会超限。2025 两种围栏标签数量相同，18 号的 y 却差 5.08 mm。保留原始精度并核对完整姿态。表中红方点是按这两年规则算出的对照值，不代表该处获准行驶。

### 旧 Choreo 路线的反例

读 [标准穿桩](../../src/main/deploy/choreo/practice-v3-6766-a-standard-slalom.traj) 的 697 个已求解车心样本。首末均在 (1,5)，两张图上都空闲。下表把中间样本和独立的物理几何对照。

| 赛季 | 时间与车心，m | 进入实体的依据 |
| --- | --- | --- |
| 2025 | 3.76651 s，(4.45671, 4.10536) | 到 [蓝 Reef](../../simulation/fields/reefscape/Reefscape.java) 中心 (4.489323, 4.026) 仅 0.0858 m，小于内切圆半径 0.831723 m |
| 2026 | 3.84085 s，(4.54794, 4.15817) | 到 [蓝 Hub](../../simulation/fields/rebuilt/Rebuilt.java) 中心 (4.625594, 4.0345) 仅 0.1460 m，小于正方形半边长 0.5969 m |

因此两年都不能直接复用这条穿桩路线。一个进入实体的样本足以否决，全部采样点落在空格也还要查样本间扫过的车身。另核实 [straight](../../src/main/deploy/choreo/straight.traj) 和 [back](../../src/main/deploy/choreo/back.traj) 各有 48 个时间样本，而 [三桩](../../src/main/deploy/choreo/practice-three-post.traj) 有 8 个编辑点、零个时间样本。后者走编辑点装载，不能当成固定自动。

## 已有整车记录的离线复核

数据来自 [#27 演练记录](https://github.com/yuhao1118/frc-2027/blob/f3783822e2f1a04de2313350caf1d976974d3a19/specs/20261225-navigation-followup/report.md)对应的四份本机源日志。各次 `run.txt` 显示基于 7f3ada4 且有未提交改动，蓝方、种子 6766、视频流关闭，`session.txt` 完成，历史 JUnit 各通过 1 项。不能把它们当成两个快照或本分支的新运行。

| 年份与输入 | 运行号 | PathfindToPose 起止，日志秒 | 真值最小净距与对象，m | 停车最大平移误差，真值 / 融合，mm |
| --- | --- | --- | --- | --- |
| 2025 Auto | `425bab95` | 898009.277454–898012.569300 | 0.0906，Barge | 10.0 / 10.3 |
| 2025 Back | `c281c4d4` | 898019.544546–898022.798218 | 0.0951，Barge | 8.8 / 9.0 |
| 2026 Auto | `b7454f7f` | 898030.853266–898033.998972 | 0.2618，蓝 Hub | 8.6 / 11.0 |
| 2026 Back | `ddbcc1ba` | 898041.063142–898044.303627 | 0.2810，蓝 Hub | 9.6 / 10.4 |

- 用 [wpilog_query.py](../../scripts/wpilog_query.py) 读输入、事件和输出。四次 `Field/Schema=2`，`Field/LayoutId` 和 `Pathfinding/Map/LayoutId` 同为当年的 `sim-FRC_2025_REEFSCAPE_WELDED` 或 `sim-FRC_2026_REBUILT_WELDED`。地图版本 1，`Matched` 和 `MapReady` 为真。日志中的原图和参数文本与本分支该年资源一致。
- 用 RobotPy 解码 `Simulation/Arena/TagIds` 和 `Tags`，按 ID 对照前述 Welded 资源的三维平移和四元数，等价的正负四元数取较小差值。两年分别 22、32 张，位置与旋转分量误差均小于 10⁻¹²。这只能证明装配一致，不能独立证明现场贴对了标签。
- 实际选项分别为 `practice-pathfind` 和 `Teleop`。四次均只发起一次，结果 `SUCCESS` 且调度 `FINISH`。活动期间物理和电池 `RunValid` 均为真，`DroppedSeconds` 和 `Overflow` 均为零。净距取历史 JUnit 输出。误差由此次离线重算，从成功到首个满 0.65 s 的样本，各自相对 (7.25,4.05) 取峰值。手动在这段时间持续按住 Back，之后脚本会主动推杆，不能拿日志最后一帧算停车误差。
- 另有 `425bab95` 与 `ddbcc1ba` 两份**旧回放文件**。`replay-compare` 分别有 153/159、130/137 对原始输出一致，未比较 219、223 项。差异限控制台、五个寻路耗时字段和后一份的事件文本。按时间、顺序和 JSON 内容重比，14、16 个事件各自与源日志相同。其余两份未做回放对照。

## 三队源码取舍

| 固定版本与调用 | 可借用的做法 | 留在本项目的决定 |
| --- | --- | --- |
| [1678 C2025 · AutoHelpers.getAutoScoreTrajectoryFromDrivePose](https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/robot/autos/AutoHelpers.java#L46) | 在实际执行时按联盟选目标，再从当前位置生成轨迹 | 复用现有命令的冻结时机和 Drive 占用，不移植该队机构层级与命令包装 |
| [2910 2026 · AutoFactory](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L71-L104) | 调用 `FieldConstants.getLeftFeedPreloadStartingPose` 等按用途命名的点位，路线表达动作顺序 | 场地给几何，OpMode 编排。没有实际任务前不照搬点位目录或速度档 |
| [254 FRC 2025 · PathfindingAutoAlignCommand.initialize](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java#L583-L638) | 按任务决定直达还是接入指定末段 | 到练习空地继续用单点。只有真实任务要求入射方向时再设计末段，不引入第二套寻路指令或独占标签策略 |

**证据边界。** 初查 5810 已有其他 Java 进程。r1 全程未启动本机整车 SIM 或 REPLAY，未手动驾驶、重新求解 Choreo、验收实体相机、上车或部署。没有验证新赛季或新场地的跨平台行为。原始日志、临时副本和 CSV 不进仓库。本页记录方案调研，实施后的整车验收另按[报告要求](../../docs/guidance/acceptance.md#带图验收报告)留证。
