# 四场可以共用 WPILib 资源加载器

## 官方依据

[项目构建](../../build.gradle)使用 `2027.0.0-alpha-8`。已核对 [allwpilib 的对应提交 4817543](https://github.com/wpilibsuite/allwpilib/tree/4817543253e343afcf2b630537e995d74d21db62/fields) 和 Gradle 实际解析的 `fields-java`。结论限定在这版。

- [Fields.java](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/fields/src/generated/main/java/org/wpilib/fields/Fields.java#L154-L236) 是生成的封闭 Java 枚举。项目无法给它注册 practice。`Field.loadField(Fields)` 委托给枚举，用生成的标签和尺寸构造对象，原始 JSON 按需读取。[资源根目录和相对文件名](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/fields/src/generated/main/java/org/wpilib/fields/Fields.java#L238-L364) 都是公开的。
- [Field.java 类注释与字段](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/fields/src/main/java/org/wpilib/fields/Field.java#L22-L125) 规定 name、season、game、program 和以米为单位的 field-dimensions。图片和标签可选。[FieldTag.java](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/fields/src/main/java/org/wpilib/fields/FieldTag.java) 的 ID 和 pose 对应 [Welded 原文](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/fields/src/main/native/resources/org/wpilib/fields/frc/2025-reefscape-welded.json) 与 [practice-v3](../../src/main/fieldmap/practice/practice-v3.json) 的 field-tags。训练场可以省略底图。旧 [AprilTagFieldLayout](https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/apriltag/AprilTagFieldLayout.html) 的 tags/field 格式不适用于本项目。
- [Field.loadFromResource](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/fields/src/main/java/org/wpilib/fields/Field.java#L428-L496) 读 UTF-8，私有 `fromJson` 使用 Avaje Jsonb，另存原文和资源路径。没有公开的字符串加载方法。回放沿用相同的 Jsonb 适配器，保留日志原文。没有必要把日志写成临时文件。
- [官方坐标说明](https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html) 解释了 2024 镜像与旋转场地的差别。在线文档目前也有中心原点说明。此处原点以锁定版 Field 和[项目坐标约定](../../docs/reference/coordinates-config.md)为准，蓝方固定，不能跟着网页版本迁移。切换原生原点会影响 `getTagPose`，也不能替代 Choreo 的镜像轮力处理。

## 隔离探查

在项目外用 JDK 25 和本工作区 `sourceSets.main.runtimeClasspath`，以 `processResources` 输出和依赖 jar 为输入。年度组比较 `Field.loadField(source)` 和 `Field.loadFromResource(Fields.BASE_RESOURCE_DIR + source.resourceFile)`。练习组比较源文件的 `loadFromFile` 与资源入口。再用记录原文经过现有回放解码，逐 ID 比较 `getTagPose`。用 WPILib 位姿相等语义，未声称浮点逐位一致。

| world | 原生资源，年度省略 /org/wpilib/fields/ | 长 × 宽（米） | 标签数 / 位姿差异 | 格图长 × 宽、行 × 列 |
| --- | --- | --- | --- | --- |
| practice | `/fieldmap/practice/practice-v3.json` | 16.518 × 8.043 | 14 / 0 | 16.518 × 8.043，41 × 83 |
| 2024 | `frc/2024-crescendo.json` | 16.541 × 8.211 | 16 / 0 | 16.540 × 8.210，28 × 56 |
| 2025 | `frc/2025-reefscape-welded.json` | 17.548 × 8.052 | 22 / 0 | 17.548 × 8.052，27 × 59 |
| 2026 | `frc/2026-rebuilt-welded.json` | 16.541 × 8.069 | 32 / 0 | 16.540 × 8.070，27 × 56 |

四场原始 JSON 字符串均相等，分别加载两份得到不同对象，初始内容相等。只改第二份原点，第一份保持零原点。三张年度图有一个容易误判的差异，枚举构造的 `fieldImage.path` 带 `frc/`，资源解码得到文件名。两者的 `getImageResource()` 一致，整对象 `equals` 为假。**新旧入口对照比较实际尺寸、标签、解析出的图片地址和 JSON**。只有两边都用同一入口时才用整对象相等检查。未测试图片渲染。

Jsonb 直接解码后四场 `getJson()` 均为空。旧属性文本和空串由解析器拒绝，JSON 的 `null` 得到空对象引用，缺尺寸对象也会抛错。空标签数组的 `hasTags()` 为真，故需保留非空标签检查。原图与布局差 1 mm 的 2024、2026 证明 2 mm 容差有实际用途。四张现图任意串换至少一轴超差。

**数值精度。** 用项目 JDK 25 的源文件运行模式再次逐标签比较坐标和四元数。WPILib 按位姿语义判等，70 个年度标签均相等。逐分量位级相等的分别有 10/16、14/22、22/32 个，官方生成常量与自带 JSON 的解码结果最大单轴差 1.78 × 10⁻¹⁵ m，四元数分量最大差 1.11 × 10⁻¹⁶。新入口和旧日志 JSON 解码结果则是 70/70 个逐分量一致。没有调整坐标或舍入数据。[旧日志实测](report.md)另列。

## 为什么仍需自己的格图边界

[LocalADStar 的读取代码](https://github.com/mjansen4857/pathplanner/blob/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/pathplannerlib/src/main/java/com/pathplanner/lib/pathfinding/LocalADStar.java#L94-L135) 直接读取部署路径，读图异常不会替机器人拒绝启动搜索。[SystemCore 打包](../../build.gradle) 的静态部署还设置了 `deleteOldFiles = false`。原图全文比对、封闭围栏和路径连续检查各自挡住不同问题。[本项目地图测试](../../src/test/java/frc/robot/field/FieldMapTest.java) 已按实体对照练习场全部格子，适合接手抽样检查。验收仍独立查[年度原生标签](../../src/simtest/java/frc/robot/drive/ArenaChecks.java)，不能从生产选择反推期望。

## 谁在查哪条线

沿实际调用区分格图、建轨和执行。旧类链接固定到开工时的 `73cbbe3`，保留的测试和寻路执行入口指向交付基线 `e5595dd` 上的工作区。

[GridSearch.submit](../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java#L74) 交给原生搜索器的是障碍提示、起点与终点。[RoutePlanner](../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java#L120) 拿到候选后才平滑。[转角回退测试](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java#L320) 在原图上证明，原折线可用，磨圆却会碰障碍。只在搜索阶段检查无法覆盖这个变化。

当前寻路的 [input 规则](../../src/main/java/frc/robot/pathplanning/AGENTS.md#动态寻路)要求不依赖本车业务，[ChoreoWaypoints](../../src/main/java/frc/robot/pathplanning/input/ChoreoWaypoints.java#L64) 已在同一目录解析外部格式。格图只需 JSON、期望长宽和左下角坐标，可以去掉对 `frc.robot.field` 的全部依赖。

基线只有 `FieldGrid` 实现生产查询。原[平移测试](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java#L254) 的匿名 `shiftedView` 把行、列、格子查询等原样转交，给格心加偏移，给查询点减偏移。需要保留的是[平移原点的能力](../../docs/reference/coordinates-config.md#L23)。偏移 (−16.125, −3.125) m 并非整格，必须先减原点再除以格距取整。用 [PathfindingRig](../../src/test/java/frc/robot/pathplanning/planner/PathfindingRig.java#L38) 提供候选，这项测试不证明原生 LocalADStar 能读取非零原点的部署图。

用 JShell 和现有 `NavigationFixture.load` 逐格检查 `cellCenter` 加上上述偏移再减回后，`sharesGridCell` 与按行列查占用的结果。practice、2024、2025、2026 分别 3403、1568、1593、1512 个格心，合计 8076 个，均无差异。训练图上 (14.7, 2.5) 至 (14.9, 2.7) 擦角被拒，终点 y 改成 2.69 通过，横穿中央岛被拒，两种原点结果相同。另用 Wrapper 复跑平移、圆角回退、擦角和点到线段距离四个现有用例，均通过。这里只验证基线的换算方法，合并后的结果见[验收报告](report.md)。

- [NavigationGrid](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/main/java/frc/robot/pathplanning/input/NavigationGrid.java#L22) 在基线只声明查询。[FieldGrid](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/main/java/frc/robot/field/FieldGrid.java#L138) 实现线段与占用方格相交，先查端点再查中间格。端点落在格线上时要检查两边，封闭外圈能在访问相邻格前拦住零坐标。[现有测试](../../src/test/java/frc/robot/field/FieldMapTest.java#L181) 中 (5, 4) 和 (9.8, 4) 都空，连线穿岛。擦角与反向也有用例。只查端点会漏掉这些情况。
- [GridSearch.prepare](../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java#L52) 给搜索器补提示。[candidateFrom](../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java#L160) 接好真实起点与终点。[单点](../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java#L120) 和[门序](../../src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java#L112) 查最终采用的相邻段。[BasePathfinding](../../src/main/java/frc/robot/pathplanning/commands/BasePathfinding.java#L90) 将任务约束交给 [MotionChecks](../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java#L34)，等路和跟随仍需检查实际运动与参考。门序准备时，空格中心的占用确实被重复读取，但 `canTraverse(center, center)` 还核对任务净空，不能整体删去。无需在 field 增加快捷分支。
- [三桩用例](../../src/test/java/frc/robot/opmode/auto/PracticeThreePostOpModeTest.java) 使用同一张地图。三张年度图均占用第 4 道门，普通起步检查可拒绝。原三桩是附加通行条件的唯一生产调用者。删除后 (3, 5) → (5, 5) 在练习图上允许直走，现有 [PathClearance](../../src/simtest/java/frc/robot/course/PathClearance.java) 仍独立测量放线与软桩。
- [ResponseOpModes](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/main/java/frc/robot/opmode/utility/ResponseOpModes.java#L25) 传入的查询同时用于[起步走廊与当前点](../../src/main/java/frc/robot/commands/drive/DriveResponse.java#L76)。命令直接调用 `pointModules` 或 `runVelocity`，只借用 `MotionChecks.stableSince` 计时。训练场限制来自 [FieldGrid 的包装](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/main/java/frc/robot/field/FieldGrid.java#L88)。[现有测试](https://github.com/yuhao1118/frc-2027/blob/73cbbe32781a9ec3fcb95864a135c3f2ecfd04c2/src/test/java/frc/robot/commands/drive/DriveResponseTest.java#L130) 原先把有效的 2026 图和错图都判成不可用，当前测试已分开。

用 JDK 25 的 JShell 和当前测试类路径调用 `NavigationFixture.load(world, world)`。从 (4, 2, 0°) 按现有 `Transform2d` 偏移对比两个方法。前进查 x 从 3.85 到 6.35 m，后退查 4.15 到 1.65 m，定角两端同为 4 m。三列依次列出 y 为 1.85、2.00、2.15 m 的通用查询结果。

| 地图 | 前进 | 后退 | 定角 | 原练习场包装 |
| --- | --- | --- | --- | --- |
| practice | 通、通、通 | 全通 | 全通 | 全通 |
| 2024 | 通、通、阻 | 全通 | 全通 | 全拒绝 |
| 2025 和 2026 | 通、通、通 | 全通 | 全通 | 全拒绝 |
| 2026 布局配 practice 图 | 阻、阻、阻 | 全阻 | 全阻 | 全拒绝 |

以上只验证真实格图查询。无法据此断言实物净空或车辆已经启动。[自动试验](../../src/simtest/java/frc/robot/SimScenario.java#L41) 的三项响应与两项 SysId 取消共用 `Exercise.RESPONSE`，[预检](../../simulation/robots/combat-a/java/combata/world/WorldOptions.java#L82) 限定训练场，[摆位](../../simulation/robots/combat-a/java/combata/world/WorldAssembly.java#L80) 固定为上述起点。[整车断言](../../src/simtest/java/frc/robot/drive/CalibrationChecks.java#L41) 要求完成和停车。保留该基准，手动 SIM 走 `MANUAL`，与实车共用 Utility。

## 三队先例

按[调研指南](../../docs/guidance/research.md)核对下列源码，链接固定到实际 commit。三队使用较早的 AprilTagFieldLayout，借鉴的是分工。

| 仓库与源码 | 观察及取舍 |
| --- | --- |
| frc1678/C2026-Public [RobotConstants](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/RobotConstants.java#L25)、[FieldLayout](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/util/FieldLayout.java#L52-L62) | `currentFieldType` 决定 `kAprilTagMap` 选 AndyMark 还是 Welded。保留明确版型，免去另外手抄两组尺寸 |
| FRCTeam2910/2026CompetitionRobot-Public [FieldConstants](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/constants/FieldConstants.java#L19-L47) | `FIELD_LAYOUT` 选 Welded，固定蓝方原点，从布局取长宽。采用同源尺寸，目标换边继续交给 Choreo |
| Team254/FRC-2025-Public [Constants](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/Constants.java#L164-L180)、[FlippingUtil](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/lib/pathplanner/util/FlippingUtil.java#L10-L66) | `kAprilTagLayout` 派生尺寸，`FieldSymmetry` 区分镜像和旋转。保留两种几何含义，不引入新全局变换器和标签子集 |

## 当前程序的操作基线

本节仅记录修改前的 `73cbbe3`，实施后的复测另见[验收报告](report.md)。macOS arm64、JDK 25.0.4.1、Wrapper 9.4.1。用[测试计划](test-plan.md)里的场地测试及 `:jar` 连续选 2024、2025、2026、practice，每场同一组 26 项均通过。逐次核对 jar 内 world 和目录，源图与部署图、包内图、部署备份逐字一致。仅 practice 带训练布局。使用 `simScenarios` 确认入口后，四场串行运行 `pathfind-auto`，默认蓝方起点、种子 6766，关闭视频流。各次 Matched、MapReady 均为真，JUnit 均通过。

| 场地 | 本次运行编号前缀 | 日志活动时段（秒） | 实际结果 |
| --- | --- | --- | --- |
| practice | 98a0183e | 1193351.130–1193356.699 | 到达 Goal，停车后最大真值偏差 11.2 mm |
| 2024 | 98ea6eb4 | 1193333.186–1193339.250 | 到达，12.7 mm |
| 2025 | fb2a0354 | 1193019.693–1193025.434 | 到达，9.2 mm |
| 2026 | cb696096 | 1193344.875–1193345.676 | 终点禁行，任务 FAULT，零搜索并停车 |

首趟 practice（9102cb5b）在活动前累计 500 步 Overflow，活动期间未增长，验收通过。上表采用重跑时开局也为零的样本。蓝方运行不证明红方执行，换边由普通测试覆盖。

按[测试计划](test-plan.md)的定向 `:test` 复跑场地、容器、寻路、三桩、响应和 WorldOptions，107 项通过，含原先拒绝年度图的断言。另跑 `drive-response-forward`，practice 记录 `f1304c3a`，1194019.495–1194023.295 s。源日志显示 MapReady 为真，启动时 RunValid 转真。1194022.765761 s，响应从 RUNNING 转为 COMPLETE，底盘从 Velocity 转为 Idle。真值前进 1.9938 m，横偏 −0.0001 m，溢出 0 步，JUnit 通过。没有用这次训练场样本证明年度行为。

其中场地地图、路线规划、导航与底盘响应四组共 43 项另行复跑通过，覆盖转角回退、负坐标平移、擦角和运动超差。这组与 107 项重叠，均为合并格图类前的结果。

将 2025 源日志交给 `AKIT_LOG_PATH`，不传 world，确认本机产物已回到 practice。回放实际恢复 `2025 / FRC_2025_REEFSCAPE_WELDED`，结果在 1193024.685212 s 同时转 SUCCESS。`replay-compare` 比较 121 对，119 对原样一致。另两项为 Console 和 Scheduler/Events。控制台有输出路径与 SIM 驾驶提示差异。用 RobotPy 2027.0.0a8 逐时间戳解析两侧事件 JSON，8 组共 14 条的内容和顺序相同。另有 219 个未比较项，包含仿真输出、告警和 MapFile，不算一致。本节只计改前结果，不含实车、Linux 或 Windows。

## 多点输入和变向

- [Choreo 编辑点](https://choreo.autos/usage/editing-paths/) 可固定 XY 和车头角。本仓库只使用保存的参数和限制。PathplannerLib-java 2027.0.0-alpha-4.1 本地源码 `PathPlannerTrajectory.generateStates` 以弧长在两个旋转目标间做余弦插值，每个目标附近放慢转动。直接使用原生 `RotationTarget` 和原生角度插值。[上游实现](https://github.com/mjansen4857/pathplanner/blob/main/pathplannerlib/src/main/java/com/pathplanner/lib/trajectory/PathPlannerTrajectory.java)作对照，版本以项目源码包第 213–239、761 行为准。[原命令约定](../20261229-pathplanning-navigator/spec.md)把等路和跟随都计入 14 秒，超时来自工程自身。删除整趟上限，保留 1 秒等路和单门 2 秒纠偏限制。
- [三队路径实现对照](../20261224-dynamic-pathfinding/research.md#L136) 中 254 的 `PathfindingAutoAlignCommand`（ae1aa58）按目标选择接入，1678 的 `AutoHelpers`（413a90e）从实测位置建轨，2910 的 `AutoFactory.followThenScore`（1b9e161）按实际距离衔接。沿用实测起点与实测放行，没有照搬专用接近段或改用离线整轨。
- [WPILib 三次样条](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/trajectories/trajectory-generation.html)的 `SplineHelper.getCubicSplinesFromControlVectors` 从坐标得到中间点的连续行进方向。仅靠门前的最后一个搜索样本会让方向随采样变化。PathPlanner 的 `PathPlannerPath` 默认约 20 cm 一个样本，原生定时按指向下一个样本的方向推算各轮速度。在 10 cm 的门内可能只看到一次采样，转向前馈会过早切换。用库的 `waypointsFromPoses` 生成控制点，按弦长每 5 cm（过点容差的一半）分一份，用 `GeometryUtil.cubicLerp` 取同一条曲线上的点。锚点原样保留。这个间距按弦长估计，曲线上不等距。
- `PathPlannerTrajectory` 的正反向定时限制电机力矩、轮速与角加速度，能建出轨迹仍可能跟不上。去掉文件限速后，单靠上述条件在第二点出现提前转过头。改用单点已用的 `goalTrackingLimits` 与削峰，保留 `RobotConfig`。多点还要给车头留出转动时间。以两次固定角之间的弧长 L、当前位置弧长 s、最短角差 Δθ 来看，原生余弦插值的角加速度为 `Δθ/2 × [(πv/L)² cos(πs/L) + (πa/L) sin(πs/L)]`。前一项来自行进速度，后一项来自切向加速度。按平方和给两项各分配 `α/√2`，其中 α 沿用 `ef8baa8` 中 `TrajectoryGenerator.solveSpin` 对角加速度的选择，取底盘物理上限与已有 `HEADING_ACCELERATION`（10 rad/s²）中较小者。由此得到每段的平移速度和加速度上界。角差为零不施加这项限制。它是保守的跟随约束，实际执行仍有离散采样和跟踪误差，不代表最快时间或实测极限。没有另算点间角度、指定圈数或按路线调速度。
- 旧版本 `ef8baa8` 的 `PracticeThreePostOpMode.withTangents` 取最近桩到点的半径，逆时针转 90°，若与前后点连线点积为负则翻向。首尾用单侧连线。逐点结果、真值和失败样本见[整车验收](report.md)。这里只把算出的方向写成编辑数据，运行时无需桩位。
