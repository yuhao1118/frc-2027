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
- 在 `9badf89`，多点曾按固定车头间弧长与角差把角加速度换成平移上限。它能压低跟随误差，却会额外降低过点速度。F9 删除这一层，直接比较原生轨迹、控制请求和车体反馈，见下文。
- 旧版本 `ef8baa8` 的 `PracticeThreePostOpMode.withTangents` 取最近桩到点的半径，逆时针转 90°，若与前后点连线点积为负则翻向。首尾用单侧连线。逐点结果、真值和失败样本见[整车验收](report.md)。这里只把算出的方向写成编辑数据，运行时无需桩位。

## 必经点与实际到达

### 原生实现的边界

以项目锁定的 [2027.0.0-alpha-4.1 源码包](https://3015rangerrobotics.github.io/pathplannerlib/repo/com/pathplanner/lib/PathplannerLib-java/2027.0.0-alpha-4.1/PathplannerLib-java-2027.0.0-alpha-4.1-sources.jar) 为准，路径相对 `com/pathplanner/lib/`。[跟随单条路线](https://pathplanner.dev/pplib-follow-a-single-path.html)和[动态建路](https://pathplanner.dev/pplib-create-a-path-on-the-fly.html)说明了两种入口。

- `commands/FollowPathCommand.java` 第 147–170 行用计时器采样、派发事件和结束。`events/EventScheduler.java` 第 50–56 行按时间戳触发。`commands/PathPlannerAuto.nearFieldPosition` 可以按距离产生触发信号，但不会让轨迹等待车头达标。改用这些入口会丢掉必经点和终点持稳语义。
- 用 `PathPlannerPath.fromPathPoints`、`RotationTarget` 和 `GoalEndState` 表达目标。原生库生成、定时、采样和纠偏。项目只在已有跟随器控制采样进度和放行。保留 WPILib 样条、导航图、底盘约束和原生轮组设定值生成。
- `9badf89` 已检查实测位姿。提前满足条件时，跟随器仍把参考时刻写到该点的标称时刻。样本 c1272c77 中，最大一次比实际周期多走了 77 ms。晚到时则可能卡住参考时间却保留向前的速度。F9 去掉了跳时，晚到时收回继续运动的前馈。

### 直线过点速度由谁决定

[PathPlanner 的底盘配置](https://pathplanner.dev/robot-config.html)给出质量、转动惯量、轮组和抓地等参数。[动态建路](https://pathplanner.dev/pplib-create-a-path-on-the-fly.html)传入路径约束与终点速度。项目版本 `trajectory/PathPlannerTrajectory.java` 第 84–102 行先向前求加速，再设置终点速度，从终点反推制动。第 454–528 行按转速、可用电流及抓地计算轮力，结合质量、转动惯量和加速度约束逐轮反推。中间点可以有非零速度。这套计算给出模型下的可执行参考，不能保证实车闭环到位或时间全局最优。

固定起点 (1.2,4)、A (3,4)、终点 (6,4)，只移动 B，所有车头向东。不指定 A、B 速度，不调用项目的角加速度换算、制动弯速和削峰。原生建轨沿用现有 `goalTrackingLimits()` 的 4.55 m/s、5 m/s² 通用余量。跟随器的平移加速度纠偏留到物理上限，保留显式区间约束。5 m/s² 来自标称跟踪配置，底盘计算的单轴上限是 11.76 m/s²。各点的规划速度直接取自生成轨迹，车速取物理真值最接近 B 的一帧。三组均通过普通直线整车检查。

| B 到终点 | A 规划速度 | B 规划速度 | B 附近实际速度 | 日志 |
| --- | --- | --- | --- | --- |
| 2 m | 4.24 m/s | 4.47 m/s | 4.48 m/s | 6e811eea |
| 1 m | 4.24 m/s | 3.16 m/s | 3.36 m/s | eba7c039 |
| 0.25 m | 4.24 m/s | 1.58 m/s | 1.64 m/s | 01602adf |

B 在 X=5 m 时，比较同一入口的四种约束。所有实验保留过点方向、误差、终点持稳和故障停车。

- 仅去掉统一过点限速，保留通用制动、弯速与削峰，耗时从 3.429 s（7b385cbf）降到 2.514 s（3f17f858），复测 2.630 s（a9f97e40）。B 的规划速度为 2.70 m/s，仍受项目的终点制动余量影响。
- 原生定时加通用余量，若跟随纠偏也限制到 5 m/s²，车身最大越过终点约 23.5 cm，回到终点后才停稳（60ed98a5）。保持同样的规划条件，只给纠偏留出物理加速度余量，越过终点约 2.8 cm、2.7 cm（eba7c039、1442034d）。
- 原生定时只给物理上限 5.21 m/s、11.76 m/s²，规划在 B 为 4.77 m/s、终点为零。车身到 X=6 m 附近仍有约 3 m/s，跟偏超过 25 cm，连续两次报错退出（a0185ab6、b33b3db0）。规划、请求、轮组可执行速度和车速存在差距，不能仅据此归因于某一硬件参数。
- 将上表的原生方案固定，三点改为 90°、0°、90° 时第一点未通过（61f12818），四点拐弯只通过两点（6e0b8f6b）。保持原始 16 点和验收不变，只通过第一点（69255517）。直线结果不能推及连续转头。

### 统一过点限速的对照实验

在 `9badf89` 的隔离副本，走 `./gradlew simAcceptance -Pscenario=pathfind-three-post -Pworld=practice`。起点 (1.2, 4, 0°)。普通路线只替换临时编辑点，验收按相应点数和下一段方向核对，保留原有误差、前进、停车和净空要求。先固定通用候选，再用原始 16 点和原验收检验。下表耗时从 RUNNING 到退出，峰速来自物理真值。编号为源日志目录前八位。

| 标注与试验 | 整车结果 | 结论 |
| --- | --- | --- |
| (3,4)、(5,4)、(6,4)，车头均 0° | PR b046e3ee 用 2.501 s，峰速 4.48 m/s。统一限速实验 8dea96af 用 3.427 s，峰速 3.16 m/s | 直线也付出了 0.926 s 代价 |
| 同一组 XY，车头改为 90°、0°、90° | PR 的区间加速度复核报 `segment acceleration`。删角度换算、跳时和到点后的前馈后，b57eb34c 在第一点跟偏超过 25 cm，零放行。预留制动距离后 cb152a0d、db6ea314 分别用 3.796、3.771 s 通过旧验收 | 等冲到点上才刹车会太晚。cb152a0d 仍有下述提前放行 |
| 三点转头 30°、−45°、0° 和四点拐弯 | e5850655、868df895 分别用 3.450、4.527 s，全部通过 | 点数和方向不同，使用相同建轨和跟随逻辑 |
| 原始 16 点 | PR c1272c77 用 17.266 s。统一限速实验 85ee511b、56f07e91 均用 16.909 s，峰速 2.24、2.23 m/s，最近桩 8.79、8.52 cm。4b1928ea 重启后用 16.845 s，最近桩 9.19 cm | 两次运行和重启符合旧验收。三次都未观察到跳时。仅能说明这些样本的表现 |

**为什么排除统一限速。** 试验把 10 cm 的到位容差当成剩余停车距离，把终点 0.10 s 持稳时间当成制动反应时间。代入 `stoppingSpeed` 和 5 m/s² 得到 0.618 m/s，施加在每个中间锚点上。两个假设都没有物理标定依据。7b385cbf 里 B 点的规划速度为 0.618 m/s，实际最靠近 B 时仍为 1.21 m/s。按理想刹停距离取消时间余量也不能保证成功，84d0cc0e 的第 11 点真值比放行晚约 130 ms，2d331761 重启后第 10 点真值没达标。

**被旧验收漏掉的反例。** cb152a0d 第一点放行时，融合误差为 1.99 cm、1.47°，真值为 3.18 cm、1.73°。真值再过 39.73 ms 才首次同时满足 10 cm、1.5°。旧验收给真值留出事件后 0.30 s，掩盖了这次提前放行。4b1928ea 重启后第 3 点真值在放行前约 30 ms 已达标，到事件当拍角差为 1.65°。控制只能读车上定位，不能用仿真真值纠偏。现分别核对放行前真值是否到位和放行当拍的误差。机构取物反馈仍是独立条件。

**其余取舍。** 强制到标称时刻才放行，导致下一区间限速测试中已经到位的车仍无法放行。单独删削峰会破坏普通双弯速度测试。同时去掉制动弯速与削峰后，四点拐弯 72a7067d 只过两点。不能把单点和多点的这些处理一起删除。另有物理丢时及定位不可用的试次，不计通过。

统一限速实验在隔离副本通过 49 项寻路测试，包含人为晚到 130 ms 和一直角度不对直至超时的输入。六份源日志按 2025 场地重算，过点、阶段、相位、参考位姿、误差和终态逐项一致。每份自动比较 121 项中 119 项相同，调度事件按时间、顺序和 JSON 内容复核相同，控制台有差异，另有 219 项未比较。以上是设计探查，不能替代变更后的正式验收。

### 从普通路线测量跟随误差

**弯道限速从哪里来。** 本版 `path/PathPlannerPath.java` 第 191–197、917–941 行从点列和约束计算曲率上限 `PathPoint.maxV`。但 `trajectory/PathPlannerTrajectory.java` 正向第 438–451 行、反向第 570–587 行从 `state.constraints` 取速度上限。多点只把库已算好且更低的上限交给 `constraints`，终点交给 `GoalEndState`。不再另算转头所需的平移限制、倒推制动或削峰。单点仍保留现有绕障制动和削峰，去掉它们会破坏双弯回归。两种任务都保留明确写入的限制。

**哪一步没跟上。** `controllers/PPHolonomicDriveController.java` 第 103–135 行将目标速度与位置、角度反馈相加。原生轨迹能生成，执行时的转速仍会滞后。保持输入对时和原生定时，暂时不补转速延迟，三点转头 `d96a1931` 和四点弯道 `b81b4e13` 均在首点失败。三点转头在首点 10 cm 内的最小真值角差为 1.51°。没有扩大 1.5° 容差。

在六条普通路线的原生状态上，取车头角在每个内部样本前后 6 ms 的差分。将原生角速度与差分按 1 ms 平移，按均方误差最小估计两者时差。对请求角速度和车身真值角速度做同样的比较，排除起步前 0.1 s 参考和最后 0.2 s 停稳。测量使用统一的 30 ms 探查配置，表中是两次测量各自的时差。两者相减估计实际需要的补偿，各次结果有差异。

| 普通路线 | 日志 | 原生角速度领先角度差分 | 车身落后控制请求 | 还差 |
| --- | --- | ---: | ---: | ---: |
| 三点转头 | e8961af1 | 11 ms | 39 ms | 28 ms |
| 弧线连续转头 | 275507cb | 13 ms | 40 ms | 27 ms |
| 四点拐弯 | 6bf8105b | 14 ms | 39 ms | 25 ms |
| 直线连续转头 | 3ea19ced | 15 ms | 34 ms | 19 ms |
| 反向转头 | c045dcbb | 14 ms | 36 ms | 22 ms |
| 小角度换向 | 9ae1ee5f | 10 ms | 41 ms | 31 ms |

平均 25.3 ms，[在线调参](../../docs/guidance/tuning.md#三桩在线调参)默认取 **25 ms**。只用这个偏移取原生角速度，不超过当前未通过的点。参考位姿、平移速度和过点判定均不前移。此值只反映这台桌面模型上的估计，采样、载荷与电源条件变化后要复核。没有将 16 点用于计算该数值。

**反馈样本也有时间差。** 未对齐时，重启样本 `5a1629ba` 在第二次起步约 7.68 s 后触发低压保护，随后第 15 点车头未到，跟偏超过 25 cm 退出。输入中有相邻周期重复使用一份定位的现象。用同一输入回放，仅将控制反馈换为 `PoseState.predict(0)`。它按采样年龄补到当前，不写回定位。原始融合位姿继续决定进度、过点、停车和安全检查。不可预测时仍使用融合位姿。

在第二次起步后 0.40–7.67 s 的 727 个请求样本内，转回场地坐标，按相邻请求差除以时间差计算平移加速度，跳过超过 14 ms 的间隔。第 90 百分位从 11.76 降到 6.97 m/s²，超过 11.7 m/s² 的占比从 15.17% 降至 0%。普通弧线 `f807c7d4` 同一指标从 3.29% 降至 0%。六组输入重算的融合位姿、相位和已过点数在取样区间内均相同。回放只能说明指令变化，不能证明低压触发原因或车身已经跟上。未改电源保护。最终结果看[独立整车验收](report.md)。
