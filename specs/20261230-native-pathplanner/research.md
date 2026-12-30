# 合并升级的调研与实验依据

2026-12-30。工程基线 `8fa309ab573b0ccc8f245ded53b1da9487613f42`。这里记录迁移前的旧版整车与独立 Beta 工程探查。实施取舍见[计划](plan.md)，合并后的整车数据见[验收报告](report.md)。

## 官方来源

[PR 1193](https://github.com/mjansen4857/pathplanner/pull/1193) 的 `new-path` 草案固定在 [404adf9b00f75e2d989228d23501eb82675a832a](https://github.com/mjansen4857/pathplanner/tree/404adf9b00f75e2d989228d23501eb82675a832a)。从 [Actions run 52413945425](https://github.com/mjansen4857/pathplanner/actions/runs/52413945425#artifacts) 的 GitHub 工件接口核对 head、下载 [PathPlannerLib-0.0.0-dev-1437](https://github.com/mjansen4857/pathplanner/actions/runs/52413945425/artifacts/18099882768)。大小 150,716,806 B，约 143.7 MiB，标注到期时间 2027-03-29 00:06:03 UTC。ZIP 的 `shasum -a 256` 与官方摘要相同。本次在原工作区外重新核对上游检出提交、ZIP 与两份 JAR，结果如下。

| 文件 | SHA-256 |
| --- | --- |
| 官方 ZIP | `f0fe73e003cf80bc60a7fc900628245348ecc9308b30c7a488c8a8c491a52d5f` |
| `PathPlannerLibCore-java-0.0.0-dev-1437.jar` | `4ebdfdd55199aa5cbe29bf5c7c9c6e97880f9881bcedcd46ecf6c6fb38752941` |
| `PathPlannerLibCommandsV3-java-0.0.0-dev-1437.jar` | `a2bf723991a7567878d68e2cb34927f5ebc23f0311711b88420051357b109af6` |

官方 sources JAR 的 29 份 Java 文件与上述提交 `pathplannerlib/{core,commandsV3}/src/main/java` 一致。采用两份发行 JAR、对应 POM、Gradle module 元数据、vendor 清单与[上游许可](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/LICENSE)。两份 JAR 共 128,945 B，无需长期跟踪 5,219 行上游源码。工件会过期，保留最小的本地 Maven 目录，避免每次构建下载整个工件。

## 依赖能走到哪一步

Apple Silicon macOS，JDK 25.0.4.1，Gradle 9.4.1。先前实验用工程外 Java 项目、GradleRIO、桌面 nativeRelease 与 JUnit，本次核对 XML 和原始日志，另用空白输出目录补测地图、相机和占用变化。这批探查使用独立类路径。当时仍保留旧版项目作为对照。

| 一手依据和实验 | 结论与取舍 |
| --- | --- |
| [WPILib 发布说明](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.1-1.0-beta)、[Phoenix 示例](https://github.com/CrossTheRoadElec/Phoenix6-Examples/blob/2027_beta1/java/SwerveWithPathPlanner/.wpilib/wpilib_preferences.json)、[PP 构建](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/build.gradle) | GradleRIO/WPILib `2027.1-1.0-beta`，工程 `projectVersion` 和 vendor `wpilibVersion` 为 `2027.1-1`。Alpha 8 的 GradleRIO 拒绝两份新清单。采用同代二进制，不更改清单年份、不维护 Alpha 源码移植 |
| 官方 PP 二进制加 Beta 栈 | 原实验上游 Java 测试 81/81，隔离探查 7/7。补测只放两组 JAR/POM/module，以 `exclusiveContent` 限定模块组，其他依赖用本机缓存，`--offline clean test` 通过 3/3（格图加载、占用与恢复、Limelight 双标签帧）。尚需项目干净依赖解析和整车测试 |
| [Phoenix 6](https://api.ctr-electronics.com/changelog) `27.0.0-beta-1`、[AdvantageKit](https://github.com/Mechanical-Advantage/AdvantageKit/releases/tag/v27.0.0-beta-1) `27.0.0-beta-1`、[PhotonVision](https://maven.photonvision.org/repository/internal/org/photonvision/photonlib-json/1.0/photonlib-json-1.0.json) `dev-v2027.0.0-alpha-2-113-g6b9a99a9` | 已跑组合用官方 CommandsV3、AprilTag、CameraServer 和 `akit-processor`。PhotonVision 版本名含 alpha，清单实际声明 `2027.1-1`，按固定版本解析。AKit 原 `akit-autolog` 坐标不存在。版本跟随工程锁定，不能取滚动地址替换 |
| 同一基线的未改 `src/main/java` 副本，用 Beta 栈、移除旧 PP 和 Choreo 试编译 | 失败涉及旧轨迹类、Choreo、Phoenix 泛型、Limelight、AKit 等。官方 corvus 27.0.0 用 A/B 输入在外部生成了样本，出现第四个 Pigeon 类型参数和新传感器接口。核对 `generation/ctre` 与 `DriveIOPhoenix` 后按标准方式生成，不能从错误条数推算整车完成度 |

官方 JAR 测试先遇到上游同包测试与模块路径冲突，改为独立测试类路径。首次遗漏 JVM 开放项，Commands v3 的 6 项失败。对照[原测试配置](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/commandsV3/build.gradle)，使用 `--enable-native-access=ALL-UNNAMED` 和 `--add-opens=java.base/jdk.internal.vm=ALL-UNNAMED`、`--add-opens=java.base/java.lang=ALL-UNNAMED` 后通过。无更改官方二进制或跳过用例。

7 项探查覆盖四图路线、固定输入耗时、距离交接、条件交接、真实 Commands v3 Scheduler 调度、场地坐标和设备加载。设备项运行 HAL、TalonFX SimState、PhotonCamera 空队列、Limelight 构造、Conduit 采样（12 V）及 AutoLog 生成，调度项核对四轮输出。未连接视觉协处理器，未测试实际帧或运行整车闭环。

### Limelight 的真实读取端和桌面发送端

[WPILib Beta 驱动](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/drivers/src/main/java/org/wpilib/drivers/vision/limelight/LimelightResults.java) 的 `drivers-java` 提供读端，检查已解析的 Beta JAR 没找到 `LimelightSim`。[厂商 beta1 清单](https://github.com/LimelightVision/limelightlib-public/blob/main/LimelightLib-beta1.json) 指向 `com.limelightvision:limelightlib-java:2027.1.9-alpha7`，清单仍使用 `wpilibYear`。仅在桌面模拟源集直接引用它列出的原版 Maven 包。按设备名连接，不把旧读端带进主程序。

工程外实际运行 `LimelightSim(String, LIMELIGHT_4)`，用 `Origin.CENTERED`、种子 6766、角点管线、安装位姿 (0.25,0,0.5) m，场地 12 × 8 m，两张标签 (0,−1.5,0.5) 与 (0,−0.5,0.5)。真值 (2,−1,0,180°)。WPILib Beta 的 `readResultsQueue` 读到 20 个有效双标签帧。首帧 `robotPoseMT1` 约 (2,−1)，`robotPoseMT1WpiBlue` 约 (8,3)。最终 20 帧最大三维位置误差 1.04 cm，最大旋转误差 0.568°。

首次探查用了已变更的 `Rotation3d.minus`，改为相对位姿后又将等价的反号四元数错算为大旋转。改用单位四元数点积绝对值计算最短转角后重跑。这个结果证明中心输入的模拟器到 Beta 读端可以收发，未覆盖不同固件对中心轴的定义、真实地图上传、单标签、抖动和整车融合。实车必须用已知非对称摆位核对轴向。

## 坐标与地图需要分别验证

[WPILib Field](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/fields/src/main/java/org/wpilib/fields/Field.java) 默认中心、+X 朝蓝方。设 origin 影响 `getTagPose` 的相对结果，不会改写 `getTags` 和 `getJson`。项目在 `FieldAssembly` 记录原始定义，必须换资源并统一所有读取方。

直接按 ID 比较 Alpha 8 与 Beta 的 `fields-java` 中 `org/wpilib/fields/frc/{2024-crescendo,2025-reefscape-welded,2026-rebuilt-welded}.json`。用 `(L/2−x,W/2−y,z)` 和场地 Z 轴左乘 π，16、22、32 张标签全部对应。平移最大差 1.66×10⁻¹⁴ m，四元数取两种符号中较小的欧氏差，最大 2.01×10⁻¹⁶。年度直接用 Beta 资源。训练场另按同一式迁移 `practice-v3.json` 的 14 张。

[NavGrid](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/NavGrid.java#L96-L128) 的格心由格数与格距决定。旧图按蓝方角点起算。只将旧原点设为 `(−L/2,−W/2)` 后，把练习场 3,320 个场内旧格心按 Beta 换算回查，1,012 个通行结果相反，含 506 个漏禁点。物理半长宽 (8.259,4.0215) m 与格图半跨度 (8.30,4.10) m 不同，直接倒序也会产生偏移。

按 [FieldMapTest](../../src/test/java/frc/robot/field/FieldMapTest.java) 的现有几何规则在中心对齐的 0.20 m 网格试算。围栏、岛、柱外接框和坡投影仍留 0.90 m。禁行格预计从 1,979 变为 1,913，原 16 个位姿和 Goal 均可通行。逐点对照原 Choreo 的 `params.waypoints` 与 [T6](test-plan.md) 的中心坐标，16/16 的位置和朝向符合换算。禁行起点仍被挡。此为几何预估，实际叠图和路径净空待 T2、T4、T6。

### 未改库读图与搜索的隔离结果

`GridPathfinder(File)` 完成构造后无需持有文件。把当前四张图各自写入一次性文件，构造后删除，逐个格心调用 `canAdvance(p,p,p)` 与输入矩阵比较，8,076 格无差异。用已删除路径重新构造，库回退为空场，分别发现下表的差异数。可用这个公开接口检测回退，不改上游，也不依赖回放机上的部署文件。

| 场地 | 列×行，格距 m | 格图半跨度 m | 缺图差异格 | 原探查节点数 | 原探查替代距离 m | 原探查 p99 / 最大 ms |
| --- | --- | --- | --- | --- | --- | --- |
| practice | 83×41，0.20 | 8.30，4.10 | 1,979 | 5 | 0 | 0.1701 / 0.2841 |
| 2024 | 56×28，0.30 | 8.40，4.20 | 568 | 8 | 0 | 0.0453 / 2.5519 |
| 2025 | 59×27，0.30 | 8.85，4.05 | 422 | 5 | 0 | 0.0271 / 0.0441 |
| 2026 | 56×27，0.30 | 8.40，4.05 | 605 | 4 | 0.3536 | 0.0183 / 0.0622 |

原探查用旧矩阵，起点为旧 (5,4) 或年度 (2.25,4.05)，目标旧 (15.2,4,0°)，都仅减格图半跨度以测库本身。约束 (3 m/s,3 rad/s,5 rad/s²)，每场预热 100 次、测 1,000 次 `setStartPosition + getCurrentPath`。另有同图偏移后保留路径、阻断后换路、整墙无路的样本。上述耗时和 35.36 cm 是旧矩阵上的桌面探查，不能当作中心地图验收、整车周期或实机结果。

[ModuleConfig](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/config/ModuleConfig.java) 需要已减速电机、限流和摩擦电流。用工程当前 Kraken X60 FOC、6.12244898、半径 0.0508 m、60 A、摩擦系数 1.2。在 12 V、5.21 m/s 处反算 −15.3023 A，限制为 0 A 后模型上限 5.04776 m/s。这是输入模型不一致带来的上限差，尚无新旧实车速度对照。

## 占用后靠近与恢复

[MotionResult](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/MotionResult.java) 已经把请求点和最后规划出的落点分开。`REACHED` 对应落点，`NO_ROUTE` 或 `INTERRUPTED` 也可能保留上次落点。[NavGrid.nearest](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/NavGrid.java#L161-L193) 对空闲目标保留精确位置，对占用目标选欧氏距离最近的空格中心，同距按行序。选点后才检验有无路径，隔墙的最近格不保证可达。不能从“有落点”推出“能到达”。

补测使用未改官方 JAR、练习矩阵中一片空区。起点 (−5,−2)，请求 (−4,−2,37°)，先可达。用 `setDynamicObstacles` 覆盖目标周围 ±0.05 m，调用 `getPathUpdate`，末点变成 (−4,−2.2,37°)，偏移 0.20 m。撤掉占用再更新，同一请求重新回到 (−4,−2,37°)。测试通过。此实验只证明原生规划器换点和恢复的行为，未模拟车的运动，也未接入真实障碍感知。

采纳原生修正。导航按所选落点停车。任务根据最新实测状态判定可否操作，数值示例见[需求](spec.md)。保留原请求是为了重算、解释偏移和做任务判断，不把它变成所有路线的放行条件。

## 哪些库信号能用来放行

| 一手依据与复现实验 | 设计判断 |
| --- | --- |
| [GridPathfinder.getPathUpdate / keepRoute](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/GridPathfinder.java#L45-L148) 由 setter 标脏，消费时同步 A*，同一路径可复用。`NavGrid.load` 可回退空图，`nearest` 能替换被占端点 | 明确提交重算，启动按文件验证，主线程检查原始目标。不能把官方自动纠偏理解成自动发现障碍 |
| [PathPlannerPath.fromWaypoints](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java#L250-L283) 默认 0.25 m，[PathFollower](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L401-L432) 还可按投影或视线交接。原点至 A(1,0) 再到 B(2,0)，设 0.10 m，在 (0.96,0.50) 已转向 B | 几何拐点可用。必经任务要真实反馈 |
| 同图把 A→B 改 `withCondition("ready")`，在原点就给真，第一拍已转 B。`enterNode` 在选中目标时发起事件。`cornerLimit` 只看距离出边 | 显式组合位置、车头、方向或道具条件。不能假定条件会等距离满足或自动为条件分支降速 |
| [PathFollower.calculate](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L478-L578) 进入末点容差便结束。默认 0.10 m、2°。实调 [PathPlannerCommands](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/commandsV3/src/main/java/com/pathplanner/lib/commandsv3/PathPlannerCommands.java) 的 `pathfindToPose`，距目标 0.01 m、实测速度 1 m/s，实际回传 `REACHED` | 在规划落点另验低速、外推角、连续静止及交接后漂移。任务另看实测位姿 |
| [AutoRunner](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/graph/AutoRunner.java) 的条件可中断当前子项，完成边只知道子项结束。[GraphBindings](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/graph/GraphBindings.java) 支持条件、事件和预检查 | 使用 Commands v3 的 AutoBindings。多步任务由现有 OpMode 与根图处理，不能从子项结束推断拿到道具 |
| [SwerveDriveConfig.Motion.tick](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/config/SwerveDriveConfig.java#L492-L536) 输出已生成的 setpoint，[generator](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/util/swerve/SwerveSetpointGenerator.java) 的无电压重载取当前 HAL 电压 | 直接用原生跟随器的车体系速度，让 Drive 传本拍已记录电压，避免重复离散化、重复前馈或第二个设备写口 |

## 四个入口和真实 API

以本仓库 `8fa309a` 的 [ControlBindings](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/controls/ControlBindings.java)、[单点练习](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java)、[三桩练习](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 和 [ResponseOpModes](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/opmode/utility/ResponseOpModes.java) 为入口。当前的 [Navigator](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/Navigator.java) 持有设备引用、配置、规划器和 `BasePathfinding`，四个创建方法返回四种具体命令。`ResponseOpModes` 已示范从容器取依赖直接构造和调度命令。保留后一种接线习惯，去掉工厂转交。

| 迁移前的实现与实际使用者 | 核对后的取舍 |
| --- | --- |
| [DirectDriveToPose](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/commands/DirectDriveToPose.java) 切换接近点和终点，`atGoal()` 供灯效读取。到位后按住仍需保持 | [PathPlannerPath.fromWaypoints](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java#L249-L280) 可只给一个 `Waypoint.pose`。按阶段跟单点，完成后受扰重建。保留接近逻辑、手动接管、连续持稳和本命令的 `Assist` 日志 |
| [DirectDriveAlongLine](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/commands/DirectDriveAlongLine.java) 通过 [DriveRequest.velocityIn](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/controls/DriverControls.java) 把驾驶员速度投影到目标轴。[原 alongLine](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/follower/PoseController.java#L117-L135) 优先保证前进分量 | [PathFollower.calculate](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L524-L574) 会根据目标距离主动给平移速度。沿线不应追点。保留 `Pose2d.relativeTo`、`MathUtil.slewRateLimit`、`ChassisVelocities.toRobotRelative` 和实际轴向输入。两种辅助没有相同的失位处理 |
| [PathfindToPose](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/commands/PathfindToPose.java) 委托 `BasePathfinding.runTo`，Back 另有接管 | 用 [GridPathfinder.getPathUpdate](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/GridPathfinder.java#L45-L98) 和 `targetForReplan` 续接。`PathFollower.calculate(pose, speeds, finder, limits)` 跟线性搜索结果。保留许可、重调度、邻近落点、`succeeded()` 和退出停车 |
| [PathfindThroughPoses](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/commands/PathfindThroughPoses.java) 委托 `runThrough`，当前 OpMode 输入来自 Choreo。`onGatePassed` 只有旧测试使用 | 由任务直接定义原生图和 [AutoBindings](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/commandsV3/src/main/java/com/pathplanner/lib/commandsv3/AutoBindings.java)，`calculate(pose, speeds)` 跟随。仅需重接当前节点时才调用搜索器。保留真实经过的证据和有序动作，去掉门号回调，不用单点命令串联 |

[PathBuilder.withCondition](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathBuilder.java#L66-L91) 修改最近追加的边，`withWaypoint(B).withCondition("atA")` 的条件决定 A 到 B 的交接。[PathFollower.enterNode](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L350-L365) 在开始追目标时派发事件。事件可以提前准备，不能代替已到位。普通节点的 [DistanceTransition](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java#L171-L181) 有 0.10 m 下限，距离交接还可能按投影放行。业务节点要用实测条件。图上用明确的 ID 标识每次访问，避免 `PathNode.pose` 自动产生的随机 UUID 干扰同版回放比对。

[PathConstraints](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathConstraints.java) 三个数依次是线速度、角速度和角加速度。原手动辅助的 3 m/s² 平移限幅仍用 WPILib 矢量变化率限制。`PathFollower` 默认短构造器取 20 ms，本车要传 10 ms。[长构造器](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L281-L324) 接收条件、`PathEvents`、增益、周期、制动加速度、模块和最大转舵速度。`calculate` 已返回车体系速度。沿线只在本地轴转换一次，直接对位在场地系做矢量限幅后转回，寻路直接交给 Drive。

静态复核同时使用指定开发包的 sources JAR 和 `javap` 检查 Core、Commands v3 及 Beta WPIMath 的重载。构造器和方法示意见[实施计划](plan.md#四条命令怎样执行)。实际接入和整车结果见[验收报告](report.md)。

## 为什么路线会出现折角

这里固定到 dev-1437。三桩由 [OpMode](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 指定 16 个必经位姿和 15 个普通引导点。[多点命令](../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java) 按 `path.nodes()` 的顺序记录 `Pathfinding/Route`，这张线性图在看板上有 31 个点。单点则由 [NavGrid.findPath](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/NavGrid.java#L269-L300) 搜索后按视线删去多余拐点，[GridPathfinder](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/GridPathfinder.java#L95-L105) 把结果变成节点。两种来源都没有插值成时间轨迹。上游编辑器也用[端点连线](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/lib/widgets/editor/path_painter.dart#L245-L276)绘制图的边。

- [PathFollower.calculate](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L479-L580) 每拍朝当前目标给出平移速度，按该段直线的有符号横向偏差纠偏，按剩余路径长度与约束制动，另算车头角速度。换目标后速度请求可以改变方向。轮组约束和车身惯性影响实际走线。测量平滑程度时用车心真值的位移方向，不用陀螺角度代替。
- [交接与制动](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L400-L469) 只在当前节点的距离出边上按转角、抓地、制动和转舵能力限速。距离交接可按半径或投影触发。条件交接只查已注册的谓词。[上游说明](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/Writerside/topics/pplib-Follow-a-Single-Path.md#automatic-corner-braking)也指出，条件的预览距离只影响预览。第一个条件尚未通过时，调大后面引导点的交接距离帮不上忙。
- [Waypoint](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/Waypoint.java#L20-L54) 的固定朝向、保持朝向和指向场地目标语义不同。仅指向目标可选择无角度剖面。[PathNode.withMaxVelocity](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/path/PathPlannerPath.java#L105-L122) 能直接改该目标的线速度上限。它限制追向该点时的请求，交接后使用下一节点的约束，不能据此推断经过点心瞬间的车速。

对应的同输入对比见[三桩速度](report.md#三桩速度)。

## 栅格与坐标的职责

现有 [NavigationGrid](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/pathplanning/input/NavigationGrid.java) 还被 `ResponseOpModes` 用来检查试车线段，库的 `NavGrid` 则为包内实现，并可能回退为空图。保留本队现有严格校验和线段查询，迁为 `field/FieldNavigationGrid.java`。`FieldAssembly` 保留选图、日志输入和初始化。使用原生 `GridPathfinder` 搜索，不能在栅格里再包一套寻路命令。

坐标数值在现有地图、场地定义、目标、视觉读端、仿真和显示中直接替换。[FieldTransforms](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/field/FieldTransforms.java) 只处理现有的联盟换边和目标局部接近。[FieldAssembly](https://github.com/yuhao1118/frc-2027/blob/8fa309ab573b0ccc8f245ded53b1da9487613f42/src/main/java/frc/robot/field/FieldAssembly.java) 沿用本版布局与日志输入，不支持旧格式识别、自动转换或双字段。

## 三队与本队的差别

- Team 254，2025，`ae1aa582b1cadb8462e6cb90718880d11a8f42b1`。[PathfindingAutoAlignCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/commands/PathfindingAutoAlignCommand.java#L600-L634) 从当前姿态判断如何接入，能选 `pathfindThenFollowPath` 或 `pathfindToPose`。采纳按现场状态接入，舍弃其特定场区选择和旧版 API。
- Team 1678，2025，`413a90e6e4c61083dc9497a07ede19749744192e`。[AutoHelpers.getAutoScoreTrajectoryFromDrivePose](https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/robot/autos/AutoHelpers.java#L46-L59) 延迟构造，[AutoModeBase.cmdWithAccuracy](https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/robot/autos/AutoModeBase.java#L95-L117) 对精度等待加时限。采纳启动时读取、限制纠偏时间。这里还需区分超时和成功，不沿用 Choreo 路线层。
- Team 2910，2025，`1b9e161c7719da0522ec826e2a48d2afb63232a5`。[AutoFactory.followThenScore](https://github.com/FRCTeam2910/2025CompetitionRobot-Public/blob/1b9e161c7719da0522ec826e2a48d2afb63232a5/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L464-L491) 按离终点距离提前准备，按 `hasCoral` 选择后续。采纳分离预备和持有证据，不复制当季机构、距离或重定位动作。

## 旧版整车对照

实际入口从 [RobotContainer](../../src/main/java/frc/robot/RobotContainer.java)、[自动模式](../../src/main/java/frc/robot/opmode/auto)、[手柄绑定](../../src/main/java/frc/robot/controls/ControlBindings.java) 到 [Drive](../../src/main/java/frc/robot/subsystems/drive/Drive.java)。原任务在同一基线运行 `simAcceptance`，训练场、seed 6766、关闭视频流，保留图像投影。以 [PathfindChecks](../../src/simtest/java/frc/robot/course/PathfindChecks.java) 和 [PathClearance](../../src/simtest/java/frc/robot/course/PathClearance.java) 判读，四次均由 JUnit 通过并正常退出。下表记录原样本编号和测量值。原日志按仓库约定留在本机。

| 场景、起点 (m,m,°) | 编号 | 首次发速 ms | 到停稳 s | 停后最大真值误差 cm | 超 10 ms / 总拍，最长 ms |
| --- | --- | --- | --- | --- | --- |
| pathfind-auto (5,4,0) | `24c49059-2016-40c6-8c9d-30fc8a93f685` | 37.969 | 4.494 | 0.74 | 2/448，26.932 |
| pathfind-auto (5.35,4.35,10) | `05864cd3-15b0-40a1-a4f1-6abd13506583` | 28.877 | 4.579 | 1.42 | 1/458，18.165 |
| pathfind-auto (4.65,3.65,−10) | `0b79e84c-1e58-432a-9083-2b9f97d1e7e2` | 28.788 | 4.314 | 1.43 | 2/431，17.752 |
| pathfind-three-post (1.20,4,0) | `580dd810-cee1-4d65-86b4-11254b771f63` | 274.327 | 12.835 | 0.83 | 2/1282，29.241 |

三桩真值最小净距 8.36 cm。软桩半径 12 cm，方车外接半径约 63.64 cm，净距至少 5 cm，车心需距桩心至少 80.64 cm。相邻两个正交方向标记直接连线距桩心仅约 70.71 cm。原生图的中间几何必须单独顾及净空。

对第二行源日志做旧版同版 REPLAY。`replay-compare` 比较 122 对，120 对一致。`Console` 包含运行模式、路径和场景差异。`Scheduler/Events` 的 4 组差异为 JSON 键顺序，按同一时刻解析各项后命令、事件、资源、中断者和顺序相同。另有 219 个单侧字段未比较，含仿真真值和运行环境。没有据此判定所有字段或新版回放通过。新版工程和碰撞恢复另见[整车与同版回放](report.md)。
