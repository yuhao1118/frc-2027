# 实施计划

[需求](spec.md) · [完整目录](#完整目标目录) · [五条调用链](#五条命令怎样执行) · [实验](research.md) · [任务](tasks.md) · [验收](test-plan.md)

去一个工位用 `PathfindToPose`。多个工位逐站停靠，在 OpMode 里多次等待这个命令。连续通过点列用 `FollowPath`。从不固定的起点直接接入点列用 `PathfindThenFollowPath`。三种选择直接对应官方 Commands v3 的同名方法。

## 完整目标目录

以下是本次涉及的目标结构。`→` 保留职责迁移或改名，`~` 修改，`+` 新增，`=` 沿用或复核，`−` 删除。目录按仓库根展开，花括号列出同一目录的并列文件。第一棵树完整列出 `commands/drive`、`field`、`opmode/auto`，其余目录列受影响的文件与必要的读取入口。实际编译发现的其他 Beta 调用点在所属文件就地替换，交付再逐文件核对。

```text
src/main/java/frc/robot/
  ~ Robot.java、Constants.java             Beta 生命周期、日志与模式
  ~ RobotContainer.java                   装配 Field、栅格、Drive、PoseState 和一份 PathPlannerBridge
  controls/
    ~ ControlBindings.java                面键和 Back 直接创建对应命令，保留松开、接管、灯效
    ~ DriverControls.java                 联盟前方与轴向输入
    = DriverIOGamepad.java                保留按键语义
  opmode/
    = RobotOpMode.java                    原有根图和取消边界
    auto/
      ~ PracticeNavigateToGoalOpMode.java  单点预览、许可、启动
      ~ PracticeThreePostOpMode.java       只选放线点顺序、速度与交接距离
      + PracticeCycleOpMode.java           停车后按本次机构反馈发起下一步
    = utility/ResponseOpModes.java         直接传 navigationGrid()::isSegmentFree
  commands/drive/
    → DirectDriveToPose.java              直接追点、保持和 atGoal
    → DirectDriveAlongLine.java           驾驶员进退、横向纠偏和 OnLine
    → PathfindToPose.java                 等待单点原生命令，检查结果和实测停稳
    → FollowPath.java                     原生 waypoint 列表，一次连续跟随
    + PathfindThenFollowPath.java         原生寻路到首点后连续跟随
    ~ DriveWithHeading.java               保向及现有角速度限幅
    ~ DriveResponse.java                  响应试验自己的持续计时
    ~ TeleopDrive.java                    默认驾驶交给 Phoenix
    = CharacterizeDrive.java              底盘辨识
    = WheelRadiusCalibration.java          轮径标定
    → AGENTS.md                           从旧寻路规则迁入仍有效的约定
  field/
    → FieldNavigationGrid.java             原 input/NavigationGrid.java，校验与格、线段查询
    ~ FieldAssembly.java                   选图、记录和恢复、装配原生寻路器
    ~ FieldConstants.java                  各场 Goal、对位点和三桩固定标记
    ~ FieldGeometry.java                   中心边界与原有标签查询
    ~ FieldTransforms.java                 一次换边、目标局部接近点
    = FieldDefinition.java                 继续加载训练及年度原生 Field
  pathplanning/
    + PathPlannerBridge.java               装配 SwerveDriveConfig、PathPlannerCommands 和车模约束
  subsystems/
    ~ drive/{Drive,DriveIO,DriveConfig,DriveIOPhoenix,DriveIOSim}.java   速度请求和已生成轮组请求分开下发
    = drive/{DriveAssembly,DrivePoseEstimator,FieldPoseConfirmation}.java  复核传感器零位和确认
    ~ vision/{VisionAssembly,photon/PhotonFrameAdapter,photon/VisionIOPhotonVision}.java
    ~ vision/limelight/{VisionIOLimelight,LimelightFrameAdapter}.java
    = vision/{Vision,VisionIO,VisionConfig}.java                   保持相机和观测分工
    = elevator/{ElevatorIOPhoenix,ElevatorIOSim}.java、lights/LightsIOCANdle.java  核对厂商 API
  = robotstate/{PoseState,GamePieceState,RobotComponentState}.java   位姿和局部坐标归属不变
  = superstructure/{Superstructure,ElevatorGraph}.java              沿用 Action 与一张根图
  ~ generated/TunerConstants{6766,12429}.java                       按官方原始输出生成
```

```text
~ build.gradle、settings.gradle、.wpilib/wpilib_preferences.json     Beta、设备包与源码备份
~ gradle/simtest.gradle、.gitignore                             桌面依赖、场景和指定 JAR
vendordeps/
  − ChoreoLib.json、PathplannerLib.json、VisionRuntime.json、LimelightLib-alpha7.json
  ~ CommandsV3.json、AdvantageKit.json、photonlib.json
  → Phoenix6.json → Phoenix6-27.0.0-beta-1.json
  + AprilTag.json、CameraServer.json、PathPlannerLib{Core,CommandsV3}.json
third_party/pathplanner/
  + README.md、LICENSE
  + maven/com/pathplanner/lib/PathPlannerLib{Core,CommandsV3}-java/0.0.0-dev-1437/
      对应原版 .jar、.pom、.module
generation/ctre/
  = swerve.json、swerve-b.json                                 标准输入与标定对照
  ~ TunerConstants{6766,12429}.java.raw                         corvus 的 A/B 原始输出
src/main/
  − deploy/choreo/{practice-three-post.traj,practice-v3-6766-a.chor}
  ~ fieldmap/{practice,2024,2025,2026}/navgrid.json、fieldmap/practice/practice-v3.json
  = fieldmap/PathPlanner-License.txt
simulation/
  ~ fields/{layout/ArenaLayout,practice/Practice,practice/Obstacles}.java、fields/practice/field.svg
  ~ fields/{crescendo/Crescendo,reefscape/Reefscape,rebuilt/Rebuilt}.java
  = fields/seasons/SeasonGeometry.java、core/                  核对选场和通道，物理内核不改
  ~ devices/{ctre/PhoenixSwerve,wpilib/PowerPanel,photonvision/PhotonCameraRig,limelight/LimelightCameraRig}.java
  robots/combat-a/java/combata/
    ~ world/{WorldOptions,WorldAssembly,PhysicsLoop}.java、impact/ImpactCar.java
    ~ installation/InstalledCameras.java、logging/{FieldLog,PowerLog}.java
    = CombatASimulation.java、installation/ChassisAssembly.java、logging/{WorldLog,CameraLog}.java
scripts/
  ~ generate_swerve.py、sim/wpilib2027/sim/SimDriver2027.java、sim/tests/sim/SimDriver2027Test.java
  ~ requirements-agent.txt                                    核对同版 RobotPy
  = wpilog_query.py、sim/common/、sim/wpilib2026/               验证读数，跨年独立
launcher/
  ~ query/{LaunchOptions.java,options.gradle}                   选图、负坐标、场景与传参
  = src/main/java/launcher/{Launcher,Screen,Gradle}.java、lib/launcher.jar
  = src/test/java/launcher/GradleTest.java                     需要改工作台源码时才重建随包 JAR
dashboards/advantagescope/
  ~ {auto,drive,vision,training,historical}.json、assets/Field3d_6766TrainingV3/config.json
  = assets/Field3d_6766TrainingV3/*.glb                         实测轴向决定是否需调整
```

```text
src/test/java/frc/robot/
  ~ RobotContainerTest.java、controls/DriverIOGamepadTest.java
  ~ field/{FieldMapTest,FieldStartupTest,FieldTest,NavigationFixture}.java
  ~ commands/drive/{DriveAssistTest,DriveResponseTest,DriveUtilityFixture}.java
  + commands/drive/{PathfindToPoseTest,FollowPathTest}.java
  + pathplanning/PathPlannerBridgeTest.java  车模接入、原生约束与跟随器
  ~ opmode/auto/PracticeThreePostOpModeTest.java
  ~ subsystems/drive/{DriveControlTest,DriveIOSimTest,DrivePoseEstimatorTest,DriveStatePublishTest}.java
  ~ subsystems/vision/{MixedVisionTest,VisionFrameTest,VisionRig,VisionTest}.java
  ~ subsystems/vision/{limelight/LimelightFrameAdapterTest,photon/PhotonFrameAdapterTest,photon/PhotonPhysicsSimTest}.java
  − pathplanning/{NavigatorTest,follower/GatedTrajectoryFollowerTest,input/ChoreoWaypointsTest}.java
  − pathplanning/planner/{PathfindingRig,RoutePlannerTest}.java
~ src/test/java/combata/world/{WorldOptionsTest,ImpactCarTest}.java
src/simtest/java/frc/robot/
  ~ SimMain.java、SimScenario.java、support/{SimLog,SimSession}.java
  ~ course/{PathfindScenarios,PathfindChecks,PathClearance}.java
  ~ drive/{ArenaScenario,ArenaChecks,DriveScenario,DriveChecks,CalibrationChecks,ClearanceChecks}.java
  ~ drive/{ImpactChecks,SideImpactChecks,FlightChecks,RampChecks,RampStep}.java
  ~ vision/{OpticsChecks,VisionChecks}.java
  = RobotBehaviorTest.java、elevator/{ElevatorScenario,ElevatorChecks}.java
~ AGENTS.md、README.md、ARCHITECTURE.md、src/main/deploy/README.md
~ src/main/java/frc/robot/{subsystems/drive,subsystems/vision,robotstate}/AGENTS.md
~ simulation/{README.md,fields/practice/README.md}、dashboards/advantagescope/README.md
~ docs/reference/{coordinates-config,logging,commands-v3-architecture,verification-scenarios}.md
~ docs/guidance/{environment,workspace-setup,tuning,calibration,acceptance,ctre-integration}.md
= .github/workflows/{ci,extended}.yml、.agents/skills/、Launcher.sh   复核调用，按实际失效处改
specs/20261230-native-pathplanner/
  ~ spec.md、plan.md、research.md、tasks.md、test-plan.md       需求、设计、依据、进度和验收方法
  + report.md、assets/                                        两轮代码评审、实测、四场叠图和本次截图
```

## 删掉哪些逻辑

旧 `pathplanning` 有 18 个 Java 文件、2,877 行。三个命令保留原名，连续多点按原生能力命名为 FollowPath，栅格迁入 `field` 并改名。下列 13 个文件删除。原包只保留 `PathPlannerBridge.java`。原文件名仅供核对删除范围。

| 删除文件 | 哪些行为消失，仍需要的行为去哪里 |
| --- | --- |
| `Navigator`、`BasePathfinding` | 去掉工厂、统一执行循环、预热、轮询和转交。调用者按 `DriveWithHeading`、`DriveResponse` 的现有方式直接构造命令。命令自己处理许可、超时、取消、资源和停止 |
| `RoutePlanner`、`GridSearch` | 删除 LocalADStar 线程、候选输入、选择和异步接轨。用每场一个原生 `GridPathfinder` 在主线程同步搜索 |
| `ChoreoWaypoints`、`GatePathBuilder` | 删除编辑器解析、门序建路和专用回调。任务给出原生 waypoint 的位置、角度与约束 |
| `TrajectoryGenerator`、`TrajectorySegment`、`GatedTrajectoryFollower` | 删除时间采样、相位推进、过点门、终点门、弯速修形和转向预取。让 `PathFollower` 跟随实测状态，停稳只在真要停车的命令里确认 |
| `PoseController`、`TrajectoryConfig` | 移除旧控制器与建轨模型。底盘继续提供物理能力，库使用原生约束和增益。驾驶员横向辅助、保向和必要限幅留在对应命令 |
| `MotionChecks`、`ExecutionLog` | 删掉跨四条命令的执行状态、同名转发和旧轨迹日志。每条命令直接写结果。场地图校验仍在 `FieldNavigationGrid`。`DriveResponse` 在原处计算连续时间 |

原 `MotionChecks.Alignment` 的两个调用方各自保留计时。直接对位第一次到达后被推开要继续纠偏，沿线驾驶失线后要重新计时。单点记录规划落点，多点记录任务点列。五条命令由 Commands v3 管理生命周期，共用底盘、位姿和原生车模，不需要公共执行类、对位状态类或单独的日志对象。

## 1. 依赖和可复现构建

| 范围 | 做法与理由 |
| --- | --- |
| WPILib | Java 25、现有 Wrapper、GradleRIO/WPILib `2027.1-1.0-beta`。工程改用 `projectVersion=2027.1-1`，按 Beta 工程模板核对本机 Maven 目录和 CI。保留队号、两车型与部署目标 |
| Phoenix、AdvantageKit | 采用各自 `27.0.0-beta-1` 原始清单。AKit 用 `akit-processor`，核对注解生成、Conduit、日志及 JNI。先解析，第四步用 corvus 27.0.0 重生成 A/B |
| PhotonVision Dev | 固定 `dev-v2027.0.0-alpha-2-113-g6b9a99a9`，使用配套官方 AprilTag、CameraServer、CommandsV3。移除 `VisionRuntime.json` 的旧 JNI 补充，检查桌面和设备依赖树，不重复装载 OpenCV |
| Limelight | 主程序用 `org.wpilib.drivers.vision.limelight`。移除 `LimelightLib-alpha7.json`。仅 `simadapter` 的桌面编译/运行类路径引入厂商 Beta 1 清单指定的模拟器 JAR，见[实测试帧](research.md)。通过相机名称对接，主程序、实车包与 REPLAY 无旧厂商 SDK 依赖 |
| PathPlanner | 固定 PR #1193 的 `404adf9b00f75e2d989228d23501eb82675a832a`、`0.0.0-dev-1437`。随仓库保留 Core、CommandsV3 原版 Java JAR、POM、module、JSON 和许可。Gradle 只让 `com.pathplanner.lib` 从项目内 Maven 目录解析，保留 Gson 和正常 WPILib 依赖，源码备份含所需文件。只对指定 JAR 放开忽略规则。公开稳定仓库能提供目标构建后可退掉这份本地目录 |
| 移除 | 删除旧 PP、ChoreoLib、`.chor` 与 `.traj`、相关部署/测试复制。先按原文件核对 16 个位置、朝向、启用约束和模型输入，迁到任务和独立验收。选图、原图比对、许可、源文件备份保留 |

旧工程的 Java 源在第一步后暂不完整。先做依赖解析和独立验证，不引入过渡接口来让每一步单独编译。正式全量编译和代码复核在第四步之后。

## 2. 坐标只有一个基准

### 数据怎么迁

原点在场地中心地面，+X 指向蓝方，+Z 朝上。按本场原生 `Field` 的物理长宽 L、W 一次性换算旧值，保留数据原本所在的文件。以下公式只用于换算和独立验算。运行时只读中心值，不设坐标版本字段、旧数据分支、迁移器、转换服务或换系包装。

| 对象 | 迁移规则 |
| --- | --- |
| 场地位置、朝向 | `x′ = L/2 − x`，`y′ = W/2 − y`，`θ′ = wrap(θ + π)`。三维姿态按场地 Z 轴左乘 180° 旋转，Z 不变。矩形重新取上下界，检查轮廓顶点、坡面朝向和图像像素映射 |
| 场地向量 | 水平速度、加速度、场地力向量的 X、Y 同时取反。角速度、相对角度、时间、长度不变。车体速度、相机安装、模块位置、机器人组件、关节和轮力保持原本的局部坐标 |
| 场界和合法性 | `FieldGeometry.contains` 用 `±L/2`、`±W/2` 和原边距。中心 (0,0) 是合法位置。定位健康看真实证据，不能用坐标值推断是否完成初始化。设备协议的缺失哨兵只在解码边界处理 |
| 联盟与手感 | `PoseState`、标签和地图不随联盟变化。固定练习目标在红蓝两站都指向同一实物。相对联盟的对位目标选定时换边一次，关闭路径二次翻转。2024 镜像 `(−x,y,π−θ)`，另外三场 `(−x,−y,θ+π)`。蓝方驾驶前方为 π，红方为 0。未知保持 empty，普通驾驶沿用原物理参考方向，依赖联盟的任务不启动 |
| 首次定位 | 场地航向和传感器自身零位分开。SIM 只在传感器边界提供符合约定的读数，禁止两次加 π。无视觉冷启动、首次多标签确认、重置、短暂失视、重连前后以同输入轮速方向复核。保留禁用期间可信视觉初始化、驾驶期间的融合和复核规则 |

年度使用 Beta 的 Crescendo、Reefscape Welded、Rebuilt Welded。训练场保留实物版型 `practice-v3`，更新 14 张标签及姿态。沿用 `Field/{World,LayoutId,Definition}`，保存这次选择的版型和中心布局。REPLAY 只恢复 Beta 本版。不同维度的场地按同一实物摆放距离算出本场练习点。目标、手柄预览、脚本和物理起点共用中心语义，不把练习场半长当成通用常量。

| 场地 | 尺寸 m | 单点起点 (x,y) m | 请求的 Goal (x,y) m |
| --- | --- | --- | --- |
| practice | 16.518 × 8.043 | (3.259, 0.0215) | (−6.941, 0.0215) |
| 2024 | 16.541 × 8.211 | (6.0205, 0.0555) | (−6.9295, 0.1055) |
| 2025 | 17.548 × 8.052 | (6.524, −0.024) | (−6.426, 0.026) |
| 2026 | 16.541 × 8.069 | (6.0205, −0.0155) | (−6.9295, 0.0345) |

以上朝向均为 180°。训练场对位点 (5.259,1.0215,180°)，接近距离 0.60 m 在目标局部轴中计算。三桩完整序列见 [T6](test-plan.md)。练习用的绝对点按同一蓝墙和侧边的物理距离维护。上表直接给出各场新值。任务点和摆位在各自原有入口取本场值，不设从旧角点实时换算的接口。

### 格图、实体和显示如何对齐

1. 从独立的尺寸和底图出发，使用赛季 WPILib 原图/场馆图纸、训练场实地尺寸和标线。迁移 `ArenaLayout`、四个赛场的实体与通道、碰撞车、坡面、标线、边界和车身摆位，核对 MuJoCo 世界坐标和输出。轮胎、惯量、摩擦、接触参数及时间步保持原值。
2. 按原生 PathPlanner 对称补边，格心为 `((i+0.5−列数/2)×格距,(j+0.5−行数/2)×格距)`。第 0 行靠 −Y，第 0 列靠 −X。年度图保留原格距。训练场单独采用下方 0.10 m 格图。年度图按原图中有意保留的避让区、物理轮廓和净空复核。标清实物边缘、车心禁区、场地边界与补边，避免二次膨胀。禁止为了跑通而抹掉真实障碍。
3. 每场一张同尺度正投影叠图。用场地四角和蓝红方向标定底图，再画独立物理轮廓、标签朝向、补边、禁行格、请求点、规划落点、路线和实际车身。重点核对训练场三根绕行桩、三根原有硬柱和坡、2024 Stage 与斜墙、2025 Reef 与 Barge、2026 Hub、Tower 和通道。相同数据画两遍不能证明位置正确。量化偏差，逐处解释格距和刻意外扩。
4. 更新工程内 AdvantageScope 场地配置、看板、练习场示意和启动器。用已安装版本核对中心选项、GLB 自身轴向、蓝红站位、相机朝向与模型。只在缺失处改模型姿态，避免在显示层再次旋转数据。不修改用户已有布局或偏好。

### 训练车外廓与三根实体桩

- 以本车半轮距 301.361 mm 加 66.675 mm 得到车架半宽。按[保险杠依据](research.md#训练车保险杠)再外扩 88.9 mm，MuJoCo 碰撞箱和 AdvantageScope 的 Robot_6766Training 外廓均为 913.872 mm 见方，平地距地 50.8–177.8 mm。只调整保险杠，轮距、车架、控制参数、质量与偏航惯量不动。

- `simulation/fields/practice/Obstacles.java` 把 A、B、C 加在原三个圆柱后，半径 0.12 m，圆心依次 (6.259, −0.9785)、(4.259, −0.9785)、(2.259, −0.9785)。`Practice.build` 沿用 `ArenaLayout.disk`，移除三处仅画圈的 `markCircle` 和重复的软桩定义。摆车十字和范围标线仍无碰撞。对所有训练场模式生效，仿真接触名称可识别。同步 SVG、看板与场地说明。场地标签和机器人参数不变。
- `src/main/fieldmap/practice/navgrid.json` 固定为 166 列 × 81 行。按物理边界重新栅格化。现有墙、岛、粗柱外接框与坡沿用 0.90 m 余量。年度三场按原实体与围栏独立复查，整格最近距离需达到车身半对角加 5 cm。2025 的四格改为禁行，另两张图不变。对新桩按格子闭矩形到桩心的最近距离判断，少于 0.12 m 桩半径 + 车体外接半径约 0.6462 m + 0.05 m 净距的格子禁行。勿将粗柱外扩规则再叠加一遍，勿挖空目标格。示意图、碰撞实体、规划禁区和实测轨迹分别核对。10 cm 是地图分辨率，与交接距离独立。
- 按部署文件创建一个未派生的 `GridPathfinder`。规划、交接和占用查询都使用同一份地图。禁止临时加厚格角、另造障碍、关闭视线交接或重建搜索链。训练场实体、实际净距和车体参数仍独立验收。
- 几乎卸载的车轮可能在绝对冲量已收敛时超过相对抓地上限。MuJoCo 接触复核同时约束绝对和相对残差，提前收敛也须执行。保留原轮胎、惯量、轮力、子步和验收阈值。
- `FieldConstants.threePostMarks(field)` 用具名、不可变的 `Pose2d` 给出十个不同位置与朝向，包含最外两点相对放线中心向内 8 cm 的既有目标偏置。A、B、C 从蓝墙沿 −X 排列，名称按训练场图左蓝、上 −Y。重复经过直接复用同一标记。四场标记位置都从原始放线尺寸核对，年度场没有新实体桩，仍按各自禁行区决定是否能完成。机器人无需导入仿真模型。

### FieldNavigationGrid 只管理选中地图的格子与通行性

- `FieldAssembly` 依旧从部署文件读取原文并与本场打包资源比对。`field/FieldNavigationGrid.java` 从原 `pathplanning/input/NavigationGrid.java` 迁移改名，保留尺寸、格距、布尔矩阵、封闭外圈及直线响应试验的压边检查。使用原生中心索引，开口、坏图、非有限数、场外目标、禁行起点要安全拒绝。禁行目标可交给库找邻近点。直接对位和沿线辅助仍只用于已知净空区域。
- 原生寻路器要指定地图时接收 `GridPathfinder(File)`。REAL/SIM 在初始化时用已核对的部署文件。REPLAY 从 `Field` 和 `Pathfinding/Map` 恢复，启动时把日志原文写入本进程的临时文件，构造后在 `finally` 清理。这个文件只满足库的 File 入参，内容仍是源日志中的 Beta 原图。没有历史转换。所有文件操作在现有 `FieldAssembly.loadGrid` 初始化阶段完成。
- 加载时逐格校验 `canAdvance(p,p,p)`。有有效图才给 `Pathfinding.setPathfinder` 安装本场实例。该入口是静态的，只有当前持有 Drive 的单点命令能使用，换图或新容器不能沿用上次引用。多点跟随不使用全局规划器。

## 3. 命令、任务与业务放行

### 五条命令怎样执行

读 [ControlBindings](../../src/main/java/frc/robot/controls/ControlBindings.java) 和三个练习 OpMode 就能看到调度哪条命令。以下为项目 API。上游调用按 [dev-1437](research.md) 核对。每段例子省略生命周期代码，`clock` 为 `container.now()`，`paths` 为 `container.pathPlanner()`。

```java
// 普通任务只给一个目标，或一串必须依次经过的目标。
var single = new PathfindToPose(paths, goal, clock);
var slower = new PathfindToPose(paths, goal, clock).withPathConstraints(paths.pathConstraints(1.5));
var several = new FollowPath(paths, List.of(pickup, crossing, station), clock);
```

```java
// PracticeThreePostOpMode。接近段和点列都用本车默认约束。
var p = FieldConstants.threePostMarks(container.fieldDefinition());
var route = List.of(
    p.aLeft(), p.aTopLeft(), p.aTop(), p.aTopRight(), p.aRight(),
    p.bBottomLeft(), p.bBottom(), p.bBottomRight(), p.bRight(), p.bTopRight(),
    p.bTop(), p.bTopLeft(), p.aRight(), p.aBottomRight(), p.aBottom(),
    p.aBottomLeft(), p.aLeft(), p.aTopLeft(), p.aTop(), p.aTopRight(),
    p.aRight(), p.bBottomLeft(), p.bBottom(), p.bBottomRight(), p.bRight(),
    p.cTopLeft(), p.cTop(), p.cTopRight(), p.cRight(), p.cBottomRight(),
    p.cBottom());
command = new PathfindThenFollowPath(container.pathPlanner(), route, container.now())
    .withHandoffDistance(.20)
    .logAs(NAME)
    .onlyWhile(() -> container.alliance().isPresent() && !RobotState.isFMSAttached());
```

```java
// ControlBindings。Back 仅检查已知联盟，面键按下时只换边一次。
var back = new PathfindToPose(paths, goal, clock)
    .logAs(PracticeNavigateToGoalOpMode.NAME)
    .onlyWhile(() -> robot.alliance().isPresent())
    .withManualOverride(controls::manualOverride);
var pose = new DirectDriveToPose(paths, target, clock)
    .withApproachMeters(FieldConstants.APPROACH_METERS)
    .withManualOverride(controls::manualOverride);
var line = new DirectDriveAlongLine(drive, state, target, clock)
    .withDriverInput(controls::driveRequest);
```
**调用约定**　四个追点命令都接收原生 `PathConstraints`，省略时使用本车上限，额外限制按分量取小。沿线驾驶用 `withSpeedLimit`。三条原生路径命令保留目标预览、已知联盟和驾驶员接管，按下述接口执行。需要条件和事件的业务可单独使用库的 AutoBindings 和原生图。当前点列接口只提供连续跟随。

`PathPlannerBridge` 用本车 `RobotConfig`、已发布 PoseState、实测四轮、10 ms 周期、实际转舵上限和本趟增益装配 `SwerveDriveConfig`。输出回调只在命令仍持有许可时把 `SwerveSetpoint` 交给 Drive。外层取消后子命令的最后一次零速请求不能覆盖 Idle。返回官方命令入口，绑定真实 Drive 和原生 `AutoBindings`。驾驶员按住保持的直接对位仍取 Core 的跟随反馈。

#### 1. DirectDriveToPose　直接对位并保持

**左面键 → 冻结对位目标 → 可选接近点 → 原生单点跟随 → 保持到松开。** 不请求搜索器。`FieldTransforms.firstTarget` 在目标局部轴后退 0.60 m，已越过截面就直接追最终点。先检查场界。每个阶段给原生库一条只含一个位姿的路径。

```java
var point = FieldTransforms.firstTarget(state.getPose(), finalPose, approachDistance);
var waypoint = Waypoint.pose(point.getTranslation(), point.getRotation(), limits);
var path = PathPlannerPath.fromWaypoints(List.of(waypoint), tolerance);
var follower = paths.newFollower(path, gains);
```

```java
// 每拍取得车体系请求，转到场地坐标再和上拍的场地速度一起限加速度。
var pose = state.getPose();
var request = follower.calculate(pose, state.getVelocity());
var fieldSpeed = request.toFieldRelative(pose.getRotation());
var xy = MathUtil.slewRateLimit(
    lastFieldXY, new Translation2d(fieldSpeed.vx, fieldSpeed.vy), LOOP_PERIOD_SECONDS, 3.0);
var limited = new ChassisVelocities(xy.getX(), xy.getY(), fieldSpeed.omega);
drive.runVelocity(limited.toRobotRelative(pose.getRotation()));
```

- `limits` 用 `new PathConstraints(Math.min(2, model.maxVelocity()), model.maxOmega(), 10)`。dev-1437 这三个参数没有平移加速度，保留 3 m/s² 的矢量变化率限制。上拍速度以实测初始化，切阶段不断开限幅。`tolerance` 显式传入较紧的 1 cm、1.5°，不能让库默认 10 cm 先结束。
- 到接近点 10 cm、5° 内后只切一次最终点。最终点平面误差 ≤ 5 cm、角误差 ≤ 2°、实测速率 ≤ 0.10 m/s、角速率 ≤ 0.15 rad/s，连续 150 ms 才令 `atGoal()` 为真。首次 5 s 未持稳退出。达到后仍占用 Drive，漂离实时撤销灯效许可，已结束的 follower 离开其容差后按当前姿态重建。
- 命令直接记录 `Assist/{Stage,FinalPose,TargetPose,PositionErrorMeters,HeadingErrorRadians,AtGoal,Result}`。取消或退出清 `AtGoal`、停车，保留原因。

#### 2. DirectDriveAlongLine　保留驾驶员进退

**右面键 → 一拍一份 DriveRequest → 在目标轴中纠偏 → 转车体系 → Drive。** 这条命令没有纵向终点。若把车交给追点跟随器，库会主动决定前进速度，和驾驶员的输入冲突。这里保留已有控制关系，只用 WPILib 几何和限幅。

```java
var input = driver.get();  // 下文省略连接、接管和定位检查
var offset = state.getPose().relativeTo(target);
var axis = target.getRotation();
var joystick = input.velocityIn(model, axis);
double limit = Math.min(2, model.maxVelocity()) * input.speedScale();
double forward = Math.clamp(joystick.vx, -limit, limit);
double room = Math.sqrt(Math.max(0, limit * limit - forward * forward));
double sideLimit = Math.min(room, 1.0 * input.speedScale());
double side = Math.clamp(-5.0 * offset.getY(), -sideLimit, sideLimit);
var xy = MathUtil.slewRateLimit(
    lastAxisXY, new Translation2d(forward, side), LOOP_PERIOD_SECONDS, 3.0);
double omega = DriveWithHeading.headingVelocity(
    lastOmega, -offset.getRotation().getRadians(), model.maxOmega(), LOOP_PERIOD_SECONDS);
var velocity = new ChassisVelocities(xy.getX(), xy.getY(), omega);
drive.runVelocity(velocity.toRobotRelative(offset.getRotation()));
```

- `input.lateralOverride(axis)` 检查横向或转向接管。示例中的 `DriveWithHeading.headingVelocity` 是同包静态方法。`omega` 沿用原 `headingVelocity` 的短弧角差、增益 5、底盘最大角速度与 10 rad/s² 变化率。只复用这段计算，不创建保向子命令。示意数字来自当前配置，实践保留有单位的常量。
- 同样检查 5 cm、2°、0.10 m/s、0.15 rad/s 和 150 ms，但只比较横向偏差和横向速度，纵向可以行驶。首次给 5 s，对齐后失线重新给 5 s。命令自己记录 `Assist/{LateralErrorMeters,HeadingErrorRadians,OnLine,Result}`。`AtGoal` 保持假，缺输入、接管和退出时停车并清 `OnLine`。

#### 3. PathfindToPose　依当前位置绕障到单点

```java
var motion = commands.pathfindToPose(goal, constraints, FOLLOWER_TOLERANCE, outcome -> result = outcome);
```

将原生子命令交给 Commands v3 调度，保留失准、接管和许可丢失停车。由库设起终点、选路、重算、交接、跟随和停车。删除本队的 pending 检查、updateRoute、跟随器替换和逐拍算速。`MotionResult` 按本次执行清空，区分 REACHED、NO_ROUTE 和 INTERRUPTED。只有实际到达已解析落点并停稳才标记导航成功。工位被占可停在附近，是否允许机构动作另看原工位。

```java
// 需要停车的多个工位在业务协程中逐站执行。
for (var station : stations) {
  var navigation = new PathfindToPose(paths, station, clock);
  if (!cycle.await(navigation).successful() || !navigation.succeeded()) return;
  // 当前工位满足业务条件后，才请求并等待本次机构动作。
}
```

#### 4. FollowPath　连续通过多个 waypoint

```java
var points = poses.stream()
    .map(p -> Waypoint.pose(p.getTranslation(), p.getRotation(), constraints))
    .toList();
var path = PathPlannerPath.fromWaypoints(points, handoff, FOLLOWER_TOLERANCE);
var motion = commands.followPath(path);
```

一张原生图、一次跟随。省略交接距离时用库默认值。三桩按放线顺序列出原 16 次访问，在每对相邻标记之间显式选择半径 1 m、与轴线成 45° 的切向位姿，共 31 个 waypoint。每侧端点仍内收 8 cm。删除逐段格图搜索、节点重编号、条件边、经过计数、正向放行开关、准备状态和二次接回。没有多点实时绕障。通道由任务作者选择，保留实体桩和真实净空检查。直接连线不安全时报告这条练习路线有问题，不更改地图或暗插拐点。

工位间用单点寻路，局部通道用一次连续跟随，再去下一个工位。这个组合由 [FollowPathTest](../../src/test/java/frc/robot/commands/drive/FollowPathTest.java) 覆盖。若入口被占而停在邻近格，任务还需确认当前位姿适合进入通道。

```java
var enter = new PathfindToPose(paths, entrance, clock);
var local = new FollowPath(paths, waypoints, clock);
var next = new PathfindToPose(paths, nextStation, clock);
if (!cycle.await(enter).successful() || !enter.succeeded()) {
  return;
}
// 进入通道前按本次任务核对实际入口与净空。
if (!cycle.await(local).successful() || !local.succeeded()) {
  return;
}
cycle.await(next);
```

#### 5. PathfindThenFollowPath　寻路接入点列

```java
var motion = commands.pathfindThenFollowPath(path, path.root().waypoint().constraints(), outcome -> result = outcome);
```

沿用 FollowPath 的点列、约束和停稳检查，只改变调用的原生方法并检查本轮结果。三桩用这一入口。首段采用首点速度约束与库的默认接近容差。一次调度，入口不要求实测停车，也不保证恒速。进入点列后不继续寻路。回调的状态覆盖整趟，回调的位姿属于接近段，最终停车查点列最后一个目标。需要在入口停稳并核查业务条件时，改用前述两次 await。

### 三条原生路径命令都要保证什么

- 启动时拒绝坏输入和不可信定位，执行期间保留失效、接管和取消停车。原生子命令独占同一个 Drive，不注册第二个资源。停止发速和到达真实工位分开判断。
- 原生结束后按实际位姿和车速复核。位置 1 cm、朝向及外推角 1.5°、速度 0.10 m/s、角速度 0.12 rad/s 连续 100 ms，停车等待最多 2 s。库不会在结束后重新规划。保留实测无运动时的有界退出，不推算隐藏的路径剩余长度。
- 原生 `followPath` 没有寻路结果回调。多点以最终目标和实测停车为准，日志中不杜撰当前节点或已通过数。真值按既定顺序独立检查通过和碰撞。

### 如何对待占用的 Goal

| 决定 | 负责人和依据 |
| --- | --- |
| 请求去哪里 | OpMode 或 Back 传入一次确定的 `requestedGoal`。尝试导航时仍提交这个位置，避免连续重算把目的地越挪越远 |
| 这次能走到哪儿 | `GridPathfinder` 自己选格寻路。从原生结果读 `resolvedGoal`。空闲时保留精确请求点。目标被占时接受可通行的邻近点。独立验收路径几何、边界和实测净空。最近空格仍可能隔墙，没路立即停车。绝不再做一套最近格搜索 |
| 导航在哪里结束 | `PathfindToPose` 在当前有效落点跟随、降速和确认停稳。原生运动结束后只确认本次落点。纯导航可以在邻近点正常完成，显示偏移。中断、无路、刚进入容差或仅有上次落点都不能报已停稳 |
| 是否允许比赛动作 | OpMode 依据同拍 `PoseState` 和本次业务反馈做决定。精确对位看工位，区域任务看实际区域，取物看实测持有。既不以偏移非零一律拒绝，也不把 `REACHED` 当作已满足业务条件。缺条件时按该任务安排继续靠近、换目标或有界退出。无新信息时不反复请求同一不可行位置 |

单点直接使用 [MotionResult](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/MotionResult.java) 的请求点、落点和状态。落点存在不代表已到达。

### 训练任务如何检验通用能力

三桩只依赖具名放线点和上方通用列表接口。运行不读场地名、桩位或任务名来选算法。用另一条与两个单点串联的直线路径验证复用。三桩沿用本车默认约束，OpMode 仅给 20 cm 交接距离。中间点连续通过，按 4° 判读。只有终点要求按原精度停稳。

`practice-cycle` 是只在训练场运行的红蓝通用演示，未接 FMS、机构可用且主动选中才运行。`RobotOpMode.start` 仍只装配一张机构根图，子类调度协程。等待本次导航实际启动并正常结束，结果为停稳，且当前仍在任务要求的停车范围内，才 `request(UPPER)`。等待本次 `Action.ready()`，再确认仍在任务要求的停车范围内并 `request(LOWER)`。下降也要本次就绪才记演示完成。等待中每拍复核原目标、许可和动作状态，沿用机构自身故障与运动时限。请求停留在 PENDING 超过 0.25 s 就撤回并报超时。离位或失效即中止，只撤回自己未结束的请求，不补发动作。退出不调 `cancelAll`。不把历史成功、调度结束、运动结果或电梯高度解释为已得分。

示例的停车要求由任务按原工位实测确认。单点导航允许靠近，但停在该工位范围外不会请求电梯。普通测试再用同一落点验证更宽的区域任务可以继续。示例只说明请求交接，保留真实传感器缺失这一限制。

### 原生能力用到哪里

- 官方命令持有 `Motion`，驱动每拍 tick、事件、停车与结果。Bridge 不保存运行状态。库内部从 HAL 读取电池电压，REPLAY 用 `SystemcoreSim.setVInVoltage` 恢复输入端记录值，验证同版输出并单列异步电压差异。禁止在回放直接复用输出。

## 4. 整车接口与周期

### 底盘和驾驶

- 使用官方 corvus 重新读取 `generation/ctre/swerve{,-b}.json`，保留标准原始输出，更新 `scripts/generate_swerve.py` 和两份生成类。核对 Pigeon 类型、构造与访问器、设备号、方向、偏移、耦合补偿、驱动及转向减速比、速度、增益和电压接口。不得手改生成结构或改变原物理参数来对齐速度。只在 IO 层接设备，A/B 仍分别装配。
- `Drive.robotConfig` 仍取 A/B 的真实配置投影，按 `getKrakenX60Foc(1).withReduction(driveRatio)` 构造传动。用原标定轮速及 12 V 反算摩擦电流，限制在 0 到打滑电流。新库反算的轮速与驾驶限速分别报告。禁止通过改齿比、电机、标定极速或摩擦系数凑速度。
- 整合 `64fa8fc`。普通驾驶与辅助保留平移、转动限幅。Drive 按 10 ms 离散化一次，DriveIOPhoenix 复用 `SwerveRequest.ApplyRobotVelocity`，行走 Velocity、转舵 Position、轮速去饱和。定角、X 锁、SysId 不变。
- 自动路径用 `SwerveDriveConfig.builder`，明确指定 10 ms。原生生成器只生成一次，Drive 原样交给现有 `setModuleTargets`，带 FL、FR、BL、BR 的力分量。禁用及健康检查适用于两个输出入口。删除 Drive 的 generator 和 previous。禁止将已生成的轮组再次送入 runVelocity。
- 不更换 Pro 授权、车模、传感器、状态设频、限流、电压闭环、DAQ 和物理子步。Drivetrain 由 IO 独占，实测轮组来自本拍已记录输入。

### 视觉、日志与仿真

- `Field.loadFromResource` 和 `Field.getTags` 均提供中心坐标。PhotonVision 的多标签、单标签、约束解以及重投影各核对一次。Limelight 模拟器用中心输入、原始标签变换与设备名，移除旧的减半场步骤。WPILib 读端使用已验证方向的 `robotPoseMT1`，不再叠加安装变换。用带位移与非零角的标签、镜头和已知真值验证。`LimelightFrameAdapter` 只用 `!result.hasTarget() || result.reportedTagCount == 0` 标记 `NO_SOLUTION`。不读取蓝红表示，不推测位姿缺失。保留外部数据错误、时间、距离、参与标签及单标签证据校验，非有限位姿统一交给 `Vision.rejection`。明确合法原点和缺字段的歧义，见[解码实验](research.md#limelight-位姿判空)。
- 驾驶站、OpMode、`disabledStart`、`RobotState`、`SystemcoreSim`、`UnitConversions`、几何与 NT 接口按实际 Beta 签名迁移。同步模拟驱动站的模式与按键、启动器传参和场景输入。旧赛季独立脚本保持独立。主线程仍按读取传感器与融合发布、调度、配电与输出、灯效顺序运行。移除 LocalADStar 后台搜索和容器轮询。真值只供传感器模拟和验收。
- 日志沿用原生 AKit。`WPILOGWriter` 在桌面显式 `withNoCompression()` 与 `withAdvantageScopeOpenBehavior(NEVER)`，保留 `source.wpilog` 文件约定。读取 `getTimestampNanos`，逐处核对 ns、µs、s 和曝光延迟，已是纳秒的读取端不再乘 1,000。框架记录联盟、模式、调参。外部地图与传感器由 `Logger.processInputs` 恢复，回放用原时钟重算。移除后台候选、Choreo 输入、旧参考相位和预取参数，不维护跨代回放。
- 区分普通车体速度与原生轮组输出。保留任务名、请求、结果、解析落点、多点路线及实测反馈。原生 NT 的 activePath 只显示当前段，不能伪装成完整搜索路线。看板与仿真移除对隐藏节点、分段计数和单点内部图的依赖。

## 5. 编译后先审，再运行整车

先确认 main、测试、物理、模拟驾驶站、启动器在 Beta 下编译。沿上面的目标目录检查新增、删除、迁移、调用方、接线与释放。特别核对生成前后的标定、同图同方向、一次生成轮力、何时确认业务，以及地图读取失败是否静默放行。修正和重新编译后，再跑 [T1–T9](test-plan.md)。交付时把首次复核、最终差异和回归证据放进一个报告。

根 `AGENTS.md`、`README.md`、`ARCHITECTURE.md` 纠正入口和线程说明。局部规则从 `commands/drive/AGENTS.md` 进入，同步 `subsystems/drive` 和 `robotstate` 规则。`src/main/deploy/README.md` 管地图与打包，`simulation/fields/practice/README.md` 管实地练习。`docs/reference` 的 `coordinates-config`、`logging`、`commands-v3-architecture`、`verification-scenarios` 管对应契约。同步 `docs/guidance` 内构建、标定、调参、CTRE、验收及开发相关的过时引用，查模板、导航、CI 与 Skill，按实际受影响项修改。移除“改动力学同步 Choreo”和“每进程必须有搜索线程”的旧要求。历史 spec 和用户视图保持原状。

| 需求 | 决定发生在哪里 | 验证 |
| --- | --- | --- |
| F1、F7 | 构建、vendor、生成输入、Drive、视觉 IO、模拟设备和启动器 | T1、T3、T4 |
| F2 | field、四张地图、实体、视角、相机、仪表与回放输入 | T2、T4 |
| F3–F5 | PathfindToPose、FollowPath、PathfindThenFollowPath 直接选择原生命令，固定标记在 FieldConstants，次序和约束在 OpMode，独立物理证据在 simtest | T3–T6 |
| F6 | PracticeCycleOpMode 与现有 Superstructure.Action，按实际区域放行 | T3、T7 |
| F8、F9 | 日志、脚本、同版回放、文件复核和带图对比 | T8、T9 |

换季走读一，新增左右两个得分区域，只改赛季目标、对应 OpMode 和动作验证，搜索器、跟随器和 Drive 不变。走读二，官方稳定包支持严格内存读图时只替换本地 Maven 目录、依赖声明和装配处。任务成功条件、坐标、校准值和看板不应随着下载方式改变。
