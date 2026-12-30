# 实施计划

[需求](spec.md) · [完整目录](#完整目标目录) · [四条调用链](#四条命令怎样执行) · [实验](research.md) · [任务](tasks.md) · [验收](test-plan.md)

队员写 Auto，去一个 Goal 直接选 `PathfindToPose`，要连续完成几个工作点直接选 `PathfindThroughPoses`。驾驶员在已知净空区域按左面键用 `DirectDriveToPose`，右面键用 `DirectDriveAlongLine`。沿用四种命名，不增加统一工厂或父类。每个命令独占现有 Drive，自己控制何时发速、何时停车和记录什么。容器只接线。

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
      ~ PracticeThreePostOpMode.java       只选放线点顺序、速度、交接距离和正向通过
      + PracticeCycleOpMode.java           停车后按本次机构反馈发起下一步
    = utility/ResponseOpModes.java         直接传 navigationGrid()::isSegmentFree
  commands/drive/
    → DirectDriveToPose.java              直接追点、保持和 atGoal
    → DirectDriveAlongLine.java           驾驶员进退、横向纠偏和 OnLine
    → PathfindToPose.java                 单个 Goal 的搜索、换路与停稳
    → PathfindThroughPoses.java           顺序路径、实测条件与本次事件
    + PathfindingProgress.java            记录实测进展、停车与超时，统一看板状态
    ~ DriveWithHeading.java               保向及现有角速度限幅
    ~ DriveResponse.java                  响应试验自己的持续计时
    = TeleopDrive.java                    默认驾驶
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
    + PathPlannerBridge.java               接入原生跟随器、约束与调参
  subsystems/
    ~ drive/{Drive,DriveConfig,DriveIOPhoenix,DriveIOSim}.java     底盘能力、标定、接口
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
  + commands/drive/{PathfindToPoseTest,PathfindThroughPosesTest}.java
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

旧 `pathplanning` 有 18 个 Java 文件、2,877 行。四个命令保留名字，栅格迁入 `field` 并改名。下列 13 个文件删除。原包只保留 `PathPlannerBridge.java`。原文件名仅供核对删除范围。

| 删除文件 | 哪些行为消失，仍需要的行为去哪里 |
| --- | --- |
| `Navigator`、`BasePathfinding` | 去掉工厂、统一执行循环、预热、轮询和转交。调用者按 `DriveWithHeading`、`DriveResponse` 的现有方式直接构造命令。命令自己处理许可、超时、取消、资源和停止 |
| `RoutePlanner`、`GridSearch` | 删除 LocalADStar 线程、候选输入、选择和异步接轨。用每场一个原生 `GridPathfinder` 在主线程同步搜索 |
| `ChoreoWaypoints`、`GatePathBuilder` | 删除编辑器解析、门序建路和专用回调。任务用原生节点、出边和条件。仍要经过的位置与角度保留 |
| `TrajectoryGenerator`、`TrajectorySegment`、`GatedTrajectoryFollower` | 删除时间采样、相位推进、过点门、终点门、弯速修形和转向预取。让 `PathFollower` 跟随实测状态，停稳只在真要停车的命令里确认 |
| `PoseController`、`TrajectoryConfig` | 移除旧控制器与建轨模型。底盘继续提供物理能力，库使用原生约束和增益。驾驶员横向辅助、保向和必要限幅留在对应命令 |
| `MotionChecks`、`ExecutionLog` | 删掉跨四条命令的执行状态、同名转发和旧轨迹日志。每条命令直接写结果。场地图校验仍在 `FieldNavigationGrid`。`DriveResponse` 在原处计算连续时间 |

原 `MotionChecks.Alignment` 的两个调用方各自保留计时。直接对位第一次到达后被推开要继续纠偏，沿线驾驶失线后要重新计时。单点记录规划落点，多点记录真实经过的节点。四条命令由 Commands v3 管理生命周期，共用底盘、位姿和原生车模，不需要公共执行类、对位状态类或单独的日志对象。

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

### 训练场的三根实体桩

- `simulation/fields/practice/Obstacles.java` 把 A、B、C 加在原三个圆柱后，半径 0.12 m，圆心依次 (6.259, −0.9785)、(4.259, −0.9785)、(2.259, −0.9785)。`Practice.build` 沿用 `ArenaLayout.disk`，移除三处仅画圈的 `markCircle` 和重复的软桩定义。摆车十字和范围标线仍无碰撞。对所有训练场模式生效，仿真接触名称可识别。同步 SVG、看板与场地说明。场地标签和机器人参数不变。
- `src/main/fieldmap/practice/navgrid.json` 固定为 166 列 × 81 行。按物理边界重新栅格化。现有墙、岛、粗柱外接框与坡沿用 0.90 m 余量。对新桩按格子闭矩形到桩心的最近距离判断，少于 0.12 m 桩半径 + 车体外接半径约 0.6364 m + 0.05 m 净距的格子禁行。勿将粗柱外扩规则再叠加一遍，勿挖空目标格。示意图、碰撞实体、规划禁区和实测轨迹分别核对。10 cm 是地图分辨率，与交接距离独立。
- 按部署文件创建一个未派生的 `GridPathfinder`。规划、交接和占用查询都使用同一份地图。禁止临时加厚格角、另造障碍、关闭视线交接或重建搜索链。训练场实体、实际净距和车体参数仍独立验收。
- 几乎卸载的车轮可能在绝对冲量已收敛时超过相对抓地上限。MuJoCo 接触复核同时约束绝对和相对残差，提前收敛也须执行。保留原轮胎、惯量、轮力、子步和验收阈值。
- `FieldConstants.threePostMarks(field)` 用具名、不可变的 `Pose2d` 给出十个不同位置与朝向，包含最外两点相对放线中心向内 8 cm 的既有目标偏置。A、B、C 从蓝墙沿 −X 排列，名称按训练场图左蓝、上 −Y。重复经过直接复用同一标记。四场标记位置都从原始放线尺寸核对，年度场没有新实体桩，仍按各自禁行区决定是否能完成。机器人无需导入仿真模型。

### FieldNavigationGrid 只管理选中地图的格子与通行性

- `FieldAssembly` 依旧从部署文件读取原文并与本场打包资源比对。`field/FieldNavigationGrid.java` 从原 `pathplanning/input/NavigationGrid.java` 迁移改名，保留尺寸、格距、布尔矩阵、封闭外圈及直线响应试验的压边检查。使用原生中心索引，开口、坏图、非有限数、场外目标、禁行起点要安全拒绝。禁行目标可交给库找邻近点。直接对位和沿线辅助仍只用于已知净空区域。
- 原生寻路器要指定地图时接收 `GridPathfinder(File)`。REAL/SIM 在初始化时用已核对的部署文件。REPLAY 从 `Field` 和 `Pathfinding/Map` 恢复，启动时把日志原文写入本进程的临时文件，构造后在 `finally` 清理。这个文件只满足库的 File 入参，内容仍是源日志中的 Beta 原图。没有历史转换。所有文件操作在现有 `FieldAssembly.loadGrid` 初始化阶段完成。
- 构造后先在无动态障碍时逐格比对 `canAdvance(p,p,p)` 与矩阵，防止丢失或损坏时库静默使用空图。失败标明原因并禁用导航。`FieldAssembly` 把原生实例交给当前 `FieldNavigationGrid` 保存。图有效时，两个寻路命令直接取实例并调用原生 API。格图类不转发搜索方法，不保存任务进度。只有当前持有 Drive 的命令能在主线程调用它。每趟提交新起终点、清理上趟路径与事件，禁止共享旧跟随状态。

## 3. 命令、任务与业务放行

### 四条命令怎样执行

读 [ControlBindings](../../src/main/java/frc/robot/controls/ControlBindings.java) 和三个练习 OpMode 就能看到调度哪条命令。以下为项目 API。上游调用按 [dev-1437](research.md) 核对。每段例子省略生命周期代码，`clock` 为 `container.now()`，`paths` 为 `container.pathPlanner()`。

```java
// 普通任务只给一个目标，或一串必须依次经过的目标。
var single = new PathfindToPose(paths, goal, clock);
var slower = new PathfindToPose(paths, goal, clock).withPathConstraints(paths.pathConstraints(1.5));
var several = new PathfindThroughPoses(paths, List.of(pickup, crossing, station), clock);
```

```java
// PracticeThreePostOpMode。场地给出固定标记，路线选择顺序和任务约束。
var p = FieldConstants.threePostMarks(container.fieldDefinition());
var route = List.of(
        p.aLeft(), p.aTop(), p.aRight(), p.bBottom(),
        p.bRight(), p.bTop(), p.aRight(), p.aBottom(),
        p.aLeft(), p.aTop(), p.aRight(), p.bBottom(),
        p.bRight(), p.cTop(), p.cRight(), p.cBottom());
command = new PathfindThroughPoses(paths, route, clock)
    .withPathConstraints(paths.pathConstraints(1.30))
    .withHandoffDistance(.20)
    .requireForwardMotion()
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

**选项跟在具体命令后。** 示例的 1.5 m/s 只演示选配方式。沿用 `withApproachMeters`、`withManualOverride` 的写法，返回本命令，配置在首次预览或调度之前完成。构造器不接一串可选数字，不增加独立 Builder 或公共命令父类。复用命令时保留配置，清掉上趟运行状态。速度用 m/s，交接距离用 m。拒绝非有限、非正的配置，速度上限受车模约束，距离按上游最小 0.10 m 生效。

| 命令 | 省略选项时 | 可选覆盖 |
| --- | --- | --- |
| `DirectDriveToPose` | 平移最多 2 m/s，直接追最终位姿 | `withPathConstraints` 收紧原生运动约束，`withApproachMeters` 增加接近段 |
| `DirectDriveAlongLine` | 最多 2 m/s，侧向最多 1 m/s，保留手柄慢速缩放 | `withSpeedLimit` 收紧合成速度。必须提供驾驶输入，缺失停车，不创建跟随器 |
| `PathfindToPose` | 本车导航上限，搜索链与交接完全采用原生结果 | `withPathConstraints` 收紧全程 |
| `PathfindThroughPoses` 的位姿列表 | 必经点与搜索拐点均用本车导航上限，拐点用原生交接。途中按实际位置、朝向和移动速度放行 | `withPathConstraints` 只收紧追向必经点的请求，`withHandoffDistance` 只作用于搜索拐点。三桩用 `requireForwardMotion()` 额外要求车头方向的正速度 |

三桩的 1.30 不是整段速度上限。若把它作为四参数 `calculate` 的全局约束传入，库也会给普通拐点限速。三种追点命令均用 `withPathConstraints(PathConstraints)`。可直接传原生三项，或由桥接的 `pathConstraints(1.30)` 只改线速度。按节点用 `PathNode.withConstraints`，用 `PathConstraints.min` 取车模与任务各分量的较小值。原生图如需分支或机构事件，保留显式 `PathfindThroughPoses(paths, path, bindings, clock)` 入口，直接采用作者的边、约束和条件。列表专用配置不得静默覆盖手写原生图。

**装配和依赖。** `RobotContainer` 在安装绑定前用已装配的 Drive、PoseState、Field 和 FieldNavigationGrid 创建一份 `pathplanning/PathPlannerBridge`。三种追点命令共享该车的车模、定位来源、场地和跟随器构造。命令始终占用该实例关联的真实 Drive。时钟显式传入。沿线驾驶直接使用 Drive、PoseState 和驾驶输入，避免无关的栅格依赖。场地边界独立于导航图是否可用。

- 桥接类只负责把已有车模投影成 `PathConstraints`、管理一组增益、将原生搜索节点接入 `PathBuilder` 和构造原生 `PathFollower`。移出 `Drive.followerGains/newFollower`、`DriveConfig` 的 `navigationLimits` 和 `FieldNavigationGrid.withShortHandoffs`。桥接类不创建或调度四个命令，不保存当前路径、任务进度、上拍速度或日志副本。
- 删除 `WaypointPath` 与对应的分段缓存测试。`PathfindThroughPoses` 每次用原生 `getCurrentPath` 取得一段，直接追加到同一个 `PathBuilder`，结束时一次 `build()`。已有原生图直接跟随。两条命令在 `commands/drive/PathfindingProgress.java` 共用实测进度和停车判据，不共用执行循环。
- 单点和三桩在 `disabledPeriodic` 只预览请求点，`start` 先调 `super.start()` 再调度，`close` 清预览。只有持有 Drive 的命令能实际搜索。预览未生成避障路径时 `Route` 为空，不把必经点直连画成可行线。手动面键仍通过 `WithLights.decorate` 和 `Coroutine.await` 执行，未知联盟停车等松键。
- 以下 `model`、`config` 分别来自 `drive.driveModel()` 和 `drive.robotConfig()`。`state` 为 PoseState，`grid` 为本车的场地栅格，直接对位的 `tolerance` 为原生 `EndTolerance(.01, Math.toRadians(1.5))`。单点和多点寻路的原生终点距离单独在下文说明。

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

**单点 Auto、Back 或机构练习 → 固定请求 Goal → GridPathfinder → PathFollower → 当前落点停稳。** 启动时从 `FieldNavigationGrid` 取得已校验的 `GridPathfinder`。以下是首次搜索和重算共用的命令内部片段。首次 `follower` 为空，`goal` 始终保留原请求。只在有新请求时消费一次。

```java
// 每趟只提交一次请求。随后由真实地图更新触发 pending。
var finder = grid.pathfinder();
finder.setStartPosition(state.getPose().getTranslation());
finder.setGoalPosition(goal.getTranslation());

// 在循环中消费原生更新。
if (finder.isNewPathAvailable()) {
  var position = state.getPose().getTranslation();
  var active = follower == null ? null : follower.path();
  var target = follower == null ? null : follower.targetForReplan(position, finder);
  var route = finder.getPathUpdate(
      position, active, target, limits, goal.getRotation(), FOLLOWER_TOLERANCE);
  if (route == null) {
    exit("FAULT", "NO_ROUTE");
    return;
  }
  if (route != active) {
    if (follower != null) follower.stop();
    follower = paths.newFollower(route, gains);
  }
}
var request = follower.calculate(state.getPose(), state.getVelocity(), finder, limits);
drive.runVelocity(request);  // 经过本拍许可、停稳和有限值检查
```

- 正常跟随不检查候选捷径，不以跨格、偏离量或目标通视强制重算。库在 `calculate` 内跟踪和交接。收到有效的动态障碍更新时，`targetForReplan` 和 `getPathUpdate` 决定保留原对象或换路。只有搜索器给出的线性路径才把最后一个节点作为落点。
- 直接把搜索结果交给跟随器。单点默认的距离和视线规则来自库。近点按半径、远处按视线提前切换都有可能。评审通过净距和实测行为判断适用性，不能通过改写默认边或覆盖寻路器方法改变结果。
- 命令写 `GoalPose`、`ResolvedGoal`、`TargetPose` 以及路径变化和结果。`succeeded()` 只表示本趟已在安全落点停稳。它允许邻近落点，机构另查实际业务条件。

#### 4. PathfindThroughPoses　连续经过一串位姿

**位姿列表 → 每段原生搜索 → 一张原生图 → 同一跟随器连续跟随 → 末点停车。** 三桩与其他普通路径走同一入口。OpMode 删除 `course`、`visit`、`guides`、`crossed` 和手动注册条件的循环。需要到达的位姿由列表给出。绕障拐点数由地图决定，可为零。

1. 收到不可变的非空位姿序列。检查起步许可、静止、精定位、场界、通行性。首段从当前实测点到第一目标，其余段按相邻必经点搜索。使用现有协程每拍最多提交一次同步搜索，准备中保持停车并响应取消、失准和禁用。禁止一次在调度器内连跑 16 次搜索。记录准备耗时并计入首次发速。全部就绪前不报已出发。
2. 每次显式指定起终点。空路、起点被替代或必经终点被替代时拒绝运动。省去每段搜索起点，保留库给出的拐点和终点位姿。只有任务要求更低的必经点速度时，才用原生 `withConstraints` 设置该点的约束。按任务序号给每次访问独立 ID。即使两次坐标相同，也不得按坐标合并业务目标。起点已在目标、单点、无拐点和原地转向单独覆盖。
3. 从必经点离开的边用 `withCondition`，从普通拐点离开的边沿用库的默认距离，有明确任务要求时才用 `withHandoffDistance`。交接类型取决于边的起点。拐点朝向沿用原生搜索按该段终点朝向返回的值。第一段若有拐点，以首个实际目标节点起图。没有中间拐点时，必经点直接以条件边连下一必经点。末点使用 `FOLLOWER_TOLERANCE`。
4. 列表使用带 `finder` 和车模上限的 `calculate`，由库处理拐点和条件边。任务另有分支和事件时，可直接提交原生图、绑定和已定义的条件，用两参数重载跟随。显式图的调用方负责选通路。入口受阻拒绝执行，不构造第二个跟随器。

```java
// 每段的原生搜索。目标和朝向都取自传入列表。
finder.setStartPosition(from);
finder.setGoalPosition(to.getTranslation());
var segment = finder.getCurrentPath(paths.pathConstraints(), to.getRotation());
```

```java
// 示意某段恰有一个拐点。实际按原生搜索结果依次追加。
bindings.registerCondition(PathPlannerBridge.AT_WAYPOINT, this::atWaypoint);
var path = PathPlannerPath.startAt(required)
    .withWaypoint(corner).withCondition(PathPlannerBridge.AT_WAYPOINT)
    .withWaypoint(next).withHandoffDistance(handoffMeters)
    .build();
bindings.validateConditions(path.conditionNames());
bindings.withEvents(() ->
    follower = paths.newFollower(path, gains, bindings));
bindings.withEvents(() ->
    request = follower.calculate(state.getPose(), state.getVelocity(), finder, limits));
```

- 途中精确位姿要求同拍位置误差 ≤ 8 cm、角误差 ≤ 1.2°、实测平移速度 > 0.10 m/s。普通全向运动不假定车头就是运动方向。选用正向通过时，把场地速度投影到目标车头方向，要求分量 > 0.10 m/s。这个选项由三桩选用，不按桩号推断。最终停车单独判断。条件函数只读传感器。事件、投影进度、仅进入节点和距离交接都不能证明实际经过。
- 只有跟随器真的离开已满足条件的必经点时才记一次 `Passed`。保留 `Node` 及物理验收的逐拍证据，使用稳定 ID，禁用与重启清理进度。不得按路径长短、坐标相等或拐点个数推断完成。
- 原生图只跟随一次。偏离由库横向纠偏。没有第二条绕行图、接回状态或按投影进度重新组图。若任务未完成就失去许可、到达时限或无法安全继续，停车并交回上层。调用方可用真实反馈决定下一项。
- `Waypoints` 显示原始任务点，`Route` 显示实际采用的搜索折线，`Simulation/GroundTruth` 单独显示车心真值。通过条件和方向用 [T6](test-plan.md) 单独判读。禁止硬编码点间几何、旋转时间估算或串联多个逐点停车的命令。

### 两条寻路命令都要保证什么

- `requirements()` 返回 `Set.of(drive)`。启动和运行检查急停、定位可信度、地图、数值和调用方许可。起步还需静止、场内且不在禁行格。三种练习 Auto 在已知联盟且未接 FMS 时才可运行。Back 移除蓝方专属限制，保留已知联盟、手柄许可和接管。联盟丢失停止，不自动重启。行驶中仍检查场界、定位、输入和许可。车心禁格含格距与车身留量，作为原生规划输入。命令不再拿格图逐拍否决轨迹，物理车身到实体和边界的净距独立验收。没有有效输出就停车，不沿用上拍速度。
- 每个 10 ms 周期最多一次搜索。已知障碍以本场地图为准。`setDynamicObstacles` 只在测试中提供真实的占用变化，不用它调整拐角。25 cm 为正常路径真值偏离验收值，不触发换路。不读取仿真真值作控制。
- 寻路用原生 `EndTolerance(.005, Math.toRadians(1.5))`。实际停车窗口仍为 1 cm。跟随器一旦结束就只给零速，因此让它收进窗口的一半再撤速，给停车过程和定位更新留出距离。导航按有效落点检查位置误差 ≤ 1 cm、平移速度 ≤ 0.10 m/s、角速度绝对值 ≤ 0.12 rad/s、当前及外推 0.10 s 的角误差都 ≤ 1.5°。连续 0.10 s 符合且请求零速才算停稳。漂离就清掉稳定计时，重新满足条件或超时。这个停车标准仅用于停车动作，运动中取物或经过不强制停车。
- 使用控制时钟。当前任务剩余安全距离或近端角误差有实质改善才算进展。连续 2 s 无进展或首次进入末端后 2 s 仍未稳定就退出。换路、改落点、抖动和反复进出容差不刷新期限。模式结束和业务截止时间优先，无通用 14 s 总时限。无路、越界、失准、非有限输出、断连与接管立即撤销请求。`onExit` 清理事件并停车，重调度不继承结果。
- 命令使用原生 `run(Coroutine)`、`cycle.yield()`、`onCancel()` 和 `onExit()`。每次启动清上一趟结果。用现有 `Logger.recordOutput` 就地写预览、请求、节点变化、结果和清理，不暴露日志对象。选项关闭只清自己的预览，禁止旧目标留到下趟。单点不维护多点计数，多点不借用单点的成功标记。原 `command.log.recordPreview()` 和 `command.log.clearPreview()` 改为在具体命令上调用 `recordPreview()` 和 `clearPreview()`。`Name` 由调用方传入任务名，驾驶站和手柄记录区分 Auto 与 Back。`Stage` 与实际路线区分无目标和位于场地中心的真实目标，不能靠 `Pose2d.ZERO` 判断。

### 如何对待占用的 Goal

| 决定 | 负责人和依据 |
| --- | --- |
| 请求去哪里 | OpMode 或 Back 传入一次确定的 `requestedGoal`。尝试导航时仍提交这个位置，避免连续重算把目的地越挪越远 |
| 这次能走到哪儿 | `GridPathfinder` 自己选格寻路。从本次有效原生路径的末节点读 `resolvedGoal`。空闲时保留精确请求点。目标被占时接受可通行的邻近点。独立验收路径几何、边界和实测净空。最近空格仍可能隔墙，没路立即停车。绝不再做一套最近格搜索 |
| 导航在哪里结束 | `PathfindToPose` 在当前有效落点跟随、降速和确认停稳。换落点后重计稳定时间，保留本趟进度超时。纯导航可以在邻近点正常完成，显示偏移。中断、无路、刚进入容差或仅有上次落点都不能报已停稳 |
| 是否允许比赛动作 | OpMode 依据同拍 `PoseState` 和本次业务反馈做决定。精确对位看工位，区域任务看实际区域，取物看实测持有。既不以偏移非零一律拒绝，也不把 `REACHED` 当作已满足业务条件。缺条件时按该任务安排继续靠近、换目标或有界退出。无新信息时不反复请求同一不可行位置 |

沿用开发包 [MotionResult](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/MotionResult.java) 的请求点、所选落点和状态含义。使用 Core 跟随入口时命令读原生搜索路线末点，不假设 `PathFollower` 返回 `MotionResult`。日志同时保留请求、每次落点、实测位姿、导航结果与业务决定。偏移量可由两个位置直接求出。测量噪声和落点调整是两种误差。

### 训练任务如何检验通用能力

三桩只依赖具名放线点和上方通用列表接口。运行不读场地名、桩位或任务名来选算法。用另一条不同几何、拐点数和朝向的路线证明复用。三桩的 1.30 m/s 与 20 cm 只在 OpMode 设定，按原实测标准验收。

`practice-cycle` 是只在训练场运行的红蓝通用演示，未接 FMS、机构可用且主动选中才运行。`RobotOpMode.start` 仍只装配一张机构根图，子类调度协程。等待本次导航实际启动并正常结束，结果为停稳，且当前仍在任务要求的停车范围内，才 `request(UPPER)`。等待本次 `Action.ready()`，再确认仍在任务要求的停车范围内并 `request(LOWER)`。下降也要本次就绪才记演示完成。等待中每拍复核原目标、许可和动作状态，沿用机构自身故障与运动时限。请求停留在 PENDING 超过 0.25 s 就撤回并报超时。离位或失效即中止，只撤回自己未结束的请求，不补发动作。退出不调 `cancelAll`。不把历史成功、调度结束、运动结果或电梯高度解释为已得分。

示例的停车要求由任务按原工位实测确认。单点导航允许靠近，但停在该工位范围外不会请求电梯。普通测试再用同一落点验证更宽的区域任务可以继续。示例只说明请求交接，保留真实传感器缺失这一限制。

### 原生能力用到哪里

- 直接把 `PathPlannerCommands.pathfindToPose` 接到现有轮组会经过 `SwerveDriveConfig.Motion.tick`，它在内部读取电压、生成最终轮组 setpoint 并写遥测。现有 Drive 也负责生成轮力并使用可回放电压。采用原生 Core 搜索和跟随、PP Commands v3 的条件绑定、WPILib Commands v3 的调度与资源管理，保持唯一输出链。不自写 A*、速度曲线、路径跟随器、门类型或得分框架。

## 4. 整车接口与周期

### 底盘和驾驶

- 使用官方 corvus 重新读取 `generation/ctre/swerve{,-b}.json`，保留标准原始输出，更新 `scripts/generate_swerve.py` 和两份生成类。核对 Pigeon 类型、构造与访问器、设备号、方向、偏移、耦合补偿、驱动及转向减速比、速度、增益和电压接口。不得手改生成结构或改变原物理参数来对齐速度。只在 IO 层接设备，A/B 仍分别装配。
- `Drive.robotConfig` 仍取 A/B 的真实配置投影，按 `getKrakenX60Foc(1).withReduction(driveRatio)` 构造传动。用原标定轮速及 12 V 反算摩擦电流，限制在 0 到打滑电流。新库反算的轮速与驾驶限速分别报告。禁止通过改齿比、电机、标定极速或摩擦系数凑速度。
- 跟随使用 `PathConstraints` 的平移速度、角速度和角加速度。能力取现有底盘、轮速、可用轮力与转动惯量，制动交给原生控制器。`PathPlannerBridge.newFollower` 传入 `Math.min(4.0, robotConfig.maxBrakingAcceleration())`，为转舵和电机响应预留距离，物理配置和驾驶限幅不变。实传 0.010 s、模块、转向速率和 `PathFollowerGains`。每趟读取一次原 `KpXy/KpHeading` 并记录，横向用库默认值。移除仅旧时间轨迹使用的 `AngularVelocityLeadSeconds`。
- 只保留一份车模和一组调参。`Drive` 在建立 generator 时保留原生 `RobotConfig`，原 `Drive.robotConfig(model)` 仍为模型投影入口。`PathPlannerBridge` 使用这份车模和底盘参数计算三参数 `PathConstraints`，注册两个 tunable。容器取消活跃命令后释放桥接类，再关闭 Drive。追点或寻路启动时读取一次 `PathFollowerGains`，重算继续用同一份。沿线与保向维持固定增益。无须给每种命令新建反馈对象和发布器。
- `Drive.runVelocity` 收车体系速度，按现有限速裁剪，用本拍记录的电池电压和 10 ms 周期做一次 generator 离散化和最终轮力分配。四轮顺序 FL、FR、BL、BR。移除 Navigator 后仍由命令退出和既有 Drive 关闭路径停车。

### 视觉、日志与仿真

- `Field.loadFromResource` 和 `Field.getTags` 均提供中心坐标。PhotonVision 的多标签、单标签、约束解以及重投影各核对一次。Limelight 模拟器用中心输入、原始标签变换与设备名，移除旧的减半场步骤。WPILib 读端使用已验证方向的 `robotPoseMT1`，不再叠加安装变换。用带位移与非零角的标签、镜头和已知真值验证。`LimelightFrameAdapter` 只用 `!result.hasTarget() || result.reportedTagCount == 0` 标记 `NO_SOLUTION`。不读取蓝红表示，不推测位姿缺失。保留外部数据错误、时间、距离、参与标签及单标签证据校验，非有限位姿统一交给 `Vision.rejection`。明确合法原点和缺字段的歧义，见[解码实验](research.md#limelight-位姿判空)。
- 驾驶站、OpMode、`disabledStart`、`RobotState`、`SystemcoreSim`、`UnitConversions`、几何与 NT 接口按实际 Beta 签名迁移。同步模拟驱动站的模式与按键、启动器传参和场景输入。旧赛季独立脚本保持独立。主线程仍按读取传感器与融合发布、调度、配电与输出、灯效顺序运行。移除 LocalADStar 后台搜索和容器轮询。真值只供传感器模拟和验收。
- 日志沿用原生 AKit。`WPILOGWriter` 在桌面显式 `withNoCompression()` 与 `withAdvantageScopeOpenBehavior(NEVER)`，保留 `source.wpilog` 文件约定。读取 `getTimestampNanos`，逐处核对 ns、µs、s 和曝光延迟，已是纳秒的读取端不再乘 1,000。框架记录联盟、模式、调参。外部地图与传感器由 `Logger.processInputs` 恢复，回放用原时钟重算。移除后台候选、Choreo 输入、旧参考相位和预取参数，不维护跨代回放。
- 保留 `Pathfinding/{Name,Stage,Result,Reason,GoalPose,TargetPose,Passed}` 中仍有消费者的字段。`GoalPose` 始终是请求点，`ResolvedGoal` 只表示有效路径的落点并标明有无，`TargetPose` 是当前跟随点。记录实际路线、节点和业务交接。准备以 Stage 和 Route 区分，稳定时间按实测速度和位姿复核。删除重复的入口、就绪、搜索计数、重搜计数、耗时、稳定秒数和上次通过编号。任务重启和换路要清理失效结果。节点标识按任务顺序。耗时只用于观测，不参与决策。

## 5. 编译后先审，再运行整车

先确认 main、测试、物理、模拟驾驶站、启动器在 Beta 下编译。沿上面的目标目录检查新增、删除、迁移、调用方、接线与释放。特别核对生成前后的标定、同图同方向、一次生成轮力、何时确认业务，以及地图读取失败是否静默放行。修正和重新编译后，再跑 [T1–T9](test-plan.md)。交付时把首次复核、最终差异和回归证据放进一个报告。

根 `AGENTS.md`、`README.md`、`ARCHITECTURE.md` 纠正入口和线程说明。局部规则从 `commands/drive/AGENTS.md` 进入，同步 `subsystems/drive` 和 `robotstate` 规则。`src/main/deploy/README.md` 管地图与打包，`simulation/fields/practice/README.md` 管实地练习。`docs/reference` 的 `coordinates-config`、`logging`、`commands-v3-architecture`、`verification-scenarios` 管对应契约。同步 `docs/guidance` 内构建、标定、调参、CTRE、验收及开发相关的过时引用，查模板、导航、CI 与 Skill，按实际受影响项修改。移除“改动力学同步 Choreo”和“每进程必须有搜索线程”的旧要求。历史 spec 和用户视图保持原状。

| 需求 | 决定发生在哪里 | 验证 |
| --- | --- | --- |
| F1、F7 | 构建、vendor、生成输入、Drive、视觉 IO、模拟设备和启动器 | T1、T3、T4 |
| F2 | field、四张地图、实体、视角、相机、仪表与回放输入 | T2、T4 |
| F3–F5 | PathfindToPose、PathfindThroughPoses 各自执行运动，固定标记在 FieldConstants，次序和约束在 OpMode，独立物理证据在 simtest | T3–T6 |
| F6 | PracticeCycleOpMode 与现有 Superstructure.Action，按实际区域放行 | T3、T7 |
| F8、F9 | 日志、脚本、同版回放、文件复核和带图对比 | T8、T9 |

换季走读一，新增左右两个得分区域，只改赛季目标、对应 OpMode 和动作验证，搜索器、跟随器和 Drive 不变。走读二，官方稳定包支持严格内存读图时只替换本地 Maven 目录、依赖声明和装配处。任务成功条件、坐标、校准值和看板不应随着下载方式改变。
