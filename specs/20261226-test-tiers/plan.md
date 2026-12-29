# 联合版文件分工与取舍

联合版 r4。沿用 r1 的生产清理方向，按独立故障和同版输入重新核定 r2 的测试删留。见[直接删除](research.md#直接删除的方法)、[参数](research.md#缩减参数)、[合并](research.md#合并准备和断言)和[保留](research.md#普通用例逐个去向)。下文的机器人、仿真判读和车型路径分别从 [src/main/java/frc/robot](../../src/main/java/frc/robot/)、[src/simtest/java/frc/robot](../../src/simtest/java/frc/robot/) 和 [simulation/robots/combat-a/java/combata](../../simulation/robots/combat-a/java/combata/) 起算。

## 1. 直接删、移动或合并

```text
src/main/java/frc/robot/opmode/
├── auto/                                    15 → 4 个文件
│   ├── = PracticeNavigateToGoalOpMode.java    单目标
│   ├── ~ PracticeThreePostOpMode.java         同入口，16 门六圈
│   ├── ~ AutoFactory.java                    造命令、预热、预览
│   ├── ~ PracticeRoutes.java                 三桩几何与四条标准路线
│   ├── - HoldAuto.java、StraightOpMode.java、ArcOpMode.java、ExampleOpMode.java
│   ├── - OpenDoubleEightOpMode.java、OpenSlalomOpMode.java、OpenSprintOpMode.java
│   └── - PracticeAuto.java                   预览与启动并入下方 CourseOpModes
└── utility/
    ├── → CourseOpModes.java                  从 auto 移入，四个 Utility 去掉第二份 Auto 注解
    ├── → CourseTuning.java、CourseTuningInputs.java   从 auto 移入，归试调
    ├── ~ TuningOpModes.java                  保留三个显式试调入口
    ├── ~ ResponseOpModes.java                复用当前响应试验名称
    └── = SysIdOpModes.java、WheelRadiusOpMode.java
src/main/deploy/choreo/
├── - 6766-A.chor、straight.traj、arc.traj、back.traj
├── - practice-v3-6766-a-open-{double-eight,slalom,sprint}.traj
├── = practice-v3-6766-a.chor
├── ~ practice-three-post.traj                保留编辑源，更新为六圈路线
└── = practice-v3-6766-a-standard-{double-eight,obstacle,slalom,sprint}.traj
```

七个废弃模式共 216 行，七份旧资源共 398,816 字节。`PracticeAuto` 的 27 行中有现役行为。新入口沿用同级 `TuningOpModes` 的一个抽象基类和带注解子类写法。保留 `src/main/deploy/routes.svg` 的四项标线。用官方 Choreo 核对项目引用，移除旧项目或旧导出，不手改采样点。

原做法由 `Robot` 在扫描后裁菜单，仍需维护旧类、打包排除表、日志分支和脚本白名单。只去注解也会留下这些文件。建议直接消除旧入口，保留唯一的现役命令工厂。找“穿桩为什么不能启动”时，从 `utility/CourseOpModes` 到 `AutoFactory` 看场地和联盟，再到 `FollowTrajectory` 看实际退出原因。

|具体位置|删、改或保留的理由|
|---|---|
|[Robot.java](../../src/main/java/frc/robot/Robot.java) 的 `addAnnotatedOpModeClasses`|保留父类扫描、试调的场地、队号条件和短程、年度场地排除三桩。去掉按 11 个历史名字移除模式的逻辑。扫描早于 `Logger.start`，REPLAY 不用本机默认图裁掉源日志可能选择的现役 ID。|
|[AutoFactory.java](../../src/main/java/frc/robot/opmode/auto/AutoFactory.java) 和 [PracticeRoutes.java](../../src/main/java/frc/robot/opmode/auto/PracticeRoutes.java)|删 `ROUTES`、`includeLegacy`、旧 `hiddenAutos` 列表、`command("Hold")` 分支、`recordHold`、`Legacy`、`OPEN*`、`open` 档与限速分叉。完整练习图只预热四份标准文件，校验裸名、蓝方限制、缺件停车。删掉 Hold 不影响遥控锁轮。|
|`pathplanning/pathloader/ChoreoPathLoader.java`|删仓内没有调用的批量 `preload(Iterable)`。保留工厂实际逐条调用的 `load` 和三桩的 `loadWaypoints`，各自独立缓存。|
|`utility/CourseOpModes.java`、`utility/TuningOpModes.java`|四个正式 ID 是 `course-sprint`、`course-slalom`、`course-double-eight`、`practice-obstacle`。三个试调 ID 是 `tune-sprint`、`tune-slalom`、`tune-double-eight`。固定项禁用时预览，启动只调度本次命令，结束沿用 `RobotOpMode` 取消。普通项不带临时值。|
|`RobotContainer.java`、`AutoFactory.java`、`utility/CourseTuning{,Inputs}.java`|试调独占输入、窗口、回执和关闭。把 `readTuningInputs` 的资格判断移给 `CourseTuning`，容器只在原初始化、调度前和关闭时接线。`CourseTuning` 从工厂读取所选路线的有效默认约束。`TuningOpModes` 用同一预览和固定路线命令，明确调用 `forTrial`。`AutoFactory.command` 去掉 Hold 后可直接返回 `FollowTrajectory`，不用再包一层试调转发。只公开 Utility 需要的路线常量和读接口，不公开输入字段，不建新工厂或后台线程。|
|`commands/drive/FollowTrajectory.java`、`AutoFactory.first/next/rejectUnknown`、`superstructure/Superstructure.java`|保留公共首段、续段、过门回调、就绪、撤回、异常停车。`ExampleOpMode` 曾是唯一生产组合，但[独立的 A4 需求](../20261215-auto-readiness/spec.md)先于该示例，且[曾复现未知续段永久等待](../20261215-auto-readiness/report.md)。用测试中的短轨迹继续验，去掉示例名、Hold 特判及专属输出。|
|[build.gradle](../../build.gradle)|`omit` 及源码备份只需排除两项桌面动态模式，保留 Response 的独立排除和实车仅标准资源的 `stageDeploy`。删未读取的 `includeDesktopSupport`。保留 `practiceBuild` 的明确拒绝，不能让旧命令静默换包。|

## 2. 只保同版日志

|文件|去掉的兼容及必须保持的行为|对应的测试调整|
|---|---|---|
|[field/FieldAssembly.java](../../src/main/java/frc/robot/field/FieldAssembly.java)|删 `LEGACY`、缺表猜 2026 Welded、`schema=1`、`legacyPractice()`、仅由此产生的空定义分支和导航判断。普通及年度仍写 Field 2，短程写 Field 3，按 `LayoutId` 与 `Course` 校验。|`FieldStartupTest.requiresBothFieldsOrNeither` 改为缺表、缺一项、混版拒绝。年度换边、短程四标签和恢复原变换继续验。|
|`FieldAssembly.MapInputs/validate`、[FieldDefinition.navigation](../../src/main/java/frc/robot/field/FieldDefinition.java)|去掉地图版本 0 从本地补数据、−1 猜版本和早期可缺字段。现役地图要求版本 1、匹配、布局、原图、场地定义及正确换边。练习图用 resource，年度图用 wpilib。坏图禁用寻路。实车未开寻路，合法源可无地图，不读本机图冒充。|先改 `field/NavigationFixture.load/blockedApproach` 用完整同版输入。`FieldGridTest` 的读回、坏图、同形错图、短程目标、软桩缺项和无图分别命中目标原因，去裸 Welded 与旧 shortBounds/shortBraking 片段。避免缺版本提前失败造成假通过。|
|`CourseTuningInputs.fromLog`、`CourseTuning.update`|去掉全无协议和空 boot 时继续的旧分支。现役 `CourseTuningSchema=1`、源模式、队号、boot、原始修订号、请求和超长标记照常录回。无注册与无协议分开判断。|`CourseTuningTest` 移入 `opmode/utility`。`legacyReplayIgnoresAnAbsentProtocolButSchemaRequiresCompleteInputs` 改测当前缺表、缺项和未知版本拒绝。`replayOfRawInputsYieldsSameDecision` 补真实根元数据。49 → 40 次，另接手两项 FMS 和驾驶站检查，类内共 42 次。只减合法中间值和同一词法规则的 9 次重复，旧窗口残留、畸形确认和启动态竞争都是现役故障。|
|`subsystems/power/{PowerIO,PowerIOReal,PowerManager}.java`|原 REAL/SIM 都在设备读取前写 `version=1,present=true`。去这两个旧格式标记及跳过 evaluate、按电压单独解锁、绕开过流的分支。仍每拍处理 `connected`、备用电压、有效电机数、`MissingInputs` 和分级保护。|删 `PowerManagerTest.legacyLogsHaveNoFictitiousCurrentOrVoltageFault`。更新同类及 `RobotContainerTest` 假 IO。电流不齐不许恢复，双电压失效必须 CRITICAL。|
|`controls/{DriverIO,DriverIOGamepad}.java`、`drive/DriveChecks.java`|`robotRelative/resetForward` 仍记录 LB 与 Start，供整车判读。保留原始输入，不复活旧驾驶功能，不做新旧双写。|`DriverIOGamepadTest.previousLogsDefaultToReleasedAndNewLogsRoundTrip` 改为本版按下再松开往返。保留 `RobotContainerTest.startAndLeftBumperNeverRotateTheFieldOrInterruptTheDriver`。|
|`lib/hardware/ctre/TalonFXPower.java`、`subsystems/drive/{DriveIO,DrivePoseEstimator}.java`、`subsystems/vision/`、`pathplanning/RoutePlanner.java`|保留电机缺测、时间有效性、曝光历史、空帧清空及候选编号。它们保护的是这次运行中的断连、迟到和过期数据。|保留 `TalonFXPowerTest`、`DriveControlTest`、`VisionFrameTest` 和真实搜索回归，不因注释提到旧日志而降级。|
|`field/FieldTransforms.java`|删 `shouldSwitch`。只有 `FieldTest.hysteresisOnlySwitchesBeyondMargin` 调用。[原设计 D1](../20261215-drive-assist/spec.md)允许多目标出现时再引入。|撤对应一例。按下锁定目标、换边、退出与接近轴仍测。|

### 同版日志的边界

- `Robot.addAnnotatedOpModeClasses` 在父类构造时运行，先于 `Logger.start()`。REPLAY 先保留全部现役入口，避免本地默认选图误裁三桩或试调。`FieldAssembly.start` 从日志恢复场地后，`Robot.restoreMenu` 按源布局、试调身份、来源模式与队号收窄并发布菜单。实车源额外排除动态寻路和三项 Response。实车包只用 `ResponseOpModes` 的编译期常量，不带桌面类。最后由框架解析源 `DriverStation/OpModeId`。删除的是旧名称兼容，保留现役 ID 的模式区分、无效选择、断连与清空。
- `FieldDefinition.navigation` 继续允许年度、短程及不具备三桩数据的合法单目标。缺软桩、边界或切向时禁止三桩，不得借本地几何补齐。当前 `Map.Version=1`、`Field.Schema=2/3`、试调 `Schema=1` 属于不同表。只移除过时的 `Field.Schema=1`。当版 SIM 读图或编辑点失败的错误文本要能原样驱动拒绝。实车未加载导航、试调未注册、设备本拍断线各自仍是合法输入状态。
- `CourseTuningInputs.start/read` 对不注册的当前场地仍写身份和请求字段。当前根元数据与子表都要保留，回放用同一个输入对象读多拍。`PowerManager` 撤 `version/present` 后，继续按记录的两路电压和各电机新鲜度判断。缺电流不能靠电压单独恢复，两路电压都失效进入 CRITICAL，限流不接管速度与停车命令，缺失输入不能沿用健康值。`DriverIOGamepadTest` 复用同一个读端先读按下再读松开，不能只构造默认对象。
- 保留 `Pathfinding/Map`、`Pathfinding/Editor/practice-three-post` 的 Source/Error 及 `Pathfinding/Inputs` 的原始点、错误、Request/Interval。`RoutePlanner.readInputs` 的区间编号用于识别错窗口，与历史菜单 ID 无关。`ChoreoPathLoader.loadWaypoints` 在回放只读源输入。固定训练仍用该版打包的标准轨迹，不能借当前编辑文件重造三桩。按 [T3](test-plan.md#t3--同版日志与损坏输入fr-002006007008) 验证。

## 3. 整车场景与普通测试一起迁

|文件或入口|删留方法和验证条件|
|---|---|
|[SimScenario.java](../../src/simtest/java/frc/robot/SimScenario.java)、`auto/{AutoScenarios,AutoChecks}.java`|撤 `example`、`example-cancel`、`straight`、`arc`、`arena-straight`，去 `fullRoute`、`example`、`cancelExample`、旧端点和示例电梯判读。`arena-drive` 并入 `teleop`。保留 `returnTo` 给寻路与重开，`complete/finish` 给 `practice-obstacle`，`cancel/checkSettled` 给训练与试调。|
|`power/{PowerScenario,PowerChecks,BatteryChecks}.java`、`auto/AutoChecks.java`|`disable` 并入 `arena-power-cycle -Pcourse=sprint`，首段选 Utility。默认摆位验跨启动连续放电，再用 `-Dfrc.sim.pose=2,1.2,0` 触发独立偏置验证。偏置组先断言重置前真值距目标至少 0.10 m，避免旧检查直接返回。第一拍只重置估计，检查前后曝光、四轮转子和航向、电量、取消后停稳、再加速。新起点沿 X 仍为 2 m，保留真实前进量判断。两个输入都必跑才可并。|
|`drive/ArenaChecks.blocked` → `course/CourseChecks.blocked`|`arena-blocked` 并入 `course-blocked -Pcourse=sprint`。墙面 x 从 3.15 变 5 m，全程车心距墙严格大于 0.42 m，即 2.73 和 4.58 两个原边界等价。先启动再撞指定 Block，查正冲量、TIMEOUT 或 FAULT、Idle，不能只看最后一拍。|
|`auto/AutoScenarios.restart`、`drive/ArenaChecks.returnedToStart`|迁 `restart -Pcourse=slalom`。中途须有转角和位移，手动回到 (1,5,0°)，再走全程。用相对位移、手柄与连续真值查确实开回，保留 3 cm、1.5°、速度 <0.1 m/s 和重启后完整停稳窗。使用现役 `CourseScenarios.drive` 的路线时长预算，控制器超时不变。|
|`auto/AutoScenarios.vision`、`vision/{VisionChecks,OpticsChecks}.java`|`arena-vision -Pcourse=sprint` 用同一现役折返重复 nominal、offset、reverse。保留 2.5 秒预热、正常供电、曝光真值、分位误差、错误精定位时长和停车窗。按新路线独立给终点 (2,1,0°)，旧直线结果不能横比。|
|`course/{PathfindScenarios,PathfindChecks}.java`|`menu` 去掉旧 Auto/course-slalom 专用恢复。保留无效 ID、0、短程或年度三桩不符、重连及清空。`complete/auto` 在完整练习场改为 Utility 折返 ↔ 动态目标，仍查预览互清、无调度、无运动。年度和短程直接走动态入口，不能强加载固定路线。|
|`course/{CourseScenarios,CourseChecks,TuningChecks}.java`|删 `mode/option/expectedMode/reference` 中的旧档和旧 ID 路径。保持 `course-*`、`practice-obstacle`、`tune-*` 的实际选择与被跟随路线分开核对。预热后仍查路线、定位、阶段、交还和拒绝。|
|`opmode/auto/{PracticeRoutesTest,AutoFactoryTest}.java`、`RobotContainerTest.java`|删隐藏名单和旧文件选择两例。双档例只撤旧档部分，现役断言合回预热。真实注册与三桩适用条件由 `pathfind-menu` 查。四项预热不再分运行模式，单一入口核四条标准文件和上限。两项试调资格与 FMS 中断测试随试调移至 `utility`，沿用实际调度和 IO，不能为测试公开内部状态。`invalidStartsDoNotMoveOrReset`、`invalidContinuationStopsBeforeFirstReset` 去 Hold，保留未知名、缺件、零续行与停车。`autonomousReservesDriveAndUtilityNeverRunsTeleopOutputs` 用有合法输入的动态 Auto 验占用与切模式。|
|`course/CourseAssetTest.java`、`pathplanning/RoutePlannerTest.java`|`exportsUseActualFollowerAndHaveClearance` 三科都跑，只去 open 内循环。`fixedAndEditedPathsCacheSeparatelyInEitherOrder` 换同名含编辑点和已求解样本的最小测试数据，仍查两种读取顺序。三桩文件在 main 有 8 个编辑点，PR30 r5 有 16 个，二者都没有已求解采样，不能拿它顶替双用途夹具。`src/test/fixtures/choreo/cache-fixture.traj` 只由根 Gradle 的 `stageTestFiles` 与必要的场地输入同步到 `build/test-work`，不写生产部署目录。带事件的标准文件不能当无事件编辑点读，也不把生产示例留给夹具。|

## 4. 全仓其余取舍

|位置|建议与依据|
|---|---|
|[world/WorldOptions.java](../../simulation/robots/combat-a/java/combata/world/WorldOptions.java)、`WorldAssembly.java`、`simulation/fields/practice/Practice.java`|撤 `DRIVE/STRAIGHT/BLOCKED` 旧专用分支与第一堵临时墙。保留训练场直道区域 `Practice.STRAIGHT`。重开只接穿桩，放电与视觉只接折返，按 `PracticeStart` 摆车。VISION 仍保留光学条件，不能直接套用会吃掉光学条件的通用解析。同步 `WorldOptionsTest.softConesAndTemporaryBlocksHaveDifferentFootprints` 和 `ImpactCarTest` 的场地构造。|
|`WorldOptions.Tires.parse`、`drive/ArenaChecks.grip`|撤未引用的 `Tires.NEW` 与 `slick/worn` 别名。等效输入分别为 `-PwheelGrip=0.5` 和 `-PwheelWearMm=1.016`（本版名义半径 50.8 mm）。按显式输入选检查，仍查摩擦系数、峰值滑速 >0.25、轮程差 >0.02、半径 ×0.98 和 `checkWear`。重车、弱电、半电与 WPILib 对照保留。|
|[gradle/simtest.gradle](../../gradle/simtest.gradle)、`WorldOptionsTest`|删 `frc.sim.legacyAutos` 注入与清除、`pace/trial` 转发与旧分支。旧参数 `pace/trial/defender` 在边界明确拒绝，防静默改跑别项。删 `courseOnlyPlacesTheVehicle`，显式摆位仍有短程与整车覆盖。`opticalChangesAreConfinedToTheirTrial` 分开测 VISION/OPTICS，不能带非法 trial 导致错条件也通过。|
|`simulation/core`、`devices`、`robots/combat-a`|保留 `HardStopSim` 机构模板、`example/Passage.java` 独立库消费者、`PowerBus`、`PhoenixSwerve`、`PhotonCameraRig`、`ImpactCar/ImpactDrive` 的侧撞和推坡。固定碰撞车不做防守决策。`MujocoWorld.Point` 运算和 `checkFootprint` 可变参数缺仓内调用证据，但属库接口，未认定废弃。保留开局重叠拒绝及原生摩擦互斥。|
|`simulation/fields/{crescendo,reefscape,rebuilt,seasons}`、`src/main/navigation/{2024,2025,2026}`、`src/main/resources/frc/robot/field/*.properties`|每年都有现役标签、通道、实体与寻路双入口。保留 `SeasonGeometryTest`、`FieldGridTest` 和年度整车。旧 Welded 兜底与显式选 2026 是两条调用。|
|[scripts/sim](../../scripts/sim/README.md)|保留 `common`、`wpilib2027`、`tests/sim/SimDriver2027Test.java`。八项全部保留。其他用例没验证斜向位和松开。`utilityAndLegacyAutoWithTheSameNameHaveIndependentIds` 用自造 Calibrate 验跨模式选择，改名去 Legacy，仍拒绝过期或错选。`wpilib2026/{DriveExample,SimDriver2026}.java` 是可独立移植的驱动，2027 不编译，删它省 0 次。|
|`scripts/{tune_course,course_score,wpilog_query,generate_swerve}.py`|保留现行申请、计分、同版日志解码和生成。清掉旧档可选说明，仍拒绝不合规来源。改生成脚本 v2 旧注释。保留 `generation/ctre`、`vendordeps`、工具链版本及独立 Python 环境。|
|`dashboards/advantagescope`、`.vscode`|`auto.json` 的 `Auto/ElapsedSeconds` 已无生产写端，换 `Auto/Phase`。用 27.0.0-beta-2 原生保存和重新导入，说明这是可停顿的轨迹进度秒数。去 README 的旧日志引导。保留 `historical.json` 无模型视图、训练场及 1778 九件套。`launch.json` 只改旧设备显示名，`settings.json` 去未依赖的 JUnit 4 与 Mockito 补全，保留 JNI。|
|`.github/workflows/ci.yml`、`.agents/skills`|无旧 Auto 专用 job。保留实车权限、观测、生成与故障流程。CI 去两次执行 passage 的重复调用，不减检查。|

### 普通测试删到哪里

|文件|取舍与剩余职责|
|---|---|
|`src/test/java/frc/robot/robotstate/HealthStateTest.java`、`src/test/java/frc/robot/subsystems/power/PowerConfigTest.java`、`src/test/java/wpilib/BatterySimTest.java`|删除这三个文件。相机和定位恢复后还有电梯故障的情形在容器中验证，A/B 固定配电身份进 S1 实读，电池公式由物理库和电梯双控各守一端。测试支持类仍被其他用例使用的保留。|
|`opmode/auto/AutoFactoryTest.java` 23 → 15|删 6 个测试内示例分支，另 2 个与真实注册和无效启动共用输入。保留真实调度器的首续段、不连续与等待中漂移、抢占、超时、未知续段、门回调和机构先到仍不得跳过卡门。迁走的试调两项仍算在这 15 个里。|
|`commands/drive/{CharacterizeDriveTest,DriveResponseTest}.java` 25 → 13|减轴向、符号和退出条件的交叉排列，保留两种波形、两个轴、两个方向、退出当拍零新写入和 3 种反馈故障路径。生产 8 个辨识入口及 3 个响应动作不变。|
|`robotstate/GamePieceStateTest.java` 10 → 6，`PoseStateTest.java` 8 → 4|保留实际坐标、分键、更新、事件、时效和日志，保留 `GamePieceStateFixture` 两个进程 300 拍的字节对照，避免只靠自回放证明几何正确。|
|`subsystems/vision/photon/PhotonFrameAdapterTest.java` 25 → 22|撤重复的普通约束解、PnP 回退和回调细节。缺内参、缺畸变、仅 3 个角点、最低歧义与同分 ID、缺曝光航向均为 A。保留错误输入、独立航向、曝光历史与跨角。`VisionTest` 核双机送帧，`DrivePoseEstimatorTest` 独立验第二次实际修正，两者都是 A。|
|`simulation/core/src/test/java/org/frcsim/` 74 → 54|沿用 `PhysicsLoop.STEP=0.001`。只在专门的收敛试验和独立对照台架保留对应双步长。撤历史敏感性扫描，保留反向过坡、磨损跨零、偏置承重、卡住与脱困。|

上述分组按原文件计数。具体以[逐方法清单](research.md#普通用例逐个去向)为准。清理后去掉失去所有调用的测试辅助函数、常量与 import。保留独立库和原生测试入口，不增加“测试本身的单测”。

## 5. CI 与日常命令

- 根 `build.gradle` 复用两个现有 `test` 任务，只给 B 的原生对照方法和 C 的 98 个专项方法标 JUnit `@Tag`。保留物理库独立构建，无项目专用扫描器。A 不标记，驾驶站的 8 项和整车独立执行。
- 默认全量。`required` 排除 B 与未选择的 C，支持 `-Pspecial=drive,course` 等[七组](test-plan.md#普通专项如何选择)。`withSpecial` 排除 B，`special` 只取 C，`advisory` 只取物理库 B。不认识的档、空组或错误组合抛错。
- [.github/workflows/ci.yml](../../.github/workflows/ci.yml) 对 main 的 PR、push 和手动执行一律跑 A+C，不根据路径猜测业务影响。`checks` 执行 `build :simChecks -PtestTier=withSpecial --continue`，含格式、打包、物理与独立 `passage`。`teleop` 单独准备，关流保留相机观测。两者在不同 Ubuntu 26.04 x64 runner 同时跑。原 `Build and test` 通过 `always()` 收集两个结果，两个都为 success 才放行。
- 沿用 Temurin 25、只读权限、固定 action 版本、同 PR 取消旧任务和 15 分钟限制。失败保留根工程与物理库的 XML、HTML 或对应隐藏整车目录 7 天。GitHub 实际检查、并发等待和分支保护与本地验证分开。
- [.github/workflows/extended.yml](../../.github/workflows/extended.yml) 手动并列跑 B 的独立原生摩擦台架、`arena-north` 和 `arena-tour`。各分支单独报错，不互相取消。相关业务变更仍要补验。C 整车随[实际变更](test-plan.md)触发，机器人试调走现有双进程客户端。真实故障回归始终保留。
- 原方案允许纯说明缩小为 A。实际采用不做例外的版本，省去跨提交差异、改名、删除、符号链接和路径截断导致的漏跑。

## 6. 下一次从哪里改

按[软件设计](../../docs/guidance/software-design.md)和[代码风格](../../docs/guidance/code-style.md)，入口、数据和检查放回各自负责人。找新固定项目从 `utility/CourseOpModes` 到 `PracticeRoutes`，不再给 `Robot` 添隐藏名单。增加年度地图从 `FieldDefinition`、对应资源、`SeasonGeometry` 和场地测试进入，试调与驾驶站协议不动。保留既有主线程顺序，使用官方 Gradle、JUnit、AdvantageKit，不增加中间调度层。

|需求|长期入口及同步项|复核|
|---|---|---|
|FR-001、002、006|`AGENTS.md`、`README.md`、`ARCHITECTURE.md`、`pathplanning/AGENTS.md`、`robotstate/AGENTS.md`、`src/main/deploy/README.md`。替换旧菜单、示例命令和固定路线入口。|T1–T3|
|FR-003、004、005|`docs/guidance/{development,acceptance}.md` 维护必跑命令和专项触发，`docs/reference/verification-scenarios.md` 维护场景参数和判据。|T1、T4、T6|
|FR-007、008|`docs/reference/{logging,coordinates-config}.md`、`simulation/fields/practice/README.md`、`dashboards/advantagescope/README.md` 和指向旧命令的 `docs/guidance/{workspace-setup,ctre-integration,code-style,calibration}.md`。清旧字段承诺及参数，核生成与显示入口。历史 spec 原样保留。|T2、T3、T5|

## 7. 三桩与 PR30 的整合边界

[PR30](https://github.com/yuhao1118/frc-2027/pull/30) 的 [r5 要求](https://github.com/yuhao1118/frc-2027/blob/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60/specs/20261226-route-speed-planning/spec.md)已把六圈纳入原三桩。[对方报告](https://github.com/yuhao1118/frc-2027/blob/0dd3ebd71c964c5df4457b051cb0f871eb1dcf60/specs/20261226-route-speed-planning/report.md)记录 564 次普通测试、32 局整车、4 份回放及最终 5 局三桩通过。2025 自动首轮同步 12.807 ms 超时，后两次通过。五局三桩整车有 5 拍超过 10 ms。以上均是对方分支的历史证据，联合结果待测。

|交界处|整合时如何取舍|
|---|---|
|`PracticeThreePostOpMode → AutoFactory.threePost → PracticeRoutes.threePost → PathfindToPose → RoutePlanner`|保留现有自动入口、真实起位和预览。`PracticeRoutes` 只去旧档和旧选择，留 r5 的 16 个切向、排除格和线段净距。`practice-three-post.traj` 与 `src/main/resources/frc/robot/field/practice.properties` 同步打包，缺项或错配须拒绝。|
|`ChoreoPathLoader`、`RouteTrajectoryGenerator`、`GatedTrajectoryFollower`、`TrajectoryConstants`|保留编辑源的整圈数、Goal 规划、轨迹约束、整段验障回退、交付当拍停车和下一拍跟随。按 `PathfindChecks.threePost` 的 r5 判据验 15 个通过门、1 个停车门和 2160°。main 的八门与第 2、4、6 门定向属于旧动作，不同时套用。净距、计时和停车阈值不动。|
|`PathfindChecks`、`PathfindScenarios`、`PracticeRoutesTest`、`RoutePlannerTest`、`ChoreoPathLoaderTest`、`PathfindToPoseTest`|保留 r5 的三桩判读、单目标、取消及新增反例。改菜单与旧 `straight` 夹具时只替换旧依赖。不整文件覆盖。保留 [T7](test-plan.md#t7--同一候选联合验收fr-009) 所列五个新增方法为 A。|
|`README.md`、部署说明、`pathplanning/AGENTS.md`、`logging.md`、`verification-scenarios.md`|沿用 r5 的十六门日志与帧序说明，删除旧 Auto 示例和旧八门的兼容承诺。旧八门样本留在历史报告，同版录回用整合后自己生成的输入。`extraTurns=0` 是合法现役输入，不能一并删。|

## 8. 实时路径与当前执行段

从 [PathfindToPose.run](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java#L272) 开始。每列回答同一个问题。近目标当场拿到计划，需要等待的两条路线由 [pollPlan](../../src/main/java/frc/robot/pathplanning/RoutePlanner.java#L319) 每拍推进。

| 任务 | 启动 | 推进 | 建轨 | 交付 |
| --- | --- | --- | --- | --- |
| 近目标纠偏 | startNearbyGoal | 当场返回 | 直接跟随固定目标 | Plan.nearbyGoal |
| 实时单目标 | startLiveGoal | pollLiveGoal | generateLiveTrajectory | Plan.liveGoal |
| 带门多点 | startSegmentGoal | RouteDraft.pollSegmentGoal | generateSegmentTrajectory | Plan.segmentGoal |

单目标由命令选定位置和朝向。规划器在提交搜索时冻结目标，接收、建轨和复核沿用该目标。预热传自己的直线终点。地图只负责通行判断。仅 SIM 复用原 LocalADStar 线程，主线程在 readInputs 接收候选，REPLAY 恢复同一窗口的原始点。保留一次刷新、拒绝原因与超时。

多点从实测位姿开始，每拍连接一个门。直连失败才提交绕障。全部接入后，preflightSegments 预检所有停车段，只交付首段。命令用 `activePlan.crossingGateForward(task, passed - offset, fieldVelocity)` 检查请求身份、段内序号和实测速向。通过后才推进全程计数。停车门可以等待动作，之后从实测位姿重建余段。命令负责总时限、动作撤销和退出停车。

### 为什么用两个嵌套类

**跨拍数据随请求结束。** 只改方法名会把多点的门序、切向和采样点留在规划器上，单目标和取消也要关注这些字段。[RouteDraft](../../src/main/java/frc/robot/pathplanning/RoutePlanner.java#L372) 集中管理它们。新请求、停车后续段或取消时释放旧草稿。当前 Plan 持有本段的方向快照、独立跟随器、预览与时长，跟随期间无需回查草稿。

**速度计算只活一次。** [生成器](../../src/main/java/frc/robot/pathplanning/RouteTrajectoryGenerator.java#L38)只接收配置、几何和本次运动条件，预热与正式请求共用。单目标先按弧长等距采样、对称平均，逐段检查原图。任一段退化或碰障就整条退回已验折线。多点保留编辑几何与区间约束。

```java
return new TrajectoryPipeline(points, velocity, goal.getRotation())
    .limitForBrakingAndTurns()
    .limitForAcceleration()
    .reduceSpeedPeaks()
    .generate(start.getRotation());
```

这条链共享一次建轨的点列、初速与曲率。多点只调用第一步和最后一步。两种流程都在入口写出固定顺序，省去动态注册和逐阶段复制。PathPlanner 负责定时，RoutePlanner 复核整轨，Drive 保留最终离散化和轮力。

### 文件与职责

| 相对 src 的文件 | 改动与阅读入口 |
| --- | --- |
| main/java/frc/robot/commands/drive/PathfindToPose.java | 修改。选择目标、等待计划与动作、跟随和退出。 |
| main/java/frc/robot/pathplanning/RoutePlanner.java | 修改。请求、候选检查、拼接、预检和 Plan 静态工厂。 |
| 同目录 RouteTrajectoryGenerator.java | 新增。单次几何与速度计算，独立于跨拍状态。 |
| 同目录 TrajectoryConstants.java | 修改。分开物理能力与单目标参考的纠偏余量。 |
| 同目录 GatedTrajectoryFollower.java | 修改。复用 Gate.finalStop，保留每拍门控和反馈。 |
| 同目录 AGENTS.md | 修改。说明目标、建轨与当前段的归属。 |
| test/java/frc/robot/pathplanning/RoutePlannerTest.java | 修改。目标独立、候选消费、双弯与碰障、段范围和请求身份。 |
| test/java/frc/robot/commands/drive/PathfindToPoseTest.java | 修改。跨停车段的动作、方向和序号。 |

下次换目标从命令看起，调整弯道速度只需看生成器与上限来源。改过门动作顺序时沿命令的 passGate 和 waitForGateAction 查，点列生成与输入日志应保持不变。

### r5 在原三桩练习中连续转六圈

保留原 OpMode、正常入口和地图，沿用[独立试验](research.md)的 16 门切向和 2.22 m/s 路线约束。沿用实测接入和先预检再执行的生命周期。三桩的桩位与过门方向只在场地参数、编辑文件和练习装配中决定。通用规划器无需知道路线名、圈数或坐标。

- 原位修改 src/main/deploy/choreo/practice-three-post.traj、src/main/resources/frc/robot/field/practice.properties。opmode/auto/PracticeRoutes.java 按已记录的切向表核对门数，PracticeThreePostOpMode.java 的运行入口不变。
- pathplanning/pathloader/ChoreoPathLoader.java 从原始编辑值读取展开角，RoutePlanner.Point 另存整圈数。未指定整圈沿用原逻辑，非停车点拒绝整圈。原图、切向表和编辑源仍由原生回放恢复。
- RouteTrajectoryGenerator.java 将 WPILib 梯形角速度与原生平移对齐，按组合轮速检查各节点。Plan.segmentGoal 使用同一时相连续采样车头与角速度，沿用原门、取消、定位失效与停车。单目标流水线不变。
- 复用同名测试、course/PathfindChecks.java 的独立物理验收与原始回放。同步 README、部署说明、标准场景及日志说明。正式截图进入本目录，原速视频与原始日志独立保存。

原 r5 首批 5 次有两次首段交付超过原同步时限。SIM 启动时用同一条 24 m 合成直线预热单目标和带一圈自转的分段建轨，覆盖接近长路线的样本量，不向地图提交搜索或向底盘发送请求。仅做这一步仍有超期。若把整圈段暂存在草稿中再交付，会让交付时的位姿落后一拍。最终在建轨当拍完成全部预检并交付，计划携带本段是否多圈的信息，命令在本拍保持停车，下一拍先复核定位、通行和总时限，再首次跟随。普通段和单目标时序不变。计时包含两拍，交付时轨迹首点须和当拍位姿严格相等。
