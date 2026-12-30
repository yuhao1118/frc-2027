# 从一次曝光到一次换路

[评审范围](spec.md) · [版本和测距依据](research.md) · [怎样验证](test-plan.md)

## 1. 先看一个周期

```text
MuJoCo 同一物理步的本车与 ImpactCar
  → InstalledCameras → ExposureCamera.process → PhotonCameraSim.process → NT
  → PhotonCamera.getAllUnreadResults()  每台设备只读一次
  → VisionIOPhotonVision → VisionIOGroup → Logger.processInputs("Vision/Frames")
                                            ↑ REPLAY 从这里恢复
  → Vision.updateInputs() 统一协调
    ① AprilTagDetectionFrame → AprilTagDetector.update → Drive 融合
    ② Drive.publishState → PoseState
    ③ RobotDetectionFrame + 曝光时刻的 PoseState → RobotDetector.update → ObstacleState
  → 每次调度前 PathPlannerBridge → 本场 GridPathfinder.setDynamicObstacles
  → PathPlannerCommands.pathfindToPose → 原生 Motion.tick 选路跟随 → Drive.runSetpoint
```

[RobotContainer.beforeScheduler](../../src/main/java/frc/robot/RobotContainer.java) 只负责接线和先后顺序。每拍只调用一次视觉入口，随后照常检查配电、灯和定位。

```java
drive.readInputs();
vision.updateInputs();
pathPlanner.updateDynamicObstacles();
```

两个检测器都是 `subsystems/vision/` 的包内类。两次 `update` 使用同一批已记录的输入和同一个时间，分别交付自己的结果。`Vision.java` 的周期入口如下。

```java
public void updateInputs() {
  io.updateInputs(inputs);
  Logger.processInputs("Vision/Frames", inputs);
  recordConnections();

  double now = clock.getAsDouble();
  aprilTagDetector.update(inputs, now);
  drive.publishState();
  robotDetector.update(inputs, now);
}
```

- `Vision` 管 IO、记录、逐相机连接状态和调用顺序。将容器里原有的 `drive.publishState()` 移到两次 `update` 之间。即使没有新标签、所有帧被拒或未装车辆镜头，也要由 Drive 正常发布一次本拍位姿。容器不再重复发布，`resetPose` 的即时发布不变。保留 `disconnectedCameras()`，关闭时释放检测器告警和相机 IO。
- `AprilTagDetector` 接手 [Vision.java](../../src/main/java/frc/robot/subsystems/vision/Vision.java) 的 `recordTagPoses`、`filterFrames`、`rejection` 和 `publishByCaptureTime`。保留按曝光时间和相机名排序、逐相机去重、拒绝原因、同曝光成组交付和标签显示。只用最近 0.5 s 是否发布过合格标签观测更新 `Vision/Healthy` 和告警。标签位姿求解仍在各厂商适配器，融合归 Drive。
- `RobotDetector.update` 筛选车辆帧，按曝光时刻查 `poseState.getPoseAt`，完成测距、场地投影和过期判断，最后调用一次 `obstacleState.accept(snapshot)`。没有新帧仍检查有效期，无可用结果就交付空快照。它不送定位观测。
- `RobotContainer.create` 创建同一份 `PoseState` 和 `ObstacleState` 供视觉与导航使用。通过 `VisionAssembly` 在构造时把 `drive::addVisionObservation` 交给 `AprilTagDetector`，把两个状态交给 `RobotDetector`。每拍只传输入与时间。两个检测器各自去重，不读 NT，不调用规划器，也无需共同接口。

## 2. 第二辆车怎样进入相机

- 训练场在 `pathfind-auto` 下加 `-Pcondition=avoid`。沿用 `WorldOptions.impactTrial()` 和 `WorldAssembly.build`，给 `ImpactCar.Trial` 加一条独立的定时动作。两车用同一 `world.step()`，对方有自己的轮子、电池和碰撞体。只改变初始摆位和速度请求，不写车身位姿。无检测源的 `crossing` 仍验证撞后恢复。按本车通过横穿线的实测时间差，将试验车驱动窗口整体提前 0.4 s，保持两车摆位、试验车速度和驱动时长不变。
- 增加可选的 PhotonVision 检测相机角色，训练时追加 `robot-front`，机位初值为车心前 0.25 m、高 0.50 m，水平朝前。沿用 960×720、30 FPS、60 ms 平均延迟和原种子分配。只在新工况装配，原三台的顺序、名称、噪声和视频开关不变。由桌面启动端根据已验证的选项选择是否装这台镜头，机器人装配只认设备配置。实车默认不装，明确配置后读取相同的 PhotonVision 物体检测管线，不在运行中切换标签管线。
- `CombatASimulation.beforeInputs` 取 `current.last()`。本车用 `last.pose()`，另一辆用 `PhysicsLoop.Sample.pose(last.impact().car())`。在模拟设备层按与官方本车历史相同的单调时钟，在调用 `VisionSystemSim.update` 前记录同批对方姿态。只为运动目标使用 WPILib `TimeInterpolatableBuffer<Pose3d>`，覆盖相机延迟，核对首末样本范围。无需自写插值器、曝光调度或延迟队列。
- 复用 [ExposureCamera.process](../../simulation/devices/photonvision/ExposureCamera.java) 已求得的 `projectedAt`。仅检测镜头从这份历史取同曝光的对方姿态，将原点沿车体 Z 轴抬到保险杠中高，用实体 `bumper.length()/width()/thickness()` 建 `TargetModel`。用四参数 `VisionTargetSim(pose, model, classId, confidence)`，明确浮点置信度。检测镜头给 `super.process` 的列表只含物体，遮挡、缺样或越界时给空列表。标签镜头仍只看标签。不把当前对方位置塞进所有镜头的共享目标集合。
- 只在检测镜头的 `SimCameraProperties` 中让 `getPixelRot` 调用官方 `getCorrectedPixelRot`，匹配实车离轴俯仰定义。保留官方像素噪声、视场、角点、时间戳和 NT 发布。不改厂商包，不写 `PhotonPipelineResult`。模拟类别 0 和置信度 0.9 为合成输入，仅说明链路可用。实车类别由实际模型确定。
- 模拟器没有完整的场地遮挡和神经网络。选用无遮挡的平面路段。测试单列 `ProjectedAt` 与相机 `ReportedAt` 的差，车端始终使用上报曝光时间。

## 3. 记录、投影、失效

**每台相机一条读取链。** `VisionAssembly` 复用 `PhotonPort` 和真实读端。`VisionConfig` 用可选检测配置指定一台专用 PhotonVision 镜头，未配置的相机保持原角色。按相机职责在 `VisionIOPhotonVision` 同一批、同一 32 帧上限内分流。标签照旧进入 `PhotonFrameAdapter`。物体镜头仅交付非 fiducial 检测，空帧也保留时间。物体和无解帧不改变标签数、单标签资格、`Vision/Healthy` 或定位许可。相机在线状态仍来自同一设备。

| 位置 | 记录内容 |
| --- | --- |
| `Vision/RobotCamera` 启动输入 | 按 `FieldAssembly` 模式一次记录和恢复启用状态、逻辑名、标称 `robotToCamera`、车型类别、置信度下限、目标高度和有效距离。仅一台可选检测源。回放不猜 A/B 外参，不读模拟开关。 |
| `Vision/Frames/Measurements` | `AprilTagDetectionFrame[]` 沿用标签帧的字段、顺序和 144 字节布局，保留日志键与 `Methods` 对应关系。Java 文件和 record 同步改名，更新 WPILOG 结构类型名、Python 查询注册和同版回放测试，不承诺旧类型名的日志兼容。 |
| `Vision/Frames/RobotDetections` | `RobotDetectionFrame[]` 记录相机索引、序号、曝光和发布秒、同步年龄、类别、置信度、yaw/pitch 度。按固定长度记录展平，同一曝光的多个框用同一相机索引、序号和曝光时间，整组处理。空帧记无目标类别 −1，无新帧为空数组。`VisionIOGroup` 对两种帧按相机数偏移索引。 |
| `RobotState/Obstacles/Centers`、`CaptureTime` | 同次有效曝光的不可变场地中心列表和曝光秒。无有效结果发布空数组和无效时刻。 |
| `Pathfinding/DynamicObstacles` | 实际提交的两角点，按每框最小角、最大角平铺成 `Translation2d[]`，清除时记空。停车沿用 `ResolvedGoal`、`Stage`、`Reason`、`Result`。 |

**只复用一份本车历史。** `Drive.publishState` 在发布快照时把已有 `poseEstimator::samplePose` 作为只读查询交给 `PoseState`。增加 `PoseState.getPoseAt(captureTime)`，限主线程、发布之后使用。沿用估计器已有的 1.5 s 历史、超界拒绝和 reset 清空，限制到已发布的最新采样。没有历史的快照返回空。它是当时记录的估计，后到的视觉修正不会回填旧样本。不从 Drive 开放新位姿 getter，不复制历史，不用负时间 `predict` 或收帧时位置补洞。

**测距只接受匹配的几何定义。** 第一版在平地使用水平、无横滚的相机和已知中高的整圈保险杠类别。检测框对准中心。由车端标称配置给出高度，不从模拟碰撞体取。计算如下，角度先转换为弧度。

```text
distance    = PhotonUtils.calculateDistanceToTargetMeters(cameraHeight, bumperHeight, 0, pitch)
cameraDelta = PhotonUtils.estimateCameraToTargetTranslation(distance, Rotation2d.fromDegrees(-yawDeg))
fieldCamera = new Pose3d(poseAtCapture).transformBy(robotToCamera).toPose2d()
center      = fieldCamera.getTranslation().plus(cameraDelta.rotateBy(fieldCamera.getRotation()))
```

这里的 `bumperHeight` 指离地中高 0.1143 m。yaw 右正转为左正，pitch 上正。车体和镜头偏置各乘一次，场心坐标不按联盟翻转。检查相机身份、连接、帧时序、有限数值、类别、置信度、视线朝向、距离和场界。水平镜头看低目标时，目标俯仰为负。几何边界用 `FieldGeometry.contains`。近水平、负距离、超量程和无历史均不外推。这些阈值只用于检测源。训练初值为置信度至少 0.5、平面距离 1–5 m，参数依据与局限见[调研](research.md)。

**单次遍历。** 只保留最新一次合格曝光的全部有效框，不另分组或逐帧写判断日志。无新帧、重复、乱序、空帧和无效框不续期。按曝光时间保留至 150 ms，断连、精定位丢失或重置后缺少历史时清空。每拍发布一次。调度阶段重置会在下一拍视觉更新后反映到全场。

## 4. 谁拥有障碍，谁改地图

**采用 `robotstate/ObstacleState`。** `RobotDetector` 管观测质量和有效期，每拍向状态交付一份结果。状态只保存最新的不可变快照并记录，读取不做 IO 或推进时间。规划读取这份场地估计。状态里没有相机句柄、MuJoCo 对象、导航格或 PathPlanner 类型。保留目标中心和曝光时间，车身膨胀策略只在导航端。场地布局和原图已归 `field/`，不加总括的 `FieldState`。`GamePieceState` 在调度后更新，适合显示挂点道具，不能及时供本拍导航。

**主循环持续刷新全场动态层。** `PathPlannerBridge` 接收状态并将中心转换为 `List<Pair<Translation2d, Translation2d>>`，使用 `org.wpilib.util.Pair`。每个框的对角点为 `center ± (h,h)`。地图描述的是本车车心禁区。两辆 0.913872 m 方车未知相对朝向，各取外接半径 0.646205 m。建议训练初值如下。

```text
h = 本车半径 + 对方半径 + 既有净距 + 投影误差预算 + 观测期间位移预算
  ≈ 0.646205 + 0.646205 + 0.05 + 0.30 + 1.0 × 0.15 = 1.79241 m
```

1.0 m/s 是本次低速横移假设，0.30 m 需要用有效帧验证。控制侧采用标称尺寸和训练假设，实际仿真尺寸独立供成像和验收。车宽、误差或速度未知时这个框没有通用安全保证。不从图上再取一次静态外扩，不另画栅格或预测路线。

1. `RobotContainer.beforeScheduler` 在视觉更新后调用一次 `pathPlanner.updateDynamicObstacles()`。地图不可用时跳过。每拍将所有中心扩成对角点，连同当前车位交给 `grid.pathfinder().setDynamicObstacles(...)`。无观测时传空列表，静态格不变。
2. 地图直接使用原生 `GridPathfinder`。导航命令只管各自的许可、停车和执行结果，不创建、不清除动态障碍。单点及接续的寻路段沿用原生更新。固定点列只做原有起步检查，运行中不额外改道。
3. 在 [FieldMapTest](../../src/test/java/frc/robot/field/FieldMapTest.java) 查原生地图换路，命令测试复核跨命令的占用。整车按曝光、禁行框、实际运动和两车净距判定。无需拦截取路或读取规划器内部路径。

## 5. 各处改动

```text
src/main/java/frc/robot/
├── lib/vision/
│   ├── AprilTagDetectionFrame.java   由 AprilTagFrame.java 改名
│   └── RobotDetectionFrame.java      新增车辆观测
├── subsystems/vision/
│   ├── Vision.java                  一次读取，按顺序协调两路检测
│   ├── AprilTagDetector.java        从 Vision 拆出标签处理
│   └── RobotDetector.java           车辆测距、投影、失效和发布
└── robotstate/
    ├── PoseState.java               提供曝光时刻的本车估计
    └── ObstacleState.java           保存并记录最新障碍快照
```

下表的机器人路径相对 [src/main/java/frc/robot](../../src/main/java/frc/robot/)，模拟车型相对 [combata](../../simulation/robots/combat-a/java/combata/)。省略未改的现有依赖。

| 队员要查什么 | 文件与改动 | 对应验证 |
| --- | --- | --- |
| 对手怎么动、哪个镜头能看见 | 车型 `world/{WorldOptions,WorldAssembly}.java`、`impact/ImpactCar.java`、`CombatASimulation.java`、`installation/InstalledCameras.java`。设备 `simulation/devices/photonvision/{PhotonCameraRig,ExposureCamera}.java`。复用现成试验车、曝光钩子和官方投影 | F1，T1、T2 |
| 如何接一台检测相机 | `subsystems/vision/{VisionConfig,VisionAssembly,VisionIO,VisionIOGroup}.java`、`photon/VisionIOPhotonVision.java`。桌面 `src/simtest/java/frc/robot/SimMain.java` 在建车前根据已校验工况设定 `frc.sim.vision.robots`，仅 `VisionAssembly` 的 SIM 装配读取这个设备开关。REAL 用相机清单，REPLAY 用启动输入 | F1、F4，T0、T1、T3 |
| 标签定位如何保持原行为 | 上图两种帧和两个检测器由 `Vision.java` 协调。标签改名同步到 `photon/PhotonFrameAdapter.java`、`limelight/LimelightFrameAdapter.java`、`VisionObservation.java` 及 IO。保留 `AprilTagSolution`、`AprilTagNoise` 和 `VisionIO.CameraFrame` 的职责与名字 | F1、F4，T0、T3 |
| 为什么估计偏了或消失 | `subsystems/drive/Drive.java`、`robotstate/PoseState.java` 交付只读采样。`RobotDetector.java` 直接更新 `robotstate/ObstacleState.java`。`RobotContainer.java` 通过 `Modules` 传递同一个障碍状态，移除容器里的重复位姿发布 | F2，T0、T1、T3 |
| 为什么换路、何时清空 | `pathplanning/PathPlannerBridge.java` 每周期从状态换算并提交占用。使用 #39 原有的地图、命令、原生搜索和跟随逻辑 | F3，T0–T3 |
| 怎样验证 | `src/simtest/java/frc/robot/SimScenario.java` 限定工况，`course/PathfindChecks.java` 调用 `VehicleAvoidanceChecks.java` 对齐曝光、实际轨迹与真值，`vision/OpticsChecks.java` 更新帧名。沿用 `PathfindScenarios.complete`。更新 `RobotContainerTest` 和视觉测试的装配、帧类型和筛选入口。`VisionTest`、`MixedVisionTest`、`LimelightFrameAdapterTest` 不再在视觉更新后补发位姿。同步 `VisionRig`、`VisionFrameTest`、`PhotonPhysicsSimTest`、`VisionSimTest`，补 `VisionTagInputsTest`、`DriveStatePublishTest`、`PathfindToPoseTest`、`FollowPathTest`，按构造签名同步 `DriveUtilityFixture`、`DriveAssistTest`、`PathPlannerBridgeTest`。投影反例集中在新增 `subsystems/vision/RobotDetectorTest.java` | F1–F4，T0–T3 |
| 怎样读日志和操作 | `scripts/wpilog_query.py` 同步两个结构。更新根 `AGENTS.md`、`README.md`、`ARCHITECTURE.md`、`simulation/README.md`、`docs/guidance/localization-walkthrough.md`、`docs/reference/{logging,coordinates-config,verification-scenarios}.md`、`docs/guidance/acceptance.md`、`src/main/deploy/README.md`、`dashboards/advantagescope/README.md` 和子系统共用、视觉、底盘、状态、驾驶命令各自的 `AGENTS.md`。保留现有日志键和布局，更新筛选入口、对手识别和测试车适用范围 | F4，T4 |

下次只更换检测模型和机位时，核对车辆检测配置和测距假设，标签定位和导航命令应保持原样。只改标签拒绝条件时，从 `AprilTagDetector` 和它的测试开始，不动 `RobotDetector`。若要给多点加实时换路，需要另行处理未完成必经点和事件。所有变更只在本任务工作区进行。
