# 源码核对和单目测距边界

本项目基线 [ae88908](https://github.com/yuhao1118/frc-2027/tree/ae88908c83d5e4dbcbc493d7bfa0350b1b51eb61)。下述结论来自固定提交的 Java 源码及工程实际 JAR 的 `javap` 签名核对。以下描述基线和取舍，数字算例为几何推算。本次整车结果见[验收报告](report.md)。

## 1. 基线的能力和本次取舍

| 代码入口 | 证据和取舍 |
| --- | --- |
| [WorldAssembly.build](../../simulation/robots/combat-a/java/combata/world/WorldAssembly.java)、[ImpactCar](../../simulation/robots/combat-a/java/combata/impact/ImpactCar.java)、[PhysicsLoop.advance](../../simulation/robots/combat-a/java/combata/world/PhysicsLoop.java) | `WorldOptions.impactTrial()` 已支持横穿、斜推、侧撞、追撞。两车先施力，再共同推进一步，`Sample` 同时含本车和 `impact.car()`。复用既有动力学和电池，不设运动学替身。按[底盘接入](../../docs/guidance/ctre-integration.md)保留轮组、生成常量和车模约束。 |
| [CombatASimulation.beforeInputs](../../simulation/robots/combat-a/java/combata/CombatASimulation.java)、[InstalledCameras](../../simulation/robots/combat-a/java/combata/installation/InstalledCameras.java)、[ExposureCamera](../../simulation/devices/photonvision/ExposureCamera.java) | 主线程已经拿到两车，基线只把本车传给相机。现有镜头保存了每次 `projectedAt`，可在官方排定的曝光点选择目标。无需在 1 ms 子步做成像。 |
| [VisionIOPhotonVision](../../src/main/java/frc/robot/subsystems/vision/photon/VisionIOPhotonVision.java)、[PhotonFrameAdapter](../../src/main/java/frc/robot/subsystems/vision/photon/PhotonFrameAdapter.java)、[VisionIOGroup](../../src/main/java/frc/robot/subsystems/vision/VisionIOGroup.java) | 已有单次排空、最多保留末 32 帧和跨设备索引偏移。单标签资格会看整帧目标个数。把车混进标签帧可能损失单标签资格。专用镜头按角色分流，保留一次排空。 |
| [Vision](../../src/main/java/frc/robot/subsystems/vision/Vision.java)、[LimelightFrameAdapter](../../src/main/java/frc/robot/subsystems/vision/limelight/LimelightFrameAdapter.java)、[VisionFrameTest](../../src/test/java/frc/robot/subsystems/vision/VisionFrameTest.java) | 两家相机各自生成标签解。基线的 `Vision` 同时负责输入、标签筛选、去重、分组、显示和告警。把记录后的标签处理整体移到 `AprilTagDetector`，保留 `Vision` 统一读入和协调。测试直接调用的 `Vision.rejection` 随实现迁移。物体可见不能续期标签健康。 |
| [AprilTagDetectionFrame](../../src/main/java/frc/robot/lib/vision/AprilTagDetectionFrame.java)、[VisionIO](../../src/main/java/frc/robot/subsystems/vision/VisionIO.java)、[查询脚本](../../scripts/wpilog_query.py)、[视觉日志约定](../../docs/reference/logging.md) | 标签帧含相机索引、序号、时刻、解和噪声。`Measurements` 来自输入字段，Python 的 `CUSTOM_STRUCTS` 用类型名作键。更名为 `AprilTagDetectionFrame` 时保留原字段，按新类型注册，和 `RobotDetectionFrame` 一起覆盖同版读写及空批清除。 |
| [RobotContainer.beforeScheduler](../../src/main/java/frc/robot/RobotContainer.java)、[Drive.publishState](../../src/main/java/frc/robot/subsystems/drive/Drive.java)、[MixedVisionTest](../../src/test/java/frc/robot/subsystems/vision/MixedVisionTest.java) | 基线的调用方在 `vision.updateInputs()` 返回后才发布位姿。若在该方法内直接连续运行两个检测器，车辆检测会读到上一拍的精定位许可和历史截止时刻。把现有常规发布移到两个 `update` 之间，保持 Drive 独占融合和发布，容器和视觉测试同步删除后置调用。 |
| [DrivePoseEstimator.samplePose](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java)、[PoseState](../../src/main/java/frc/robot/robotstate/PoseState.java)、[状态规则](../../src/main/java/frc/robot/robotstate/AGENTS.md) | 估计器已经能按历史时间取完整姿态，越界拒绝、重置清空。`sampleHeading` 只给航向，`predict` 只允许前瞻。按 3 m/s、60 ms 计算，用接收时本车位置会带入 18 cm 平移误差。通过 PoseState 增加只读历史查询。 |
| [PathfindChecks.checkMotion](../../src/simtest/java/frc/robot/course/PathfindChecks.java)、[PathClearance](../../src/simtest/java/frc/robot/course/PathClearance.java) | `crossing/push` 要求出现冲量才能证明碰撞恢复。其余单点工况核对起终点直线是否需要绕障、实际运动净距和无接触，基线未直接记录换路前后的折线。新工况另查两辆车的相对运动和途中路线改变，不能只看静态障碍或最终 SUCCESS。 |

## 2. PhotonVision 能给出什么

[工程版本](../../vendordeps/photonlib.json) 为 `dev-v2027.0.0-alpha-2-113-g6b9a99a9`。使用 [PhotonVision 6b9a99a9](https://github.com/PhotonVision/photonvision/commit/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3) 核对以下差异。[官方仿真说明](https://docs.photonvision.org/en/latest/docs/simulation/simulation-java.html)解释了为什么可以沿用实车读取端。

- [VisionTargetSim](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-lib/src/main/java/org/photonvision/simulation/VisionTargetSim.java#L56-L91) 三参数的整数是标签 ID。四参数的整数才是物体类别，第四项是 float 置信度，fiducial 为 −1。置信度传负数时按面积估算，小而远的目标可能分数极低，不能把它当实车模型标定。用 [TargetModel](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-targeting/src/main/java/org/photonvision/estimation/TargetModel.java#L77-L110) 三个长度参数表示八顶点长方体。
- [PhotonCameraSim.process](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java#L447-L560) 检查朝向、视场、距离、角点和面积，投影加入噪声后取最小外接矩形中心。只有四角且有 fiducial ID 的目标走方形 PnP。普通物体可从 [PhotonTrackedTarget](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-targeting/src/main/java/org/photonvision/targeting/PhotonTrackedTarget.java#L121-L168) 读取 `getDetectedObjectClassID()`、`getDetectedObjectConfidence()`、`getYaw()`、`getPitch()`。不能拿 `getBestCameraToTarget()` 当车距。模拟器不读取 MuJoCo 的场地遮挡几何。
- [VisionSystemSim.update](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-lib/src/main/java/org/photonvision/simulation/VisionSystemSim.java#L395-L444) 按 `timestampNT − latency` 回查机器人和机位，却给所有镜头传同一批当前目标。每拍只调用 `setPose(now)` 会把目标提前约一帧延迟。模拟层用原生 [WPILib Beta 1 TimeInterpolatableBuffer](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/wpimath/src/main/java/org/wpilib/math/interpolation/TimeInterpolatableBuffer.java#L101-L143) 补对方运动历史，边界外要先拒绝，避免取到最近端点。[生成 metadata](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java#L668-L680) 用处理时钟减延迟，可能与投影时刻有差。保留这两个时刻以便对照。
- [实车 ObjectDetectionPipeline](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-core/src/main/java/org/photonvision/vision/pipeline/ObjectDetectionPipeline.java#L56-L142) 选择模型并输出 2D 目标。[TrackedTarget](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-core/src/main/java/org/photonvision/vision/target/TrackedTarget.java#L249-L269) 使用可配置的参考点和机器人偏置。要求框中心、无额外偏置和已标定相机。不能假设现有三路标签流同时带物体检测，或默认模型认识本队定义的保险杠类别。
- **离轴定义不同。** 实车 [TargetCalculations.calculateYawPitch](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-core/src/main/java/org/photonvision/vision/target/TargetCalculations.java#L45-L86) 用 `fy / cos(yaw)`，模拟 [process](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java#L511-L519) 调用 `getPixelRot` 只用 fy。水平镜头下，目标水平斜距 4 m、偏航 30°，直接按这个模拟 pitch 测得约 3.46 m。官方 [getCorrectedPixelRot](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-lib/src/main/java/org/photonvision/simulation/SimCameraProperties.java#L445-L491) 已有相同修正，且该版本方法可覆写。只让物体模拟机位使用它，实车和回放不再二次修正。批准后用偏轴实测帧复核正负号。

## 3. 为什么只能粗测保险杠位置

[PhotonUtils](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-lib/src/main/java/org/photonvision/PhotonUtils.java#L34-L74) 用高差除以总仰角的正切得到平面距离。[官方目标换算](https://docs.photonvision.org/en/v2026.1.1/docs/programming/photonlib/using-target-data.html) 说明 yaw 换为逆时针正。单目一个方向不能同时解出高度和距离。现有 [VisionConfig](../../src/main/java/frc/robot/subsystems/vision/VisionConfig.java) 的水平机位高 0.50 m。若整车框中心恰在 0.50 m 高度，高差和俯仰都接近零，无法稳定测距。框的面积也随朝向和遮挡改变。

[训练模型](../../simulation/robots/combat-a/java/combata/installation/ChassisAssembly.java) 的保险杠是 0.913872 × 0.913872 m 方形，下沿 0.0508 m、厚 0.127 m，中高 0.1143 m。用 0.3857 m 高差估算。下表每列单独改变一项，其他量理想。

| 真实水平距离 | 理想上正俯仰 | 上偏 0.2° 导致的距离误差 | 实际参考点高出 2 cm 的误差 |
| --- | --- | --- | --- |
| 2 m | −10.92° | +0.04 m | +0.11 m |
| 3 m | −7.33° | +0.09 m | +0.16 m |
| 5 m | −4.41° | +0.24 m | +0.27 m |
| 6 m | −3.68° | +0.35 m | +0.33 m |

即使无噪声，透视也会让框心偏离车心。举例，正对方车、车心距镜头 3 m，近侧下沿与远侧上沿对应的下降斜率分别为 `0.4492/2.543064` 和 `0.3222/3.456936`。用两者平均值反算只有约 2.86 m。外推到任意朝向、车高或只露一面时没有相同误差保证。

因此 1–5 m、误差预算 0.30 m 只是要验证的训练起点。近处要给完整框留视场，远处俯仰误差迅速放大。60 ms 平均延迟加两帧 30 FPS 间隔约 127 ms，留到 150 ms 以覆盖调度抖动，按曝光计时。失视后仍可能碰撞。实车先确认检测对象、置信度、外参、姿态和量程，无法满足时保持关闭。

## 4. PathPlanner 的原生行为

核对[本地固定包](../../third_party/pathplanner/README.md) 对应的 `mjansen4857/pathplanner@404adf9b`（dev-1437）及上游测试。用 `javap -p -c` 检查工程所带两份 JAR 的实际调用顺序，沿用 #39 注册同一个 finder 的方式。

| 固定源码 | 对本项目的影响 |
| --- | --- |
| [NavGrid.setDynamicObstacles](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/NavGrid.java#L127-L158)、[NavGridTest](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/test/java/com/pathplanner/lib/pathfinding/NavGridTest.java#L42-L61) | 每次先复制固定占用，再将全部轴对齐矩形覆盖到格子。自动裁边，包含角点格，比较合并后占用。没有车身外扩和超时。撤销要传空列表。 |
| [GridPathfinder.setDynamicObstacles / getPathUpdate / keepRoute](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/pathfinding/GridPathfinder.java#L45-L148) | 仅有效占用改变时以当前车位标记待搜。消费时同步搜索，未受影响的活动路径可复用，旧路被堵或候选明显更短可换路。没有可用更新与消费后找不到路须分开处理。 |
| [GridPathfinderTest](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/test/java/com/pathplanner/lib/pathfinding/GridPathfinderTest.java#L170-L204)、[本项目单点命令](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java)、[PathPlannerBridge](../../src/main/java/frc/robot/pathplanning/PathPlannerBridge.java) | 本车由 `Pathfinding.setPathfinder` 注册本场实例，协程等待 `PathPlannerCommands.pathfindToPose`。调度前持续更新同一实例，保留落点、超时和实测停车判断。 |
| [SwerveDriveConfig.Motion.tick](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/config/SwerveDriveConfig.java)、[PathFollower.activePathPoses](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java) | `Motion` 自己设置起终点，每拍查 `isNewPathAvailable`，用 `targetForReplan` 和 `getPathUpdate` 获取更新。另取一次会消费更新。遥测的 `activePathPoses` 只含当前段起点和目标。直接使用原生 finder，整车只核对障碍和实际轨迹。 |
| [FollowPath](../../src/main/java/frc/robot/commands/drive/FollowPath.java)、[PathfindThenFollowPath](../../src/main/java/frc/robot/commands/drive/PathfindThenFollowPath.java)、[#39 实测](../20261230-native-pathplanner/report.md) | 多点沿给定点列走，接续命令仅寻路到首点。三桩放线和朝向验收仍属该任务，本次核对起步时共享有效动态层，不宣称解决三桩净空问题。 |

## 5. 三队实现对照

检索下列仓库固定提交的 `src/main/java`，关注物体测距、视觉输入与动态障碍。没有找到能原样移入本项目的“PhotonVision 检车到 dev-1437”完整实现。

| 仓库与文件 | 可借鉴之处与界限 |
| --- | --- |
| frc1678/C2026-Public `0f403dd8` 的 [CombinedLimelightCameraIO.getAllGamePieces](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/io/vision/limelight/CombinedLimelightCameraIO.java#L86-L108)、[CameraSubsystem.updateDetection](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/bases/CameraSubsystem.java#L58-L71) | 按类别和已知高度从角度推场地位置并排除场外点。借用参考高度的思路。该实现取当前底盘位姿，空检测提前返回，本项目按曝光采样并在无帧时也过期。 |
| FRCTeam2910/2026CompetitionRobot-Public `921c85bf` 的 [VisionIOLimelight.updateInputs / calculateRobotPose](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java#L91-L194) | 按标签像素高度和插值表测距，再旋转相机偏移。采用明确标定和偏移变换的分工。未标定的车辆框尺寸和规整标签不同，不能借用该插值表。 |
| Team254/FRC-2025-Public `ae1aa582` 的 [VisionIOSimPhoton.readInputs](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/vision/VisionIOSimPhoton.java#L87-L110)、[LocalADStar.setDynamicObstacles](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/lib/pathplanner/pathfinding/LocalADStar.java#L385-L429) | 采用官方模拟曝光后复用硬件读取逻辑。这里可直接读 PhotonCamera，无需转写 Limelight 表。其旧版搜索接口接收速度并有后台线程，本项目保持单线程官方库。 |
