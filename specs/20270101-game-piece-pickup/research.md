# 调研记录

## 1. 当前项目

以下相对路径基于 [yuhao1118/frc-2027 · 109c4463](https://github.com/yuhao1118/frc-2027/tree/109c4463dd622c27b9e61a37190f25107f356aad)。已有道具显示、机器人状态和[视觉动态障碍](../20261230-vision-dynamic-obstacles/report.md)各自解决了部分问题。本次交付涉及新的控制和业务行为，单独建 Full Spec。

| 入口和符号 | 观察与采用理由 |
| --- | --- |
| [VisionIOPhotonVision.robotFrames](../../src/main/java/frc/robot/subsystems/vision/photon/VisionIOPhotonVision.java)、[RobotDetectionFrame](../../src/main/java/frc/robot/lib/vision/RobotDetectionFrame.java) | 物体帧包含原始类别、置信度、yaw、pitch、序号、曝光、发布时间与同步年龄。空帧为 −1。沿用读端和字段，避免另开相机或二次排队。 |
| [VisionAssembly.create](../../src/main/java/frc/robot/subsystems/vision/VisionAssembly.java)、[VisionConfig.Detection](../../src/main/java/frc/robot/subsystems/vision/VisionConfig.java)、[RobotDetector.project](https://github.com/yuhao1118/frc-2027/blob/109c4463dd622c27b9e61a37190f25107f356aad/src/main/java/frc/robot/subsystems/vision/RobotDetector.java) | 已有单物体镜头、输入记录、曝光历史、水平镜头测距和角度符号转换。保险杠和 Fuel 模型都可能返回 0，必须显式区分用途。球消失时不能继续追等下一组有效框。 |
| [RobotContainer](../../src/main/java/frc/robot/RobotContainer.java)、[GamePieceState.Source](../../src/main/java/frc/robot/robotstate/GamePieceState.java)、[PoseState.getPoseAt](../../src/main/java/frc/robot/robotstate/PoseState.java) | 车载坐标每拍随当前车姿变化。静止球必须按曝光时刻得到一次场地坐标，重复发布不能累积位移。空历史应撤销观测。地面球单独在调度前交付可避免控制多消费一拍失效数据，原挂点仍在调度后计算。 |
| [DirectDriveToPose.run / onExit](../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java)、[PathfindToPose.succeeded](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) | 定点对位保留接近点和持续纠偏，退出会清除到位灯。寻路结束后可检查结果。动态对位则需在结束保持前检查到位信号，提前结束不能触发升降。 |
| [PracticeCycleOpMode.run](../../src/main/java/frc/robot/opmode/auto/PracticeCycleOpMode.java)、[PathfindScenarios.cycle](../../src/simtest/java/frc/robot/course/PathfindScenarios.java)、[PathfindChecks.cycle](../../src/simtest/java/frc/robot/course/PathfindChecks.java) | 现有驾驶站入口和根图已有导航、升降和撤回。当前验收默认把非正常工况当取消，并要求停车持续在原点。新增工况需按阶段核对，保留原固定练习的要求。 |
| [InstalledCameras](../../simulation/robots/combat-a/java/combata/installation/InstalledCameras.java)、[ExposureCamera](../../simulation/devices/photonvision/ExposureCamera.java)、[训练场栅格](../../src/main/fieldmap/practice/navgrid.json) | 原模拟端已能按曝光时间提供带类别、置信度的移动目标。用同一接口放球。0.1 m 栅格中，x = −6.941、−7.01、−7.10、−7.20 m 和 y = 0.02、0.20 m 取样均可通行。球心靠墙，车心必须留出退距。取样不替代整车实测。 |

## 2. 三队源码对照

| 直接证据 | 做法与取舍 |
| --- | --- |
| [frc1678/C2026-Public · 0f403dd · CombinedLimelightCameraIO.getAllGamePieces](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/io/vision/limelight/CombinedLimelightCameraIO.java#L86-L108) | 从检测角度和已知高度算位置，筛选类别和场内范围。借用几何与边界检查。该处跳过类别 0 并使用传入的当前姿态，不能直接套到单类 Fuel 和延迟曝光。 |
| [FRCTeam2910/2026CompetitionRobot-Public · 921c85b · VisionIOLimelight.calculateRobotPose](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/subsystems/vision/VisionIOLimelight.java#L160-L194) | 先处理相机到目标的几何，再按机器人旋转处理安装偏移。采纳明确分开镜头和车心的坐标约定。此处用标签定位，无法证明球的识别或抓取效果。 |
| [Team254/FRC-2025-Public · ae1aa58 · VisionIOSimPhoton](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/vision/VisionIOSimPhoton.java#L88-L110) | 更新 Photon 模拟系统，从未读结果给常规读端提供设备数据。采用真实和仿真共读端。本项目直接消费 Photon 结果，省去该队通往 Limelight 的中间表。 |

三队各自提供局部证据。检视的文件未证明与这里相同的 Commands v3 追球再升降闭环。框架接口以当前项目锁定版本为准，不移植历史 Java 包和硬件层。

## 3. 为什么选 2026 Fuel

- [2826 Wave Robotics 的发布帖](https://www.chiefdelphi.com/t/introducing-wave-robotics-yolov11-model-for-rebuilt/512701)介绍了公开 YOLO11n 模型。[PhotonVision PR #2332](https://github.com/PhotonVision/photonvision/pull/2332)标注了队伍来源。论坛压缩包直链在本环境返回 HTTP 403。改核对与项目 [photonlib.json](../../vendordeps/photonlib.json) 同一提交 `6b9a99a9` 内的公开权重，避免依赖论坛下载。
- 已通过上游仓库确认 [fuelV1-yolo11n.tflite](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-server/src/main/resources/models/fuelV1-yolo11n.tflite) 和 [fuelV1-yolo11n.rknn](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-server/src/main/resources/models/fuelV1-yolo11n.rknn) 两份模型可读。[NeuralNetworkModelManager](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-core/src/main/java/org/photonvision/common/configuration/NeuralNetworkModelManager.java#L163-L193) 将其登记为单类 Fuel，类别 0。只读检查显示 TFLite 为 2,931,760 字节，输入为一张 640×640 三通道 uint8 图像，有框、分数和类别输出。单图实测见[验收报告](report.md#实拍图与模拟相机)。
- [FIRST 2026 手册 §5.10.1](https://firstfrc.blob.core.windows.net/frc2026/Manual/HTML/2026GameManual.htm) 给出 15 cm 直径，取球心高度 7.5 cm。地面球的框中心是近似量，离轴、遮挡和镜头标定都会影响距离。球腾空、堆叠和低于视场的情况均不在本次定位承诺内。
- 实拍样本来自 PhotonVision 测试资源 [BlueOutpostFuelSpread.jpg](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/test-resources/testimages/2026/BlueOutpostFuelSpread.jpg)。已用未经框标的实拍原图和桌面 TFLite 运行时离线核对。依据[官方物体检测说明](https://docs.photonvision.org/en/v2026.3.2/docs/objectDetection/about-object-detection.html)与设备适配情况另行验证实车管线。主机推理不能证明协处理器吞吐、下发模型或相机标定。

## 4. 框架与控制取舍

- PhotonVision [TargetModel](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-targeting/src/main/java/org/photonvision/estimation/TargetModel.java#L112-L143)、[VisionTargetSim](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-lib/src/main/java/org/photonvision/simulation/VisionTargetSim.java#L65-L86) 和 [PhotonCameraSim](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-lib/src/main/java/org/photonvision/simulation/PhotonCameraSim.java#L446-L560) 支持球形目标及物体类别、置信度。结合 [TargetCalculations](https://github.com/PhotonVision/photonvision/blob/6b9a99a98e24b1d95a9bec4a94eb55b18d76dad3/photon-core/src/main/java/org/photonvision/vision/target/TargetCalculations.java#L45-L86) 与现有水平镜头的离轴角度约定，用四参物体目标构造函数，避免把类别误传成 Tag ID。相机模拟不运行 YOLO。
- PathPlanner [PathFollower 构造](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L292-L324)绑定路径、节点和控制器。[calculate](https://github.com/mjansen4857/pathplanner/blob/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib/core/src/main/java/com/pathplanner/lib/controllers/PathFollower.java#L474-L523)接收实测姿态与速度，没有原地替换终点的公开接口。故保留一个活跃跟随器，只有累计变化越过门槛才限频更换。主要风险是换点后控制器内部状态重置，需要查速度曲线和更新次数。
- WPILib [Commands v3 文档](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/creating-commands.html)、[Coroutine.await](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/commandsv3/src/main/java/org/wpilib/command3/Coroutine.java#L434-L475) 与 [Command.onExit](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/commandsv3/src/main/java/org/wpilib/command3/Command.java#L132-L151) 说明等待子命令和清理的生命周期。在本项目锁定的 2027.1-1.0-beta 中，`until` 让子命令与等待条件竞争，任一方结束均可退出。直接续接升降无法区分丢球和到位。父协程用 `fork` 启动跟踪，`waitUntil` 等待有效到位或提前退出，停止保持前读取状态。
