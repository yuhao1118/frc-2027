# 调研记录

调研问题：位姿估计器归哪个模块，视觉观测怎样进入估计器。对照 254、1678、2910 和本项目 2026 赛季代码（`../AdvantageKit6766`）。

## 1. 254（2025，`ae1aa58`）

- 文件：[DriveIOHardware.java](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOHardware.java#L38)、`DriveSubsystem.java`、`RobotState.java`、`RobotContainer.java`。
- 做法：`DriveIOHardware` 第 38 行 `extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder>`，估计器随 CTRE 的底盘类留在底盘 IO。第 83–85 行 `resetOdometry` 调 `super.resetPose(pose)`，第 92–103 行 `addVisionMeasurement` 调继承来的同名方法。`DriveSubsystem` 第 220–222、237–239 行把这两个调用转发给 `io`。`RobotContainer` 第 223–229 行把 `driveSubsystem.addVisionMeasurement` 包成视觉估计的接收方。
- 结论：底盘是位姿的唯一来源，视觉观测经底盘的入口进入估计器，采纳。估计器放在 IO 层的做法不采纳：本项目的 IO 只交原始轮组批次，估计在主线程计算，回放时才能用当前代码重新融合。

## 2. 1678（2026，`0f403dd`）

- 文件：[Drive.java](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/subsystems/drive/Drive.java#L411)、`GeneratedDrivetrain.java`、`CameraSubsystem.java`。
- 做法：`GeneratedDrivetrain` 第 29 行 `extends TunerSwerveDrivetrain`。`Drive` 第 392–394 行提供 `getPose()`，第 411–421 行的 `addVisionUpdate` 和 `resetPose` 转发给生成的底盘类。`CameraSubsystem` 第 85–89 行直接调用 `Drive.mInstance.addVisionUpdate(...)`。
- 结论：视觉子系统直接调用底盘的视觉入口，采纳。`Drive.mInstance` 这种单例写法不采纳，本项目由容器装配并传入依赖。

## 3. 2910（2026，`921c85b`）

- 文件：`RobotState.java` 第 30–69 行提供 `addPoseObservation`、`addOdometryMeasurement`、`addVisionObservation`，由容器创建。证据见 [上一份 spec](../20261210-localization-ownership/spec.md) 第 2.2 节。
- 结论：位姿由全局的 `RobotState` 提供，与本项目现状是同一种分工，本次不采用。

## 4. 本项目 2026 赛季代码（`../AdvantageKit6766`，`dbbac62`）

- 文件：`src/main/java/frc/robot/subsystems/drive/Drive.java` 第 99–100、182、306–308、322–328 行；`src/main/java/frc/robot/RobotContainer.java` 第 57–58 行。
- 做法：`Drive` 持有 `SwerveDrivePoseEstimator`，在主线程按采样时刻 `updateWithTime`。`getPose()` 直接返回估计位姿，`addVisionMeasurement` 调 `poseEstimator.addVisionMeasurement`。容器装配为 `drive = new Drive(); vision = new Vision(drive::addVisionMeasurement, drive::getPose);`。
- 结论：底盘子系统在主线程持有 WPILib 估计器，视觉经底盘进入融合。采纳，它与本项目“IO 交原始批次、主线程重算”的回放设计兼容。

## 5. 与本项目现状的差异

| 项 | 现状（`main` `349d017`） | 254、1678、2026 赛季代码 | 本次目标 |
| --- | --- | --- | --- |
| 估计器归属 | `Localization`，由容器创建后注入 `Drive`、`Vision` | 底盘 | `Drive` 创建并持有 |
| 视觉观测的入口 | `Vision` 调 `localization.addVisionObservation` | 视觉调底盘的入口 | `Vision` 调 `drive.addVisionObservation` |
| 位姿与健康状态的查询 | `drive.getPose()` 转发；健康状态经 `drive.localization()` 取 | 只查底盘 | 只查 `Drive` |
| 底盘输入到估计器 | `Drive` 把九个字段包成 `DrivetrainObservation` 交出 | 没有这一层 | `Drive` 用自己的输入直接更新估计器 |

254 和 1678 的估计器都在 CTRE 的底盘类里，两个仓库中没有“主线程用原始轮组批次融合”的实现可供对照。这一部分沿用 2026 赛季代码的做法，并保留本项目已有的健康判定、历史缓冲和播种逻辑。
