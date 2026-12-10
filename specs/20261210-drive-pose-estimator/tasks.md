# 实施任务

- [x] 基线：在未改代码的任务分支上运行 `./gradlew build`，通过，98 项测试。保留 `.trae/evidence/localization-ownership/after-source.wpilog`，作为回放对照的源日志。
- [x] 分支改名：`refactor/drive-pose-estimator` 改为 `refactor/localization-into-drive`。
- [x] FR-001：新增 `subsystems/drive/DrivePoseEstimator.java`，迁移 `Localization` 的算法。`update` 改为读取 `DriveIOInputs`，日志键改为 `Drive/*`。`LocalizationTest` 移为 `DrivePoseEstimatorTest`，随接口调整。
- [x] FR-001：`Drive` 持有估计器，新增 `addVisionObservation`、`sampleHeading`、`poseHealthy`、`posePrecise`，构造函数改为接收时钟，删除 `localization()`。
- [x] FR-002：`Vision`、`VisionAssembly` 改为接收 `Drive`，合格帧调用 `drive.addVisionObservation`。调整 `VisionTest`、`FrameObservationTest`。
- [x] FR-003：`DriveAssembly`、`RobotContainer` 改为只做装配，`Lights` 的参数名同步。调整 `RobotContainerTest`。
- [x] FR-005：`WheelRadiusCalibration`、`DriveWithHeading`、`DriveToPose`、`CharacterizeDrive` 改用 `drive.poseHealthy()`、`drive.posePrecise()`。调整 `DriveAssistTest`、`FollowTrajectoryTest`。
- [x] 已确认的删除：`DriveIO.addVisionMeasurement` 和 `FakeDriveIO` 中的同名实现、`VisionObservation` 的六参构造、估计器的四参构造。
- [x] FR-006：删除 `localization/` 目录和 `DrivetrainObservation`，更新三份 AdvantageScope 布局和它的 README。
- [x] FR-007：按 [实施计划](plan.md) 的文档同步表更新文档与规则。
- [x] 按 [测试计划](test-plan.md) 完成验证，结果见 [验收报告](report.md)。3D 截图用加了机器人源的布局临时副本取得；仓库布局原样导入后不显示机器人。
- [x] 核对最终 diff，完成 report，交用户 review。
