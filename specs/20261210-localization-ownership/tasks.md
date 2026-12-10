# 实施任务

- [x] 基线：在未改代码的任务分支启动仿真，录一份含视觉观测的源日志，留作回放对照。
- [x] FR-001、FR-003：新增 `DrivetrainObservation`（定义在 `subsystems/drive/`），`VisionObservation` 移到 `subsystems/vision/`；`Localization` 改为构造时接收 `disabled`，`update` 改为 `addDrivetrainObservation`，`observe` 改为 `addVisionObservation`。
- [x] FR-002：`Drive` 改为构造时接收 `Localization`，`readInputs()` 送出轮组批次，健康停车独立为 `stopIfUnhealthy()`；删除 `pendingVision`、`queueVisionObservation()`、`updateLocalization()` 和无调用方的六参构造。
- [x] FR-002：`Vision` 的依赖从 `Consumer<VisionObservation>` 改为 `Localization`，`updateInputs()` 直接送出视觉观测。
- [x] FR-001：`DriveAssembly`、`VisionAssembly`、`RobotContainer` 改为传入 `Localization`，同步周期顺序。
- [x] 测试：按 spec 2.3 更新 `LocalizationTest`、`VisionTest`、`FrameObservationTest`、`RobotContainerTest`、`DriveAssistTest`、`FollowTrajectoryTest`。
- [x] FR-006：同步根、`drive`、`vision`、`localization` 四份 `AGENTS.md` 和 `subsystems/AGENTS.md`，以及 `ARCHITECTURE.md`、`docs/guidance/localization-walkthrough.md`。
- [x] 按 [测试计划](test-plan.md) 验证，结果已写回 spec.md；AdvantageScope 截图未完成，原因见 spec.md 第 5 节。已按用户要求提交并本地合入 `main`。
