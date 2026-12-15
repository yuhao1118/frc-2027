# 实施任务

r2（已确认）：

- [x] 基线：在未改代码的任务分支上运行 `./gradlew build`，103 项测试通过；录了一份含视觉融合的仿真日志（`.trae/evidence/robot-state/baseline-source.wpilog`），作为回放对照的源日志。
- [x] FR-001：新增位姿状态类（当时叫 `RobotState`）和 `subsystems/drive/DriveStateSnapshot.java`；`RobotContainer` 创建并装配。
- [x] FR-003：按 [实施计划](plan.md) 的表迁移读取方；`Drive` 的 `getPose`、`getRotation`、`posePrecise` 和单参构造删除，`getVelocity`、`poseHealthy` 改为私有。
- [x] FR-003：调整 `RobotContainerTest`、`DriveAssistTest`、`FollowTrajectoryTest`、`VisionTest`、`FrameObservationTest`、`DriveIOSimTest` 中随接口变化的用例。
- [x] FR-005：预测从 `DrivePoseEstimator` 迁到位姿状态类，按“当前时刻 + 前瞻时间”实现；新增位姿状态的测试和 `DriveStatePublishTest`。
- [x] FR-006：按 [实施计划](plan.md) 的文档同步表更新 AGENTS、ARCHITECTURE 和 docs。

r3（按用户 2026-12-13 的反馈，已随 r7 确认）：

- [x] FR-002：发布时机改为每周期一次。`RobotContainer.beforeScheduler()` 在 `vision.updateInputs()` 之后调用 `drive.publishState()`；`readInputs()` 和 `addVisionObservation()` 不再发布；`resetPose()` 仍然立即发布。
- [x] FR-007：`FusedPose`、`OdometryOnly`、`Quality`、`Healthy` 改由位姿状态类记录；`DriveStateSnapshot` 增加纯里程计位姿和质量；融合过程的诊断留在 `Drive/*`。
- [x] FR-007：三份 AdvantageScope 布局和引用这些日志键的文档、注释示例改为新键。
- [x] 调整 `DriveStatePublishTest` 和各测试里模拟周期的辅助方法，使其与生产的调用顺序一致。
- [x] 自我 code review 一轮，结论见 [验收报告](report.md)。

r4（用户 2026-12-13 确认在本分支统一，已随 r7 确认）：

- [x] FR-008：`RobotContainer` 只保留一个构造器，接收位姿状态和装配好的模块；生产入口改为静态工厂 `create`；`Robot` 改为调用它。
- [x] FR-008：`RobotContainerTest` 用替身 IO 建好各模块，调用与生产相同的构造器。
- [x] 同步 ARCHITECTURE、AGENTS 和导读里对容器构造的描述。
- [x] 按 [测试计划](test-plan.md) 重新验证，结果见 [验收报告](report.md)。

r5（用户 2026-12-14 要求先拉取最新的 main、解决冲突后再汇报）：

- [x] 拉取远端 main，本地 main 从 `39cc5b6` 快进到 `757df5a`。
- [x] 把任务分支同步到 `757df5a`：未提交的改动先存入 stash，分支快进后重新应用。
- [x] 解决 4 个文件的冲突：`RobotContainer.java`、`RobotContainerTest.java`、`docs/reference/logging.md`、`subsystems/AGENTS.md`。
- [x] 按新 main 的接口调整 `ElevatorAssembly.create`、`Superstructure`、`Elevator` 的调用，`Modules` 去掉 `elevatorConfig`。
- [x] 在新 main 的基础上重新验证，结果见 [验收报告](report.md)。

r6（用户 2026-12-15 建议把状态和道具可视化迁移到同一个模块，已随 r7 确认）：

- [x] FR-001、FR-010：新建包 `robotstate/`；位姿状态类改名 `PoseState` 并移入；新增模块的 `AGENTS.md`。
- [x] FR-009：`GamePieceVisualizer` 改为 `GamePieceState` 并移入 `robotstate/`；从 `PoseState` 读当前位姿；增加 `getPieces(key)`；由 `RobotContainer` 创建并每周期更新。
- [x] FR-007：日志键改为 `RobotState/Pose/*` 和 `RobotState/GamePieces/<key>`；三份 AdvantageScope 布局和文档同步。
- [x] 撤掉为 WPILib `RobotState` 同名而加的静态导入处理，相关文件恢复普通的 import。
- [x] FR-006、FR-010：同步根 AGENTS、ARCHITECTURE、模块 AGENTS、定位导读、坐标配置、日志契约等文档。
- [x] 调整测试：`PoseStateTest`、`GamePieceStateTest`、`GamePieceStateFixture` 以及读取位姿的测试。
- [x] 按 [测试计划](test-plan.md) 重新验证，结果见 [验收报告](report.md)。

r7（用户 2026-12-15 要求把 `RobotVisualizer` 也迁入模块，已确认）：

- [x] FR-011：`RobotVisualizer` 改为 `RobotComponentState` 并迁入 `robotstate/`；依赖改为电梯高度的供应者；增加 `getComponents()`；由 `RobotContainer` 创建并每周期更新。
- [x] FR-011：日志键改为 `RobotState/RobotComponents`；AdvantageScope 的说明和文档同步。
- [x] 调整 `RobotComponentStateTest`，新增 `update()` 之后 `getComponents()` 的用例。
- [x] 按 [测试计划](test-plan.md) 重新验证，结果见 [验收报告](report.md)。
- [x] 用户 review：2026-12-15 确认「合入 main 并推送」。
