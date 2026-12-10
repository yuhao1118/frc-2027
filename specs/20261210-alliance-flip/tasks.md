# 实施任务

- [x] 基线：在未改代码的任务分支记录 `./gradlew build` 的测试数（100 项，1 项与本次无关的偶发失败，见 test-plan.md）。
- [x] FR-001、FR-002：按 spec 2.2 改写 `FieldTransforms`，删除 `mirror()`；`ControlBindings` 与 `RobotContainer` 的调用去掉 `field` 参数。
- [x] FR-003：`AutoFactory.preview` 按联盟换边。
- [x] 测试：按 spec 2.2 更新 `FieldTest`、`FollowTrajectoryTest`、`DriveAssistTest`。
- [x] FR-005：同步 `pathplanning/AGENTS.md`、`FieldConstants.java` 注释、根 `AGENTS.md`、`verification-scenarios.md` 与 `frc-run/SKILL.md`。
- [x] 按 [测试计划](test-plan.md) 验证并记录结果。
- [ ] AdvantageScope 截图：桌面自动化未完成，按用户要求停止，没有产出截图。
- [x] 核对最终 diff 与 spec，把结果写回 spec.md；用户自行验证并确认逻辑正确。
