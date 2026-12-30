# 实施任务

- [x] 在 [spec.md](spec.md) 记录获准范围。按用户要求只做整车验收。
- [x] FR-001、FR-002 在 `Drive.java`、`DriveIO.java` 和 `DriveIOPhoenix.java` 移除生成器及其状态，保留规划模型、定角、锁轮、停车和辨识路径。
- [x] FR-002 适配 `FakeDriveIO`、`DriveUtilityFixture`、`RobotContainerTest` 与 `DriveIOSimTest`，更正 `PowerManagerTest` 注释。未新增回归用例。
- [x] FR-003 同步 `FlightChecks`、`ClearanceChecks`、三份 AdvantageScope 布局、项目规则、底盘与寻路说明、控制架构、日志和调参入口。
- [x] 按[测试计划](test-plan.md)各跑一次整车驾驶和三桩，复核差异并回填结果与截图。临时驾驶场景已移除。
- [ ] FR-002 三桩第 3 门未通过。后续自动调校范围待确认，保留现有过门判据。
