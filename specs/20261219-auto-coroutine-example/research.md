# 调研记录

- [1678 C2026 0f403dd · LeftSweep](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/robot/autos/midline/LeftSweep.java) 在具体路线组织多个动作。保留一处可读顺序，不移植 Commands v2。
- [2910 2026 921c85b · AutoFactory.createLeftNeutralZoneAuto](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoFactory.java#L82-L113) 串联位置与机构动作。借鉴任务分段，保留项目已有的 Choreo 过门判据。
- [254 2025 ae1aa58 · RobotContainer.getAutonomousCommand](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/RobotContainer.java#L474-L477) 选择自动由统一入口交付。沿用原生 OpMode 扫描，无需另一个选择器。
- 本地示例 [runTwoLines](../../src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java#L149) 已有请求句柄与继续条件。[官方 Choreo CLI](https://github.com/SleipnirGroup/Choreo/releases/tag/v2027.0.0-alpha-3) 与项目 ChoreoLib 对齐。
