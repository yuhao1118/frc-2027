# 现状和取舍 · r1

本地基线 `yuhao1118/frc-2027@3e0a15f`。以下旧文件链接固定到调研时的版本。

- [项目装配](https://github.com/yuhao1118/frc-2027/blob/3e0a15f/build.gradle#L119-L124)按 src 整体备份源码。迁到 src 后必须显式排除 simtest，不能只看 Java 编译输出。普通测试使用 JUnit，`AutoFactoryTest` 用真实调度器和替身输入，[算法测试](../../src/test/java/frc/robot/pathplanning/GatedTrajectoryFollowerTest.java)构造轨迹。它们可独立验证局部逻辑。
- [运行任务](https://github.com/yuhao1118/frc-2027/blob/3e0a15f/scripts/sim/acceptance.gradle)存项目场景清单、种子和主类。[Scenario](https://github.com/yuhao1118/frc-2027/blob/3e0a15f/scripts/sim/frc2027/Scenario.java#L148-L154)兼管电梯故障，[SimLog](https://github.com/yuhao1118/frc-2027/blob/3e0a15f/scripts/sim/tests/SimLog.java#L127-L136)在 checkMode 内判底盘 Idle。[原结构复核](../20261217-acceptance/report.md#结构复核与交付)描述了操作顺序，未发现按机构名难以找到判据。保留双进程及退出清理，按变更原因拆职责。
- [FollowTrajectory](../../src/main/java/frc/robot/commands/drive/FollowTrajectory.java)按实际加载的轨迹和阶段写出目标。[旧判据](https://github.com/yuhao1118/frc-2027/blob/3e0a15f/scripts/sim/tests/AutoChecks.java#L56)又拿它当答案。核对 [arc](../../src/main/deploy/choreo/arc.traj) 93 点、[straight](../../src/main/deploy/choreo/straight.traj) 48 点，蓝方起点都是 (2,2,0)，末点分别是 (4,3,1) 和 (4,2,0)，位置单位米，航向弧度。此次只在测试中表达业务预期，不改官方资产，不做自建资产校验。
- [1678 2026 · 0f403dd](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/build.gradle) 的 build.gradle 使用 simulationRelease、configureTestTasks 和 JUnit。沿用官方桌面运行方式。
- [2910 2026 · 921c85b](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/build.gradle) 用 replayWatch 关联主运行时，测试由 configureTestTasks 配置。保留项目的显式独立任务和已有回放入口。
- [254 2025 · ae1aa58](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/build.gradle) 有 simulateJavaRelease 和 main.allSource。采用区分运行与打包范围的思路，保留本工程现有 run 与备份约定。

仅对比上述三队的构建入口，无据推断其整车测试如何组织。规则导航和蓝方练习路线终点由本工程决定。
