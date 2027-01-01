# 从 State 到轮组

1. 业务提供 `Supplier<Optional<Pose2d>>`。两个命令都把固定点保存为常量来源，寻路仍走固定点原生入口。直驱的两项位姿容差分别约束跟随器纠偏和实测到位，保留更新节流和首次到位时限，到位后继续保持。沿用 [PathfindToPose](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 的许可、时钟、约束和退出检查。动态入口读取已记录输入，校验场内位置和有限朝向，更新现有目标日志。空值终止本趟，由上层决定何时再调度。
2. [PathPlannerCommands](../../third_party/pathplanner/pathplannerlib/commandsV3/src/main/java/com/pathplanner/lib/commandsv3/PathPlannerCommands.java) 将来源传入 [SwerveDriveConfig.Motion](../../third_party/pathplanner/pathplannerlib/core/src/main/java/com/pathplanner/lib/config/SwerveDriveConfig.java)。请求保留约束与容差。位姿变化时丢弃旧路线，沿用当拍速度、轮组和转向进度。调度前的障碍更新与终点变化在同一次原生搜索中处理。
3. Motion 到达后终止搜索。`withEndTolerance` 约束原生到达和停车期间新请求相对最后请求的变化。`withStopTolerance` 约束实测位姿相对可达点的偏差。沿用 Bridge 的 `awaitStop` 和 `withStopTimeout`。默认值及连续停稳要求不变，失去目标或请求移出容差就失败。请求点和可达点分开检查，禁止把邻格到达当作机构许可。
4. 直接编译 [third_party/pathplanner](../../third_party/pathplanner/README.md) 下的两个 Java 源目录，删除本地 Maven 副本及两份 vendor 清单。现有 GradleRIO、WPILib 和源文件备份继续使用。LimelightCameraRig 原先借用 vendor 的传递依赖，仿真源集显式声明与主程序相同的 Gson。将导入、上游可用的补丁和本车调用分开，升级时只复核库补丁。更换目标来源只需改调用处。
