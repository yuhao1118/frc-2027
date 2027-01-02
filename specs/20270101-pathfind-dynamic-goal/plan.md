# 从 State 到轮组

1. 业务提供 `Supplier<Optional<Pose2d>>`。沿用 #55 的二维 `ObjectObservation`，由 `PracticeCycleOpMode` 将场地坐标转换为对位目标。两个命令都把固定点保存为常量来源，寻路仍走固定点原生入口。直驱用实测容差限制跟随器和目标更新门槛，保留更新节流和首次到位时限，到位后继续保持。沿用 [PathfindToPose](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 的许可、时钟、约束和退出检查。动态入口读取已记录输入，校验场内位置和有限朝向，更新现有目标日志。是否继续提供上次有效坐标由 OpMode 决定。显式空值终止本趟，主动结束用原生条件组合。
2. [PathPlannerCommands](../../third_party/pathplanner/pathplannerlib/commandsV3/src/main/java/com/pathplanner/lib/commandsv3/PathPlannerCommands.java) 将来源传入 [SwerveDriveConfig.Motion](../../third_party/pathplanner/pathplannerlib/core/src/main/java/com/pathplanner/lib/config/SwerveDriveConfig.java)。请求保留约束与容差。位姿变化时丢弃旧路线，沿用当拍速度、轮组和转向进度。调度前的障碍更新与终点变化在同一次原生搜索中处理。
3. 四个命令都用 `withStopTolerance(Distance, Angle)` 配置实测位姿容差。三种导航命令沿用原有的原生距离与实测距离比例，角度相同。Motion 到达后停止采样，沿用 Bridge 的 `awaitStop` 和 `withStopTimeout` 检查最后可达点或路径末点。保留默认值和连续停稳要求，实际工位许可单独检查。
4. 直接编译 [third_party/pathplanner](../../third_party/pathplanner/README.md) 下的两个 Java 源目录，删除本地 Maven 副本及两份 vendor 清单。现有 GradleRIO、WPILib 和源文件备份继续使用。LimelightCameraRig 原先借用 vendor 的传递依赖，仿真源集显式声明与主程序相同的 Gson。将导入、上游可用的补丁和本车调用分开，升级时只复核库补丁。更换目标来源只需改调用处。
