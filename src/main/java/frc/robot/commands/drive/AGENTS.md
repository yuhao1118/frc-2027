# 驾驶命令

从 [ControlBindings](../../controls/ControlBindings.java) 或 [Auto](../../opmode/auto/) 直接选命令，交给 Scheduler 或 `Coroutine.await`。命令各自实现 Commands v3 的 `Command`，独占同一个 [Drive](../../subsystems/drive/Drive.java)。启动时重读车上状态，清掉上次执行的结果。运行只用已记录输入和控制时钟，退出时停车。

| 任务 | 命令 | 谁决定下一步 |
| --- | --- | --- |
| 手动驾驶、锁定车头 | [TeleopDrive](TeleopDrive.java)、[DriveWithHeading](DriveWithHeading.java) | 驾驶员，保向时自动修正短弧角差 |
| 已知净空，靠近并保持目标 | [DirectDriveToPose](DirectDriveToPose.java) | 先跟接近点，再跟最终位姿 |
| 已知净空，沿工位方向进退 | [DirectDriveAlongLine](DirectDriveAlongLine.java) | 驾驶员给纵向速度，命令纠正侧偏和车头 |
| 从现在的位置绕障去一个 Goal | [PathfindToPose](PathfindToPose.java) | 原生栅格选路和确定可达落点 |
| 连续经过指定位置 | [FollowPath](FollowPath.java) | 任务选择已知净空的通道，库按距离交接 |
| 从其他位置寻路接入点列 | [PathfindThenFollowPath](PathfindThenFollowPath.java) | 库寻路到首点，再跟随给定点列 |

四种追点命令从 [PathPlannerBridge](../../pathplanning/PathPlannerBridge.java) 取本车约束和本趟增益，调用原生 API。沿线驾驶只需底盘、状态、目标、时钟和驾驶输入。先构造命令，按需链式配置，在首次预览或运行前完成。直接对位、单点和多点用 `withPathConstraints` 接收 PathPlanner 的 `PathConstraints`，三项与本车上限按分量取小。只指定平移上限可用 `bridge.constraintsForSpeed(1.30)`。沿线由驾驶员控制，用 `withSpeedLimit`。

## 直接对位与沿线驾驶

训练场面键按下时按联盟换边一次。未知联盟保持停车，释放后重按。两条命令都不查栅格，要求精定位。位置 5 cm、车头 2°、线速度 0.10 m/s 和角速度 0.15 rad/s 连续达标 150 ms 才算稳定，首次等待上限 5 s。

- 固定对位用 `withGoalPose(pose)`，可选 `withApproachMeters`。动态目标与接近点互斥。固定点用 `FieldTransforms.firstTarget` 算接近点。已越过接近截面时直接追最终位姿。原生跟随器结束后仍要测量，按住时被推开就撤销 `AtGoal` 并再次对位。
- 近场 `new DirectDriveToPose(bridge, clock).withGoalPose(state::target)` 每拍读取一次 `Supplier<Optional<Pose2d>>` 提供的场地目标。目标为空时立即停车。目标从哪种状态选取由调用方决定。以最新目标判到位。相对上次下发点的更新门槛默认 2 cm、0.5°，超过任一项时最多每 100 ms 更新一次。动态直驱的更新门槛和原生跟随器容差分别以实测距离、角度容差为上限。更新保留速度限制和首次 5 s 总期限。到位后持续保持，退出清除 `atGoal`。调用方用 Commands v3 的 `fork` 与 `waitUntil` 在保持期间判断到位，子命令提前结束不代表到位。选球、通道检查与升降许可归 `PracticeCycleOpMode`。
- 沿线每拍只读一次 [DriveRequest](../../controls/DriverControls.java)。在目标局部坐标系只考察横向位置、横向速度和朝向。沿轴进退保留驾驶员输入，横向或旋转接管就退出。失线重新计时，`OnLine` 不能点亮 `AtGoal`。

## 动态寻路

[选图](../../../../../deploy/README.md#动态寻路和地图)和加载在启动时完成。[FieldNavigationGrid](../../field/FieldNavigationGrid.java) 校验场地、尺寸、边界和每格读图结果，只创建一个官方 `GridPathfinder`。发车时需要精确定位、起点可通行且已停稳。行驶中检查定位、许可、急停、场内范围和有限数值。三种路径命令都不重置位姿。

三个命令的构造器只传入 `container.pathPlanner()`。用 `withGoalPose(goal)` 指定单点，或用 `withWaypoints(route)` 保存点列快照。显式传空点列会抛出配置异常。漏配时预览提示 `INVALID_GOAL`，调度时拒绝发车。首次预览或运行后配置锁定，清除预览也不会解锁。

从每个命令的 `run` 看选择的原生方法、`cycle.await` 和结果处理。[PathPlannerBridge](../../pathplanning/PathPlannerBridge.java) 的 `checkStart` 报告发车故障，`createCommands` 为当前调度创建原生 `PathPlannerCommands`。两种点列命令用 `buildPath` 构造路径。原生运动结束后用 `awaitStop` 确认停车。

- 单点用 `PathPlannerCommands.pathfindToPose`。原生库搜索、重规划、跟随和停车。目标被占时可能停在邻近空格，实际落点读本次 `MotionResult`。
- 动态单点用 `new PathfindToPose(bridge).withGoalPose(state::target)`，与固定目标一样需要从静止启动。来源返回场地坐标的 `Optional<Pose2d>`。每拍只读一次，目标位置或朝向改变时由同一 Motion 更新路线。来源要能重复读取已发布的状态，显式预览时也会读取。
- 是否保留上次观测由 OpMode 的目标来源决定。寻路中明确返回空值会停车且本趟失败。原生到达后停止读取目标，只对本次可达落点确认停稳。用 `succeeded()` 判断本趟导航是否完成。
- [PathPlannerBridge.updateDynamicObstacles](../../pathplanning/PathPlannerBridge.java) 每拍在调度前把 `ObstacleState` 转成禁行框提交给本场原生栅格。空快照清除动态占用，静态图不变。命令不写动态层。单点寻路、多点起步检查和响应试验的净空查询都读这一份。
- 多点用 `PathPlannerPath.fromWaypoints` 创建路径，一次调用 `followPath`。中间按距离交接，省略距离就用库的默认值。点间没有绕障，编排时应检查净空。
- [三桩示例](../../opmode/auto/PracticeThreePostOpMode.java) 用 `pathfindThenFollowPath`。接续时可能降速，首点以后不重新规划。回调位姿是入口，停稳检查用最后一点。
- [组合测试](../../../../../../test/java/frc/robot/commands/drive/FollowPathTest.java)在同一 Coroutine 中依次等待单点、连续路径和下一次单点。每段都要确认调度正常且本次停稳。多个需要停车的工位可直接串联单点。

## 到位条件

四个命令都可选 `.withStopTolerance(Centimeters.of(3), Degrees.of(4))`。它配置实测位姿的距离和角度误差上限，速度和稳定时间不变。

| 命令 | 实测参照 | 默认值 | 结束条件 |
| --- | --- | --- | --- |
| PathfindToPose | 原生寻路的可达落点 | 1 cm、1.5° | 停稳后成功 |
| FollowPath、PathfindThenFollowPath | 路径末点 | 1 cm、1.5° | 停稳后成功，中间点交接不变 |
| DirectDriveToPose | 最新目标 | 5 cm、2° | `atGoal()` 为真后持续保持 |

导航的原生终点距离取实测容差的一半，角度相同。直驱跟随器的纠偏门槛默认 1 cm、1.5°，逐项受实测容差限制。只需进入范围可用 `cycle.await(command.until(this::inRange).named("Approach"))`。条件触发会取消子命令，范围事件与成功停稳要分开判断。

## 停车交接

1. 寻路默认把原生终点距离设为 5 mm。撤速后仍要按默认 1 cm 的实际停车容差检查位置、朝向、速度、外推朝向及零速请求。持续 0.10 s 达到[停车条件](../../../../../../../docs/guidance/tuning.md#参数边界)才能放行。漂离时清零稳定时间。未停稳就不能放行。
2. 原生运动中连续 2 s 实测速度处于停车范围就按停滞退出。原生运动结束后另计停车等待时间，默认 2 s，三条命令都可在预览或执行前用 `.withStopTimeout(3.0)` 改为 3 s。只接受正有限秒数。漂离不会延长截止时间，也不会重新启动跟随。无路、失准、急停、接管和取消立即停车。
3. [升降练习](../../opmode/auto/PracticeCycleOpMode.java) 等根图复位后才出发。`await` 正常返回和本趟 `succeeded()` 只说明到了导航落点。发机构请求前、等待中都要检查原工位和许可。只有本次 `Action.ready()` 才能继续。异常退出只撤回自己的未完成请求。

## 验证入口

读[寻路日志](../../../../../../../docs/reference/logging.md#动态寻路)，按[整车场景](../../../../../../../docs/reference/verification-scenarios.md#动态寻路)复查起步、路线、净空、过点、停车、打断和同版回放。改车模或速度限制还要核对 [Drive 的输入与输出](../../subsystems/drive/AGENTS.md)。
