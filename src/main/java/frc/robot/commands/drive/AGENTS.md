# 驾驶命令

从 [ControlBindings](../../controls/ControlBindings.java) 或 [Auto](../../opmode/auto/) 直接选命令，交给 Scheduler 或 `Coroutine.await`。命令各自实现 Commands v3 的 `Command`，独占同一个 [Drive](../../subsystems/drive/Drive.java)。启动时重读车上状态，清掉上次执行的结果。运行只用已记录输入和控制时钟，退出时停车。

| 任务 | 命令 | 谁决定下一步 |
| --- | --- | --- |
| 手动驾驶、锁定车头 | [TeleopDrive](TeleopDrive.java)、[DriveWithHeading](DriveWithHeading.java) | 驾驶员，保向时自动修正短弧角差 |
| 已知净空，靠近并保持目标 | [DirectDriveToPose](DirectDriveToPose.java) | 先跟接近点，再跟最终位姿 |
| 已知净空，沿工位方向进退 | [DirectDriveAlongLine](DirectDriveAlongLine.java) | 驾驶员给纵向速度，命令纠正侧偏和车头 |
| 从现在的位置绕障去一个 Goal | [PathfindToPose](PathfindToPose.java) | 原生栅格选路和确定可达落点 |
| 连续经过指定位置 | [PathfindThroughPoses](PathfindThroughPoses.java) | 任务选一串必经位姿，原生库找拐点，命令按实测交接 |

三种追点命令从 [PathPlannerBridge](../../pathplanning/PathPlannerBridge.java) 取本车约束和本趟增益，创建各自的跟随器。沿线驾驶只需底盘、状态、目标、时钟和驾驶输入。先构造命令，按需链式配置，在首次预览或运行前完成。直接对位、单点和多点用 `withPathConstraints` 接收 PathPlanner 的 `PathConstraints`，三项与本车上限按分量取小。只指定平移上限可用 `paths.pathConstraints(1.30)`。沿线由驾驶员控制，用 `withSpeedLimit`。

## 直接对位与沿线驾驶

训练场面键按下时按联盟换边一次。未知联盟保持停车，释放后重按。两条命令都不查栅格，要求精定位。位置 5 cm、车头 2°、线速度 0.10 m/s 和角速度 0.15 rad/s 连续达标 150 ms 才算稳定，首次等待上限 5 s。

- 对位用 `FieldTransforms.firstTarget` 算接近点。已越过接近截面时直接追最终位姿。原生跟随器结束后仍要测量，按住时被推开就撤销 `AtGoal` 并再次对位。
- 沿线每拍只读一次 [DriveRequest](../../controls/DriverControls.java)。在目标局部坐标系只考察横向位置、横向速度和朝向。沿轴进退保留驾驶员输入，横向或旋转接管就退出。失线重新计时，`OnLine` 不能点亮 `AtGoal`。

## 动态寻路

[选图](../../../../../deploy/README.md#动态寻路和地图)和加载在启动时完成。[FieldNavigationGrid](../../field/FieldNavigationGrid.java) 校验场地、尺寸、边界和每格读图结果，只创建一个官方 `GridPathfinder`。发车时需要精确定位、起点可通行且已停稳。行驶中检查定位、许可、急停、场内范围和有限数值。两条寻路命令都不重置位姿。

- 单点从实测位置提交起点和目标。`isNewPathAvailable()` 为真才取 `getPathUpdate`。有原生障碍更新时，把当前路径和 `targetForReplan` 传给库。返回原对象就继续跟随，换路才重建跟随器。被占目标可以落到附近空格。机构动作另查原工位。
- 多点见[三桩示例](../../opmode/auto/PracticeThreePostOpMode.java)。普通任务只需 `new PathfindThroughPoses(container.pathPlanner(), route, container.now())`。默认使用车模上限。`withPathConstraints` 设置追向必经点的三项上限，`withHandoffDistance` 设置绕障拐点的交接距离。任务只选必经点，不预排转向时间。
- 多点准备时停车，每拍最多搜一段。通过 `getCurrentPath` 拿到本段，直接追加到原生 `PathBuilder`。所有必经点复用一个条件，按跟随器当前目标判定。同址回访分配不同 ID。绕障拐点不计数。必经点须同时满足 8 cm、1.2° 和实测移动速度大于 0.10 m/s。`requireForwardMotion()` 改查目标朝向上的速度分量。只有实际通过条件边才计数。附近空格不能替代必经点。
- 栅格搜索得到的路径用四参数 `PathFollower.calculate`。拐点交接和通视判断使用库的默认行为，允许提前切段。推偏时跟随器继续追点。项目没有动态对手识别。
- 分支或机构事件直接传入 `PathPlannerPath` 和 `AutoBindings`。任务负责原生图的通路和条件，命令检查从实测起点到首点的直线。跟随用两参数 `calculate`。`withEvents` 负责事件作用域。条件只读状态。

## 停车交接

1. 寻路把原生终点距离设为 5 mm。撤速后仍要按 1 cm 的实际停车容差检查位置、朝向、速度、外推朝向及零速请求。持续 0.10 s 达到[停车条件](../../../../../../../docs/guidance/tuning.md#参数边界)才能放行。漂离时清零稳定时间。未停稳就不能放行。
2. 两条命令共用[实测进度与停车计时](PathfindingProgress.java)。连续 2 s 无实际进展或进入末端 2 s 仍未停稳就结束。换路不能重置期限。无路、失准、急停、接管和取消立即停车。
3. [升降练习](../../opmode/auto/PracticeCycleOpMode.java) 等根图复位后才出发。`await` 正常返回和本趟 `succeeded()` 只说明到了导航落点。发机构请求前、等待中都要检查原工位和许可。只有本次 `Action.ready()` 才能继续。异常退出只撤回自己的未完成请求。

## 验证入口

读[寻路日志](../../../../../../../docs/reference/logging.md#动态寻路)，按[整车场景](../../../../../../../docs/reference/verification-scenarios.md#动态寻路)复查起步、路线、净空、过点、停车、打断和同版回放。改车模或速度限制还要核对 [Drive 的输入与输出](../../subsystems/drive/AGENTS.md)。
