# 驾驶命令

从 [ControlBindings](../../controls/ControlBindings.java) 或 [Auto](../../opmode/auto/) 直接选命令，交给 Scheduler 或 `Coroutine.await`。命令各自实现 Commands v3 的 `Command`，独占同一个 [Drive](../../subsystems/drive/Drive.java)。启动时重读车上状态，清掉上次执行的结果。运行只用已记录输入和控制时钟，退出时停车。

| 任务 | 命令 | 谁决定下一步 |
| --- | --- | --- |
| 手动驾驶、锁定车头 | [TeleopDrive](TeleopDrive.java)、[DriveWithHeading](DriveWithHeading.java) | 驾驶员，保向时自动修正短弧角差 |
| 已知净空，靠近并保持目标 | [DirectDriveToPose](DirectDriveToPose.java) | 先跟接近点，再跟最终位姿 |
| 已知净空，沿工位方向进退 | [DirectDriveAlongLine](DirectDriveAlongLine.java) | 驾驶员给纵向速度，命令纠正侧偏和车头 |
| 从现在的位置绕障去一个 Goal | [PathfindToPose](PathfindToPose.java) | 原生栅格选路和确定可达落点 |
| 连续经过指定位置 | [PathfindThroughPoses](PathfindThroughPoses.java) | 任务定义路径图、引导点和通过条件 |

## 直接对位与沿线驾驶

训练场面键按下时按联盟换边一次。未知联盟保持停车，释放后重按。两条命令都不查栅格，要求精定位。位置 5 cm、车头 2°、线速度 0.10 m/s 和角速度 0.15 rad/s 连续达标 150 ms 才算稳定，首次等待上限 5 s。

- 对位用 `FieldTransforms.firstTarget` 算接近点。已越过接近截面时直接追最终位姿。原生跟随器结束后仍要测量，按住时被推开就撤销 `AtGoal` 并再次对位。
- 沿线每拍只读一次 [DriveRequest](../../controls/DriverControls.java)。在目标局部坐标系只考察横向位置、横向速度和朝向。沿轴进退保留驾驶员输入，横向或旋转接管就退出。失线重新计时，`OnLine` 不能点亮 `AtGoal`。

## 动态寻路

[选图](../../../../../deploy/README.md#动态寻路和地图)和加载在启动时完成。[FieldNavigationGrid](../../field/FieldNavigationGrid.java) 校验场地、尺寸、边界、每格读图结果和实际端点。起步需定位精确、位于可通行区域且已停稳。运行检查许可、急停、有限数值、实测扫过段及交接后直达线段。两条寻路命令都不重置位姿。

- 单点在起步、超过当前段 25 cm、受阻或停后漂离时从实测位置重搜。原生动态障碍输入有变化时，用 `targetForReplan` 和 `getPathUpdate` 判断是否保留当前路径。没有请求就沿用跟随器。地图上跨格本身不触发搜索。
- 栅格路线用四参数 `PathFollower.calculate`。关闭仅凭半径即可切段的视线模式，原生交接必须通过 `canAdvance`。带拐角的线性搜索结果用 `fromWaypoints` 将距离交接收至 10 cm，原终点容差不变。
- 多点任务在 OpMode 用 `PathPlannerPath` 和 `AutoBindings` 建图。对刚接上的边调用 `withCondition`，条件由任务检查本次实测位置、朝向或机构反馈。相同位置多次到访用不同 ID。条件函数不写输出。普通引导点用距离交接。
- 连续的固定位姿含条件交接时，按实际起点、两个必经点的直线间距、原生角速度和角加速度、航向 P 与允许角差估算平移速度上限。约束只收紧当前段，含引导点。直行沿用作者限速。分支图、动态朝向和纯距离交接不预推转向。
- 原任务图用两参数 `calculate`，每次运行在 `withEvents` 作用域内处理事件。仅当条件边真正通过才增加 `Passed`。中途脱离或当前段受阻时保留原图，只临时绕到未完成的点，能直达后交还原图。附近落点不能代替指定位置。

## 停车交接

1. 原生跟随器完成时继续看实测位置、朝向、速度、外推朝向及零速请求。持续 0.10 s 达到[停车条件](../../../../../../../docs/guidance/tuning.md#参数边界)才能放行。漂离时重新跟随，稳定时间清零。
2. 两条命令共用同一套进度和停车计时。连续 2 s 无实际进展或进入末端 2 s 仍未停稳就结束。换路不能重置期限。无路、失准、急停、接管和取消立即停车。
3. [升降练习](../../opmode/auto/PracticeCycleOpMode.java) 等根图复位后才出发。`await` 正常返回和本趟 `succeeded()` 只说明到了导航落点。发机构请求前、等待中都要检查原工位和许可。只有本次 `Action.ready()` 才能继续。异常退出只撤回自己的未完成请求。

## 验证入口

读[寻路日志](../../../../../../../docs/reference/logging.md#动态寻路)，按[整车场景](../../../../../../../docs/reference/verification-scenarios.md#动态寻路)复查起步、路线、净空、过点、停车、打断和同版回放。改车模或速度限制还要核对 [Drive 的输入与输出](../../subsystems/drive/AGENTS.md)。
