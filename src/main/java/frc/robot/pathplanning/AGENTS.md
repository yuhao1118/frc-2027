# 寻路规则

[Navigator](Navigator.java) 按目标或门序创建四种导航命令。每个容器绑定一次底盘、定位、场地、规划器和时钟。调用 `container.navigator()` 创建独立的 Commands v3 命令，再交给 Scheduler 或 `Coroutine.await`。命令独占同一个 Drive，配置只属于该命令，首次运行后固定。重复调度时重读实测起点并重置结果。

| 动作 | 创建命令 | 调用方决定 |
| --- | --- | --- |
| 已知净空的直接对位 | [directDriveToPose(goal)](commands/DirectDriveToPose.java) | 传入已换边的目标，按需配置 `withApproachMeters` 和 `withManualOverride`。到位后保持，灯效读 `atGoal()` |
| 沿线进退 | [directDriveAlongLine(target)](commands/DirectDriveAlongLine.java) | 调用 `withDriverInput(controls::driveRequest)`，驾驶员控制进退。缺少输入源时启动即记录 FAULT 并停车 |
| 实时绕障到单点 | [pathfindToPose(goal)](commands/PathfindToPose.java) | [单点 Auto](../opmode/auto/PracticeNavigateToGoalOpMode.java) 和 [Back](../controls/ControlBindings.java) 共用 [Goal](../field/FieldConstants.java)。Back 配置 `withManualOverride` |
| 连续通过有序门 | [pathfindThroughPoses(points)](commands/PathfindThroughPoses.java) | [三桩 Auto](../opmode/auto/PracticeThreePostOpMode.java) 读取普通 Choreo 位姿序列，沿用当前地图 |

两种寻路命令用 `logAs(name, source)` 标明任务名和入口，用 `onlyWhile(condition)` 提供每拍检查的任务许可。省略条件时仍检查急停、定位、地图与运动边界。赛季目标、驾驶员意图、联盟和 FMS 条件留在调用处。

在 `opmode/auto` 新增自动流程时，练习入口用 `Practice` 前缀，正式赛题用 `Real` 前缀。两项练习直接继承 [RobotOpMode](../opmode/RobotOpMode.java)，各自在 `disabledPeriodic` 预览、`start` 启动根图后调度寻路、`close` 清预览。两项各自在调用处要求蓝方且未接入 FMS。Back 由手柄绑定要求蓝方。预览只展示任务，启动时才写 `Ready`。控制器负责共用的原生调参和记录，OpMode 不接触增益。Utility 保留给独立调车工具。

## 直接对位与沿线驾驶

[ControlBindings](../controls/ControlBindings.java) 仅在练习场安装两个面键。按下时冻结换边目标，未知联盟停车等松开。两者只在已知净空处使用，地图失效不影响直接对位。灯效与松开重按由绑定和输入仲裁负责。

- [MotionChecks.Alignment](execution/MotionChecks.java) 按 150 ms 连续持稳、5 s 首次稳定时限判断，超时当拍不再发速。点对位先跟可选接近点，再保持终点。被推离后 `atGoal()` 恢复为假并继续纠偏。
- 沿线每拍读一次 [DriveRequest](../controls/DriverControls.java)。横向推杆或转向触发接管，沿目标轴的速度优先。[PoseController.alongLine](follower/PoseController.java) 使用固定增益纠正横向和朝向，稳定后失线才重开 5 s。`OnLine` 允许纵向移动，不能用作机构到位许可。详见[目标坐标和接管](../../../../../../docs/reference/coordinates-config.md#驾驶辅助的目标坐标)。

## 动态寻路

| 要改什么 | 从哪里读 |
| --- | --- |
| 换场或查禁行格 | [FieldAssembly](../field/FieldAssembly.java) 选图、比对部署文件并恢复日志。[NavigationGrid](input/NavigationGrid.java) 解析格图并检查点、线段和格角 |
| 底盘约束与过门容差 | [RobotContainer.create](../RobotContainer.java) → [TrajectoryConfig](input/TrajectoryConfig.java) |
| 候选到达当拍能否发速 | [BasePathfinding.follow](commands/BasePathfinding.java) 先核许可、实测与时限，再向规划器取整轨。单点可当拍发速，多点交轨后再等一拍复查 |
| 候选无效、接门、建轨 | [RoutePlanner](planner/RoutePlanner.java) 的 `startPathSearch → pollInputs → advancePlanning`。查 [GridSearch](planner/GridSearch.java) 的原始点、[GatePathBuilder](planner/GatePathBuilder.java) 的区间与方向、[TrajectoryGenerator](planner/TrajectoryGenerator.java) 的时间轨迹 |
| 弯道和停车前的速度 | [TrajectoryGenerator](planner/TrajectoryGenerator.java) 将原生弯速写入多点轨迹约束，交给 PathPlanner 定时。单点绕障另保留制动余量和双弯间的削峰 |
| 过门、反馈、制动 | [GatedTrajectoryFollower](follower/GatedTrajectoryFollower.java) 的 `step` 推进相位，[Gate](planner/TrajectorySegment.java) 判断门前制动、穿门与到位。近点静止参考和两种寻路采样都进 [PoseController.calculate](follower/PoseController.java)，由同一算法给出场地速度 |
| 为什么停车 | BasePathfinding 先检查接管、急停、精定位和命令给出的许可。[MotionChecks](execution/MotionChecks.java) 核实测移动和本拍参考。[ExecutionLog](execution/ExecutionLog.java) 记录阶段、结果与数值 |

`input` 无上层依赖。`planner` 只用输入，交付只读 [TrajectorySegment](planner/TrajectorySegment.java)。`follower` 依赖输入与段，`execution` 读取段和跟随结果。四包都不依赖本车代码。新增算法改对应实现，新的跨段策略放 OpMode。Navigator 在创建命令时交给它所需的依赖。两种寻路命令共用一份 [BasePathfinding](commands/BasePathfinding.java)，在各自的协程中等路、跟随，退出时停车并清理搜索。直接对位和沿线驾驶各自保持和停车，四种命令共用 `PoseController`。

### 规划与输入

- [选图](../../../../deploy/README.md#动态寻路和地图)在启动时完成。实车和 SIM 有效图每进程共用一个 `LocalADStar`。线程只做格网搜索，主线程在位姿发布后调用 `navigator.readInputs()`，记录或恢复原始点，调度时校验。REPLAY 从[记录输入](../../../../../../docs/reference/logging.md#动态寻路)重算，不读本机地图、编辑文件或 NT。
- 一次装配只创建一张 NavigationGrid。它按格图左下角换算下标，实际场地原点为 (0, 0)。线段碰禁行格的边或角都不通。单点与多点共用相同通行条件。
- [MotionChecks](execution/MotionChecks.java) 在首次搜索前核对地图、目标或完整门序。单点和每一门都等待 GridSearch 候选，等路期间让出调度。预热使用独立合成目标。起终格跳过搜索提示，交付前核对最终形状的每条边。整趟等路上限 1 s。
- [ChoreoWaypoints](input/ChoreoWaypoints.java) 在构造三桩 OpMode 时读取 v3 保存的 SI 数值。解析失败看 `Pathfinding/InvalidTask/<任务>`，保留空门序，启动拒绝出发。只允许终点 StopPoint。逐拍接门，所有门接好后的下一拍一次生成全程轨迹。每个区间取两端要求与底盘能力的交集。WPILib 的 SplineHelper 用点列推算行进方向。车头由 PathPlanner 在原生旋转目标之间插值，整条路线统一定时。中间点不指定通过速度。建轨给纠偏留出余量，实际跟随仍受底盘能力和显式区间限制约束。
- 核对搜索起点同格、实测漂移不超过 5 cm、终点相符。同格缓存直接接到本次实测起点。单点先平滑，平滑线遇阻才验整条未平滑线。带门路径沿原生搜索结果以门向接入，逐边查通行与门向，交付时复核改变的首边。定时保留节点位置，核时间、门向、速度与区间限制。单点建轨失败仍在原 1 s 内等新候选。门序接齐后建轨失败直接退出停车。

## 跟随算法

- 两项练习 Auto 和 Back 从 `PoseState` 取起点，按各自许可检查精定位、静止和通行条件，不重置位姿。近点对位由绑定按联盟换边。近点、单点和多点由控制器各在启动时读一次[在线反馈](../../../../../../docs/guidance/tuning.md#三桩在线调参)，标称模型始终决定建轨与进度。
- 每趟只建一个跟随器。按实测推进参考，每拍最多走一个周期，最多走到当前必经点。多点跟随用 `PoseState.predict(0)` 将控制反馈对齐到本拍，过点、停车和安全检查仍看原始定位。只预取角速度前馈，截止到当前点。提前量由 [PoseController](follower/PoseController.java) 在多点启动时读取，默认 0.025 s，0 关闭。目标位姿、平移速度和日志仍用本拍进度。补偿来自桌面仿真，实车要核对请求和实际转速的时差。
- 门号从 1 开始，每拍最多过一门。参考尚未到达时，只有在本门时间窗内沿行进方向越过中心线才可提前认定。指定车头时，同一拍要满足位置和朝向。只限位置时允许短步穿过。进入较慢的区间前先制动，`MotionChecks` 核对实测方向。提前通过不跳时，到点仍未通过就撤掉运动前馈，留在该点纠偏。
- 参考到达末门后，位置、速度、航向和外推航向连续满足[停车条件](../../../../../../docs/guidance/tuning.md#参数边界) 0.10 s 才成功。稳定期间请求零速，漂出从零重新纠偏，卡门时限不重置。原生全向控制器合成前馈和反馈，在场地坐标中限加速度，再转为车体速度。Drive 独占离散化和最终轮力。

## 停车交接

1. 只有 `PathfindThroughPoses` 提供 `onGatePassed`。需要到 A 停车再请求机构时，把 A 设为这一趟的终点，OpMode 在调度前注册回调。终点停稳且检查通过才通知。单点 `PathfindToPose` 没有这个回调。回调当拍只向已有根图提交 `superstructure.request(...)`，不能阻塞或争用 Drive。两个练习入口都不驱动电梯。
2. 单点和多点都没有总时限。等路最多 1 s，参考到达当前门后最多纠偏 2 s。需要中途停车等机构时，由 OpMode 在 `Coroutine` 中串联两个原子命令，确认本次实际运行且 `cycle.await(first).successful()`、`first.succeeded()` 和本次 `Action.ready()` 都成立后再启动下一趟。处理超时、取消和替换，只撤自己的待处理请求。
3. 取消、故障和正常退出都由 `onExit` 停车。两种寻路在此清理搜索，不能等取消后的协程恢复。协程 `await` 的成功只说明调度完成。核对[连续过门](../../../../../test/java/frc/robot/pathplanning/NavigatorTest.java)、[过门请求与根图](../../../../../test/java/frc/robot/RobotContainerTest.java)和[整车场景](../../../../../../docs/reference/verification-scenarios.md#动态寻路)。

按[验收预算](../../../../../../docs/guidance/spec-driven-development.md#验收预算)选受影响的行为。改寻路退出优先用 `pathfind-cancel` 合验接管、断连、禁用和切模式。改连续过门或重启可用 `restart` 观察中断和完整行程。只有场地或入口差异影响结果时才补对应对照。记录或恢复受影响时，复用代表日志做同版回放。练习误差先[对照需求](../../../../../../docs/guidance/spec-driven-development.md#验收标准与需求不符时)，保留避障、定位失效和停车保护。实车按[现场授权与条件](../../../../../../docs/guidance/acceptance.md#实车)单独验证。
