# 寻路规则

先读 [PathfindToPose.run](../commands/drive/PathfindToPose.java)。练习由 [单点](../opmode/auto/PracticeNavigateToGoalOpMode.java)和[三桩](../opmode/auto/PracticeThreePostOpMode.java)两个原生 Auto 编排，手动由 [ControlBindings](../controls/ControlBindings.java) 绑定 Back。两者持有同一个 Drive 资源，命令在本次运行期间独占它。赛季目标、手柄、设备和模式判断放在库外。

在 `opmode/auto` 新增自动流程时，练习入口用 `Practice` 前缀，正式赛题用 `Real` 前缀。两项练习直接继承 [RobotOpMode](../opmode/RobotOpMode.java)，各自在 `disabledPeriodic` 预览、`start` 启动根图后调度寻路、`close` 清预览。两项都调用 `requirePracticeStation` 检查练习站、FMS 和急停。只有三桩在启动时读取并记录两个可调增益。Utility 保留给独立调车工具。

## 动态寻路

| 要改什么 | 从哪里读 |
| --- | --- |
| 换地图、底盘约束或总预算 | [FieldAssembly](../field/FieldAssembly.java) → [PathfindingAssembly](../PathfindingAssembly.java) → [TrajectoryConfig](input/TrajectoryConfig.java)。地图和装配只做一次 |
| 新增目标来源 | 输入产出 [RouteGoal](input/RouteGoal.java)。地图终点用 `toPose`，有序门用 `through`。[三桩 Auto](../opmode/auto/PracticeThreePostOpMode.java) 组合已有地图与 Choreo 门序。场地按门点和线段判断通行，同一条路线不另建 Java 文件 |
| 候选无效、接门、建轨 | [RoutePlanner](planner/RoutePlanner.java) 的 `start → poll`。查 [GridSearch](planner/GridSearch.java) 的原始点、[GatePathBuilder](planner/GatePathBuilder.java) 的区间与方向、[TrajectoryGenerator](planner/TrajectoryGenerator.java) 的时间轨迹 |
| 单点弯速、两弯间尖峰 | `timeLiveGoal` 与 [SpeedProfile](planner/SpeedProfile.java)。带门的 `buildSegmentGoal` 只共用反推制动和弯速 |
| 过门、反馈、制动 | [GatedTrajectoryFollower](follower/GatedTrajectoryFollower.java) 维护跟随进度，[TrajectoryVelocity](follower/TrajectoryVelocity.java) 计算一拍场地速度 |
| 为什么停车 | 命令先查定位、接管和时限，再由 [MotionChecks](execution/MotionChecks.java) 核实测和参考。[ExecutionLog](execution/ExecutionLog.java) 记录阶段、结果与数值 |

`input` 无上层依赖。`planner` 只用输入，交付只读 [TrajectorySegment](planner/TrajectorySegment.java)。`follower` 依赖输入与段，`execution` 读取段和跟随结果。四包都不依赖本车代码。新增算法改对应实现，新的跨段策略放 OpMode，避免复制速度出口。

### 规划与输入

- [选图](../../../../deploy/README.md#动态寻路和地图)在启动时完成。实车和 SIM 有效图每进程共用一个 `LocalADStar`。线程只做格网搜索，主线程在位姿发布后接收原始点，调度时校验。REPLAY 从[记录输入](../../../../../../docs/reference/logging.md#动态寻路)重算，不读本机地图、编辑文件或 NT。
- 单目标相距不超过 0.40 m 时先查短线，直接纠偏，跟偏按点到短线距离计算。较远时等 Live Goal 候选。预热使用独立合成目标。起终格跳过搜索提示，交付前核对最终形状的每条边。每段等路上限 1 s。
- [ChoreoWaypoints](input/ChoreoWaypoints.java) 在装配时只读 v3 保存的 SI 数值。解析失败看 `Pathfinding/InvalidTask/<任务>`，保留空门序，启动拒绝出发。带门的 Segment Goal 逐拍接门，建到下一停车门就定时，停稳后用实测起点续段。每个区间取两端要求与底盘能力的交集。多圈停车按平移时长算角速度，预检组合轮速。
- 核对搜索起点同格、实测漂移不超过 5 cm、终点相符。同格缓存直接接到本次实测起点。单点先平滑，平滑线遇阻才验整条未平滑线。带门路径逐段查通行与门向，交付时复核改变的首边。定时保留节点位置，核时间、门向、速度与区间限制。没有可用路线就停车。

## 跟随算法

- 从 `PoseState` 取起点，蓝方、精定位、静止且可通行才出发，不重置。三桩启动只读一次[在线反馈](../../../../../../docs/guidance/tuning.md#三桩在线调参)，标称模型始终决定建轨与进度。
- 每个停车段新建跟随器。按实测推进相位，取一次本拍目标，算速度再判门。门号从 1 开始，每拍最多过一门。普通门保留过点前馈，指定朝向时另查角差。按慢出口提前制动，实际方向由 `MotionChecks` 核对。日志与通行检查直接读本拍样本。
- 末门卡住后，位置、角度、线速度、角速度和外推结果连续满足 0.10 s 才成功。稳定期间请求零速，漂出从零重新纠偏，卡门时限不重置。场地速度只转一次车体系，Drive 独占离散化和最终轮力。

## 停车交接

1. 过门动作在 OpMode 写。调度前用 `path.onGatePassed(...)` 接收全程门号，检查通过才会通知。回调当拍只向已有根图提交 `superstructure.request(...)`，不能阻塞或争用 Drive。两个练习入口都不驱动电梯。
2. 停车门持稳后自动从实测重建余段，仍共用 14 s。若下一段必须等机构，按真实停车点分成两趟，在 OpMode 等到停车通知和本次 `Action.ready()` 再继续。处理超时、取消和替换，只撤自己的待处理请求。
3. 取消、故障和正常退出都要停车。协程 `await` 的成功只说明调度完成。核对[三门续段](../../../../../test/java/frc/robot/commands/drive/PathfindToPoseTest.java)、[过门请求与根图](../../../../../test/java/frc/robot/RobotContainerTest.java)和[整车场景](../../../../../../docs/reference/verification-scenarios.md#动态寻路)。

改搜索、门控或时序后要复核四场双入口、三桩、重启、接管、异常与同版回放。实车按[现场授权与条件](../../../../../../docs/guidance/acceptance.md#实车)单独验证。
