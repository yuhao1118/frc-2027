# 寻路规则

先读 [PathfindToPose.run](../commands/drive/PathfindToPose.java)。训练由 [PathfindingOpModes](../opmode/utility/pathfinding/PathfindingOpModes.java) 串流程，手动由 [ControlBindings](../controls/ControlBindings.java) 绑定 Back。两者持有同一个 Drive 资源，命令在本次运行期间独占它。赛季目标、手柄、设备和模式判断放在库外。

## 动态寻路

| 要改什么 | 从哪里读 |
| --- | --- |
| 换地图、底盘约束或总预算 | [FieldAssembly](../field/FieldAssembly.java) → [PathfindingAssembly](../PathfindingAssembly.java) → [TrajectoryConfig](input/TrajectoryConfig.java)。地图和装配只做一次 |
| 新增目标来源 | 输入产出 [RouteGoal](input/RouteGoal.java)。地图终点用 `toPose`，有序门用 `through`。训练几何见 [ThreePostGoal](../opmode/utility/pathfinding/ThreePostGoal.java)，换赛季只换提供目标的代码 |
| 候选无效、接门、建轨 | [RoutePlanner](planner/RoutePlanner.java) 的 `start → poll`。查 [GridSearch](planner/GridSearch.java) 的原始点、[GatePathBuilder](planner/GatePathBuilder.java) 的区间与方向、[TrajectoryGenerator](planner/TrajectoryGenerator.java) 的时间轨迹 |
| 单点弯速、两弯间尖峰 | `timeLiveGoal` 与 [SpeedProfile](planner/SpeedProfile.java)。带门的 `timeSection` 只共用反推制动和弯速 |
| 过门、反馈、制动 | [GatedTrajectoryFollower](follower/GatedTrajectoryFollower.java) 维护跟随进度，[TrajectoryVelocity](follower/TrajectoryVelocity.java) 计算一拍场地速度 |
| 为什么停车 | 命令按顺序调用 [MotionChecks](execution/MotionChecks.java)、[GateActions](execution/GateActions.java)，[ExecutionLog](execution/ExecutionLog.java) 只记已经发生的事 |

`input` 无上层依赖。`planner` 只用输入，交付只读 [TrajectorySegment](planner/TrajectorySegment.java)。`follower` 依赖输入与段，`execution` 读取段和跟随结果。四包都不依赖本车代码。新增算法改对应实现，新的跨段策略放 OpMode，避免复制速度出口。

### 规划与输入

- [选图](../../../../deploy/README.md#动态寻路和地图)在启动时完成。实车和 SIM 有效图每进程共用一个 `LocalADStar`。线程只做格网搜索，主线程在位姿发布后接收原始点，调度时校验。REPLAY 从[记录输入](../../../../../../docs/reference/logging.md#动态寻路)重算，不读本机地图、编辑文件或 NT。
- 单目标相距不超过 0.40 m 时先查短线，直接纠偏，跟偏按点到短线距离计算。较远时等 Live Goal 候选。预热使用独立合成目标。起终格跳过搜索提示，实际复核仍查全部点与线。拒收同格旧起点后至多刷新一次，保持 10 cm 容差、原请求号和 1 s 等待时限。
- [ChoreoWaypoints](input/ChoreoWaypoints.java) 只在装配时读 v3 编辑值，按名缓存。坏任务保留空门序，启动报 `INVALID_TASK`。带门的 Segment Goal 逐拍接门，先校验整条路径，只交付首个停车段。每个区间取两端要求与底盘能力的交集。多圈停车按平移时长算角速度，预检组合轮速。
- 接受的候选建轨后仍须检查起终点、时间、运动状态与通行性。单点平滑遇阻时用整条已查过的折线。没有可用路线就停车。

## 跟随算法

- 从 `PoseState` 取起点，蓝方、精定位、静止且可通行才出发，不重置。短程按 Schema 3 恢复四个标签与目标。三桩启动只读一次[在线反馈](../../../../../../docs/guidance/tuning.md#三桩在线调参)，标称模型始终决定建轨与进度。
- 每个停车段新建跟随器。按实测推进相位，取一次本拍目标，算速度再判门。门号从 1 开始，每拍最多过一门。普通门保留过点前馈，指定朝向时另查角差。按慢出口提前制动，实际方向由命令另查。日志与通行检查直接读本拍样本。
- 末门卡住后，位置、角度、线速度、角速度和外推结果连续满足 0.10 s 才成功。稳定期间请求零速，漂出从零重新纠偏，卡门时限不重置。场地速度只转一次车体系，Drive 独占离散化和最终轮力。

## 停车交接

1. 在 OpMode 为命令的 `actions()` 绑定已核对目标与全程门号。`onGate` 当拍交付一次短动作，`releaseWhen` 只用于停车门。机构通过唯一根图请求。`monitor` 观察本次请求并只撤回自己的待处理动作。
2. 命令先查运动、参考与实测方向，再交付动作并复核失败。末门动作也可令任务失败。停车等待时继续检查位姿、速度、故障和总预算。放行后从实测重建剩余门序，仍共用 14 s。
3. 取消或故障必须停车。协程串多个任务时同时核对调度结果与 `Result.SUCCESS`。手柄接管或松开后，恢复手动驾驶。参见[三门测试](../../../../../test/java/frc/robot/commands/drive/PathfindToPoseTest.java)和[整车场景](../../../../../../docs/reference/verification-scenarios.md#动态寻路)。

改搜索、门控或时序后要复核四场双入口、三桩、重启、接管、异常与同版回放。实车按[现场授权与条件](../../../../../../docs/guidance/acceptance.md#实车)单独验证。
