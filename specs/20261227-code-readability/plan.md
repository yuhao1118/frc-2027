# Auto 串流程，命令执行一趟，底盘只接速度

[需求与历次确认](spec.md) · [测试矩阵](test-plan.md) · [验收结果](report.md) · [外部源码与算法取舍](research.md)

## 按任务找入口

| 想改的事情 | 直接读 | 何时才要往下读 |
| --- | --- | --- |
| 选哪条路、过门触发什么 | [两个 Practice Auto](examples/PracticeAuto.md)、[过门通知](examples/GateEvents.md) | 新的通过条件需要实测位置、速度或方向时再看跟随 |
| 车为什么等、为什么停 | [PathfindToPose](examples/PathfindToPose.md) | 查看某一条拒绝条件再进 [MotionChecks](examples/MotionChecks.md) |
| 想缩小过弯速度 | [改第 7 门](examples/TrajectoryGenerator.md) | 先改编辑点。多条路线都超限才动通用算法 |
| 调跟随误差 | [当前采用的增益](examples/TunableDouble.md) | 需要改变反馈公式才动 `TrajectoryVelocity` |
| 车已经看见标签，仍不能对位 | [底盘读数](#底盘怎样减掉两次转手) | 先查轮组读数是否新鲜，再查同组相机能否确认 |
| 加新地图或目标 | [来源与扩展](#把机器人接到库上) | 新目标仍是单点或门序，保持下游不动 |

## 文件预算和命名

基线为本轮复审前的 [PR #32 提交](https://github.com/yuhao1118/frc-2027/commit/126cb089d0a79103707beb7f78ad298e2efa43f2)，下表只比较 r11–r14，行数包括 import、空行和注释。数字链接打开改前版本，文件名打开当前版本，已删除的打开原文件。`留` 列出相邻但未改动的库文件。旧版固定路线到 r10 的历史变化另见[原先的目录比较](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/plan.md#文件预算和命名)。

```text
frc/robot/                              复审前 → 当前
├─ Robot、RobotContainer                  按场地登记原生 Auto，保留唯一装配
├─ opmode/
│  ├─ utility/pathfinding/                2 → 0，Utility 只保留独立调车
│  └─ auto/                               0 → 4，两个入口、共享生命周期、三桩门序
├─ commands/drive/PathfindToPose          540 → 285 行
├─ pathplanning/                          15 → 14 份，2912 → 2390 行
│  ├─ input/                              4 → 4，目标、地图、编辑点、约束
│  ├─ planner/                            6 → 6，选路、构形、定时、交付段
│  ├─ follower/                           2 → 2，跟随与速度反馈
│  └─ execution/                          3 → 2，实测检查与记录
├─ subsystems/drive/                      13 → 10 份，2389 → 1819 行
└─ robotstate/PoseState                   99 → 112 行，接收唯一快照
```

### 生产文件

| 文件 | 改前 | 改后 | 职责与调整 |
| --- | ---: | ---: | --- |
| 改 [Robot.java](../../src/main/java/frc/robot/Robot.java) | [253](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/Robot.java) | 248 | 按地图过滤原生菜单，记录双电压配置 |
| 改 [RobotContainer.java](../../src/main/java/frc/robot/RobotContainer.java) | [368](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/RobotContainer.java) | 367 | 装配地图、练习门序和规划器，周期读取搜索输入 |
| 改 [commands/drive/PathfindToPose.java](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) | [540](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/commands/drive/PathfindToPose.java) | 285 | 一趟持有 Drive，等路、跟随、送过门通知、退出停车 |
| 增 [opmode/auto/PracticeNavigateToGoalOpMode.java](../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) | — | 15 | 单点菜单，目标取自当前地图 |
| 增 [opmode/auto/PracticePathfindingOpMode.java](../../src/main/java/frc/robot/opmode/auto/PracticePathfindingOpMode.java) | — | 50 | 包内共用禁用预览、启动、关闭和站点检查 |
| 增 [opmode/auto/PracticeThreePostOpMode.java](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) | — | 131 | 三桩菜单，一次读取两项增益，回放恢复输入 |
| 增 [opmode/auto/ThreePostGoal.java](../../src/main/java/frc/robot/opmode/auto/ThreePostGoal.java) | — | 85 | 三桩切向、禁入区和门序，随练习任务移到 Auto |
| 删 [opmode/utility/pathfinding/PathfindingOpModes.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/opmode/utility/pathfinding/PathfindingOpModes.java) | [182](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/opmode/utility/pathfinding/PathfindingOpModes.java) | — | 退役 Utility 路径菜单和临时身份 |
| 删 [opmode/utility/pathfinding/ThreePostGoal.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/opmode/utility/pathfinding/ThreePostGoal.java) | [85](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/opmode/utility/pathfinding/ThreePostGoal.java) | — | 移至 opmode/auto |
| 改 [pathplanning/execution/ExecutionLog.java](../../src/main/java/frc/robot/pathplanning/execution/ExecutionLog.java) | [265](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/execution/ExecutionLog.java) | 227 | 只记可观察的输入、阶段、目标、结果和时长 |
| 删 [pathplanning/execution/GateActions.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/execution/GateActions.java) | [77](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/execution/GateActions.java) | — | 移除测试专用注册表和动作放行协议 |
| 改 [pathplanning/execution/MotionChecks.java](../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) | [112](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) | 94 | 实测移动、参考净距、跟偏和通过方向 |
| 改 [pathplanning/follower/GatedTrajectoryFollower.java](../../src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) | [319](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) | 227 | 管理相位、停稳和一次过门，交付本拍参考与速度 |
| 改 [pathplanning/follower/TrajectoryVelocity.java](../../src/main/java/frc/robot/pathplanning/follower/TrajectoryVelocity.java) | [114](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/follower/TrajectoryVelocity.java) | 62 | 前馈、误差反馈、限速和加速度约束 |
| 改 [pathplanning/input/ChoreoWaypoints.java](../../src/main/java/frc/robot/pathplanning/input/ChoreoWaypoints.java) | [239](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/input/ChoreoWaypoints.java) | 214 | 只读编辑点与区间约束，校验格式和单位 |
| 改 [pathplanning/input/NavigationGrid.java](../../src/main/java/frc/robot/pathplanning/input/NavigationGrid.java) | [42](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/input/NavigationGrid.java) | 38 | 可行域、网格原点、坐标变换与净距查询 |
| 改 [pathplanning/input/RouteGoal.java](../../src/main/java/frc/robot/pathplanning/input/RouteGoal.java) | [142](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/input/RouteGoal.java) | 132 | 单点或带门目标及其区间约束 |
| 留 [pathplanning/input/TrajectoryConfig.java](../../src/main/java/frc/robot/pathplanning/input/TrajectoryConfig.java) | [85](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/input/TrajectoryConfig.java) | 85 | 保留物理限值、增益和独立预算 |
| 改 [pathplanning/planner/GatePathBuilder.java](../../src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) | [315](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) | 285 | 按门接段，直连受阻才绕行，按停车门分段 |
| 改 [pathplanning/planner/GridSearch.java](../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) | [325](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/GridSearch.java) | 280 | LocalADStar 坐标转换、候选读取与检验 |
| 改 [pathplanning/planner/RoutePlanner.java](../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) | [265](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) | 203 | 按目标选建段算法，管理一趟请求 |
| 改 [pathplanning/planner/SpeedProfile.java](../../src/main/java/frc/robot/pathplanning/planner/SpeedProfile.java) | [161](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/SpeedProfile.java) | 135 | 制动、弯速、抑制尖峰和原生时间参数化 |
| 改 [pathplanning/planner/TrajectoryGenerator.java](../../src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) | [307](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) | 283 | 生成、校验段并求多圈朝向 |
| 改 [pathplanning/planner/TrajectorySegment.java](../../src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) | [144](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) | 125 | 近点、实时和门段共用采样接口 |
| 改 [robotstate/PoseState.java](../../src/main/java/frc/robot/robotstate/PoseState.java) | [99](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/robotstate/PoseState.java) | 112 | 保留一份快照，统一发布与预测 |
| 改 [subsystems/drive/Drive.java](../../src/main/java/frc/robot/subsystems/drive/Drive.java) | [426](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/Drive.java) | 371 | 实测起步，单次生成轮力和速度，直接交付定位快照 |
| 改 [subsystems/drive/DriveAssembly.java](../../src/main/java/frc/robot/subsystems/drive/DriveAssembly.java) | [153](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveAssembly.java) | 112 | 核对车型和电压单位，创建本车私有轮组副本 |
| 改 [subsystems/drive/DriveConfig.java](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java) | [282](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveConfig.java) | 145 | 保留车型参数，取消未投用的分轴电流策略 |
| 改 [subsystems/drive/DriveIO.java](../../src/main/java/frc/robot/subsystems/drive/DriveIO.java) | [203](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveIO.java) | 186 | 保留测量、限流和反馈，去掉无生产者的故障字段 |
| 留 [subsystems/drive/DriveIOCombatA.java](../../src/main/java/frc/robot/subsystems/drive/DriveIOCombatA.java) | [18](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveIOCombatA.java) | 18 | 保持 A 车接线 |
| 留 [subsystems/drive/DriveIOCombatB.java](../../src/main/java/frc/robot/subsystems/drive/DriveIOCombatB.java) | [18](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveIOCombatB.java) | 18 | 保持 B 车接线 |
| 改 [subsystems/drive/DriveIOPhoenix.java](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) | [618](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) | 473 | 一次核对电压增益，缓存实际采样并提交轮组请求 |
| 留 [subsystems/drive/DriveIOSim.java](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) | [40](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) | 40 | 保持原生模拟设备端 |
| 改 [subsystems/drive/DrivePoseEstimator.java](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java) | [357](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java) | 285 | 一份曝光历史，一次给出完整快照 |
| 删 [subsystems/drive/DriveStateSnapshot.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveStateSnapshot.java) | [28](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/DriveStateSnapshot.java) | — | 合并到 PoseState.Snapshot |
| 改 [subsystems/drive/FieldPoseConfirmation.java](../../src/main/java/frc/robot/subsystems/drive/FieldPoseConfirmation.java) | [152](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/FieldPoseConfirmation.java) | 171 | 同组互证、初始化、累计和失效 |
| 删 [subsystems/drive/MotorModels.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/MotorModels.java) | [21](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/MotorModels.java) | — | 电机模型归唯一使用处 Drive.robotConfig |
| 删 [subsystems/drive/VisionConvergence.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/VisionConvergence.java) | [73](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/subsystems/drive/VisionConvergence.java) | — | 两个曝光计数归 FieldPoseConfirmation |
| 合计 34 → 32 份 | 6828 | 5502 | 减少 1326 行 |

以上统计含 `Robot`、`RobotContainer` 和迁移的菜单。只数命令和四包为 3452 → 2675 行。底盘加 `PoseState` 为 2488 → 1931 行。两个菜单各有公开同名类，菜单相关代码合计增加 14 行。三桩目标换包，行数不变。定位确认从两份 225 行收成一份 171 行。

**长度取舍。** 100–250 行是优先区间。`PathfindToPose` 的退出、取消与循环同读。`GridSearch` 把异步候选、记录与坐标变换留在同一边界。`GatePathBuilder` 的路径片段只服务这一条门序，`TrajectoryGenerator` 必须一起检查时间、整圈转角和组合轮速。`DrivePoseEstimator` 同时维护历史和重置断点。这五份各 280–285 行。`Drive` 和 `DriveIOPhoenix` 更长。前者保留唯一资源和输出入口，后者集中原生回调、慢信号、限流和关闭顺序。没有把校验挪到新文件，也没有为凑行数把分支写到一行。

### 受影响的普通测试与夹具

| 文件 | 改前 | 改后 | 职责与调整 |
| --- | ---: | ---: | --- |
| 改 [RobotContainerTest.java](../../src/test/java/frc/robot/RobotContainerTest.java) | [1098](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/RobotContainerTest.java) | 1102 | 实际调度、菜单、站点和根图收到过门请求 |
| 改 [commands/drive/PathfindToPoseTest.java](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) | [567](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) | 465 | 取消、拒绝、门序、续段和反馈只读一次 |
| 增 [opmode/auto/ThreePostGoalTest.java](../../src/test/java/frc/robot/opmode/auto/ThreePostGoalTest.java) | — | 151 | 随三桩目标迁移，检查编辑点和禁入区 |
| 删 [opmode/utility/pathfinding/ThreePostGoalTest.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/opmode/utility/pathfinding/ThreePostGoalTest.java) | [159](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/opmode/utility/pathfinding/ThreePostGoalTest.java) | — | 移至 opmode/auto |
| 改 [pathplanning/follower/GatedTrajectoryFollowerTest.java](../../src/test/java/frc/robot/pathplanning/follower/GatedTrajectoryFollowerTest.java) | [329](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/pathplanning/follower/GatedTrajectoryFollowerTest.java) | 300 | 真实门、相位、停车和多圈 |
| 改 [pathplanning/planner/PathfindingRig.java](../../src/test/java/frc/robot/pathplanning/planner/PathfindingRig.java) | [127](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/pathplanning/planner/PathfindingRig.java) | 125 | 沿用原整车依赖 |
| 改 [pathplanning/planner/RoutePlannerTest.java](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java) | [756](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java) | 701 | 搜索候选、负坐标、弯速、停车续段 |
| 改 [robotstate/GamePieceStateFixture.java](../../src/test/java/frc/robot/robotstate/GamePieceStateFixture.java) | [280](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/robotstate/GamePieceStateFixture.java) | 280 | 沿用 PoseState 的新快照 |
| 改 [robotstate/GamePieceStateTest.java](../../src/test/java/frc/robot/robotstate/GamePieceStateTest.java) | [338](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/robotstate/GamePieceStateTest.java) | 338 | 直接交付一份快照 |
| 改 [robotstate/PoseStateTest.java](../../src/test/java/frc/robot/robotstate/PoseStateTest.java) | [84](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/robotstate/PoseStateTest.java) | 83 | 快照、发布和预测 |
| 改 [subsystems/drive/DriveControlTest.java](../../src/test/java/frc/robot/subsystems/drive/DriveControlTest.java) | [622](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/DriveControlTest.java) | 60 | 保留双电压、车型、四角副本和增益回读 |
| 改 [subsystems/drive/DrivePoseEstimatorTest.java](../../src/test/java/frc/robot/subsystems/drive/DrivePoseEstimatorTest.java) | [538](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/DrivePoseEstimatorTest.java) | 537 | 实际曝光分组、历史与失效，新增跨 ±π 插值 |
| 改 [subsystems/drive/DriveStatePublishTest.java](../../src/test/java/frc/robot/subsystems/drive/DriveStatePublishTest.java) | [91](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/DriveStatePublishTest.java) | 92 | 验证融合之后及重置时发布 |
| 改 [subsystems/drive/FieldPoseConfirmationTest.java](../../src/test/java/frc/robot/subsystems/drive/FieldPoseConfirmationTest.java) | [162](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/FieldPoseConfirmationTest.java) | 175 | 两类确认的时间、次数和冲突 |
| 删 [subsystems/drive/VisionConvergenceTest.java](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/VisionConvergenceTest.java) | [52](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/drive/VisionConvergenceTest.java) | — | 必要边界并入场地确认测试 |
| 改 [subsystems/vision/VisionTest.java](../../src/test/java/frc/robot/subsystems/vision/VisionTest.java) | [429](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/subsystems/vision/VisionTest.java) | 432 | 按生产批次提交曝光 |
| 改 [support/FakeDriveIO.java](../../src/test/java/frc/robot/support/FakeDriveIO.java) | [93](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/test/java/frc/robot/support/FakeDriveIO.java) | 90 | 提供四轮读数，收回测试专用速度推算 |
| 合计 16 → 15 份 | 5725 | 4931 | 减少 794 行 |

### 整车场景

| 文件 | 改前 | 改后 | 职责与调整 |
| --- | ---: | ---: | --- |
| 改 [SimMain.java](../../src/simtest/java/frc/robot/SimMain.java) | [114](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/simtest/java/frc/robot/SimMain.java) | 107 | 撤销试验性输出模式入口 |
| 改 [SimScenario.java](../../src/simtest/java/frc/robot/SimScenario.java) | [252](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/simtest/java/frc/robot/SimScenario.java) | 251 | 更新原生 Auto 的场景标识 |
| 改 [course/PathfindChecks.java](../../src/simtest/java/frc/robot/course/PathfindChecks.java) | [889](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/simtest/java/frc/robot/course/PathfindChecks.java) | 886 | 检查实际结果、净距、门序和退出，删原因转译 |
| 改 [course/PathfindScenarios.java](../../src/simtest/java/frc/robot/course/PathfindScenarios.java) | [378](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/simtest/java/frc/robot/course/PathfindScenarios.java) | 380 | 读 HAL 菜单、原生选择与重连，按真实状态报告超时 |
| 改 [drive/CalibrationChecks.java](../../src/simtest/java/frc/robot/drive/CalibrationChecks.java) | [270](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/simtest/java/frc/robot/drive/CalibrationChecks.java) | 269 | 保留实际反馈、复位和停车核查 |
| 合计 5 → 5 份 | 1903 | 1893 | 减少 10 行 |

`gradle/simtest.gradle` 同步原生场景名和退役参数。菜单发布、实际场地、日志和调车读法同步到根导航、对应包规则及操作指南。无新增运行依赖、生成文件、常驻线程或验收框架。新增的 PNG 是本次报告引用的 AdvantageScope 原图。

## 把机器人接到库上

```text
RobotContainer → PathfindingAssembly.createPlanner
  地图 + Drive.robotConfig + 限值 → RoutePlanner
  三桩编辑点 + 场地几何 → ThreePostGoal → RouteGoal
PracticeNavigateToGoalOpMode / PracticeThreePostOpMode / ControlBindings
  → PathfindToPose.run → awaitRoute → RoutePlanner.start / poll
  → follow → GatedTrajectoryFollower.step → TrajectorySegment.sample
                                          → TrajectoryVelocity.calculate
  → MotionChecks.advanceReference → 可选的过门通知 → Drive.runVelocity
  → awaitNextCycle → 重新读取本拍输入
  → onExit → Drive.stop + RoutePlanner.cancel
```

- **加目标来源。** 赛季代码在 `opmode/auto` 生成 `RouteGoal`，正式入口用 `Real…OpMode`。同一目标若也用于手柄，可在装配时构造后传给绑定。`field` 只提供地图和场地几何。通用的编辑格式归 `input`。没有专用 Practice 服务层。
- **加算法。** 搜索器接 PathPlanner 的 `Pathfinder`，在 `PathfindingAssembly` 选实例。新曲线或速度算法留在 `planner`，履行 `TrajectorySegment.sample` 的单位、门号和时间约定。更新反馈公式只进 `follower`。连续跟踪移动目标涉及刷新和中断语义，单独评审。
- **加执行条件。** 起步可行性在 `canStart`，持续有效性在 `canDrive` 与 `awaitNextCycle`。几何规则进 `MotionChecks`。只为某趟路线服务的动作由 Auto 注册，只在确认实际过门后通知 Auto。通用库不持有 `Drive`、`Superstructure`、三桩或调度器。
- **改执行策略。** 多趟顺序、重试与机构等待由 OpMode 的 Java 流程表达。单趟的真实时限或停车方式改 `PathfindToPose`。`execution` 仅提供命令要用的几何检查和观测，不能反过来调度或驱动车。

## 方法索引

| 顺序 | 读者要辨认的设计 | 实际代码 |
| --- | --- | --- |
| 1 | 原生菜单共用启动模板，只有三桩覆盖反馈读取 | [Practice Auto](examples/PracticeAuto.md) |
| 2 | 一趟只持有一个 Drive 命令，等待与跟随共享让出点 | [执行与取消](examples/PathfindToPose.md) |
| 3 | 按真实目标选择建段策略，结果为等待、失败或可采样段 | [选路](examples/RoutePlanner.md)、[建轨](examples/TrajectoryGenerator.md) |
| 4 | 三种参考共用采样和控制。推进门与计算轮速分开 | [跟随](examples/GatedTrajectoryFollower.md)、[几何检查](examples/MotionChecks.md) |
| 5 | 只在实测通过时通知一次，调用方自选动作 | [机构与事件标记](examples/GateEvents.md) |
| 6 | 原生 Tunable 与 AdvantageKit 的输入边界 | [调参](examples/TunableDouble.md)、[调车](examples/DriveResponse.md)、[配电](examples/PowerManager.md) |

## 底盘怎样减掉两次转手

**输入只交付一次。** 在 [RobotContainer.beforeScheduler](../../src/main/java/frc/robot/RobotContainer.java) 里，轮组输入先于相机，融合后发布，调度前停车保护仍生效。主线程和原生采样线程的分界见[底盘规则](../../src/main/java/frc/robot/subsystems/drive/AGENTS.md)。

```java
// 原来，Drive 拆开估计器的局部结果，再回头查三项状态。
var current = poseEstimator.current();
poseState.accept(
    new DriveStateSnapshot(
        current.pose(), current.velocity(), current.timestamp(),
        poseEstimator.healthy(), poseEstimator.precise(),
        poseEstimator.odometryPose(), current.quality()));
```

```java
// 现在，Drive 不再重组定位状态。
public void publishState() {
  poseState.accept(poseEstimator.current());
}
```

`DrivePoseEstimator.update` 只对有效样本调用一次 `updateWithTime`，保留纯里程计作对照。一份 1.5 s 位姿历史同时支持曝光对齐和 `sampleHeading`。在同一次曝光内，先用融合前的历史核对证据，再选初始化或逐个融合。`FieldPoseConfirmation` 内部两个计数各自处理多标签和优质单标签。普通视觉修正与允许精确对位仍是两个决定。重置立即发布。

**输出只准备一次。** 以前靠独立的 `reseed`、上轮目标和测试替身专用的运动学回推决定从哪里接续。现在停车、标定或重置清掉上轮目标，下一次从实测轮速开始。`Drive.robotConfig` 直接构造路径和轮力共用的电机模型，REPLAY 不依赖硬件 IO。`Drive.runVelocity` 限速后只调用一次 generator。`DriveIOPhoenix.ModuleRequest` 在控制周期组装四轮目标和轮力，原生回调只提交这份快照。

**实际保护保留。** 装配选定双电压，按设备核对 Slot0。读回异常仍限制响应试验。真实掉线、复位锁存、电压与电流限制、反馈时效、100 ms 里程计时效和标定同拍约束都在。删未投用的电流策略，保留 Voltage 的 FOC。未来启用扭矩电流闭环须重新标定和接入，不能沿用电压参数。对照 [6328 模板与本项目的差异](research.md#底盘从哪个模板学)。
