# 从目标到当前执行段

## r4 调用顺序

从 [PathfindToPose.run](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java#L272) 开始。每列回答同一个问题。近目标当场拿到计划，需要等待的两条路线由 [pollPlan](../../src/main/java/frc/robot/pathplanning/RoutePlanner.java#L288) 每拍推进。

| 任务 | 启动 | 推进 | 建轨 | 交付 |
| --- | --- | --- | --- | --- |
| 近目标纠偏 | startNearbyGo | 当场返回 | 直接跟随固定目标 | Plan.nearbyGo |
| 实时单目标 | startLiveGo | pollLiveGo | generateLiveTrajectory | Plan.liveGo |
| 带门多点 | startSegmentGo | RouteDraft.pollSegmentGo | generateSegmentTrajectory | Plan.segmentGo |

单目标由命令选定位置和朝向。规划器在提交搜索时冻结目标，接收、建轨和复核沿用该目标。预热传自己的直线终点。地图只负责通行判断。仅 SIM 复用原 LocalADStar 线程，主线程在 readInputs 接收候选，REPLAY 恢复同一窗口的原始点。保留一次刷新、拒绝原因与超时。

多点从实测位姿开始，每拍连接一个门。直连失败才提交绕障。全部接入后，preflightSegments 预检所有停车段，只交付首段。命令用 `activePlan.crossingGateForward(task, passed - offset, fieldVelocity)` 检查请求身份、段内序号和实测速向。通过后才推进全程计数。停车门可以等待动作，之后从实测位姿重建余段。命令负责总时限、动作撤销和退出停车。

## 为什么用两个嵌套类

**跨拍数据随请求结束。** 只改方法名会把多点的门序、切向和采样点留在规划器上，单目标和取消也要关注这些字段。[RouteDraft](../../src/main/java/frc/robot/pathplanning/RoutePlanner.java#L341) 集中管理它们。新请求、停车后续段或取消时释放旧草稿。当前 Plan 持有本段的方向快照、独立跟随器、预览与时长，跟随期间无需回查草稿。

**速度计算只活一次。** [生成器](../../src/main/java/frc/robot/pathplanning/RouteTrajectoryGenerator.java#L33)只接收配置、几何和本次运动条件，预热与正式请求共用。单目标先按弧长等距采样、对称平均，逐段检查原图。任一段退化或碰障就整条退回已验折线。多点保留编辑几何与区间约束。

```java
return new TrajectoryPipeline(points, velocity, goal.getRotation())
    .limitForBrakingAndTurns()
    .limitForAcceleration()
    .reduceSpeedPeaks()
    .generate(start.getRotation());
```

这条链共享一次建轨的点列、初速与曲率。多点只调用第一步和最后一步。两种流程都在入口写出固定顺序，省去动态注册和逐阶段复制。PathPlanner 负责定时，RoutePlanner 复核整轨，Drive 保留最终离散化和轮力。

## 文件与职责

| 相对 src 的文件 | 改动与阅读入口 |
| --- | --- |
| main/java/frc/robot/commands/drive/PathfindToPose.java | 修改。选择目标、等待计划与动作、跟随和退出。 |
| main/java/frc/robot/pathplanning/RoutePlanner.java | 修改。请求、候选检查、拼接、预检和 Plan 静态工厂。 |
| 同目录 RouteTrajectoryGenerator.java | 新增。单次几何与速度计算，独立于跨拍状态。 |
| 同目录 TrajectoryConstants.java | 修改。分开物理能力与单目标参考的纠偏余量。 |
| 同目录 GatedTrajectoryFollower.java | 修改。复用 Gate.finalStop，保留每拍门控和反馈。 |
| 同目录 AGENTS.md | 修改。说明目标、建轨与当前段的归属。 |
| test/java/frc/robot/pathplanning/RoutePlannerTest.java | 修改。目标独立、候选消费、双弯与碰障、段范围和请求身份。 |
| test/java/frc/robot/commands/drive/PathfindToPoseTest.java | 修改。跨停车段的动作、方向和序号。 |

下次换目标从命令看起，调整弯道速度只需看生成器与上限来源。改过门动作顺序时沿命令的 passGate 和 waitForGateAction 查，点列生成与输入日志应保持不变。
