# 从目标到当前执行段

## 调用顺序（r5）

从 [PathfindToPose.run](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java#L272) 开始。每列回答同一个问题。近目标当场拿到计划，需要等待的两条路线由 [pollPlan](../../src/main/java/frc/robot/pathplanning/RoutePlanner.java#L319) 每拍推进。

| 任务 | 启动 | 推进 | 建轨 | 交付 |
| --- | --- | --- | --- | --- |
| 近目标纠偏 | startNearbyGoal | 当场返回 | 直接跟随固定目标 | Plan.nearbyGoal |
| 实时单目标 | startLiveGoal | pollLiveGoal | generateLiveTrajectory | Plan.liveGoal |
| 带门多点 | startSegmentGoal | RouteDraft.pollSegmentGoal | generateSegmentTrajectory | Plan.segmentGoal |

单目标由命令选定位置和朝向。规划器在提交搜索时冻结目标，接收、建轨和复核沿用该目标。预热传自己的直线终点。地图只负责通行判断。仅 SIM 复用原 LocalADStar 线程，主线程在 readInputs 接收候选，REPLAY 恢复同一窗口的原始点。保留一次刷新、拒绝原因与超时。

多点从实测位姿开始，每拍连接一个门。直连失败才提交绕障。全部接入后，preflightSegments 预检所有停车段，只交付首段。命令用 `activePlan.crossingGateForward(task, passed - offset, fieldVelocity)` 检查请求身份、段内序号和实测速向。通过后才推进全程计数。停车门可以等待动作，之后从实测位姿重建余段。命令负责总时限、动作撤销和退出停车。

## 为什么用两个嵌套类

**跨拍数据随请求结束。** 只改方法名会把多点的门序、切向和采样点留在规划器上，单目标和取消也要关注这些字段。[RouteDraft](../../src/main/java/frc/robot/pathplanning/RoutePlanner.java#L372) 集中管理它们。新请求、停车后续段或取消时释放旧草稿。当前 Plan 持有本段的方向快照、独立跟随器、预览与时长，跟随期间无需回查草稿。

**速度计算只活一次。** [生成器](../../src/main/java/frc/robot/pathplanning/RouteTrajectoryGenerator.java#L38)只接收配置、几何和本次运动条件，预热与正式请求共用。单目标先按弧长等距采样、对称平均，逐段检查原图。任一段退化或碰障就整条退回已验折线。多点保留编辑几何与区间约束。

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

## r5 在原三桩练习中连续转六圈

保留原 OpMode、正常入口和地图，沿用[独立试验](research.md)的 16 门切向和 2.22 m/s 路线约束。沿用实测接入和先预检再执行的生命周期。三桩的桩位与过门方向只在场地参数、编辑文件和练习装配中决定。通用规划器无需知道路线名、圈数或坐标。

- 原位修改 src/main/deploy/choreo/practice-three-post.traj、src/main/resources/frc/robot/field/practice.properties。opmode/auto/PracticeRoutes.java 按已记录的切向表核对门数，PracticeThreePostOpMode.java 的运行入口不变。
- pathplanning/pathloader/ChoreoPathLoader.java 从原始编辑值读取展开角，RoutePlanner.Point 另存整圈数。未指定整圈沿用原逻辑，非停车点拒绝整圈。原图、切向表和编辑源仍由原生回放恢复。
- RouteTrajectoryGenerator.java 将 WPILib 梯形角速度与原生平移对齐，按组合轮速检查各节点。Plan.segmentGoal 使用同一时相连续采样车头与角速度，沿用原门、取消、定位失效与停车。单目标流水线不变。
- 复用同名测试、course/PathfindChecks.java 的独立物理验收与原始回放。同步 README、部署说明、标准场景及日志说明。正式截图进入本目录，原速视频与原始日志独立保存。

首批 5 次有两次首段交付超过原同步时限。SIM 启动时用同一条 24 m 合成直线预热单目标和带一圈自转的分段建轨，覆盖接近长路线的样本量，不向地图提交搜索或向底盘发送请求。仅做这一步仍有超期。若把整圈段暂存在草稿中再交付，会让交付时的位姿落后一拍。最终在建轨当拍完成全部预检并交付，计划携带本段是否多圈的信息，命令在本拍保持停车，下一拍先复核定位、通行和总时限，再首次跟随。普通段和单目标时序不变。计时包含两拍，交付时轨迹首点须和当拍位姿严格相等。

### r5 最终文件复核

相对 main，`src` 下 17 个变动文件由 4,254 行变为 4,702 行。新增一个 Java 文件。以下行数包含注释和空行。

```text
src/
├─ main/
│  ├─ deploy/
│  │  ├─ README.md                         M   74  编辑约束与启动说明
│  │  └─ choreo/practice-three-post.traj   M   30  原路线的点列和展开角
│  ├─ resources/frc/robot/field/practice.properties
│  │                                       M   16  按门排列的行进切向
│  └─ java/frc/robot/
│     ├─ commands/drive/PathfindToPose.java M  603  目标、交付、动作和停车
│     ├─ opmode/auto/
│     │  ├─ PracticeRoutes.java             M  150  练习接入和方向表配对
│     │  └─ PracticeThreePostOpMode.java    M   35  原入口的职责说明
│     └─ pathplanning/
│        ├─ AGENTS.md                      M   56  维护与验收说明
│        ├─ GatedTrajectoryFollower.java    M  493  停车门与跟随进度
│        ├─ RoutePlanner.java               M  807  请求、候选、分段与计划
│        ├─ RouteTrajectoryGenerator.java   A  264  几何、速度和角速度
│        ├─ TrajectoryConstants.java        M  110  物理上限与反馈余量
│        └─ pathloader/ChoreoPathLoader.java M 207  保留展开角并核验停车点
├─ simtest/java/frc/robot/course/
│  └─ PathfindChecks.java                  M  683  独立的物理过门、转角和停车判据
└─ test/java/frc/robot/
   ├─ commands/drive/PathfindToPoseTest.java M 382  动作与交接
   ├─ opmode/auto/PracticeRoutesTest.java    M 129  练习装配
   └─ pathplanning/
      ├─ RoutePlannerTest.java              M 587  目标、弯道、方向和不可达角度
      └─ pathloader/ChoreoPathLoaderTest.java M 76  解析与错误编辑
```

根 README 说明驾驶入口，docs/reference 下的 verification-scenarios 和 logging 分别说明场景与回放。除本 spec、独立验收截图和上述文件外，未纳入临时工具、视频、运行日志或实验分支的其他改动。
