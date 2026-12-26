# 自动规则

自动由 `pathplanning/`（轨迹装载与跟随算法）和 `opmode/auto/`（DS 可选的自动模式）配合实现。

## 动态寻路

- 桌面蓝方从 [PracticeNavigateToGoalOpMode](../opmode/auto/PracticeNavigateToGoalOpMode.java) 的 `practice-pathfind`、[PracticeThreePostOpMode](../opmode/auto/PracticeThreePostOpMode.java) 的 `practice-three-post` 或 [ControlBindings](../controls/ControlBindings.java) 的 Back 进入同一个 [PathfindToPose](../commands/drive/PathfindToPose.java)。短程用同一单目标或 Back，按 Schema 3 恢复终点和四个标签，使用原图及通用约束。通过 v3 独占 Drive。禁用时预览点序、约束和准入。启动时取 `PoseState`，不重置。
- 选图、布局与目标查[部署说明](../../../../deploy/README.md#动态寻路和地图)和 [FieldAssembly.loadGrid](../field/FieldAssembly.java)。`Grid` 提供原图的格子和线段查询。`RoutePlanner` 开局扫描一次空格，按凸角和窄通道确定搜索余量。三桩由 [PracticeRoutes](../opmode/auto/PracticeRoutes.java) 在预热时提供过门切向、排除格与线段判据。提交 `setDynamicObstacles` 时跳过起终格。`canTraverse` 独立复核候选、连接段、参考与估计运动，起终格也要检查。没有合格结果就停车。
- [RoutePlanner](RoutePlanner.java) 管理搜索、候选校验和多点接入。命令调用 startNearbyGoal 立即拿到近目标计划，或由 startLiveGoal、startSegmentGoal 启动后用 pollPlan 取结果。单目标由命令传入目标位姿，搜索、建轨和复核沿用同一目标。预热使用自己的合成目标。仅 SIM 允许一个 `LocalADStar`，进程内复用。主线程在发布位姿后读取候选，拒收同格旧起点后至多重提一次，起点容差仍是 10 cm。原请求 1 s 内只收首条合格结果，建轨后还要复核时间、运动状态、起终点和每段通行性。REPLAY 只从[日志](../../../../../../docs/reference/logging.md#动态寻路)恢复原始图、场地参数、编辑点和候选，不重跑搜索。
- [RouteTrajectoryGenerator](RouteTrajectoryGenerator.java) 将点列交给 PathPlanner 建轨。单目标先等距采样、平滑并逐段验障，遇阻整条退回已检查的原折线。内部 TrajectoryPipeline 在同一组原生点上按顺序收紧上限。两种路线都从停车点反推制动与弯速上限，单目标再从实测速率正推并削峰。多点保留过门几何和区间约束。仅停车点给出整圈时，按平移时长规划梯形角速度，校验组合轮速，跟随器按同一相位采样。[TrajectoryConstants](TrajectoryConstants.java) 分开计算底盘物理上限和单目标参考轨迹的纠偏余量，跟随器仍可用完整底盘能力。
- `Plan.nearbyGoal`、`Plan.liveGoal` 和 `Plan.segmentGoal` 分别创建就近纠偏、单目标和带门计划。RouteDraft 持有多点拼接所需的跨拍草稿。每段独占跟随进度，带门计划只保存本段的过门方向快照。命令用段内序号检查方向，用全程门号交付动作。
- 多点先校验全程，普通门连续通过，指定朝向同时检查角差。仅停车门允许等动作，随后从实测位置规划余段。单目标距目标不超过 0.40 m 时检查短线后直接纠偏，偏差按距这段线的最短距离计。运动输出由跟随器限幅，只转一次到车体系。Drive 的 generator 独占离散化和最终轮力。
- 改动后重跑三桩、[四场双入口](../../../../../../docs/reference/verification-scenarios.md#动态寻路)、取消、拒绝、原固定路线与回放。升级到原生 v3 后优先从规划适配和命令内部替换，保留安全检查、停车交接、回放和计时验证。实车不启用本功能。

## 轨迹装载

- [ChoreoPathLoader](pathloader/ChoreoPathLoader.java) 用裸名经 `Choreo.loadTrajectory` 装载并缓存，`AutoFactory` 在装配时预热。[PracticeRoutes](../opmode/auto/PracticeRoutes.java) 列出四个标准项目和三条历史开放档。只在适用布局预热。历年地图缺少全线核准时返回 `UNREVIEWED_LAYOUT`。实车包保留标准训练，不加载动态或历史示例。回放按源日志的驾驶站 ID 和布局恢复，Schema 1 另读旧档位。场地只负责摆位，跟随器的门、超时和停车保护独立生效。
- 实时任务从 v3 文件的 `params` 读取编辑值，按名独立缓存，禁用和运行期间均不读文件。失败仅拒绝该任务。固定轨迹由官方 Choreo 求解，格式与版本检查由 ChoreoLib 执行，不增加项目资产检查。
- 装载失败返回空；对应 opmode 选中后 `FollowTrajectory` 自行转成 `FAULT` 停车，不让程序崩。

## 自动模式选择

使用 WPILib 2027 原生注解。普通训练场的桌面 Auto 保留单目标和三桩，短程训练和历年场地只保留单目标。固定四项由 [CourseOpModes](../opmode/auto/CourseOpModes.java) 登记为 Utility。父类扫描完立即发布，[Robot](../Robot.java) 在扫描回调返回前按模式与名称移除历史 Auto。保留旧回放与指定场景的 Hold、straight、arc、example 和原固定路线 ID。同名 Utility 不接收旧 Auto ID。

- 路线 OpMode 选中（disabled）时经 `disabledPeriodic` 预览 `Auto/Trajectory` 与 `Auto/Name`，供 AdvantageScope 提前查看；预览按当前联盟换边，与运行时一致。
- 在 `FollowTrajectory.run` 开始时冻结联盟。联盟未知、轨迹缺失或为空、定位不健康都拒绝起步，不重置位姿。途中定位失效立即结束，恢复后需重新启动。
- 联盟轨迹变换由 `FieldTransforms.forAlliance` 处理：红方用 Choreo 的联盟变换（`Trajectory.flipped`）换到红方半场，轨迹与目标位姿共用这一变换；场地转换不在命令或跟随器内实现。

## 跟随算法

`FollowTrajectory`（`commands/drive/`）对单条 Choreo 轨迹做过点门控跟随，核心算法在 `GatedTrajectoryFollower`（纯算法，可回放）：

- **普通路段**按时间跟随：命令 = 轨迹速度前馈 + 位置 PID，始终同一个公式。
- **中途过点**时，`pass` 检查位置，保留过点速度。中途 `settle` 要求位置、朝向、线速度和角速度连续达标。条件未满足时参考进度 `phase` 停在该点。
- **终点停车**时，进度到达最后一个 `settle` 才开始计时，路线未标注时自动补上。当前四项达标，且按当前车体速度再走一个稳定时长仍在位姿容差内，才持续请求零速度。中途失去条件就重新计时并继续纠偏，纠偏总时限不重置。连续稳定后才返回成功、交还底盘。
- 调参与门容差在 `TrajectoryConstants`。

当前标定路线没有中途门。新增路线时，按[整车场景](../../../../../../docs/reference/verification-scenarios.md#自动路线如何判定停车)独立核对终点，区分正常停车、取消和停车后的偏差。

## 停车交接

单段仍用 `factory.command("straight")`。多段在具体 OpMode 中用 Commands v3 的 `Command.noRequirements` 和协程写顺序。根图由 `super.start()` 建立，电梯只通过根图请求。用 `./gradlew simAcceptance -Pscenario=example` 复查[往返示例](../opmode/auto/ExampleOpMode.java)。调度边界见 [AutoFactoryTest 的 twoLines 和 runTwoLines](../../../../../test/java/frc/robot/opmode/auto/AutoFactoryTest.java)。

1. 先用 `factory.rejectUnknown("out", "back")` 检查登记名。若有拒绝命令，执行它停车并返回。Hold 只用于选模式。运行开始时读一次 `var side = container.alliance()`，全部段共用。
2. `var out = factory.first("out", side)`。用 `out.onGate(1, ...)` 在实测通过时提交一次请求。门从 1 开始，包含末端补的 settle。每门注册一个回调，不同门可以各自绑定。回调只做短操作，不能阻塞。可用 `abortWhen` 读取本次请求是否失败，过门后同拍复核。
3. 检查 `coroutine.await(out).successful()` 和 `out.result() == Result.SUCCESS`。前者只回答调度是否成功。缺门、被抢占、卡门超时和定位失效都要退出。固定的 sequence 不会自动检查这些结果。
4. 如需等机构，用占有 Drive 的命令停车并限时 `waitUntil`，同时观察定位。被抢占或超时均不继续。再次确认本次 `action.ready()` 和定位健康后，调用 `factory.next("back", side, out.endPose())` 并同样检查调度和路线结果。外层 `whenExited` 只撤回自己未完成的请求。
5. 首段重置起点，续段核对计划衔接与实际位姿，都须满足 settle 距离和角度容差。上文的 out 是示意名。example 预览并执行 straight，停稳后请求电梯上升，最多等 2 s，就绪后用 back 返回。straight 和 arc 起点相同，不能直接串接。

## 边界

- 固定轨迹不在跟随器内拼接：一条轨迹一次跟随，需要分段就显式拆成两个命令。算法测试继续覆盖连续参考，起始工程不预制复杂路线。
- 取消或故障时停车。`TIMEOUT` / `CANCELLED` / `FAULT` 都不是成功，进度满格也不等于成功。
- 预生成的标定及赛季路线都由官方 Choreo 求解导出；模型变化后重新求解并复测，不沿用旧轨迹成绩。

算法实现见 `GatedTrajectoryFollower`；与 Choreo 原生跟随的差异见根 AGENTS 的开发导航。
