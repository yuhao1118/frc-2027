# 自动规则

自动由 `pathplanning/`（轨迹装载与跟随算法）和 `opmode/auto/`（DS 可选的自动模式）配合实现。

## 轨迹装载

- `TrajectoryRepository` 按裸名用 `Choreo.loadTrajectory` 装载并缓存，在 `AutoFactory` 构造时预热。
- 轨迹由官方 Choreo 求解，格式与版本检查由 ChoreoLib 执行，不增加项目资产检查。
- 装载失败返回空；对应 opmode 选中后 `FollowTrajectory` 自行转成 `FAULT` 停车，不让程序崩。

## 自动模式选择

走 WPILib 2027 原生注解 OpMode：`@Autonomous` 标注的 Hold 与 `straight / arc` 两条测试路线由 `LoggedOpModeRobot` 自动扫描 `frc.robot` 子包注册，DS 原生下拉直接选。不再用 `CommandOpMode` 包装或 `registerOpModes`。

- 路线 OpMode 选中（disabled）时经 `disabledPeriodic` 预览 `Auto/Trajectory` 与 `Auto/Name`，供 AdvantageScope 提前查看；预览按当前联盟换边，与运行时一致。
- 在 `FollowTrajectory.run` 开始时冻结联盟。联盟未知、轨迹缺失或为空、定位不健康都拒绝起步，不重置位姿。途中定位失效立即结束，恢复后需重新启动。
- 联盟轨迹变换由 `FieldTransforms.forAlliance` 处理：红方用 Choreo 的联盟变换（`Trajectory.flipped`）换到红方半场，轨迹与目标位姿共用这一变换；场地转换不在命令或跟随器内实现。

### 受阻练习

驾驶站另有 [recovery](../opmode/auto/RecoveryOpMode.java) 选项，预览和运行的轨迹名都是 straight。只有它通过 `withStallRecovery()` 明确允许一次低速重试。使用前须确认整段及周围净空。未验证的路线不要默认开启。受阻表示持续落后且运动接近停止，不能据此认定碰撞或前方畅通。

- 判定和预算在 [StallRecovery](StallRecovery.java)，阈值在 [TrajectoryConstants](TrajectoryConstants.java)。仅普通移动段参与，近门、低速、原地转向和短暂减速仍走原流程。
- 确认后停止推进轨迹并停车 150 ms，最多以 0.45 m/s 靠近冻结点，不重置位姿、不触发门。仅在朝向与侧偏符合要求、实测向前且距离缩短到容差内后继续。
- 距离过大、驶过目标、试探无进展、总共达到 1.5 s 或第二次受阻，按 FAULT / BLOCKED 停车。定位丢失或请求失败可提前中断。复测见[整车场景](../../../../../../docs/reference/verification-scenarios.md#3-可执行场景)。

## 跟随算法

`FollowTrajectory`（`commands/drive/`）对单条 Choreo 轨迹做过点门控跟随，核心算法在 `GatedTrajectoryFollower`（纯算法，可回放）：

- **普通路段**按时间跟随：命令 = 轨迹速度前馈 + 位置 PID，始终同一个公式。
- **中途过点**时，`pass` 检查位置，保留过点速度。中途 `settle` 要求位置、朝向、线速度和角速度连续达标。条件未满足时参考进度 `phase` 停在该点。
- **终点停车**时，进度到达最后一个 `settle` 才开始计时，路线未标注时自动补上。当前四项达标，且按当前车体速度再走一个稳定时长仍在位姿容差内，才持续请求零速度。中途失去条件就重新计时并继续纠偏，纠偏总时限不重置。连续稳定后才返回成功、交还底盘。
- 调参与门容差在 `TrajectoryConstants`。

当前标定路线没有中途门。新增路线时，按[整车场景](../../../../../../docs/reference/verification-scenarios.md#自动路线如何判定停车)独立核对终点，区分正常停车、取消和停车后的偏差。

## 停车交接

单段仍用 `factory.command("straight")`。多段在具体 OpMode 中用 Commands v3 的 `Command.noRequirements` 和协程写顺序。根图由 `super.start()` 建立，电梯只通过根图请求。完整的可执行示例见 [AutoFactoryTest 的 twoLines 和 runTwoLines](../../../../../test/java/frc/robot/opmode/auto/AutoFactoryTest.java)。

1. 先用 `factory.rejectUnknown("out", "back")` 检查登记名。若有拒绝命令，执行它停车并返回。Hold 只用于选模式。运行开始时读一次 `var side = container.alliance()`，全部段共用。
2. `var out = factory.first("out", side)`。用 `out.onGate(1, ...)` 在实测通过时提交一次请求。门从 1 开始，包含末端补的 settle。每门注册一个回调，不同门可以各自绑定。回调只做短操作，不能阻塞。可用 `abortWhen` 读取本次请求是否失败，过门后同拍复核。
3. 检查 `coroutine.await(out).successful()` 和 `out.result() == Result.SUCCESS`。前者只回答调度是否成功。缺门、被抢占、卡门超时和定位失效都要退出。固定的 sequence 不会自动检查这些结果。
4. 如需等机构，用占有 Drive 的命令停车并限时 `waitUntil`，同时观察定位。被抢占或超时均不继续。再次确认本次 `action.ready()` 和定位健康后，调用 `factory.next("back", side, out.endPose())` 并同样检查调度和路线结果。外层 `whenExited` 只撤回自己未完成的请求。
5. 首段重置起点，续段核对计划衔接与实际位姿，都须满足 settle 距离和角度容差。上文的 out、back 是示意名，未部署。现有 straight 和 arc 起点相同，不能直接串接。

## 边界

- 分段不在跟随器内拼接：一条轨迹一次跟随，需要分段就显式拆成两个命令。算法测试继续覆盖连续参考，起始工程不预制复杂路线。
- 取消或故障时停车。`TIMEOUT` / `CANCELLED` / `FAULT` 都不是成功，进度满格也不等于成功。
- 标定及赛季路线都由官方 Choreo 求解导出；模型变化后重新求解并复测，不沿用旧轨迹成绩。

算法实现见 `GatedTrajectoryFollower`；与 Choreo 原生跟随的差异见根 AGENTS 的开发导航。
