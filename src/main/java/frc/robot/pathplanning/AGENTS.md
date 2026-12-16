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

## 跟随算法

`FollowTrajectory`（`commands/drive/`）对单条 Choreo 轨迹做过点门控跟随，核心算法在 `GatedTrajectoryFollower`（纯算法，可回放）：

- **普通路段**按时间跟随：命令 = 轨迹速度前馈 + 位置 PID，始终同一个公式。
- **遇到 `pass` / `settle` 事件**：必须按实际位姿与速度验收才推进参考进度 `phase`；未通过时 `phase` 卡在门时间。参考位姿与速度随 `phase` 连续，不出现两阶段跳变。
- 末端无显式 `settle` 时自动补一个，保证终点必须验收到位。
- 调参与门容差在 `TrajectoryConstants`。

> pass 门只验位置（过点不停）；settle 门验位置、朝向、速度、角速度并持续一段时间（停车到位）。当前标定路线没有中途门，只有末端自动补的 settle；为赛季路线加 pass/settle 中途门是后续工作。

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
