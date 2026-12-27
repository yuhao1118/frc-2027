# 赛场上从哪里读一次寻路

[获批范围](spec.md) · [完整目录对照](plan.md#文件预算和命名) · [逐拍判据](test-plan.md#逐拍对照) · [复查进度](tasks.md)

2026-12-28 · Full r10 · `codex/code-readability` · [基线 main](https://github.com/yuhao1118/frc-2027/tree/a7a0a6609a04760364749cac9036651dc435ed0f)

**查车什么时候能走，先读 [PathfindToPose](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java#L40)。** 训练在 Utility 选 `practice-pathfind` 或 `practice-three-post`。手柄 Back 和单点训练共用地图终点。两车与桌面共用相同的软件路径。当前没有比赛 Auto 选项，旧 Auto ID 需重新选择。

**桌面验收**　本机 410 项通过，30 个整车场景各有通过记录。默认三桩单趟跨批次 31/36，最后一组 5/5。[同进程重启](#同进程三桩重启对照)在本版完成 3/6，补测 `main` 完成 2/2。最后两次失败都触发了旧版已有的采样间隔保护，未见门号或相位沿用。样本不足以判断重构是否改变了间断频率。

**验证边界**　停车真值超差、物理丢时和采样间断均有记录。增益默认值、停车容差、底盘限流与定位时限未变。后续[排版](tasks.md#排版复查)和[注释](tasks.md#注释复查)均通过 Spotless。复查沿用本版已有日志，新增整车样本只跑了旧版。未连接、部署或操作实车。

## 一　看懂车什么时候发速

旧实现读完 [run](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L272) 后，需要到 `DriveCommands.applyMotion` 找速度出口，再回到命令查 `resolveTarget → solveVelocity → passGate`，最后返回模板确认会不会发速。现在顺着同一个命令的头两个方法读。下方省略注解，代码摘录和行数取自[功能验收时的版本](https://github.com/yuhao1118/frc-2027/tree/0f17f770a9e99788f8151f5751c7a47f06ac0b9d)。[当前实现](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java#L40-L109)在展开单行分支后从 370 行增至 536 行，补充注释后为 540 行。

```java
public void run(Coroutine coroutine) {
  if (!startFromMeasurement()) return;
  int stoppedAt = 0;
  while (stoppedAt < goal.lastGateNumber()) {
    var route = awaitRoute(coroutine, stoppedAt);
    if (route.isEmpty()) return;
    var segment = route.get();
    if (!followSegment(coroutine, segment)) return;
    if (!holdAtStop(coroutine, segment.stopNumber())) return;
    stoppedAt = segment.stopNumber();
  }
  finish(Result.SUCCESS, Reason.NONE);
}

private boolean followSegment(Coroutine coroutine, TrajectorySegment segment) {
  var follower = new GatedTrajectoryFollower(segment, planner.config(), feedback);
  while (true) {
    var step = follower.step(now, pose, measured);
    if (!checks.isFinite(step)) return fail(Reason.INVALID_STATE);
    log.recordReference(step, follower.feedback());
    if (!checks.advanceReference(pose, step)) return fail(Reason.BLOCKED_MOTION);
    if (checks.offTrack(step)) return fail(Reason.TRACKING_ERROR);
    if (step.status() == Status.TIMEOUT) return fail(Reason.GATE_TIMEOUT);

    // 先交付末门动作，动作失败时不能把这一段判为成功。
    if (step.gatePassed() && !deliverGate(segment, step.gateNumber())) return false;
    if (step.status() == Status.SUCCESS) return true;

    log.recordFollowing(step.clamped());
    drive.runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
    if (!awaitNextCycle(coroutine)) return false;
  }
}
```

- **一趟归命令。** [等待候选](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java#L223)每拍至多调一次 `planner.poll`，按等待、搜索错误、无效任务或已就绪处理。等路或等动作放行都要停车。总预算 14 秒，单次等路 1 秒。多圈轨迹交付时停车，下一拍重验后再跟。取消和故障经 [onExit](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java#L165) 停车、清搜索、撤回未完成动作。
- **每拍只用一份参考。** 判门可把内部进度对齐到下一拍，几何检查、跟偏、记录与本拍速度仍使用同一个采样。末门先交动作，失败会在报成功和发速度前退出。手柄接管、失去定位或超过预算，均不能拿上一拍结果继续走。
- **三种建段入口。** 近点校验直线后立即返回，远点等原生搜索，带门任务逐拍接门、预检所有段、只交付下一停车段。每次放行都从实测位置重算。三种来源得到同一个 `TrajectorySegment`，后面只有这一套跟随与退出顺序。

**设计模式在代码里怎么认。** [三个静态工厂](../../src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java#L55)把近点、远点和带门结果适配为同一个 `sample(phase)`。近点返回终点和零前馈，带自转的段按时间叠加朝向。`Command` 只向跟随器取一步结果，完全不用识别目标类别来选速度算法。

**同一条线在不同任务中可以有不同答案。** [通行策略](../../src/main/java/frc/robot/pathplanning/input/RouteGoal.java#L87)只有 `map.isSegmentFree(a, b) && allowsSegment.test(a, b)`。[三桩](../../src/main/java/frc/robot/opmode/utility/pathfinding/ThreePostGoal.java#L39)注入额外净距。比如[从 (1.1, 5) 到 (3, 5) m](../../src/test/java/frc/robot/opmode/utility/pathfinding/ThreePostGoalTest.java#L125)，原图允许，三桩任务因线段穿过桩心而拒绝。新目标可以收紧通行条件，不能取消地图上的障碍。

### 从场边问题反查文件

| 要改或查什么 | 打开哪里就够 | 不需要跟着改什么 |
| --- | --- | --- |
| 这拍过门后还会发速吗 | 上述命令的 `followSegment → deliverGate`，1 份文件。查某门具体动作再看调用方对 [GateActions](../../src/main/java/frc/robot/pathplanning/execution/GateActions.java) 的绑定 | 规划、限速和日志 |
| 降低单点两弯间的峰值 | [timeLiveGoal](../../src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java#L94) 与相邻的 `timeSection` 决定应用范围。公式在 [SpeedProfile.reduceSpeedPeaks](../../src/main/java/frc/robot/pathplanning/planner/SpeedProfile.java)，共 2 份 | 三桩、过门、反馈和手柄。跟随中的制动另看 [TrajectoryVelocity](../../src/main/java/frc/robot/pathplanning/follower/TrajectoryVelocity.java) |
| 只调这一趟的平移或航向 | [ThreePost.readFeedback](../../src/main/java/frc/robot/opmode/utility/pathfinding/PathfindingOpModes.java#L90) 锁定本次输入。跟随帧核 `Pathfinding/KpXy、KpHeading` | 标称进度计算、建轨和停车阈值 |
| 换一个赛季目标 | 按 [ThreePostGoal](../../src/main/java/frc/robot/opmode/utility/pathfinding/ThreePostGoal.java) 提供已有语义的 `RouteGoal`。在相应 OpMode 或绑定中选择它，外部来源需记录输入 | 现有命令、跟随器和 Drive。新寻路算法放 `planner`，继续交付段 |
| 查电压恢复后何时解除保护 | [PowerManager.updateProtection](../../src/main/java/frc/robot/subsystems/power/PowerManager.java) | 只改方法名和唯一调用，保护顺序、档位和设备写入不变 |

以上是静态走读。没有组织陌生队员盲测，无法据此声称人读得快了多少。降低单点峰值要多看一次公式定义，这一跳让速度剖面和写回集中在一起。

### 文件和检查放在哪

以下均为 `src/main/java/frc/robot` 下的实际 Java 物理行数。`−` 表示整体移除，`→` 表示职责迁移。完整清单见[设计前后对照](plan.md#文件预算和命名)，测试与资产见[迁移表](test-plan.md#测试和文档目录对照)。

```text
~ Robot / RobotContainer                筛选场地、装配依赖和目标
+ PathfindingAssembly (55)              装配搜索、预热与本车限制
~ commands/drive/PathfindToPose (370)    唯一运行顺序、调度、退出
− commands/drive/FollowTrajectory       固定跟随退出
− opmode/auto/AutoFactory 等 4 份        固定登记退出，两个动态入口移到 Utility
− opmode/utility/Course*、TuningOpModes  固定菜单、试调协议退出
+ opmode/utility/pathfinding/
  ├─ PathfindingOpModes (149)           选单点或三桩，锁定启动值
  └─ ThreePostGoal (64)                 桩位、切向、额外禁行条件
→ pathplanning/
  ├─ input/     NavigationGrid 39 · RouteGoal 118 · TrajectoryConfig 80 · ChoreoWaypoints 191
  ├─ planner/   RoutePlanner 199 · GridSearch 250 · GatePathBuilder 247
  │             TrajectoryGenerator 232 · SpeedProfile 137 · TrajectorySegment 125
  ├─ follower/  GatedTrajectoryFollower 246 · TrajectoryVelocity 103
  └─ execution/ MotionChecks 96 · GateActions 65 · ExecutionLog 218
~ subsystems/power/PowerManager         evaluate → updateProtection
```

[依赖复查](test-plan.md#场边走读)用项目 JDK 25 的 `jdeps -verbose:class -filter:none`、源码 import 与全限定名交叉核对。库内没有对外层机器人的引用。`input` 不依赖其余三包，`planner` 只用 `input`，`follower` 只再读 `TrajectorySegment`，`execution` 读取输入、段与跟随结果，无反向依赖。

| 扫读指标 | 基线 | 当前 | 如何解读 |
| --- | --- | --- | --- |
| 全仓手写 Java 文件 / 方法 / 行 | 264 / 2,355 / 40,725 | 259 / 2,231 / 37,906 | 含仿真库、场景、驾驶站和测试，排除两份生成类 |
| 机器人手写 Java 文件 / 行 | 107 / 13,729 | 111 / 12,871 | 100–250 行是阅读偏好。装配与几何查询不凑行数 |
| 生产文件超过 250 行 | 14 | 9 | 命令保留同一份退出、重验和取消语义。跟随和规划在库里 |
| 方法 ≥50 行 / 嵌套 ≥4 层 / 连续 ≥40 行无独立注释 / 参数 ≥8 个 | 8 / 1 / 11 / 6 | 3 / 1 / 6 / 4 | [统一口径](research.md#这次实际测了什么)，四项不能相加 |
| 原来四个入口 | 命令 603，规划 807，定时 264，工厂 188 | 命令 370，规划 199，定时 232，工厂退役 | 命令最长方法 48 → 26，参数上限 7 → 4，方法最大嵌套 2 → 3，最深处在等候选。原工厂行数不计可读性收益 |
| 普通测试 / 整车场景 Java 行 | 13,770 / 6,078 | 12,818 / 5,094 | 挪回独立断言，删除固定跟随和评分专用用例 |

**哪些检查留在了哪里。** 开局把部署图与原图比对，按文件和点号报告编辑错误。装配命令时只核一次目标和约束是否符合这张图。每拍只读地图已就绪的标志来决定故障优先级。搜索返回的候选、圆角和新接入点会改变实际路线，所以仍须检查通行性。NT 数值只在启动时读。有限正数做乘法仍可能溢出，需要在角速度限幅掩盖错误前拒绝。取消、动作和停稳用当前输入。

断站时 WPILib 2027 alpha-8 的 `OpModeRobot.loopFunc` 将选项置零、关闭当前实例。`DriverStationBackend.isEnabled` 要求驾驶站在线，Commands v3 的 `Scheduler.run` 在推进协程前取消失去作用域或不能运行的命令。删掉绕过框架向已关闭命令问预览的场景，直接检查取消及停车。FMS 和急停会影响训练资格，保留在 Utility。框架在创建选项时会立即调一次 [disabledPeriodic](../../src/main/java/frc/robot/opmode/utility/pathfinding/PathfindingOpModes.java#L40)，即使此时机器人已启动。保留停用判断，避免把这次调用当成停稳预览。近点建好前协程没有让出，复用起步读数，跨拍才查位姿连续性。到门当拍已有停稳结论，等待放行跨拍后才再次查位姿与速度。没有动作则不重复询问同一拍的动作失败状态。

## 二　整车测量

本机 macOS 27.3 arm64，项目 JDK 25、WPILib 2027.0.0-alpha-8、CombatA 仿真。使用现有 `simAcceptance`，按 10 ms 周期跑真实命令。运行编号为当次日志目录中 UUID 的前八位。原始日志和中间 CSV 留在本机，报告只提交实测摘要与本次 [AdvantageScope](../../dashboards/advantagescope/README.md#命令行观测) 截图。

### 默认三桩

下表先列基线的完成样本，再列验收矩阵中的五次和最后简化近点检查后的五次独立启动，练习场 `(1.20, 4.00, 0°)`，平移 / 航向均为 5。每趟都从实测起点接入，按真值方向穿过前 15 门，在第 16 门停稳。验收独立计算整车包络与场地净距、展开航向和退出后 650 ms 的停车误差。下表时长为启动至完成，含接入段，不含出发前预览。

| 运行 | 时长 s | 自转圈数 | 最小净距 m | 最大跟偏 m | 停车 m / ° | 寻路同步峰值 ms | 整车超 10 ms 拍数 / 总拍数，最长 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 基线 2f997287 | 12.105 | 6.0020 | 0.1407 | 0.0947 | 0.0103 / 0.719 | 5.138 | 1 / 1,210，23.834 |
| f0023c5b | 12.720 | 6.0014 | 0.1132 | 0.1081 | 0.0096 / 0.506 | 6.284 | 1 / 1,271，29.676 |
| b07b3fdc | 12.870 | 6.0008 | 0.1268 | 0.1196 | 0.0100 / 0.289 | 6.405 | 1 / 1,286，28.949 |
| aab97643 | 12.719 | 6.0025 | 0.1324 | 0.1002 | 0.0103 / 0.915 | 5.986 | 1 / 1,271，28.268 |
| d039f5d3 | 12.740 | 6.0025 | 0.1153 | 0.1181 | 0.0100 / 0.897 | 6.301 | 1 / 1,273，29.335 |
| 389e7d18 | 12.767 | 6.0028 | 0.1211 | 0.0981 | 0.0102 / 1.011 | 5.168 | 2 / 1,276，27.148 |
| 23fc1d36 | 12.880 | 6.0026 | 0.1135 | 0.1075 | 0.0093 / 0.954 | 6.569 | 1 / 1,287，28.209 |
| 2051a12b | 12.840 | 6.0011 | 0.1272 | 0.0969 | 0.0092 / 0.383 | 6.407 | 2 / 1,283，27.309 |
| 261f957f | 12.211 | 6.0038 | 0.1282 | 0.1031 | 0.0160 / 1.373 | 6.664 | 1 / 1,220，29.474 |
| 8cc74bc8 | 12.840 | 6.0022 | 0.1069 | 0.1190 | 0.0096 / 0.781 | 6.409 | 1 / 1,283，30.170 |
| be300b49 | 12.872 | 6.0013 | 0.1129 | 0.1069 | 0.0105 / 0.479 | 6.039 | 1 / 1,286，30.137 |

表中的十次改后样本都在 14 s 内，旋转满足 2160° ±1.5°，最大跟偏低于 0.25 m。同步工作按 [timing](../../src/simtest/java/frc/robot/course/PathfindChecks.java#L609) 计算，整车超周期另列。以 f0023c5b 为例，整车最长拍在开始等路时，同拍 `SubmitMs` 为 1.409 ms。各次输入时刻、估计与供电有差别，不能由这些数推断提速。其他批次的失败见下文。

![绕过第一根桩后，车沿青色参考驶向下一段](assets/three-post.png)

图 1　aab97643，日志 +12.318 s。预期第二轮通过第 10 门后继续跟随。蓝车为物理真值，在 (2.834, 5.598) m，已过 10 门。青线是本次生成的参考，重叠处不能目测圈数。展开真值航向得到 6.0025 圈。

### 同一套命令跑其他任务

| 整车问题 | 输入和观察 |
| --- | --- |
| 地图单点、Back 与三张年度地图 | 完整练习场从 (5,4,0°) 及偏移 ±0.35 m / ±10° 起步。02c0e258 单点最大跟偏 0.0589 m，停车 0.0102 m / 0.006°。旧版同起点分别 0.0657 m、0.0067 m / 0.040°。Back 从 (9.8,4,0°) 起步。2024、2025、2026 从 (2.25,4.05,0°) 跑 Utility、Back 和菜单 |
| 小场地与拒绝 | 默认和 (6.1,3.3,10°)、(6.5,2.9,−10°)、(5.7,3.1,0°) 都规划到 (9.9,3.1,−45°)。另测短程 Back、菜单、取消和 (2,1,180°) 失视。整场还测红方、未知联盟、禁行起点、松开、接管、锁轮、断连与模式切换。0.39 / 0.40 / 略大于 0.40 m 的近点边界由命令测试核对 |
| 删固定路线后的视觉 | `arena-vision` 以同一手柄输入在 (2,1,0°) 前进、回中、倒退、停车。种子 6766，nominal、offset、reverse 分别核曝光、接纳及真值。一次 nominal 前进 1.8902 m、后退 1.8905 m，沿途定位误差 P95 为 0.031445 m / 0.00666° |
| 删固定路线后的电池和重启 | `arena-power-cycle` 两起点 (2,1) 和 (2,1.2) 验同一电池、轮程、航向与跨停用曝光。例 1046859.7784 s 曝光、1046859.8361 s 停用、1046859.8384 s 交付，相机没有重启。三桩第 8 门停用后看滑行、手柄归位、重新精定位和首门重启，没有重置位姿 |
| 其他 | 前进、倒退实际位移 1.9939、−1.9936 m。另测转向、两项 SysId 取消、手动、电梯、接触、供电、光学、抓地力、历史场地与坡道。连续场景运行 60.77 s，未见物理溢出 |

![地图单点绕过中场，车在南侧路障附近](assets/single-goal.png)

图 2　730e5a9f，日志 +5.881 s。预期从 (5, 4) m 绕障到绿框 (15.2, 4) m，单点无需读桩位。图中车在 (11.181, 1.476) m，紧接着真值最小净距 0.6486 m。全程 4.871 s，最大跟偏 0.1485 m，停车后最大误差 0.0101 m / 0.008°。同样起点在不同批次的跟偏并不相同。

## 三　在线试调与回退

**不推荐据此改默认参数。** 此处验证能写、能看、能撤回。只用本机 NT4 客户端连接 `127.0.0.1:5810`，在原三桩 Utility 停用时写 [两个原生 double](../../docs/guidance/tuning.md)，核对 `/value`。由现有模拟驾驶站启动。核对源输入 `Pathfinding/Feedback/*`、首个有效跟随拍起的 `RealOutputs/Pathfinding/KpXy、KpHeading` 及物理结果。启动后不再读 NT 改本次命令，开始等路时两项实际值仍为零。

| 运行 | 实际 Kp 平移 / 航向 | 观察 |
| --- | --- | --- |
| 30f36eb9 | 5.5 / 5 | 行驶中把航向改到 4.5，NT 已回显，余下跟随仍为 5。完成 6.0023 圈 |
| 98e75744 | 5 / 4.5 | 单独改航向，6.0031 圈 |
| 39be2d10 | 5.5 / 4.5 | 同时偏离默认值 10%，16 门、6.0035 圈，最小净距 0.1188 m、最大跟偏 0.1225 m |
| f1de805f | 5.5 / 4.5 → 5 / 5 | 客户端保持旧发布端，未重写。第一趟第 8 门停用，`CANCELLED / DISABLED`、`Idle`。切 Teleop 归位再选，首门重启并完成 6.0017 圈 |
| 8865ad2e | 5.5 / 4.5 → 5.5 / 4.5 | 关闭旧发布端，归位后确认默认回显，新建发布端再写同组，完成 6.0016 圈 |
| 0b18853d | 5 / 5 → 5.5 / 4.5 | 第 8 门停用见 Idle，归位重选后两项同改，16 门、6.0020 圈，停车 0.0124 m / 1.225° |

- 在桌面仿真中分四次注入 NaN、正无穷、0、负数，在 `INVALID_FEEDBACK` 退出，`RequestId` 未递增、实际增益为 0、底盘 Idle。使用 `run` 直接判源日志，这四次是负例。最大有限值乘角差发生溢出由普通测试检查。
- 首次双项试调，模拟驾驶站只留出了 24.2 ms 的连续合格预览。按原 100 ms 要求拒绝。场景在就绪后多保持 120 ms，再跑即采用两项。没有修改车上阈值。
- 在停用菜单临时预占一个进程内注册名，确认关闭冲突实例只释放自有项，重选恢复 5 / 5。第一次用普通发布端去查 ROBUST 的 `/value` 超时。改用同一原生 ROBUST 配置验证后通过。这段人为占名的操作不留在日常菜单场景。旧发布端重复发送同值可能被去重，切项后请核对新实例的回显。
- 两个 NT 数是独立值，不能推断迟到的写入。用同一进程的归位和重选做对照，没有人操作真实驾驶站或手柄，没有给机器人增加自动返程流程。

![第一趟增益 5.5 和 4.5，切回三桩后恢复为两个 5](assets/feedback.png)

图 3　f1de805f，日志 +3.51 到 +28.91 s。青、橙线是跟随器实际使用的平移与航向增益。右轴绿线是过门数。第八门取消后输出 Idle，中间的 Velocity 属于手动归位。重选后应回到默认，实测两线在 5 重合，重新通过 16 门。退出后曲线保留上一拍值，需结合 Result 和底盘请求判断。

## 四　失败和复测

整车判据比命令自身的估计更严格。下列中断、未过门和超差都计入尝试。没有调宽门线、姿态容差、跟偏阈值、丢时或过期上限。没有按结果选取输入来宣称性能改善。

| 试次和输入 | 最早能定位的差异 | 复查 |
| --- | --- | --- |
| 基线三桩 6ddeb1f5、e75732ba、a0e04068 | 前两次底盘状态年龄 109.44、108.99 ms，第三次两次采样相隔 108.70 ms。原有 100 ms 保护使定位不再精确 | 同起点第四次 2f997287 完成。基线已有中断，尚不能证明底层采样间断原因 |
| 改后三桩 88b056e2、f0df207e，重启 9f11cf45 | `POSE_NOT_PRECISE` 时输入年龄 106.70、107.00、104.07 ms。第二例底盘时间戳间隔约 214 ms，退出拍主循环 1.60 ms。重启在第八门前就已停车，场景随后等到超时 | 默认三桩前 6 趟通过 5，追加两组分别 4/5、4/5。矩阵 5/5，随后两组各 4/5，最终 5/5。相同重启场景复测通过，中断后滑行 0.5155 m，第二趟 6.0018 圈。 |
| 默认三桩 0bc3f550 | 停车估计 0.827°，真值 1.503°，首拍超过 1.5°。此后约 0.2 s 回到容差内 | 命令成功，整车失败。已计入上行第一个 4/5 |
| 两次 NT 重启 ee797e50、dd402007 | 第一例第二趟为默认 5/5，14 门最近真值 10.092 cm，超过 10 cm。第二例从 5/5 换到 5.5/4.5，退出时估计 1.057°，真值 1.530° | 参数按输入采用，整车仍失败。保留发布端复测见 f1de805f。默认换双项第三次 0b18853d 通过。 |
| (5.35,4.35,10°) a05c0c0a，正向响应 4febb6a1 | 首例行进时底盘时间戳停留约 62 ms，跟偏 0.031 → 0.271 m，触发 `TRACKING_ERROR`。后者启动过程中定位输入年龄 104.44 ms，报 `FEEDBACK_FAULT` | 两者退出停车，同参复测均通过 |
| 单点 3e3c81ea、配电 eada94cf | 分别丢失物理时间 6、9 ms。即便终点成功仍不计通过 | 相同参数复测均通过 |
| 默认三桩 abbdd160 | 1047507.592713 s 物理丢时由 0 变为 1 ms，下一拍累计 9 ms | 命令成功，整车失败。下一组首趟通过 |
| 默认三桩 5403c3d6 | 见图 4。退出时真值比估计偏了约 0.87°，650 ms 后仍有 1.742° | 未用真值参与控制。复测 53b13ca3 通过 |
| NT 重启 66f06eb4 | 第二趟已采用 5.5 / 4.5。1047542.050979 s 时底盘输入年龄 70.29 ms，仿真真值与估计分别在 (2.256, 3.967)、(2.397, 4.046) m。第 8 门真值最近 16.15 cm | 1047542.301343 s 跟偏 0.2743 m，`TRACKING_ERROR` 停车。未把采样间断归因于参数 |
| 重启 47d22f74、复测 bb01d296 | 第二趟分别已过 5、0 门，相邻里程计时间戳相差 101.657、108.595 ms。两次均在新数据到达时从 VISION 降到 ODOMETRY | 按[原有 100 ms 条件](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java#L235)中断定位历史。命令报 `POSE_NOT_PRECISE`，同拍 Idle。默认重启共 3/6，最后两次均未完成 |

![命令判成功时，融合航向仍在容差内，仿真真值已超出 1.5 度](assets/heading.png)

图 4　5403c3d6，日志 +16.674 s。停车要求真值航向误差 ≤1.5°。青线估计 0.878°，橙线真值 1.749°。下方同拍从 Velocity 切 Idle。这里能定位误差，不能单凭图判断是融合、控制还是设备采样造成的。

![采样计数停止增长，恢复时精定位撤销并停车](assets/odometry-gap.png)

图 5　bb01d296，日志 +16.312 s。青线在 1577 停留后到 1578，里程计相邻原始样本从 1049012.121943 到 1049012.230538 s。橙线是主循环耗时，间断内最长 3.379 ms。两次复查的 DAQ 失败计数、队列丢样与物理丢时均为 0。定位随后恢复，已失败的请求没有自行恢复发速。需继续查采样线程和设备更新，日志不足以确定根因。

### 同进程三桩重启对照

**重启时有没有沿用上一趟的进度？** 表中有 7 次跑到了第二趟。第一趟在第 8 门转向后取消并停车，用模拟手柄开回起点，重新选择三桩。归位期间不重置定位。第二次 `INITIALIZE` 时请求号均为 2，过门数、门号和轨迹相位均为 0。最后两次也是从头开始，启动 4.310 s 和 0.919 s 后才停车。

原版同名 `restart` 跑固定穿桩。为比较同一任务，给原版三桩 Auto [临时接入相同的驾驶站步骤和判据](tasks.md#怎样复现对照)。本版从 Utility 启动。两边均关闭视频流、保留视觉定位，两项增益均为 5。按第二趟命令运行期间的相邻有效里程计时间戳计算最大间隔。

| 版本与试次 | 第二趟启动 → 退出（相对日志起点，s） | 最大采样间隔 ms | 结果 |
| --- | --- | ---: | --- |
| main · 6b6eb170 | 15.499 → 28.019 | 31.294 | 16 门，6.0011 圈 |
| main · dfaac4cd | 15.368 → 28.049 | 46.367 | 16 门，6.0012 圈 |
| 本版 · e24d3116 | 15.145 → 27.294 | 17.396 | 16 门，6.0016 圈 |
| 本版 · cd6621f3 | 15.326 → 28.176 | 40.400 | 16 门，5.9988 圈 |
| 本版 · 9f11cf45 | 未启动 | — | 第一趟仅过 1 门，输入年龄达到 104.068 ms，停车 |
| 本版 · 1eadef08 | 15.415 → 27.618 | 37.766 | 16 门，6.0018 圈 |
| 本版 · 47d22f74 | 15.262 → 19.572 | 101.657 | 过 5 门后停车 |
| 本版 · bb01d296 | 15.393 → 16.312 | 108.595 | 未过第 1 门即停车 |

**完整场景通过率为本版 3/6、原版 2/2。** 本版真正启动第二趟的 5 次中，3 次完成。最初 3 次原版对照 0046f880、d589a7a6、b1afcaf1 都完成了，但遗漏了关闭视频流的参数，单独记录。发现差异后按相同设置补了表中 2 次。原版对照不计入本版的场景或回放总数。

![原版从第八门取消，经遥控归位后从零走到第十六门](assets/main-restart.png)

图 6　main · 6b6eb170。青线为过门数，橙线为请求号。+10.690 s 取消，归位期间的速度来自 Teleop。+15.499 s 开始请求 2，+28.019 s 完成并停车。

![本版第二次请求从零开始，重新经过五门后故障停车](assets/restart-fault.png)

图 7　本版 · 47d22f74。+10.427 s 取消，+15.262 s 同样从 0 门开始。+19.572 s 从 `RUNNING` 转为 `FAULT`，底盘同拍切到 `Idle`。

**为什么有新样本也会停车？** [输入年龄](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java#L101-L109)看最新样本距现在有多久。[采样间隔](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java#L235-L239)看中间有没有断过。间隔达到 100 ms 就清除定位历史，撤销精确对位确认。[原版也有这一条件](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java#L221-L224)。此时即使 `Healthy=true`，`Precise=false` 仍会让[命令退出](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java#L362-L364)并[停车](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java#L165-L168)。

![旧版单趟在第八门后也出现采样停顿，计数恢复时立即停车](assets/main-odometry-gap.png)

图 8　main · a0e04068，**单趟**，仅用于核对故障。+11.129 s 青线从 1052 增到 1053，原始时间戳从 1044108.581258 跳到 1044108.689959 s，相隔 108.701 ms。与图 5 一样，`VISION` 退到 `ODOMETRY`，命令报 `POSE_NOT_PRECISE` 并停车。

| 发生间断的试次 | 相邻样本间隔 ms | 中间无样本的周期数 | 退出时样本年龄 ms | 间断内主循环耗时峰值 ms |
| --- | ---: | ---: | ---: | ---: |
| main 单趟 · a0e04068 | 108.701 | 9 | 0.143 | 2.126 |
| 本版第二趟 · 47d22f74 | 101.657 | 9 | 3.571 | 2.364 |
| 本版第二趟 · bb01d296 | 108.595 | 10 | 1.056 | 3.379 |

三个窗口均未见设备复位、DAQ 失败、队列丢样、拒收数增长或物理丢时。两次本版故障后约 90 和 71 ms 恢复精确定位，原请求均未重新发速。

**判断**　旧版单趟已出现同类采样间断，两次同条件重启未复现。现有证据能解释本版最后两次为何停车，未见重启时进度残留。六份本版日志来自开发和验收的不同批次，两版的采集时刻与线程调度不同。无法判定间断的根因，也无法排除重构影响了发生频率。本次保留原保护和全部失败记录。

## 五　构建、选图与回放

### 本机检查

- `./gradlew --offline --max-workers=2 --console=plain build :simChecks simScenarios --continue`。机器人 348、仿真库 54、驾驶站 8，共 410 项，失败与跳过均为 0。清单保留 30 项。`build :simChecks -PtestTier=withSpecial --continue` 另跑一次，348 + 52 + 8，共 408 项。两组重叠，不相加。
- [负坐标样例](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java#L345)将查询和目标平移 (−16.125, −3.125) m，按 0、1/2、1 三处还原采样，比较位置、方向、速度和时长。真实年度地图未改。A、B、SIM 在分开的进程用假设备和官方搜索类，重复装配共用一个搜索线程。无图、REPLAY 均不建。
- 用 [field.properties](../../src/main/navigation/field.properties) 换四次配置，执行 `jar stageDeploy stageSimDeploy stageTestFiles :test --tests '*FieldGridTest.selectedDeployTreeMatchesBuildAndField'`。用 `jar tf`、`javap -c` 和逐字节比对复核本车原图、部署副本、源码备份、两个寻路选项和三项响应。完整练习图菜单为 Auto 0、Utility 14、Teleop 1。短程和年度少三桩。驾驶站仍可能保留旧 ID，旧选择明确失败。
- 配置分别为本车完整 / 桌面短程、本车短程 / 桌面完整、本车 2025 / 桌面短程、恢复两端完整。两端文件数分别为 3/2、2/3、2/2、3/3。拒绝年度加短程和不存在的课程。只在完整场附编辑文件。试验发现原先打包要求它必须存在，已改成按文件名收录。临时移走后，单点 18a0c706 和 Back 2344937a 完成，三桩 8627cdd8 预览报 `INVALID_TASK`。已还原输入并核对两份副本。
- 近点 f1f04dff，`run -Pscenario=pathfind-utility -PsimWorld=practice -Dfrc.sim.pose=14.90,4,0`。原整车判据专门验证远点必须收到候选，近点直接看源日志。距目标 0.30 m，1048600.061924 s 请求号从 0 变 1，当拍 SETTLING，NewPath 始终为 false。0.930 s 后 SUCCESS、Idle，末帧距目标约 9.4 mm。
- 按启动进程计，开发与验收期间改后 `simAcceptance` 共 169 次，通过 152 次。默认三桩 31/36，带 NT 试写 8/12，其余 113/121，含一次临时占名夹具失败。另有六次 `run` 核对四个坏值、缺编辑文件与近点。最后一轮菜单、取消、单点、Back、联盟拒绝、短程、2025 单点、2026 Back 均通过，重启及复测见图 5–8。

### 同版回放

本次改后的 175 份独立源日志全部重算，含失败与负例。`replay-compare` 略过框架自身耗时，配成 24,772 对输出。原始差异共 802 对，包括 175 对控制台文本、479 对寻路计时（SubmitMs、ReceiveMs、ValidateMs、GenerateMs、StepMs）及 148 对 `Scheduler/Events` 的 JSON 键序差异。

扣除控制台和五项计时后，逐时刻核对 23,997 对输出、2,230,474 个样本，数值容差 1e−9。按原时刻和顺序解析 3,746 条调度事件，仅忽略对象键序。未发现未配对样本或控制分歧。只在源端出现的 38,351 项仿真信息、告警、日志接收耗时与 `MapFile` 未计作一致。回放能复现当时的决定，原任务是否达标仍以整车验收为准。

删除本机三桩编辑文件时另回放了 1eadef08，仍可从原日志的编辑点、地图和当拍候选重建。另取 39be2d10 的副本，以 WPILib 日志接口分别删去 `KpHeading` 或改成字符串。两份坏输入都在 `FeedbackInputs.fromLog` 报缺失或类型不符。Gradle 的 `run` 在程序退出后仍打印成功，判断依据为机器人错误栈。两份副本只用于验证解析边界，不计入行驶样本。

![原始与重算日志的过门数、跟偏和结果在同一时刻重合](assets/replay.png)

图 9　1eadef08，+3.34 到 +28.99 s。预期在门 8 中断，归位后重走。原始与重算都在 1047309.936031 s 取消、1047314.871324 s 清门号重启，1047327.074346 s 完成 16 门。光标处两边均过 5 门，跟偏 0.080704 m。取消后到重启前的横线是保留的最后读数。

### 如何重跑

在项目根目录运行。日志查询使用[环境准备](../../docs/guidance/workspace-setup.md)中的 `AGENT_VENV`，本次使用 Python 3.12 与 2027 alpha-8 的 NT 和日志库。

```sh
./gradlew --max-workers=1 simAcceptance -Pscenario=pathfind-three-post \
  -PsimWorld=practice -Dfrc.sim.pose=1.20,4.00,0 -Dfrc.sim.vision.streams=false
# SOURCE 取本次输出的 source.wpilog 绝对路径。结束 SIM 后再启动 REPLAY。
unset HALSIM_EXTENSIONS
AKIT_LOG_PATH="$SOURCE" ./gradlew run
# REPLAY 取刚生成的回放文件。含空格的路径需加引号。
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py replay-compare "$REPLAY" --out "$REPLAY.csv"
```

其他场地、短程、菜单及保护按[现有场景说明](../../docs/reference/verification-scenarios.md)和[验收矩阵](test-plan.md#获批后的运行顺序)操作。图 1、2 使用训练布局调整相机。图 3–9 直接在原生曲线页绑定图例字段。旧版首页无法在本机 CLI 载入，将 [training.json](../../dashboards/advantagescope/training.json) 的版本与文档页路径同步到 AdvantageScope 27.0.0-beta-2。用独立会话和仓库资产重启，9 页均已载入。

## 六　评审结论与缺口

| 维度 | 结论 | 依据和边界 |
| --- | --- | --- |
| 需求完整性 | 代码和桌面验证完成 | FR-1–3、7 的入口与阅读成本见第一节，FR-4–6 的控制与退役见第二、四节，FR-8–9 的调参与部署包见第三、五节 |
| 范围控制 | 保留原边界 | 去掉固定跟随、资产、申请协议和评分。保留 Choreo 关键点和约束、必要安全判断、三项响应与其他独立标定。未换设备、场地、状态图、视觉算法或仿真物理 |
| 设计合理性 | 走读符合预期 | 一个命令持有 Drive，一段一个跟随器。三桩的额外净距只由任务给出。同类目标不用复制跟随。命令从草稿估计的 362 行到实装 370 行，保留退出与取消的上下文 |
| 行为正确性 | 有未消除的波动 | 30 个场景均有通过记录。跨批次出现输入间断、真值超差和丢时，详见第四节。不可据此判断实车稳定性 |
| 边界与回归 | 有正反样本 | 旧菜单、过门方向、动作失败、失视、断站、接管、重启、负原点、坏输入和回放。没有为了通过而放宽标准 |
| 一致性 | 代码和使用入口已同步 | 改门速走建轨，改反馈走 Utility，换地图先看部署配置。轮径从独立调车入口读，旧固定日志用旧版本复核。场景和调参有实际输入，轮径与旧档案只做走读 |
| 交付可信度 | 可复查，限桌面 | 9 张图与重跑步骤随分支提交。没有陌生队员试读、人工驾驶站或真手柄测试，没有 Windows、Systemcore 实机、A/B 实车源日志、部署或运动结果 |

**与方案的差别。** 保持 r10 的接口与任务边界。落实用户对减少防御性检查的补充，去掉不能通过框架发生的断站预览与同拍重复判定。修正编辑文件缺失时的打包行为、布局兼容和场景中的等待时序。没有给调参加审批、幅度或轴数限制。现场标定与实车验收仍需另行安排。
