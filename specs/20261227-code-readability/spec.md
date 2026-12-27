# 在赛场上读懂一次寻路

2026-12-27 · Full · r10 已获用户批准 · [实施与验收报告](report.md)

[完整目录前后对照](plan.md#文件预算和命名) · [装配与真实目标](plan.md#把机器人接到库上) · [全仓实车限制清单](examples/DriveResponse.md) · [在线试调](examples/TunableDouble.md) · [十队源码和全仓排查](research.md) · [验证](test-plan.md) · [任务](tasks.md)

**实车和仿真用同一套实时寻路。三桩的平移、航向可以单改或一起改，幅度由现场人员和 AI 决定。** [PathfindingOpModes](examples/PathfindingOpModes.md#菜单和-back-分别怎么接入) 只留单点和三桩。三桩选中时开放两个 `TunableDouble`，人启动时读一次。程序检查有限正数和实际运动条件，跟随日志确认采用值。去掉专用试调菜单、申请、回执、`Trial` 和自动评分。[8 个文件与具体调用行](examples/TunableDouble.md#删除哪些文件改哪几行调用)列在一起。

**训练由 Utility 编排，一趟由 Drive 命令执行。** [PathfindToPose](#先读唯一的速度出口) 从实测起步，等路、跟随、过门、停车、放行和取消。三桩六圈只调度一次，头尾共用一份超时预算，期间 Drive 只有一个拥有者。

**驾驶站选什么。** 两项练习从 Auto 搬到 Utility，同名也要重选。[旧 ID 不转译](examples/PathfindingOpModes.md#菜单身份和取消)。本工程此时没有比赛 Auto 选项，训练只能单独启动。实车和 SIM 都有[三项独立响应](examples/DriveResponse.md#三项响应怎样进入实车)。完整练习场 14 项 Utility，短程与年度 13 项。三项响应需要完整练习图和净空。Back 仍从 Teleop 直接绑定同一命令。赛季比赛流程将来写在 `opmode/auto`。

| 从哪个问题开始读 | 读到哪里可以停 |
| --- | --- |
| 谁编排？ | [两个入口与实际调用链](examples/PathfindingOpModes.md#走一次三桩)。同包 `ThreePostGoal` 解释三桩净距和切向。单点直接取 `grid.goal()`。只有三桩读反馈参数，其他入口给默认值 |
| 谁占用 Drive？ | `commands/drive/PathfindToPose` 执行一次 `RouteGoal`。多趟、重试和分支写在 [OpMode 的 Java 协程](examples/PathfindingOpModes.md#两趟谁来串)。[装配](plan.md#把机器人接到库上)不作调度决定 |
| 能否跨赛季？ | `pathplanning` 保持 `input / planner / follower / execution`。执行包只含 `MotionChecks / GateActions / ExecutionLog`，不控制循环。[换动作、检查、算法与策略](plan.md#执行包该不该知道机器人) |

**三个场边问题。** 按提案静态走读，只计必读的业务文件。没有队员计时结果。

| 场边问题 | 读到哪里可以停 | 哪些细节可以略过 |
| --- | --- | --- |
| 最后一门动作失败，这一拍还能发速度吗？ | **1 个文件**。`PathfindToPose.run → followSegment → deliverGate`。失败先返回，`onExit` 停车撤回。查注册约束才打开 [GateActions](examples/GateActions.md#绑定前后) | AD*、建轨、门号换算、菜单和日志字段 |
| 改速度要懂多少东西？ | [把三桩第 7 门调慢](examples/TrajectoryGenerator.md#场边想让第-7-门慢一点)，只改 Choreo 约束，进出两段都会受影响。改跟随时的制动曲线看 [TrajectoryVelocity.calculate](examples/GatedTrajectoryFollower.md#只读制动上限)。改在线建轨的峰值看 `SpeedProfile` 和 `TrajectoryGenerator.timeLiveGoal`。改前先区分这三个问题 | 无需改命令循环、动作和搜索。更改上限后还须重验可行性与停车距离 |
| 新增一种目标来源会动到跟随吗？ | 同样的单点或门序只在来源处产出 `RouteGoal`。已知点用 `toPose`，门序用 `through`。能复用已有格式就连生成器都不变 | 新文件仍需校验、记录和回放。若要求移动目标连续重规划，须另评刷新与失效规则 |

## 先读唯一的速度出口

[现有命令](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L271)调用通用模板，模板再三次调用命令。要知道这一拍会不会发速度，得分清三个空值出口。还要比较 `offset + output.gateIndex() > passed` 才知道刚刚过门。对照原 [run 与 applyMotion](#对照改造前的入口和速度出口) 和 [awaitPlan 与 solveVelocity](examples/PathfindToPose.md#等路和交接)。

**r10 拟议的前两个方法全文。** `goal` 由菜单或绑定选好，调度时才读真实起点。`awaitRoute` 内部停车等待，只在失败时返回空。下面这两个循环就是三类 Goal 的执行模板。外层只管哪一段可以开始，内层只管这一拍能否发速。读到这里不需要知道建轨、门下标、参数来源或日志键。

```java
@Override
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

<details>
<summary>继续往下读同一份命令 · 过门、停车许可、退出和取消的完整实现示例</summary>

```java
private boolean deliverGate(TrajectorySegment segment, int number) {
  if (!goal.requiresWaypoints()) return true;
  var crossing = measured.toFieldRelative(pose.getRotation());
  if (number != segment.stopNumber() && !segment.crossingGateForward(goal, number, crossing))
    return fail(Reason.WRONG_DIRECTION);
  var action = actions.actionAt(number);
  log.recordGate(number, action != null);
  if (action == null) return true;
  action.run();
  if (actions.hasFailed()) return fail(Reason.ACTION_FAILED);
  return true;
}

private boolean holdAtStop(Coroutine coroutine, int number) {
  if (!goal.requiresWaypoints()) return true;
  while (true) {
    drive.stop();
    if (actions.canRelease(number)) return true;
    log.recordWaitingForAction();
    if (!awaitNextCycle(coroutine)) return false;
    if (!checks.atStop(number, pose, measured)) return fail(Reason.TRACKING_ERROR);
  }
}

@Override
public void onExit() {
  log.clearReferenceSpeed();
  drive.stop();
  planner.cancel();
  if (result != Result.SUCCESS) actions.withdraw();
  if (controls != null && (controls.pathfindHeld() || controls.alignmentHeld()))
    controls.suppressAssist();
}

@Override
public void onCancel() {
  if (result == Result.RUNNING) finish(Result.CANCELLED, cancellationReason());
}
```

</details>

**用同一拍检查数据流。** [提前过门用例](examples/GatedTrajectoryFollower.md#一拍跟随)在 1.80 s 采到 x=0.81 m，判门后内部推进到 2.00 s。日志、跟偏和验障都只读这一份 `step`。实测过门方向也用计算前读出的同一个 `measured`。若方向错误，`deliverGate` 在记通过和调用动作之前退出。若动作报告失败，已交付的门号仍有记录，成功和速度两条分支都到不了。两种失败都由 `onExit` 停车。

- **为什么不用 `while (!route.isComplete())`？** 过最后一门的同一拍仍可能验障失败、动作失败或等机构。进入循环前单独读完成标志，容易漏掉最后一次交付。跟随器只报告本段进度。命令在停车许可通过后才宣布整趟成功。
- **故障和取消的区别。** `fail` 记录首个退出原因。正常返回和抢占都由 `onExit` 清参考速率、停车、取消规划，未成功才撤回本次动作，必要时抑制仍按住的辅助键。抢占接着由 `onCancel` 写取消原因。等路、跟随、等许可每次恢复均先查本拍。详见[从提交到退出的改前与改后代码](examples/PathfindToPose.md)。
- **为什么把采样和算速度一起交给 `step`？** 一拍可能先按旧相位算推进量，再按新相位取目标，通过门时内部相位还会前移。检查、日志和速度必须引用同一次目标。拆成几次可独立调用的读写，会让调用次序决定结果。见 [Step 的数据](examples/MotionChecks.md#参考检查实际收到哪些量)。

**从调用看设计模式。** `PathfindToPose` 是 Commands v3 的 Command。`run` 是唯一执行模板，用普通方法组合，协程保存放行位置。`RoutePlanner.start / poll` 是规划门面，隔开候选刷新和预检。`RouteGoal.canTraverse` 把练习规则作为策略传入。[注册一次电梯动作](examples/GateActions.md#交付放行与替换)用 Runnable 交付、BooleanSupplier 查许可，库只存绑定。`ExecutionLog` 接收结果，没有事件总线。读者从上到下能看到“采样、检查、交付、发速”的先后。

**按一次改动反查。** 在三门示例里把等电梯从停车门 1 挪到停车门 3，只改任务交给 `onGate` 和 `releaseWhen` 的编号，重核门序。把跟偏上限从 0.25 m 改成经验证的新值，只改 `MotionChecks.offTrack` 使用的阈值。若想在等许可时更改超时策略，回到命令看 `awaitNextCycle / holdAtStop`。三者从未共享一个可改写的进度表。

## 三个 Goal 在哪里合流

| 入口与条件 | 等路时发生什么 | 最早哪一拍能跟随 |
| --- | --- | --- |
| Nearby Goal，单点距离 ≤ 0.40 m | 校验短线。以目标位姿、零前馈、零时长和一个停车门交付 | 提交拍。仍需纠偏、低速、持稳与预测 |
| Live Goal，单点距离 > 0.40 m | 提交实测起点和目标。拒绝坏候选后继续等，用最新实测接入并建轨 | 合格候选交付拍。禁止直线兜底 |
| Segment Goal，指定门序，近门也要经过 | 每拍只接下一门。全部余段都可行才交付首个停车段。放行后重算余程 | 普通段交付拍。多圈段交付拍停车，下一拍重查再走 |

`practice-pathfind` 与 Back 共享单点入口，`practice-three-post` 提供 16 道门，保持 15 次定向通过、终停和六圈自转。[短程](examples/DriveResponse.md#短程怎样选择)和年度场地只显示单点寻路。[旧日志中的短程起点离目标 3.805 m](research.md#短程摆位和近点是两个条件)，走的是 Live Goal。仅蓝方且地图、定位等条件具备时可走。实车与 SIM 均可从 Utility 和 Back 寻路。REPLAY 按源日志重算，不启动搜索。三种名称只描述建段方式，菜单和执行循环都无需出现三个分支。

[把一趟车走完](examples/PathfindToPose.md#把一趟车走完)用真实的停车、通过、停车三门测试逐拍追到退出。三桩菜单本身没有挂这些测试动作。

## 试调也走这一条路

人选 `practice-three-post`，保持停用。以仿真为例，AI 分别向 `/Tunables/ThreePost/` 下的 `KpXy/tune` 和 `KpHeading/tune` 写 5.5 与 4.5。两个键独立送达，人核对两项 `/value` 后启动。`startFromMeasurement` 读取当时两值，核数值和停稳，不限制相对默认值的幅度和改动项数。首个有效 `step` 才写实际 `Pathfinding/KpXy` 与 `KpHeading`。等路中取消，两项仍为 0。重建三桩恢复默认。[从写值到回放](examples/TunableDouble.md)。

## 评审范围与验收

| 编号 | 这版做什么 | 怎么知道做到了 |
| --- | --- | --- |
| FR-1 | 按读者问题组织一个执行循环，减少回跳 | 用上面三题和[场边走读](test-plan.md#场边走读)比对实际调用栈、文件和误判。能从入口找到唯一速度出口和失败停车 |
| FR-2 | 按行为命名和放置实现，优先 100–250 行 | [目录与预算](plan.md#文件预算和命名)逐项核实际职责。超长说明共读理由。命令包不塞新的规划辅助类，删除同义中转 |
| FR-3 | 保留三种实时建段和一套跟随 | 首拍、采样、相位、门序、区间约束、六圈、停车续段、方向和预算逐拍与原任务对照。换同类来源不改执行和跟随 |
| FR-4 | 保留安全、记录和回放。配电只改 [PowerManager.updateProtection](examples/PowerManager.md) | 缺图、接管、断连、失视、故障与超时停车，取消只撤本次。保护阈值、滞回和发布时点不变 |
| FR-5 | 收敛现有验证 | 在原测试中迁移保留行为。独立验证、SIM、REPLAY 与未验证项分别报告，不新增一套验收框架 |
| FR-6 | 两项实时训练归 Utility。退役固定训练、固定执行器、已求解资产与旧菜单 ID | [退役清单](test-plan.md#固定路线退役清单)与[受影响验收](test-plan.md#借用了固定轨迹的验收)逐项对应。保留 Choreo 编辑、原三桩、独立调车 |
| FR-7 | 库能跨赛季复用，入口与细节有主次 | 库内无机器人反向依赖。换赛季路径不改算法，换搜索不改命令。核[依赖](test-plan.md#场边走读)和[非零原点](test-plan.md#把同一张地图平移一次) |
| FR-8 | 保留 PR29 在线换值、核实采用、复验与回退 | [试调验收](test-plan.md#试调验收)用原三桩验单项与两项同改、异常、回退及同版回放。实车同样开放，现场操作单独授权。不做专用协议与自动选优 |
| FR-9 | [撤销仅因平台关闭的实车功能](examples/DriveResponse.md)，清理相应断言和说明 | 两车、SIM 按相同场地条件运行寻路与响应。保留起步、反馈、制动和故障检查。轮径只修说明。仿真工具、设备能力及回放边界分别验 |

**评审取舍。** [同一口径](plan.md#文件预算和命名)下生产文件 26 → 30，比 r8 的提案少三份。库有 15 份。`PathfindToPose` 草稿 362 行，前两个方法连读 34 行。超出 100–250 行偏好，代价和[方法测量](research.md#按改后方法复查)单列。保留[负坐标地图](test-plan.md#把同一张地图平移一次)验收。固定路线途中撞墙验收退出，其他独立场景改用新输入。两端菜单相同，沿用开局场地记录，历史日志留原版读取。普通和年度单点场景名改为 `pathfind-utility / pathfind-season-utility`，菜单任务的 `Pathfinding/Source` 改为 `UTILITY`。

**实车包含在交付范围。** `COMBAT_A / COMBAT_B / SIM` 共用地图读取、编辑点、一个官方搜索器和三桩参数。`REPLAY` 恢复输入。[实车短程](examples/DriveResponse.md#短程怎样选择)建议在 `field.properties` 里选 `robotCourse=pathfind-short`，默认留空。三项响应随实车包提供，不增模式开关。[从选图到启动](examples/TunableDouble.md#实车与仿真共用一条路径)。部署、实车写值与动车需现场授权，验收见[实车调试](test-plan.md#实车调试)。

**边界。** [全仓排查](research.md)仍保留，其他重构按本次反馈暂停。只有出现独立的场边问题再分项讨论。整车、视觉、仿真、脚本仅做实时寻路接入、菜单迁移、固定退役和试调调整，不改机构、根图、物理模型、定位融合、设备 IO、依赖或控制限值。沿用项目 [spec 流程](../../docs/guidance/spec-driven-development.md)，沿用[上一轮的测试分层](../20261226-test-tiers/test-plan.md)，不重写已归档结论。

## 对照改造前的入口和速度出口

按 `run → applyMotion → readInput → resolveTarget → solveVelocity → applyMotion` 的实际调用读。中间的[输入检查](examples/MotionChecks.md#资格检查与运动历史)和[等待候选与求速](examples/PathfindToPose.md#等路和交接)另有原码。`applyMotion` 仍供两条对位命令使用。

<details>
<summary>展开改造前的原码 · PathfindToPose.run 与 DriveCommands.applyMotion</summary>

```java
@Override
public void run(Coroutine coroutine) {
  long begin = System.nanoTime();
  previewing = false;
  logTask();
  plan = null;
  result = Result.RUNNING;
  reason = Reason.NONE;
  started = clock.getAsDouble();
  planningSince = started;
  waitingAction = false;
  offset = 0;
  passed = 0;
  Logger.recordOutput("Pathfinding/Passed", 0);
  Logger.recordOutput("Pathfinding/ActionGate", 0);
  Logger.recordOutput("Pathfinding/Interval", 0);
  var pose = state.getPose();
  previous = pose.getTranslation();
  previousTarget = previous;
  var problem = readiness();
  logReadiness(problem);
  logStart(pose);
  if (problem != Reason.NONE) {
    reject(problem);
    return;
  }
  Plan immediate = null;
  if (isNearbyGoal(previous)) immediate = planner.startNearbyGoal(pose, goal());
  else if (task == null) planner.startLiveGoal(previous, goal());
  else planner.startSegmentGoal(task, 0, previous);
  Logger.recordOutput("Pathfinding/SubmitMs", (System.nanoTime() - begin) / 1e6);
  Logger.recordOutput("Pathfinding/RequestId", planner.requestId());
  if (immediate != null) {
    follow(immediate);
  } else {
    drive.stop();
    Logger.recordOutput("Pathfinding/Stage", "WAITING");
    coroutine.yield();
  }
  while (result == Result.RUNNING) {
    long before = System.nanoTime();
    DriveCommands.applyMotion(drive, state, this);
    Logger.recordOutput("Pathfinding/StepMs", (System.nanoTime() - before) / 1e6);
    if (result == Result.RUNNING) coroutine.yield();
  }
}
```

```java
static <I, T> void applyMotion(Drive drive, PoseState poseState, Motion<I, T> motion) {
  var pose = poseState.getPose();
  var input = motion.readInput(pose);
  if (input.isEmpty()) return;

  var target = motion.resolveTarget(pose, input.get());
  if (target.isEmpty()) return;

  var fieldVelocity = motion.solveVelocity(pose, input.get(), target.get());
  if (fieldVelocity.isEmpty()) return;

  drive.runVelocity(fieldVelocity.get().toRobotRelative(pose.getRotation()));
  motion.updateStatus(pose, input.get(), target.get());
}
```

</details>

## 版本与状态

| 版本 | 评审记录 | 用户确认 |
| --- | --- | --- |
| r1 | 初版按四个类示范。用户指出范围偏窄、非命令混入命令包、规划名词含混、缺少设计模式的实际协作 | 未批准，已由 r2 取代 |
| r2 | 扩大到全仓，比较七队和目录分工。用户指出方法、数据流和执行模板仍欠深入 | 未批准，由 r3 取代 |
| r3 | 补方法和全仓方案。用户明确只留三种 Goal、共用跟随，保留 Coroutine OpMode 与本队根图，收紧其他模块 | 未批准，已由 r4 取代 |
| r4 | FR-1–3 聚焦认知整合，FR-4 收窄保护改动，FR-5–6 合并验收和退役范围。用户肯定主线，指出赛季耦合、库根平铺和试调丢失 | 未批准，由 r5 取代 |
| r5 | FR-1–5 保留统一主线、保护与验证，FR-6 只撤固定专用部分，FR-7–8 加入跨赛季方向、实际接线与 PR29 迁移 | 仅认可 pathplanning 分层，整体由 r6 取代 |
| r6 | FR-1–3 明确目标、命令和本车支持代码分工，单拍共享采样。FR-7 补原图平移与错误坐标反例。保留其他范围 | 认可执行命名方向，随后提出并入子包。整体由 r7 取代 |
| r7 | FR-1–4、7 把执行判据放到通用子包，留一个持有 Drive 的命令，三桩移出 field。FR-6、8 区分试调入口与跨模式协议。其余范围和安全要求不变 | 用户要求训练仍按 OpMode、Command 分工，由 r8 取代 |
| r8 | FR-1–2、6–8 合并四项 Utility 入口，撤销独立 practice 包，保持一个原子寻路命令和库层次。FR-4–5 补菜单身份、作用域、回放和裁剪验收，FR-3 保持三类 Goal | 用户认可其余方向，要求删除专用调参协议，由 r9 取代 |
| r9 | FR-3、4、6、8 实车与 SIM 共用寻路和三桩原生 Tunable。删除桌面限制、专用菜单、协议与评分。FR-5 补两车装配、实际值、回退与同版回放。FR-1、2、7 保持 | 用户明确要求实车可调，随后要求撤去调参幅度和项数限制，扩查实车入口。未批准，已由 r10 取代 |
| r10 | FR-8 取消 ±5% 及单项限制。FR-9 实车可选短程、运行三项响应，校正轮径说明。FR-4–6 删计划中的源平台字段，复查打包、回放与相关测试。FR-1–3、7 保持 | 用户明确批准 r10，实施和验收后推送 PR，不合入 main，不部署实车 |
