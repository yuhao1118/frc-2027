# 收到候选后还要等什么

[返回方法索引](../plan.md#方法索引) · [逐拍判据](../test-plan.md#逐拍对照) · r10 设计对照，已批准

## 等路和交接

**改前的两个调用方问题。** [awaitPlan](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L354) 拼四次查询。`solveVelocity` 还要比较 `offset + output.gateIndex() > passed`，重复推断跟随器刚刚发生的事。

<details>
<summary>展开改造前的原码 · PathfindToPose.awaitPlan 和 solveVelocity 全方法</summary>

```java
private Optional<Plan> awaitPlan(Pose2d pose, double now) {
  Logger.recordOutput("Pathfinding/WaitSeconds", now - planningSince);
  if (now - planningSince >= WAIT_SECONDS) {
    finish(Result.TIMEOUT, Reason.PLAN_TIMEOUT);
    return Optional.empty();
  }
  if (planner.searchFailed()) {
    finish(Result.FAULT, Reason.SEARCH_ERROR);
    return Optional.empty();
  }

  var candidate = planner.pollPlan(pose, state.getVelocity());
  Logger.recordOutput("Pathfinding/RejectReason", planner.rejectionReason());
  if (planner.segmentFailed()) {
    finish(Result.FAULT, Reason.INVALID_TASK);
    return Optional.empty();
  }
  if (candidate.isEmpty()) {
    drive.stop();
    return Optional.empty();
  }
  if (task != null && now - started + candidate.get().duration() > TOTAL_SECONDS) {
    finish(Result.TIMEOUT, Reason.TOTAL_TIMEOUT);
    return Optional.empty();
  }
  follow(candidate.get());
  // 多圈轨迹在建轨当拍交付，组合轮速预检和首次运动输出分两拍完成。
  if (plan.multiTurn()) {
    drive.stop();
    return Optional.empty();
  }
  return candidate;
}
```

```java
@Override
public Optional<ChassisVelocities> solveVelocity(Pose2d pose, Double now, Plan activePlan) {
  var position = pose.getTranslation();
  var output = activePlan.follower().step(now, pose, state.getVelocity());
  if (!finite(output.target(), output.fieldRelativeVelocity())) {
    finish(Result.FAULT, Reason.INVALID_STATE);
    return Optional.empty();
  }
  var target = output.target().getTranslation();
  double error = activePlan.trackingError(position, target);
  Logger.recordOutput("Pathfinding/TargetPose", output.target());
  Logger.recordOutput("Pathfinding/ReferenceSpeedMps", output.referenceSpeedMps());
  Logger.recordOutput("Pathfinding/ErrorMeters", error);
  if (controls == null) {
    Logger.recordOutput("Auto/Phase", output.phaseSeconds());
    Logger.recordOutput("Auto/GateIndex", offset + output.gateIndex());
    Logger.recordOutput("Auto/Clamped", output.clamped());
    Logger.recordOutput("Auto/Status", output.status().name());
    Logger.recordOutput("Auto/TargetPose", output.target());
  }

  if (!planner.canTraverse(task, position, target)
      || !planner.canTraverse(task, previousTarget, target)) {
    finish(Result.FAULT, Reason.BLOCKED_MOTION);
    return Optional.empty();
  }
  previousTarget = target;
  if (error > MAX_TRACKING_ERROR_METERS) {
    finish(Result.FAULT, Reason.TRACKING_ERROR);
    return Optional.empty();
  }
  if (output.status() == Status.TIMEOUT) {
    finish(Result.TIMEOUT, Reason.GATE_TIMEOUT);
    return Optional.empty();
  }
  if (task != null && offset + output.gateIndex() > passed) {
    if (!passGate(activePlan, now, pose)) return Optional.empty();
  }
  if (output.status() == Status.SUCCESS) {
    finish(Result.SUCCESS, Reason.NONE);
    return Optional.empty();
  }

  String stage = "FOLLOWING";
  if (output.clamped()) stage = "SETTLING";
  Logger.recordOutput("Pathfinding/Stage", stage);
  return Optional.of(output.fieldRelativeVelocity());
}
```

</details>

## 从出发读到停车

[原 run 与 applyMotion](../spec.md#对照改造前的入口和速度出口)依次调用。命令要靠三个回调表达等待、暂停与故障。模板里的三个 `return` 都看不出是谁已经停车。两条对位命令仍可用这套模板。

### 一段只有一个执行循环

[拟议的 run 和 followSegment 全文](../spec.md#先读唯一的速度出口)排在同一文件最前面。`stoppedAt` 只存在协程栈，记上次放行的全程门号。`awaitRoute` 只交付合格段。[三桩读取两个数](TunableDouble.md#从启动到采用)，其余入口给默认值。全程只在启动时取一次。各段跟随器沿用同一份反馈，记录随实际计算写入。

[跟随器](GatedTrajectoryFollower.md#一拍跟随)只报告本段的状态。[命令接着用 deliverGate 判断能否交付](../spec.md#先读唯一的速度出口)。每段只有末门停车，普通通过门必须复核实测方向。单目标末门供持稳使用，`Auto/GateIndex` 可以为 1，`Pathfinding/Passed` 仍为 0。

`GateActions` 保存已注册的回调。`ExecutionLog.recordGate` 总记本次 Passed，有回调才在调用前记 ActionGate。两者都不接收跟随器。若回调当拍报告失败，路径为 `fail → finish(FAULT, ACTION_FAILED) → 返回 → onExit`，无二次回调或速度。`onExit` 只撤回本命令的请求。

### 什么情况下重新出发

`holdAtStop`、`onExit`、`onCancel` 紧跟在 `deliverGate` 下方。单目标无动作等待。带门段刚过末门已确认停稳，等动作跨拍才复查实测，`actions.canRelease` 的每一次调用都在 `drive.stop()` 之后。不再重新去抖。最后一段也必须放行，`stoppedAt` 才能等于总门数。任一步失败记录原因后直接返回，正常返回由调度器执行 `onExit`。取消先 `onExit` 后 `onCancel`。未开始的排队取消不能依赖回调。外层协程不得再向新持有者的底盘发停车。

## 等路线

```java
private Optional<TrajectorySegment> awaitRoute(Coroutine coroutine, int passed) {
  double submitted = now;
  if (passed > 0) {
    checks.resetReference(pose);
    log.clearReferenceSpeed();
  }
  var submission = planner.start(goal, passed, pose);
  if (passed == 0) log.recordSubmission(planner.requestId());
  if (submission instanceof Ready(var segment)) {
    log.recordSegment(segment);
    // 近点当拍建好，沿用启动时的实测。只有让出协程后才会有新一拍。
    log.beginStep();
    if (actions.hasFailed()) return rejected(Reason.ACTION_FAILED);
    return Optional.of(segment);
  }
  // 续段已经在 holdAtStop 停车。首次异步提交还没开始计 StepMs。
  if (passed == 0) drive.stop();
  log.recordWaitingForRoute();
  return awaitCandidate(coroutine, submitted);
}

private Optional<TrajectorySegment> awaitCandidate(Coroutine coroutine, double submitted) {
  while (awaitNextCycle(coroutine)) {
    log.recordWaitSeconds(now - submitted);
    if (now - submitted >= PLAN_WAIT_SECONDS) return rejected(Reason.PLAN_TIMEOUT);
    switch (planner.poll(pose, measured)) {
      case Signal.SEARCH_ERROR -> {
        return rejected(Reason.SEARCH_ERROR);
      }
      case Signal.INVALID_TASK -> {
        return rejected(Reason.INVALID_TASK);
      }
      case Signal.WAITING -> drive.stop();
      case Ready(var next) -> {
        if (!checks.fitsBudget(next, now - started)) return rejected(Reason.TOTAL_TIMEOUT);
        log.recordSegment(next);
        // 组合轮速预检和首次跟随分两拍。
        if (!next.multiTurn()) return Optional.of(next);
        drive.stop();
        if (!awaitNextCycle(coroutine)) return Optional.empty();
        return Optional.of(next);
      }
    }
  }
  return Optional.empty();
}
```

`start` 的返回只回答“有没有当场建好”。只有 Ready 和 WAITING 两种提交结果。后者按原时序停车让出，继续等 `poll`。`awaitRoute` 内部消费所有等待。调用者看到空只可能是本次已退出。首次异步提交拍只计 SubmitMs。放行接续时 `holdAtStop` 已停车，提交后要让出，不能多发一次停车或速度。等候选超时、搜索错误和坏任务返回不同原因。多圈交付再让一拍。

## 每次恢复先读这一拍

```java
private boolean awaitNextCycle(Coroutine coroutine) {
  log.endStep();
  coroutine.yield();

  log.beginStep();
  pose = state.getPose();
  now = clock.getAsDouble();
  measured = state.getVelocity();
  var issue = ongoingIssue(pose, measured, alliance.get());
  if (issue != Reason.NONE) return fail(issue);
  if (now - started >= planner.config().budgetSeconds()) return fail(Reason.TOTAL_TIMEOUT);
  if (!checks.advanceMotion(pose)) return fail(Reason.BLOCKED_MOTION);
  if (actions.hasFailed()) return fail(Reason.ACTION_FAILED);
  return true;
}

private Optional<TrajectorySegment> rejected(Reason issue) {
  fail(issue);
  return Optional.empty();
}

private boolean fail(Reason issue) {
  var status =
      switch (issue) {
        case PLAN_TIMEOUT, TOTAL_TIMEOUT, GATE_TIMEOUT -> Result.TIMEOUT;
        case MANUAL_OVERRIDE -> Result.MANUAL_OVERRIDE;
        default -> Result.FAULT;
      };
  finish(status, issue);
  return false;
}

private void finish(Result value, Reason cause) {
  result = value;
  reason = cause;
  log.recordExit(result.name(), reason.name());
}
```

`started` 和 `now` 来自注入的控制时钟。启动或等待失败的优先级见[实测和参考检查](MotionChecks.md)。驾驶站失联时框架先取消命令。Utility 运行中接入 FMS 或急停时不再交付动作或发速。所有让出都经 `awaitNextCycle`，在那里结束当前同步计时，再暂停协程。恢复后才重读位姿与速度，检查不通过就不再轮询或发速。

**日志如何避开暂停时间。** `ExecutionLog.beginRun` 记提交起点并清计时标记，`recordSubmission` 仅记首次 SubmitMs 与请求号。`beginStep` 记录纳秒起点并打开标记，`recordExit` 写完退出结果也调用下列方法。首次异步提交、启动拒绝和暂停中被取消都没有未结束的步骤。续段提交计入放行当拍。只有日志读系统纳秒钟，控制仍用注入时间。

```java
// ExecutionLog。暂停前与终止时共用，每拍最多记一次 StepMs。
public void endStep() {
  if (!measuringStep) return;
  Logger.recordOutput("Pathfinding/StepMs", (System.nanoTime() - stepStartNanos) / 1e6);
  measuringStep = false;
}
```

## 把一趟车走完

用[绑定代码](GateActions.md#在启动前把动作绑到审过的门序)和[原三门测试](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java#L124)逐拍走读。这个测试有停车、通过、停车三门，和三桩的 16 门是两个例子。

1. `RouteGoal.through → run → startFromMeasurement → awaitRoute → RoutePlanner.start`。首次请求号 1，从 PoseState 取真实起点。异步提交拍停车。
2. `readInputs → poll → tryDirect` 或等绕障，逐拍验完三条连接。下一拍 `validateAllAndBuildFirst` 先验完两段，才交首个停车段。后段不可行则不出发。
3. `followSegment → step → advanceReference → deliverGate(1)`。第一门持稳只交一次动作。`holdAtStop` 先停，再读许可。第 25 次才放行，25 次都能看到车已停。
4. 放行拍 `stoppedAt = 1`，`awaitRoute → start(goal, 1, pose)` 用当拍实测。请求号仍为 1，14 s 总钟继续，等路的 1 s 重新计。提交后让出，不在本拍开走。
5. 余段门号 2、3。第二门检查实测方向，第三门仍交付、停车、等许可。成功共 3 次动作、0 次撤回。第一门始终不放行时，14 s 仅交 1 次动作并撤回 1 次。

**到此为止，命令完成一趟。** 若要连续跑两个独立目标，[在 Utility OpMode 编排](PathfindingOpModes.md#两趟谁来串)。同一目标的停车续段仍归 `run`，无需上层重新调度或重开总预算。
