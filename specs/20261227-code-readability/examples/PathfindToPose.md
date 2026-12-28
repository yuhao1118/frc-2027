# 从第一个周期读到停车

**r16 实现。** [r14 的实际命令](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L33-L177) · [更早的 540 行版本和 r14 对照](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/examples/PathfindToPose.md) · [编译器和日志证据](../research.md#协程检查器能看见什么) · [验收](../test-plan.md#寻路在第几拍发速)

**读到 `cycle.yield()`，这一拍就结束。** 下一行只有在调度器恢复命令时才执行。三处共用 `readAndCheckMotion()`，它只读输入和检查，不再让出。下文从 `run` 到 `readAndCheckMotion` 的四个方法取自当前代码。退出钩子沿用 r14。

## 原先的调度点藏在哪里

r14 的 `follow` 用 `do … while (awaitNextCycle(cycle))`。想知道第一次发速和最后一次停车之间隔了几拍，要跳到循环尾，再翻进辅助方法。`awaitRoute` 还有两种不同的等待。

```java
// r14 的 awaitRoute，靠近返回处
if (segment.multiTurn() && !awaitNextCycle(cycle)) {
  return null;
}
```

等待候选时每拍都要停车再等。多圈段已经就绪，只需把轮速预检与首拍跟随分开一次。这第二个决定属于两个阶段的交接，放在 `run` 中最容易辨认。

## 一趟只调度一次

[两个 Auto](PracticeAuto.md) 和 Back 共用以下入口。`run` 每轮处理一个停车段。提交、检查整段预算、记录轨迹都已在 `awaitRoute` 内完成。只有 `multiTurn()` 才在交付和跟随之间让出一次。

```java
@Override
public void run(Coroutine cycle) {
  log.beginStep();
  readMotion();
  started = now;

  // 三桩启动时只读一次。停车后重建的是下一段轨迹，增益和总时限不变。
  var feedback = readFeedback.get();
  boolean ready = canStart() && feedback.isPresent();
  log.recordStart(pose, planner.requestId(), ready);

  if (!ready) {
    log.recordExit("FAULT");
    return;
  }

  int stoppedAt = 0;

  while (stoppedAt < goal.lastGateNumber()) {
    var route = awaitRoute(cycle, stoppedAt);

    if (route == null) {
      return;
    }

    // 多圈段已完成轮速预检，下一拍再开始跟随。
    if (route.multiTurn()) {
      log.endStep();
      cycle.yield();

      if (!readAndCheckMotion()) {
        return;
      }
    }

    if (!follow(cycle, route, feedback.get())) {
      return;
    }

    stoppedAt = route.stopNumber();
  }

  log.recordExit("SUCCESS");
}
```

`follow` 只有停稳后才返回真。中间停车门在同一拍进入下一段的 `planner.start`，终点在同一拍记录成功。没有循环尾的额外等待。

## 等路时先停车

近点直接返回 `Ready`，跳过等路循环。远点或带门路线先得到 `WAITING`。每次恢复先读当前状态，总时限和本次等待上限都通过才接收候选。拒绝一个候选不会重置提交时间。

```java
private TrajectorySegment awaitRoute(Coroutine cycle, int stoppedAt) {
  checks.reset(pose);
  double submitted = now;
  var route = planner.start(goal, stoppedAt, pose);

  if (stoppedAt == 0) {
    log.recordRequest(planner.requestId());
  }

  while (route == Signal.WAITING) {
    drive.stop();
    log.recordWaitingForRoute();

    log.endStep();
    cycle.yield();

    if (!readAndCheckMotion()) {
      return null;
    }

    log.recordWaitSeconds(now - submitted);

    if (now - submitted >= PLAN_WAIT_SECONDS) {
      log.recordExit("TIMEOUT");
      return null;
    }

    route = planner.poll(pose, measured);
  }

  if (!(route instanceof Ready(var segment))) {
    log.recordExit("FAULT");
    return null;
  }
  if (goal.requiresWaypoints()
      && now - started + segment.duration() + SETTLE_STABLE_SECONDS
          > planner.config().budgetSeconds()) {
    log.recordExit("TIMEOUT");
    return null;
  }

  log.recordSegment(segment);
  return segment;
}
```

带门时用全程已过去的时间加本段时长和 `SETTLE_STABLE_SECONDS` 预留停车时间。取消在生成器里另算未来段的总预算。实际运动和多圈交接仍受每拍截止检查约束。

## 跟随时先处理这一拍

`while (true)` 从现有输入直接采样。超时、验障失败、过门通知和成功停车都在唯一的速度出口之前。需要继续跟随或等候停稳时，才发本拍请求并让出。

```java
private boolean follow(Coroutine cycle, TrajectorySegment route, Gains feedback) {
  var follower = new GatedTrajectoryFollower(route, planner.config(), feedback);

  log.recordFeedback(feedback);

  while (true) {
    var step = follower.step(now, pose, measured);
    log.recordReference(step);

    if (step.status() == Status.TIMEOUT) {
      log.recordExit("TIMEOUT");
      return false;
    }
    if (!checks.advanceReference(pose, measured, step)) {
      log.recordExit("FAULT");
      return false;
    }

    var gate = step.passedGate();

    if (gate != null && goal.requiresWaypoints()) {
      log.recordGate(gate.number());
      gateListener.accept(gate.number());
    }

    if (step.status() == Status.SUCCESS) {
      drive.stop();
      return true;
    }

    drive.runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
    log.endStep();
    cycle.yield();

    if (!readAndCheckMotion()) {
      return false;
    }
  }
}
```

[第 8 门的例子](GateEvents.md)中，检查通过便在本拍送出门号。停车门也先交付再停车。单点的内部终点不触发机构。过门之后取消，第 8 门仍已交付，第 9 门不会收到通知。

## 恢复后只读一次

保留原 `awaitNextCycle` 从 `log.beginStep()` 开始的部分。`readMotion` 继续只读时钟、位姿和实测速度，预览与启动照旧调用它。`canStart` 只管起步条件，不在跟随途中再查“是否静止”。

```java
private boolean readAndCheckMotion() {
  log.beginStep();
  readMotion();

  if (controls != null && controls.manualOverride()) {
    log.recordExit("MANUAL_OVERRIDE");
    return false;
  }
  if (!canDrive() || !checks.advanceMotion(pose)) {
    log.recordExit("FAULT");
    return false;
  }
  if (now - started >= planner.config().budgetSeconds()) {
    log.recordExit("TIMEOUT");
    return false;
  }

  return true;
}
```

`log.endStep()` 放在每次让出前，`log.beginStep()` 紧贴恢复点。这样 `StepMs` 只统计本拍的同步工作。首拍从 `run` 首行计，`recordRequest` 只记首次提交后的请求号，终态由 `recordExit` 结束。挂起时被取消已结束计时，不重复写耗时。调度前取搜索输入另计，见[计时口径](../plan.md#只写一份寻路记录)。

## 挂起期间取消

已运行的命令被外部取消时，调度器直接调用以下两个钩子。无需等到 `yield` 后面的检查，也不会再取候选、发速度或交付下一门。正常结束只走 `onExit`。

```java
@Override
public void onExit() {
  drive.stop();
  planner.cancel();
  log.clearReferenceSpeed();
}

@Override
public void onCancel() {
  log.recordExit("CANCELLED");
}
```

重新启动从 0 门读起。见[原同进程重启记录](../report.md#同进程三桩重启对照)。
