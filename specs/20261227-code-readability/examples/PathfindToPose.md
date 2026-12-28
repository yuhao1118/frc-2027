# 从第一个周期读到停车

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/PathfindToPose.md)

看 [PathfindToPose.java](../../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 就能回答命令什么时候交出 Drive。把实际例子设成三桩，第 8 门刚通过，人要求停下。

## 改前需要记住什么

原命令 540 行。只读下面这段，读者还要去追 `fail → Reason → Result`，查 `deliverGate`、`holdAtStop` 和取消时的按键反推才能知道会不会继续。真实调用者没有一个根据这个细分枚举执行下一动作。

```java
if (!checks.isFinite(step)) {
  return fail(Reason.INVALID_STATE);
}

log.recordReference(step, follower.feedback());

if (!checks.advanceReference(pose, step)) {
  return fail(Reason.BLOCKED_MOTION);
}
if (checks.offTrack(step)) {
  return fail(Reason.TRACKING_ERROR);
}
if (step.status() == Status.TIMEOUT) {
  return fail(Reason.GATE_TIMEOUT);
}
```

## 现在从启动读一趟

实际 `run` 如下。三桩和单点通过同一个构造入口交给命令。`RobotOpMode` 管根图，命令只占 Drive。

```java
public void run(Coroutine cycle) {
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
    if (!follow(cycle, route, feedback.get())) {
      return;
    }

    stoppedAt = route.stopNumber();
  }

  log.recordExit("SUCCESS");
}
```

[选段](RoutePlanner.md)等不到路径时一直停车。每次提交最多等 1 秒，首拍到终点共享 14 秒。收到候选后不追着新答案换路。只有在中间停车门停稳后才从实测位置重建下一段，沿用原起点时刻和增益。

## 现在读一段

```java
private boolean follow(Coroutine cycle, TrajectorySegment route, Gains feedback) {
  var follower = new GatedTrajectoryFollower(route, planner.config(), feedback);

  log.recordFeedback(follower.feedback());

  do {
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

    if (gate != null) {
      log.recordGate(gate.number());

      if (goal.requiresWaypoints()) {
        gateListener.accept(gate.number());
      }
    }

    if (step.status() == Status.SUCCESS) {
      drive.stop();
      return true;
    }

    drive.runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
  } while (awaitNextCycle(cycle));

  return false;
}
```

- `step` 只产生本拍的样本、门、速度与状态。`advanceReference` 检查通过后才能交付。提交第 8 门通知后收到取消，已经交付的事实不会被抹掉，下一门不会收到通知。
- `awaitNextCycle` 先把控制权还给 WPILib，恢复时读实测状态。手动接管、定位丢失、地图几何越界或时间用完，立即结束。等待与跟随共用这个检查点。
- `onCancel` 记录 `CANCELLED`。成功、故障、超时、接管和取消都经过同一个退出钩子。

```java
@Override
public void onExit() {
  drive.stop();
  planner.cancel();
  log.clearReferenceSpeed();
}
```

重启会从 0 门开始。实测进度、请求号和停车情况见[同进程重启](../report.md#同进程三桩重启对照)。
