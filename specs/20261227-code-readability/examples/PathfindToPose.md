# 从第一个周期读到停车

[上一版命令](https://github.com/yuhao1118/frc-2027/blob/bab442be3bbc5dec17ef3308b46d762421c5bd39/src/main/java/frc/robot/commands/drive/PathfindToPose.java)既选近点也管远程。为了知道一次单点搜索会不会发车，要读 `goal.nearby`、`requiresWaypoints` 和 `lastGateNumber`。现在调用方直接选命令，底层不看距离决定路径类型。

## 一趟只调度一次

- [近点对位](../../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java)只用于已知净空处，按住维持目标。接近点和最终点是静止参考。
- [单点寻路](../../../src/main/java/frc/robot/commands/drive/PathfindToPose.java)由 Auto 或 Back 调度，只有一个终点。
- [多点寻路](../../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java)由三桩 Auto 调度，实测过门才交付门号，停稳才接下一段。

三个命令的速度计算见[统一参考与场地速度](GatedTrajectoryFollower.md)。两条寻路命令在命令包内共用 [PathfindCommand](../../../src/main/java/frc/robot/commands/drive/PathfindCommand.java)。它只实现公共生命周期，不出现在菜单或绑定里。根图与驾驶请求仍由 OpMode 编排。

### 单点只看这一个方法

```java
boolean navigate(Coroutine cycle) {
  planner.start(pose, target);
  var route = awaitRoute(cycle);

  if (route == null) {
    return false;
  }

  Logger.recordOutput("Pathfinding/Trajectory", route.poses());
  return follow(cycle, route, null);
}
```

`follow` 的第三个参数接收过门事件。单点没有编辑门，不会把到达终点误报成第 1 门。

### 多点才处理停车续段

```java
boolean navigate(Coroutine cycle) {
  int stoppedAt = 0;

  while (stoppedAt < waypoints.size()) {
    planner.start(pose, waypoints, stoppedAt, checks::canTraverse);
    var route = awaitRoute(cycle);

    if (route == null) {
      return false;
    }
    if (now + route.duration() + SETTLE_STABLE_SECONDS > deadline) {
      log.recordExit("TIMEOUT");
      return false;
    }

    Logger.recordOutput("Pathfinding/Trajectory", route.poses());

    // 多圈段已经在本拍做过组合轮速预检，下一拍再开始跟随。
    if (route.multiTurn()) {
      cycle.yield();

      if (!readAndCheckMotion()) {
        return false;
      }
    }

    if (!follow(cycle, route, this::passedGate)) {
      return false;
    }

    stoppedAt = route.stopNumber();
  }

  return true;
}
```

`stoppedAt` 每次启动从 0 开始。跟随器在停车门持稳才返回成功。续段用当前实测位姿，沿用本趟的截止时间和反馈。

## 等路时先停车

`PathfindCommand.run` 是模板方法。两种入口先读相同的启动条件，只在 `navigate` 中分别决定要走的段。

```java
public final void run(Coroutine cycle) {
  boolean ready =
      readStartConditions()
          && kpXy > 0
          && kpHeading > 0
          && Double.isFinite(kpXy)
          && Double.isFinite(kpHeading);
  log.recordStart(ready);

  if (!ready) {
    log.recordExit("FAULT");
    return;
  }

  deadline = now + planner.config().budgetSeconds();

  if (navigate(cycle)) {
    log.recordExit("SUCCESS");
  }
}
```

```java
final TrajectorySegment awaitRoute(Coroutine cycle) {
  checks.reset(pose);
  double submitted = now;
  log.recordPlanning(pose);

  Poll route = Signal.WAITING;

  while (route == Signal.WAITING) {
    robot.drive().stop();
    cycle.yield();

    if (!readAndCheckMotion()) {
      return null;
    }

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

  return segment;
}
```

提交后每拍停车让出。恢复时先查当前输入和总预算，再查单段 1 s 时限。候选无效继续等待，起算时间不变。

## 跟随时先处理这一拍

```java
final boolean follow(Coroutine cycle, TrajectorySegment route, IntConsumer passed) {
  var follower = new GatedTrajectoryFollower(route, planner.config(), kpXy, kpHeading);

  log.recordFeedback(kpXy, kpHeading);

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

    if (gate != null && passed != null) {
      passed.accept(gate.number());
    }

    if (step.status() == Status.SUCCESS) {
      return true;
    }

    robot.drive().runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
    cycle.yield();

    if (!readAndCheckMotion()) {
      return false;
    }
  }
}
```

单点在交付拍跟随。多圈段先完成组合轮速预检，下一拍重新检查输入再跟随。交付、第一次发速和结束的实测时刻见[报告](../report.md)。

## 恢复后只读一次

```java
final boolean readAndCheckMotion() {
  boolean available = readMotionState();

  if (controls != null && controls.manualOverride()) {
    log.recordExit("MANUAL_OVERRIDE");
    return false;
  }
  if (!available || !checks.advanceMotion(pose)) {
    log.recordExit("FAULT");
    return false;
  }
  if (now >= deadline) {
    log.recordExit("TIMEOUT");
    return false;
  }

  return true;
}
```

`readMotionState` 一次读出时钟、融合位姿和车体速度，同时核对精定位、联盟、练习站和数值。接管优先于普通故障，等待时也会检查实际移动。

## 挂起期间取消

```java
public final void onExit() {
  robot.drive().stop();
  planner.cancel();
}

@Override
public final void onCancel() {
  log.recordExit("CANCELLED");
}
```

调度器调用 `onExit` 停车并撤销规划。取消再记 `CANCELLED`，不依赖协程恢复。见[实测过门事件](GateEvents.md)与[同进程重启](../report.md#同进程三桩重启对照)。
