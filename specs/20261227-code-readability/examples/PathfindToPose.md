# 从一个命令读到发速与停车

[改前单点](https://github.com/yuhao1118/frc-2027/blob/9267f1d391348c922535d3bf0f1276f7ea043732/src/main/java/frc/robot/commands/drive/PathfindToPose.java)只有 `navigate`。要找第一次发速，读者要去[父类](https://github.com/yuhao1118/frc-2027/blob/9267f1d391348c922535d3bf0f1276f7ea043732/src/main/java/frc/robot/commands/drive/PathfindCommand.java)找 `run`，回到子类，再跳到父类的 `awaitRoute` 和 `follow`。现在每条命令都直接实现 WPILib `Command`。从同一个文件的 `run` 能读到什么时候提交、交还调度权、第一次发速和最终停车。

## 一趟只调度一次

- [已确认净空的近点](../../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java)按住对位，使用静止目标。到位仍保持，松键退出。
- [远程单点](../../../src/main/java/frc/robot/commands/drive/PathfindToPose.java)只提交一次搜索。Auto 和 Back 走同一个入口，手柄接管只在这里判断。
- [远程多点](../../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java)在同一次调度内按停车门续段。只有它会把门号送给 OpMode。

三者在 [PoseController](GatedTrajectoryFollower.md) 共用反馈和限幅。远程的等路和跟随都要读取本车反馈，本车的驾驶站、按钮和 Drive 留在命令侧。

## 单点从等路到发速

以下是单点的完整 `run`。每次让出前只发本拍请求，恢复后先核对接管、定位、通行和时间。发车时确定的总截止时间传给等路与跟随。

```java
public void run(Coroutine cycle) {
  boolean ready = canStart();
  log.recordStart(ready);

  if (!ready) {
    return;
  }

  now = robot.clock().getAsDouble();
  var config = robot.planner().config();
  double deadline = now + config.budgetSeconds();
  var route = awaitRoute(cycle, deadline);

  if (route == null) {
    return;
  }

  // 单点轨迹交付的当拍就能发速。
  var state = robot.poseState();
  var follower = new GatedTrajectoryFollower(route, config, config.kpXy(), config.kpHeading());
  log.recordFeedback(config.kpXy(), config.kpHeading());

  while (true) {
    var pose = state.getPose();
    var measured = state.getVelocity();
    var step = follower.step(now, pose, measured);
    log.recordReference(step);

    if (!checks.advanceReference(pose, measured, step)) {
      return;
    }
    if (step.status() == Status.SUCCESS) {
      recordExit("SUCCESS");
      return;
    }

    robot.drive().runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
    cycle.yield();

    if (!checkMotion(deadline)) {
      return;
    }
  }
}
```

## 等路时先停车

`planner.start` 只调用一次。每次恢复先检查当拍是否还能运动。即使候选已到，取消或超时也有优先权。

```java
private TrajectorySegment awaitRoute(Coroutine cycle, double deadline) {
  var state = robot.poseState();
  var planner = robot.planner();
  var start = state.getPose();
  planner.start(start, target);
  log.recordPlanning(start);
  double waitUntil = checks.beginSegment(start, now, deadline);
  Poll result = Signal.WAITING;

  while (result == Signal.WAITING) {
    robot.drive().stop();
    cycle.yield();

    if (!checkMotion(waitUntil)) {
      return null;
    }

    result = planner.poll(state.getPose(), state.getVelocity());
  }

  if (!(result instanceof Ready(var route))) {
    recordExit("FAULT");
    return null;
  }

  Logger.recordOutput("Pathfinding/Trajectory", route.poses());
  return route;
}
```

[多点的 awaitSegment](../../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java)同样等候，调用的是 `planner.start(start, waypoints, stoppedAt, checks::canTraverse)`。交付前还要确认剩余时间足以跑完这一段并持稳。两处都由 [MotionChecks.beginSegment](MotionChecks.md) 限制每段最多等待 1 s，不能推迟总截止时间。

## 多点才处理停车续段

每趟门号在 `run` 内从零开始。普通段交付当拍跟随。连续自转段已经做过组合轮速预检，保持交付后隔一拍发速。停稳才转到 `route.stopNumber()`，下一段从本拍实测位置起步。

```java
public void run(Coroutine cycle) {
  boolean ready =
      canStart()
          && kpXy > 0
          && kpHeading > 0
          && Double.isFinite(kpXy)
          && Double.isFinite(kpHeading);
  log.recordStart(ready);

  if (!ready) {
    return;
  }

  now = robot.clock().getAsDouble();
  double deadline = now + robot.planner().config().budgetSeconds();
  int stoppedAt = 0;

  while (stoppedAt < waypoints.size()) {
    var route = awaitSegment(cycle, stoppedAt, deadline);

    if (route == null) {
      return;
    }

    // 多圈段刚做完组合轮速预检，下一拍开始跟随。
    if (route.multiTurn()) {
      cycle.yield();

      if (!checkMotion(deadline)) {
        return;
      }
    }

    if (!follow(cycle, route, deadline)) {
      return;
    }

    stoppedAt = route.stopNumber();
  }

  recordExit("SUCCESS");
}
```

## 跟随时先处理这一拍

跟随器负责相位、采样和过门判定。命令先记录同一拍的参考，再由 [MotionChecks](MotionChecks.md) 核对。通过后才对外交付门号。单点没有门号回调。

```java
private boolean follow(Coroutine cycle, TrajectorySegment route, double deadline) {
  var state = robot.poseState();
  var follower = new GatedTrajectoryFollower(route, robot.planner().config(), kpXy, kpHeading);
  log.recordFeedback(kpXy, kpHeading);

  while (true) {
    var pose = state.getPose();
    var measured = state.getVelocity();
    var step = follower.step(now, pose, measured);
    log.recordReference(step);

    if (!checks.advanceReference(pose, measured, step)) {
      return false;
    }

    var gate = step.passedGate();

    if (gate != null) {
      Logger.recordOutput("Pathfinding/Passed", gate.number());
      gateListener.accept(gate.number());
    }
    if (step.status() == Status.SUCCESS) {
      return true;
    }

    robot.drive().runVelocity(step.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
    cycle.yield();

    if (!checkMotion(deadline)) {
      return false;
    }
  }
}
```

## 恢复后只读一次

`now` 归各自命令私有。启动读一次，每次恢复读一次，生成和跟随复用同一拍。单点在通常的运动检查前判断驾驶员接管。多点没有驾驶员接管分支。

```java
private boolean checkMotion(double deadline) {
  now = robot.clock().getAsDouble();

  if (controls != null && controls.manualOverride()) {
    recordExit("MANUAL_OVERRIDE");
    return false;
  }

  var state = robot.poseState();
  return checks.advanceMotion(
      DriveCommands.canNavigate(robot, practiceOnly),
      state.getPose(),
      state.getVelocity(),
      now,
      deadline);
}
```

## 挂起期间取消

两个命令各自在末尾写明生命周期。取消时由调度器调用 `onCancel`，正常结束、故障或取消都会进入 `onExit`。只靠日志和返回语句无法保证停车。

```java
@Override
public void onExit() {
  robot.drive().stop();
  robot.planner().cancel();
}

@Override
public void onCancel() {
  recordExit("CANCELLED");
}
```

[原生调度器测试](../../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java)覆盖同拍取消、两个时限、接管和跨停车门。整车试次和回放结果见[报告](../report.md)。
