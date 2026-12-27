# 哪一拍可以走，哪一条线被挡住

[返回方法索引](../plan.md#方法索引) · [菜单与 Back](PathfindingOpModes.md#菜单和-back-分别怎么接入) · [停车交接](PathfindToPose.md) · [逐拍判据](../test-plan.md#逐拍对照) · r10 已批准

## 预览和启动共用一次资格判断

[原 readiness](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L164) 里读联盟、定位、手柄和起点。r6 想把这些都放在执行检查里。改为通用子包后，保留“为什么这辆车现在不能开”的判断在命令。库只按给定的坐标、速度和地图验算。预览只读已发布的值，启动按调度前更新的当拍值重查。目标和地图固定，构造命令时只算一次 `validGoal = goal.validFor(planner.map())`。只有真正启动才写运动历史。

```java
public boolean preview() {
  var current = state.getPose();
  var side = alliance.get();
  var issue = startIssue(current, state.getVelocity(), side);
  log.recordPreview(current, planner.requestId(), side, issue.name(), issue == Reason.NONE);
  return issue == Reason.NONE;
}

public void clearPreview() {
  log.clearPreview();
}

private boolean startFromMeasurement() {
  log.beginRun(RobotState.getRobotMode().name());
  result = Result.RUNNING;
  reason = Reason.NONE;
  started = clock.getAsDouble();
  now = started;

  pose = state.getPose();
  measured = state.getVelocity();
  var side = alliance.get();
  checks.resetForRun(pose);
  var issue = startIssue(pose, measured, side);
  var gains = readFeedback.get();
  if (issue == Reason.NONE && gains.isEmpty()) issue = Reason.INVALID_FEEDBACK;
  log.recordStart(pose, planner.requestId(), side, issue.name(), issue == Reason.NONE);
  if (issue != Reason.NONE) return fail(issue);
  feedback = gains.orElseThrow();
  return true;
}

private Reason startIssue(Pose2d current, ChassisVelocities speed, Optional<Alliance> side) {
  var issue = ongoingIssue(current, speed, side);
  if (issue != Reason.NONE) return issue;
  if (!checks.isStationary(speed)) return Reason.MOVING;
  if (!validGoal) return Reason.INVALID_TASK;
  if (!checks.startClear(current)) return Reason.BLOCKED_START;
  if (!checks.shortSegmentClear(current)) return Reason.BLOCKED_SHORT_SEGMENT;
  return Reason.NONE;
}

private Reason ongoingIssue(Pose2d current, ChassisVelocities speed, Optional<Alliance> side) {
  if (controls != null && controls.manualOverride()) return Reason.MANUAL_OVERRIDE;
  if (RobotState.isUtility() && (RobotState.isFMSAttached() || RobotState.isEStopped()))
    return Reason.STATION_UNSAFE;
  if (side.isEmpty()) return Reason.UNKNOWN_ALLIANCE;
  if (side.get() != Alliance.BLUE) return Reason.RED_ALLIANCE;
  if (!planner.map().ready()) return Reason.MAP_UNAVAILABLE;
  if (!state.precise()) return Reason.POSE_NOT_PRECISE;
  if (!checks.isFinite(current, speed)) return Reason.INVALID_STATE;
  return Reason.NONE;
}

private Reason cancellationReason() {
  if (!RobotState.isEnabled()) return Reason.DISABLED;
  if (controls == null) return Reason.INTERRUPTED;
  if (!controls.connected()) return Reason.DISCONNECTED;
  if (controls.xLock()) return Reason.LOCKED;
  if (controls.alignmentHeld()) return Reason.ASSIST_CONFLICT;
  if (!controls.pathfindHeld()) return Reason.RELEASED;
  return Reason.INTERRUPTED;
}
```

[启动顺序](PathfindToPose.md#每次恢复先读这一拍)中，`measured` 为本次协程恢复后读取的车体速度，和 `pose` 一起在本拍用完。下一拍覆盖，不能拿它替代 `PoseState`。断开驾驶站由框架关闭菜单并取消 Drive 命令。资格检查按接管、Utility 的 FMS 与急停状态、未知联盟、非蓝、地图、定位、有限性依次返回首因。启动再查低速、任务、起点和短线。最后取一次反馈，坏值不得覆盖前面的首因。只有蓝方能走是本车策略，库不据联盟作决定。取消分类在 `onExit` 停车之后。

## 资格检查与运动历史

<details>
<summary>展开改造前的原码 · PathfindToPose.readInput 全方法</summary>

```java
@Override
public Optional<Double> readInput(Pose2d pose) {
  double now = clock.getAsDouble();
  var problem = ongoingIssue();
  if (problem != Reason.NONE) {
    reject(problem);
    return Optional.empty();
  }
  double elapsed = now - started;
  if (elapsed >= TOTAL_SECONDS) {
    finish(Result.TIMEOUT, Reason.TOTAL_TIMEOUT);
    return Optional.empty();
  }
  var position = pose.getTranslation();
  if (!planner.canTraverse(task, previous, position)) {
    finish(Result.FAULT, Reason.BLOCKED_MOTION);
    return Optional.empty();
  }
  previous = position;
  if (actionFailed.getAsBoolean()) {
    finish(Result.FAULT, Reason.ACTION_FAILED);
    return Optional.empty();
  }
  return Optional.of(now);
}
```

</details>

**改后。** `MotionChecks` 每条命令一个，构造只收 `goal / map / budgetSeconds`。唯一可变状态是上一实测与上一参考。命令先做本车检查和总时限检查，然后才推进实测线。跟随时还要再查两条线。`advance` 表示成功才更新历史，`is`、`at` 和 `fits` 开头的查询不改变状态。

```java
// pathplanning/execution/MotionChecks
public boolean startClear(Pose2d current) {
  var start = current.getTranslation();
  return goal.canTraverse(map, start, start);
}

public boolean shortSegmentClear(Pose2d current) {
  if (!goal.nearby(current)) return true;
  return goal.canTraverse(map, current.getTranslation(), goal.target().getTranslation());
}

public void resetForRun(Pose2d pose) {
  previous = pose.getTranslation();
  resetReference(pose);
}

public void resetReference(Pose2d pose) {
  previousTarget = pose.getTranslation();
}

public boolean advanceMotion(Pose2d pose) {
  var current = pose.getTranslation();
  if (!goal.canTraverse(map, previous, current)) return false;
  previous = current;
  return true;
}

public boolean advanceReference(Pose2d pose, Step step) {
  var target = step.reference().pose().getTranslation();
  if (!goal.canTraverse(map, pose.getTranslation(), target)) return false;
  if (!goal.canTraverse(map, previousTarget, target)) return false;
  previousTarget = target;
  return true;
}

public boolean offTrack(Step step) {
  return step.errorMeters() > MAX_TRACKING_ERROR_METERS;
}

public boolean fitsBudget(TrajectorySegment next, double elapsed) {
  return !goal.requiresWaypoints() || elapsed + next.duration() <= budgetSeconds;
}

public boolean atStop(int number, Pose2d pose, ChassisVelocities speed) {
  var stop = goal.points().get(number - 1).pose();
  double distance = stop.getTranslation().getDistance(pose.getTranslation());
  double angle = Math.abs(stop.getRotation().minus(pose.getRotation()).getRadians());
  return distance <= TrajectoryConfig.SETTLE_POSITION_METERS
      && angle <= TrajectoryConfig.SETTLE_ANGLE_RADIANS
      && isStationary(speed);
}

public boolean isStationary(ChassisVelocities speed) {
  return Math.hypot(speed.vx, speed.vy) <= TrajectoryConfig.SETTLE_SPEED_METERS_PER_SECOND
      && Math.abs(speed.omega) <= TrajectoryConfig.SETTLE_OMEGA_RADIANS_PER_SECOND;
}

public boolean isFinite(Step step) {
  return isFinite(step.reference().pose(), step.fieldRelativeVelocity());
}

public boolean isFinite(Pose2d pose, ChassisVelocities speed) {
  return Double.isFinite(pose.getX())
      && Double.isFinite(pose.getY())
      && Double.isFinite(pose.getRotation().getRadians())
      && Double.isFinite(speed.vx)
      && Double.isFinite(speed.vy)
      && Double.isFinite(speed.omega);
}
```

- 预览、启动的起点查询不推进历史。`resetForRun` 用本次实测初始化两条历史。等候选、等许可每拍仍查实测线。参考只在采样时推进。续段提交时只重置上一参考，不能等候选返回时再重置。
- `RouteGoal.nearby` 仅对无门序且距离 ≤0.40 m 成立。`RouteGoal.through` 即使只拿到空列表，也标为要求门序，`validFor` 必须拒绝。不能用 `!points.isEmpty()` 判定目标种类，否则读坏的文件会被当成单点。带门资格沿用[原任务校验](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L252)，包括 1–32 门、布局、末门停车、切向和可达性、有效限制与停车朝向。短线偏差取距线段的最短距离，其他取目标距离。
- 跟偏大于 0.25 m 退出。`atStop` 复核四项容差，不重计持稳。`fitsBudget` 只对显式门序额外检查剩余段时长，所有目标仍执行 14 s 实际总时限。三条线共享 [RouteGoal.canTraverse](../plan.md#从真实输入到两种目标)。

## 参考检查实际收到哪些量

`GatedTrajectoryFollower` 直接交出[已有的 Sample](GatedTrajectoryFollower.md#统一采样)。它是本拍的位姿和场地前馈。正常时 `fieldRelativeVelocity` 是反馈、限幅、平滑后的指令。[计算溢出](TunableDouble.md#试值影响哪些计算)时保留非有限量，只给命令拒绝本拍，不能交给底盘。`gateNumber` 是判门后的全程编号。三个量的时点都能从 `step` 看出来，消费者不必再调 `sample`。

```java
public record Step(Status status, ChassisVelocities fieldRelativeVelocity,
    double phaseSeconds, int gateNumber, boolean clamped,
    Sample reference, double errorMeters, boolean gatePassed) {}
```

[命令](../spec.md#先读唯一的速度出口)先拒绝非有限值，然后记录该拍，再验线段。这样被障碍挡住的参考仍能从日志查到。以下是记录端的完整读法。它收到的是结果，没有权限重新采样或调度。

```java
// ExecutionLog
public void recordReference(Step step, Gains feedback) {
  Logger.recordOutput("Pathfinding/KpXy", feedback.kpXy());
  Logger.recordOutput("Pathfinding/KpHeading", feedback.kpHeading());
  var reference = step.reference();
  Logger.recordOutput("Pathfinding/TargetPose", reference.pose());
  Logger.recordOutput("Pathfinding/ReferenceSpeedMps", reference.speed());
  Logger.recordOutput("Pathfinding/ErrorMeters", step.errorMeters());
  if (!fromMenu) return;
  Logger.recordOutput("Auto/Phase", step.phaseSeconds());
  Logger.recordOutput("Auto/GateIndex", step.gateNumber());
  Logger.recordOutput("Auto/Clamped", step.clamped());
  Logger.recordOutput("Auto/Status", step.status().name());
  Logger.recordOutput("Auto/TargetPose", reference.pose());
}
```

## 记录只描述这一次执行

`ExecutionLog` 构造只收目标、配置、只读图和是否为菜单任务 `fromMenu`。`recordPreview / recordStart` 接收当拍位姿、请求号、联盟、拒因名称和是否就绪。地图状态独立取 `map.ready()`。即使联盟未知，MapReady 也不被拒因覆盖。原 `Auto/RedRejected` 仍按传入联盟是否为红方记录，记录器不能拒绝任务。

第一次预览记点列、约束并清旧轨迹，后续只刷资格和预览字段。`clearPreview` 只清活动预览。`beginRun(modeName)` 结束预览，清进度和计时标记，把两项 Kp 清零表示尚无有效跟随拍。[数值来自跟随器](TunableDouble.md#试值影响哪些计算)，拒绝或等路时不能沿用上一趟。`Pathfinding/Source` 在菜单下记录传入的模式名 `UTILITY`，驾驶员绑定仍写 `TELEOP`。记录器不读 DS，不从目标名推断来源。`recordStart` 记资格、限制与初值，Back 不写 Auto。[计时与退出](PathfindToPose.md#每次恢复先读这一拍)另见。

对应两处容易读错的日志。一次通过门与一次动作并非同一个计数。成功过了第 2 门，但只有第 1 门绑了动作时，`Passed=2`，`ActionGate=1`。若第 2 门有动作且执行失败，两个都是 2，同时 `Reason=ACTION_FAILED`。没有触发动作时不能清上次已交付的门号。

```java
// ExecutionLog。门号递进由 Step 决定，记录器不计数。
public void recordGate(int number, boolean hasAction) {
  Logger.recordOutput("Pathfinding/Passed", number);
  if (hasAction) Logger.recordOutput("Pathfinding/ActionGate", number);
}

public void recordExit(String result, String reason) {
  Logger.recordOutput("Pathfinding/Stage", "EXIT");
  Logger.recordOutput("Pathfinding/Result", result);
  Logger.recordOutput("Pathfinding/Reason", reason);
  if (fromMenu) {
    Logger.recordOutput("Auto/Result", result);
    Logger.recordOutput("Auto/Reason", reason);
  }
  endStep();
}
```

`record…` 只写事件，`begin… / end…` 成对计时，`clear…` 清显示。只留预览标记与同步计时所必需的状态。`recordGate` 在调用动作之前，`recordExit` 在命令决定结果之后。动作、停车、撤回都不能挂在日志回调上。删除记录调用后控制顺序应完全相同。
