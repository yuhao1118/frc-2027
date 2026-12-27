# 把候选接到下一道门

[返回方法索引](../plan.md#方法索引) · [逐拍判据](../test-plan.md#逐拍对照) · r10 设计对照，已批准

## 每拍一次轮询

`pathplanning/planner` 只公开 `RoutePlanner` 和只读结果 `TrajectorySegment`。搜索、接门、建轨与限速四个实现均在包内。调用方交 `NavigationGrid / TrajectoryConfig / Pathfinder`，装配代码在[库外](../plan.md#把机器人接到库上)。

改前 [segmentFailed](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L329) 把 `draft`、`searchStart` 和表示诊断的 `rejected` 拼成结论。内层 `RouteDraft` 一面修改外层搜索，一面决定几何是否可留。空结果既能表示还没收到点，也能表示全程不可行。

<details>
<summary>展开改造前的原码 · RoutePlanner.pollPlan 与两个失败查询</summary>

```java
/** 单目标只取第一条合格候选。多点每拍接入一个门，接完后预检所有停车段。 */
public Optional<Plan> pollPlan(Pose2d pose, ChassisVelocities velocity) {
  if (searchFailed()) return Optional.empty();
  if (draft != null) return draft.pollSegmentGoal(pose, velocity);
  return pollLiveGoal(pose, velocity);
}

public boolean searchFailed() {
  return !inputs.error.isEmpty();
}

public boolean segmentFailed() {
  return draft != null && searchStart == null && !rejected.isEmpty();
}
```

</details>

**只有规划器区分三种建法。** 外部描述一个目标。每次启动或停车放行，规划器接收目标、已通过门数和当前实测。带门优先，点列无效在启动前拒绝，不能变成近点。`start` 直接给 Ready 或 WAITING。异步结果只需问一次 `poll`。

```java
// 首次出发和停车后的续段共用。只有近点能立刻交付。
public Poll start(RouteGoal goal, int passed, Pose2d pose) {
  cancel();
  if (passed == 0) requestId++;
  lastRejection = "";
  if (goal.requiresWaypoints()) {
    path = new GatePathBuilder(map, limits, goal, passed, pose.getTranslation());
  } else if (goal.nearby(pose)) {
    return new Ready(TrajectorySegment.nearbyGoal(pose, goal.target(), limits));
  } else {
    grid.submit(pose.getTranslation(), goal.target(), List.of());
  }
  return Signal.WAITING;
}

public sealed interface Poll permits Signal, Ready {}
public enum Signal implements Poll { WAITING, SEARCH_ERROR, INVALID_TASK }
public record Ready(TrajectorySegment segment) implements Poll {}

public Poll poll(Pose2d pose, ChassisVelocities velocity) {
  if (grid.hasInputError()) return Signal.SEARCH_ERROR;
  Poll answer = Signal.WAITING;
  if (path != null) answer = pollSegmentGoal(pose, velocity);
  else if (grid.searching()) answer = pollLiveGoal(pose, velocity);
  Logger.recordOutput("Pathfinding/RejectReason", lastRejection);
  return answer;
}
```

**跨拍只保留确实在做的事。** `path` 保存正接到哪一门。`grid` 只保留一次在途搜索。两者都在，表示正为这一门绕障。没有在接门、只有搜索，表示在等单目标。都没有则不会再建轨。删掉 r3 的工作状态类型和两次状态分派。保留 `Poll`，因为命令在等待、两类失败、合格段四种结果下确有不同的动作。

```java
private Poll pollSegmentGoal(Pose2d pose, ChassisVelocities velocity) {
  if (!path.startStillValid(pose)) {
    if (grid.searching()) return waitAfterRejection("START_DRIFT");
    return invalidTask("START_DRIFT");
  }
  long before = System.nanoTime();
  try {
    if (grid.searching()) return pollDetour(before);
    if (path.complete()) {
      var segment = generator.validateAllAndBuildFirst(path, pose, velocity);
      retainedInterval = path.nextInterval();
      path = null;
      Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(before));
      return new Ready(segment);
    }
    if (path.tryDirect()) return connected(before);
    grid.submit(path.end(), path.nextGoal(), path.exclusions());
    return Signal.WAITING;
  } catch (RuntimeException failure) {
    return sectionFailed(failure);
  }
}

private Poll pollDetour(long before) {
  if (!grid.hasCandidate()) return Signal.WAITING;
  var points = grid.takeCandidate();
  var issue = grid.checkCandidate(points, path.end(), path::canTraverse);
  if (issue.isPresent()) return waitAfterRejection(issue.get().name());
  if (!path.tryDetour(points)) return waitAfterRejection("BLOCKED_JOIN_" + path.nextInterval());
  return connected(before);
}
```

**实际走一遍。** 16 个门全部直连时，前 16 拍每拍只追加一道，返回 WAITING。第 17 拍预检并交付。若第 4 门直连失败，提交绕障。本次几何只含前三门。以后由 `pollDetour` 消费一个候选，合格后才追加第 4 门，下一拍再看第 5 门。只有 `appendIfValid` 末尾能写 `legs`。`GatePathBuilder.canTraverse(a, b)` 用[目标上的规则](../plan.md#从真实输入到两种目标)调用 `goal.canTraverse(map, a, b)`，绕障候选与建轨预检都传 `path::canTraverse`。失败时不回滚已连接的三门。

```java
private Poll pollLiveGoal(Pose2d pose, ChassisVelocities velocity) {
  if (!grid.hasCandidate()) return Signal.WAITING;
  long before = System.nanoTime();
  var points = grid.takeCandidate();
  var issue = grid.checkCandidate(points, pose.getTranslation(), map::isSegmentFree);
  Logger.recordOutput("Pathfinding/ValidateMs", elapsedMs(before));
  if (issue.isPresent()) return waitAfterRejection(issue.get().name());

  long build = System.nanoTime();
  try {
    var segment = generator.buildLiveGoal(points, pose, velocity, grid.goal());
    if (segment.isEmpty()) return waitAfterRejection("INVALID_TRAJECTORY");
    grid.finishSearch();
    return new Ready(segment.get());
  } catch (RuntimeException failure) {
    Logger.recordOutput("Pathfinding/GenerationError", failure.toString());
    return waitAfterRejection("GENERATION_FAILED");
  } finally {
    Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(build));
  }
}
```

`connected` 清在途与拒因，记 ValidateMs 和已接门数，返回 WAITING。`waitAfterRejection` 只更新诊断，不重计时。`invalidTask` 将下一门号留给 `retainedInterval` 后丢弃几何和在途，返回 INVALID_TASK。`sectionFailed` 先记异常和 `INVALID_SECTION_` 加 `min(nextInterval, size)` 再走同一出口。日志不参与状态判断。

搜索器始终收场地坐标。格号、格心和同格判断只问 `NavigationGrid`，库内不能用坐标正负直接判出界。见[同一条路的平移测试](../test-plan.md#把同一张地图平移一次)。

`readInputs()` 在地图就绪时取 `path.nextInterval()`，无 builder 则取 `retainedInterval`。门号为 0 只写 0/0，其余写 requestId 和门号。交付时先保留 N+1 再释放 builder，停车和等待动作时继续留号。`cancel()` 清在途、原始输入、几何和保留窗口。

| 时点 | 谁做什么 | 需要保留的区别 |
| --- | --- | --- |
| 开局与启动 | `GridSearch` 扫描凸角和窄通道一次。实车和 SIM 在地图就绪时复用一个 LocalADStar，[预热](TrajectoryGenerator.md#预热为什么不能当作出发)只做合成直线、一次跟随、整圈计算。`start` 取消旧工作，清拒因，首段递增请求号 | 续段保号，任务排除格仅作用于本次搜索。附加障碍跳过两端格，实际线段仍逐一核准 |
| 调度前 | 位姿发布后，图就绪才执行 `readInputs`。清上拍 → 实车和 SIM 按请求号及门号填窗口和原始候选 → `Logger.processInputs` → 复核窗口。在途才写 ReceiveMs | 单目标始终 0/0。带门用 `requestId / 下一门号`，含直连、预检、交付后跟随和等待动作。最后一门接完是 N+1，直到续段或取消。REPLAY 只恢复。仅带门且 newPath 时核错窗 |
| 搜索输入 | `GridSearch` 内部一次搜索保存提交端点、一次刷新记录和待记录异常。提交或刷新异常到下一次读输入才生效。`hasCandidate` 对应 newPath，`takeCandidate` 仅消费一拍 | 无输入保持等待。新候选但数组空为 EMPTY_PATH。输入错误优先，不额外写 RejectReason。等待绕障时整段起点漂移先返回，不消费本拍候选，也不跨拍缓存 |
| 接入 | 单目标接本拍实测，绕障接上次已验的门。原始真锚差在 `(1e-6, 0.01] m` 才补真实末锚。检查两端、起终连接、重复点、路径、接第二点的线 | 首点同格且可用、距提交起点超过 10 cm、接入点漂移至多 5 cm、起终异格，才由现有搜索器最多刷新一次。仍拒绝本条。终点 1 mm。带门另查余程起点漂移与通行性 |
| 单目标交付 | `pollLiveGoal` 只在有候选时消费。校验失败或建轨无效、生成异常都继续等，保留原 ValidateMs、GenerateMs 和异常字段 | 合法的第一条清在途并返回 Ready，原有最近一次拒因保留到新请求。无路不能直线兜底。带门接入成功会清拒因 |
| 退出 | `cancel` 丢在途、未消费输入、已接几何和窗口，清回放窗口，搜索实例仍复用 | 不把取消变成关线程，不把任何采样移到命令或后台线程 |

## 先接几何再定时

**改前。** [接门](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L374) 要同时维护 samples、anchors、crossingDirections、nextGate、tangent。[预检循环](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L539) 再用三个起始下标切片。`new ArrayList<>(samples.subList(...))` 只复制列表结构，里面的 `PathPoint` 仍然共享，限速阶段会改这些对象。

<details>
<summary>展开改造前的原码 · RouteDraft.preflightSegments 全方法</summary>

```java

  // 先预检余下所有停车段，仅交付第一段。
  private Plan preflightSegments(Pose2d pose, ChassisVelocities velocity) {
    Plan current = null;
    int from = 0;
    int initialGate = 0;
    double total = 0;
    for (int i = 0; i < anchors.size(); i++) {
      var point = request.points().get(firstGate + i);
      if (!point.stop()) continue;
      var stop = point.pose();
      var points = new ArrayList<>(samples.subList(from, anchors.get(i) + 1));
      points.set(0, new PathPoint(pose.getTranslation()));
      if (points.size() < 3
          || !canTraverse(request, pose.getTranslation(), points.get(1).position))
        throw new IllegalArgumentException("join");
      var trajectory =
          trajectories.generateSegmentTrajectory(points, pose, velocity, stop.getRotation());
      var spin = trajectories.applySpinProfile(trajectory, pose, point);
      if (!isValidTrajectory(trajectory, pose, stop, request)
          || !respectsSegmentLimits(trajectory, points))
        throw new IllegalArgumentException("invalid trajectory at " + (firstGate + i + 1));

      var gates = buildSegmentGates(trajectory, initialGate, i, from);
      double duration = trajectory.getTotalTimeSeconds();
      total += duration + TrajectoryConstants.SETTLE_STABLE_SECONDS;
      if (total > 14) throw new IllegalArgumentException("route duration");

      if (current == null)
        current = Plan.segmentGoal(trajectory, gates, limits, request, crossingDirections, spin);
      from = anchors.get(i);
      initialGate = i + 1;
      pose = stop;
      velocity = new ChassisVelocities();
    }
    if (current == null) throw new IllegalStateException("no final gate");
    return current;
  }
```

</details>

**改后用已经验过的一段连接作为追加单位。** `GatePathBuilder` 保存出发点、首门偏移、任务和已接 `Leg` 列表。`Leg` 嵌套在构建器中，包含全程门下标、去掉重复起点的几何点、出口切向、两端相交后的区间限制。门位姿和停车标记仍从 `RouteGoal` 取。下一门下标直接用首门偏移加连接数。只在验证全过时追加一次。

```java
private boolean appendIfValid(Translation2d[] points, Rotation2d outgoing) {
  if (sampleCount() + points.length > 512) return false;
  var last = end();
  var previous = incomingTangent();
  for (int i = 1; i < points.length; i++) {
    var delta = points[i].minus(last);
    if (delta.getNorm() < 1e-6 || !canTraverse(last, points[i])) return false;
    var direction = delta.getAngle().orElseThrow();
    if (previous != null && Math.abs(direction.minus(previous).getRadians()) > Math.PI / 4)
      return false;
    previous = direction;
    last = points[i];
  }
  int index = firstGate + legs.size();
  var added = List.copyOf(Arrays.asList(points).subList(1, points.length));
  legs.add(new Leg(index, added, outgoing, goal.intervalLimits(index, limits)));
  return true;
}
```

`sampleCount` 含最初起点，512 的检查沿用原式。`incomingTangent` 在首门与停车后为空。直连仍先按 0.39、0.26、0.15 试臂长，保留 4 cm 下限和原末点检查。绕障先通过真实两端检查，再复制、接精确端点。无显式切向时，直连由起点、绕障由倒数第二点推导。绕障非停车门或有指定切向时，末段另验 0.35 rad。两种来源最后都调用 `appendIfValid`。

**一个停车段一个局部点表。** `sections()` 按 stop 划分已验的连接，`Section` 内保留任务身份与这一组 Leg。每次建轨才物化原生点，首点一律新建，余点沿用区间约束，指定朝向在末点写原全程下标的 RotationTarget。在这里把本段点号映射回原门。`Gate.number` 取 `Leg` 的全程下标加一，`Gate.direction` 取这条连接的出口切向。几何里不存被库修改的点，也不需要执行时再减三个偏移。

```java
TrajectorySegment validateAllAndBuildFirst(
    GatePathBuilder path, Pose2d start, ChassisVelocities velocity) {
  TrajectorySegment first = null;
  double budget = 0;
  for (var section : path.sections()) {
    var points = section.newPoints(start);
    if (points.size() < 3 || !path.canTraverse(start.getTranslation(), points.get(1).position))
      throw new IllegalArgumentException("join");
    var stop = section.finish();
    var timed = timeSection(points, start, velocity, stop);
    if (!validTrajectory(timed.path(), start, stop.pose(), path::canTraverse)
        || !respectsSegmentLimits(timed.path(), points))
      throw new IllegalArgumentException("invalid trajectory at " + section.stopNumber());

    // 每段都要付出一次停稳时间。预检的后续段不能用于停车后的再出发。
    var gates = section.buildGates(timed.path());
    budget += timed.path().getTotalTimeSeconds() + SETTLE_STABLE_SECONDS;
    if (budget > model.budgetSeconds()) throw new IllegalArgumentException("route duration");
    if (first == null) {
      first = TrajectorySegment.segmentGoal(timed, gates, path.goal());
    }
    start = stop.pose();
    velocity = new ChassisVelocities();
  }
  if (first == null) throw new IllegalStateException("no final gate");
  return first;
}
```

**三个不同的速度限制。** `RouteGoal.intervalLimits` 取相邻两门与底盘限制的交集，第一个门只与自身和底盘比，续段保留上一停车门的约束。`SpeedProfile` 在本次原生点上进一步限弯速，`respectsSegmentLimits` 用收紧后的限制检查对应状态。`buildGates` 仍用 Leg 的原区间限制，查指定航向与普通门速度严格大于 0.10 m/s。跟随不能把某个弯道的点速误作整个区间上限。
