# 用目标选择建段方式

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/RoutePlanner.md)

[RoutePlanner](../../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) 的输入是一趟要求、已经停过的门号和**此刻实测位置**。输出只需表达等一拍、无法建段或拿到一段。去掉原来给命令读的拒因查询。上游只决定等、停或走。

## 入口

```java
public Poll start(RouteGoal goal, int passed, Pose2d pose) {
  cancel();

  if (passed == 0) {
    requestId++;
  }

  if (goal.requiresWaypoints()) {
    path = new GatePathBuilder(map, limits, goal, passed, pose.getTranslation());
  } else if (goal.nearby(pose)) {
    return new Ready(TrajectorySegment.nearbyGoal(pose, goal.target(), limits));
  } else {
    grid.submit(pose.getTranslation(), goal.target(), List.of());
  }

  return Signal.WAITING;
}
```

1. **附近有一个停车点。** 对没有编辑门的目标，距离不超过 0.40 m 时当拍返回近点段。起步已验证整条直线净距，后续仍做实测和参考检查。
2. **练习场从 (5, 4) 去 (15.2, 4)。** 启动时用地图和实际目标提交搜索。`beforeScheduler` 在主线程接收本拍原始候选，回放同样走 `readInputs`。`GridSearch.takeCandidate` 校验请求起点、当前实测起点、终点和通过性。锁定可用候选后，调用 `buildLiveGoal`。
3. **按 16 门走三桩。** `GatePathBuilder` 尝试直接连接下一门。受阻才提交该区间搜索，绕行也要遵守原任务的净距。逐拍接完后调用 `validateAllAndBuildFirst`。

下面是第 3 种情况的一次轮询，不在回调里等待搜索线程。

```java
private Poll pollSegmentGoal(Pose2d pose, ChassisVelocities velocity) {
  if (!path.startStillValid(pose)) {
    if (grid.searching()) {
      return Signal.WAITING;
    }

    return Signal.FAILED;
  }

  long before = System.nanoTime();

  if (path.complete()) {
    var segment = generator.validateAllAndBuildFirst(path, pose, velocity);
    Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(before));
    path = null;
    return new Ready(segment);
  }

  if (grid.searching()) {
    var points = grid.takeCandidate(path.end(), path::canTraverse);

    if (points == null || !path.tryDetour(points)) {
      return Signal.WAITING;
    }

    grid.finishSearch();
  } else if (!path.tryDirect()) {
    grid.submit(path.end(), path.nextGoal(), path.goal().excludedCells());
    return Signal.WAITING;
  }

  Logger.recordOutput("Pathfinding/ValidateMs", elapsedMs(before));
  Logger.recordOutput("Pathfinding/Interval", path.nextInterval() - 1);
  return Signal.WAITING;
}
```

## 保留哪一个例外

[GridSearch](../../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) 在给定起点与搜索器仍持有的旧起点不一致时有一次受限刷新。场上轻移约 10 cm 仍可能落在同一个格子，搜索结果不能从上次位置起步。刷新不放宽起点检查，不重置计时。网格索引按地图原点换算，见[平移对照](../test-plan.md#把同一张地图平移一次)。

以后换搜索器，直接让新实现符合现有 `Pathfinder` 接口。跟随命令不关心哪一种搜索算法找到这条路。
