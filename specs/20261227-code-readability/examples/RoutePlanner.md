# 用目标选择建段方式

**r16 实现。** [r14 源码](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) · [原生搜索对照](../research.md#原生搜索负责到哪里) · [通行与速度](TrajectoryGenerator.md) · [发速和取消](PathfindToPose.md)

[RoutePlanner](../../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) 的输入是一趟要求、已经停过的门号和**此刻实测位置**。输出只需表达等一拍、无法建段或拿到一段。去掉原来给命令读的拒因查询。上游只决定等、停或走。

## 入口

这里保留现在的 `start`。用哪种方法生成参考，在此决定一次。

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
2. **练习场从 (5, 4) 去 (15.2, 4)。** `grid.submit` 就是直接提交给 PathPlanner。`beforeScheduler → planner.readInputs` 每拍最多接一份原始点列。REPLAY 恢复同拍输入。接下来只把有效的候选送去[接入、平滑、验线和定时](TrajectoryGenerator.md#单点绕障)。失败等新候选，绝不直穿障碍。
3. **按 16 门走三桩。** `GatePathBuilder.tryDirect` 让 PathPlanner 按两端切向连一段贝塞尔曲线，整段过不了才绕障。常规 16 门连成一条路径，共同定时。第 2 门若直接用两点搜索，实测首候选末向会偏 45°，不能向前穿门。

### 远点的轮询

r14 在 `grid.takeCandidate(current, map::isSegmentFree)` 里检查原始线段，后面替换首点、平滑和定时还在验线。已去掉传入的判定函数和三段计时，只让接收处判断“这是谁的候选，能否作为输入”。唯一一次对实际采用的线做整体验收在 `buildLiveGoal`。

```java
private Poll pollLiveGoal(Pose2d pose, ChassisVelocities velocity) {
  var points = grid.takeCandidate(pose.getTranslation());

  if (points == null) {
    return Signal.WAITING;
  }

  var segment = generator.buildLiveGoal(points, pose, velocity, grid.goal());

  if (segment.isEmpty()) {
    return Signal.WAITING;
  }

  grid.finishSearch();
  return new Ready(segment.get());
}
```

### 带门的轮询

r14 写的是 `path.complete → path.sections → validateAllAndBuildFirst`，几何全部做完再扔掉后段。改后读 `complete` 就知道什么时候交付。`poll` 仍接住库异常，记录一次实际错误。记录的设备或提交错误直接失败，单点几何不可用可继续等候，带门建轨失败不能跳门。

```java
private Poll pollSegmentGoal(Pose2d pose, ChassisVelocities velocity) {
  if (!path.startStillValid(pose)) {
    if (grid.searching()) {
      return Signal.WAITING;
    }

    return Signal.FAILED;
  }

  if (path.complete()) {
    var segment = generator.buildSegmentGoal(path, pose, velocity);
    path = null;
    return new Ready(segment);
  }

  if (grid.searching()) {
    var points = grid.takeCandidate(path.end());

    if (points == null || !path.tryDetour(points)) {
      return Signal.WAITING;
    }

    grid.finishSearch();
  } else if (!path.tryDirect()) {
    grid.submit(path.end(), path.nextGoal(), path.goal().excludedCells());
    return Signal.WAITING;
  }

  Logger.recordOutput("Pathfinding/Interval", path.connectedGates());
  return Signal.WAITING;
}
```

`startStillValid` 只问和冻结起点的距离是否还在 5 cm 内。等路期间每拍的实测移动由 `MotionChecks.advanceMotion` 检查，交付前按实际首点重新验第一条边。漂移过大时保持原有等待或失败语义，不续期。每拍至多接一门，最后一门接好后下一拍才定时。

## 只建下一段

[现有 GatePathBuilder](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java#L178-L285) 保存每次成功接上的 `Leg`。每次 `start` 已经会重建它，直接让它代表从本次出发到下一停车门的所有连接。撤掉 `sections()`、`Section`、`subList`、模拟未来起点与零速度、跨停车门选择入向的分支。`newPoints` 与 `buildGates` 直接用现有 `legs`。以下方法只在已接上门后取最后一门。

```java
boolean complete() {
  return !legs.isEmpty() && finish().stop();
}

Point finish() {
  return goal.points().get(connectedGates() - 1);
}
```

| 场景 | r14 | r16 |
| --- | --- | --- |
| 只有末门停车的三桩 | 16 次接门、一次定时、多圈交接再让出一拍 | 相同。每门保持全程序号，16 门连续通过，末门停稳 |
| 测试中第 1、2 门都停车 | 第一次规划建 1、2，只用 1。停车后又建 2 | 一拍接 1、下一拍交付。停稳后以实测位置和速度 `start(goal, 1, pose)`，同理只建 2 |
| 后门坐标本就封死 | 出发前拒绝 | 相同。整份编辑点与地图只在入口配对一次 |
| 第 2 段要求在很短时间内转 40 圈 | 预建第 2 段就失败，车不动 | 能走到第 1 门。第 2 段不可行时保持停车，失败退出，不发第 2 段速度，不送第 2 门事件 |

每段最多 512 个节点，整份仍最多 32 门。多停车路线不再累计未建段的节点。每次停车续段共用同一个请求号、全程截止时刻和一份启动增益。交付时为当前停车段留足持稳时间。超过单次等路 1 s 或全程 14 s 均停车。后续若需要“任一后段失败则整趟不得出发”，应明确恢复预检语义。两项现有练习没有中停。

## 保留哪一个例外

[GridSearch](../../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) 在给定起点与搜索器仍持有的旧起点不一致时有一次受限刷新。场上轻移约 10 cm 仍可能落在同一个格子，搜索结果不能从上次位置起步。刷新不放宽起点检查，不重置计时。网格索引按地图原点换算，见[平移对照](../test-plan.md#把同一张地图平移一次)。

以后换搜索器，直接让新实现符合现有 `Pathfinder` 接口。跟随命令不关心哪一种搜索算法找到这条路。
