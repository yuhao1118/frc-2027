# 单点搜索，多点逐门连接

**r20 实现。** [r14 源码](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) · [原生搜索对照](../research.md#原生搜索负责到哪里) · [通行与速度](TrajectoryGenerator.md) · [发速和取消](PathfindToPose.md)

[RoutePlanner](../../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) 的输入是一趟要求、已经停过的门号和**此刻实测位置**。输出只需表达等一拍、无法建段或拿到一段。去掉原来给命令读的拒因查询。上游只决定等、停或走。

## 入口

调用方选命令，选了寻路就按输入类型调用 `start`，两种入口都由 `poll` 交付轨迹。

```java
public void start(Pose2d start, Pose2d target) {
  grid.submit(start.getTranslation(), target, null);
}

// 只连接到下一个停车门。续段从实测位置开始，全程门号保持不变。
public void start(
    Pose2d start,
    List<Point> waypoints,
    int passed,
    BiPredicate<Translation2d, Translation2d> canTraverse) {
  path =
      new GatePathBuilder(waypoints, passed, start.getTranslation(), model.limits(), canTraverse);
}
```

1. **已知净空的近点对位。** [手柄绑定](../../../src/main/java/frc/robot/controls/ControlBindings.java) 选 `DirectDriveToPose`，不进入寻路器。
2. **练习场从 (5, 4) 去 (15.2, 4)。** `grid.submit` 就是直接提交给 PathPlanner。`beforeScheduler → planner.readInputs` 每拍最多接一份原始点列。REPLAY 恢复同拍输入。接下来只把有效的候选送去[接入、平滑、验线和定时](TrajectoryGenerator.md#单点绕障)。失败等新候选，绝不直穿障碍。
3. **按 16 门走三桩。** `GatePathBuilder.tryDirect` 让 PathPlanner 按两端切向连一段贝塞尔曲线，整段过不了才绕障。常规 16 门连成一条路径，共同定时。第 2 门若直接用两点搜索，实测首候选末向会偏 45°，不能向前穿门。

### 远点的轮询

r14 在 `grid.takeCandidate(current, map::isSegmentFree)` 里检查原始线段，后面替换首点、平滑和定时还在验线。已去掉传入的判定函数和三段计时，只让接收处判断“这是谁的候选，能否作为输入”。`pollLiveGoal` 先尝试平滑线，受阻才查原折线。只有最终采用的点进入定时，`TrajectoryGenerator` 不再持有地图。

```java
private Poll pollLiveGoal(Pose2d pose, ChassisVelocities velocity) {
  var positions = grid.takeCandidate(pose.getTranslation());

  if (positions == null) {
    return Signal.WAITING;
  }

  var rounded = smooth(positions);

  // 圆角可能切进障碍，整条退回原始折线。两者都不通就等下一个候选。
  if (isClear(rounded)) {
    positions = rounded;
  } else if (!isClear(positions)) {
    return Signal.WAITING;
  }

  var points = Arrays.stream(positions).map(p -> new PathPoint(p, null, goalLimits)).toList();
  var segment = generator.buildLiveGoal(points, pose, velocity, grid.goal());

  if (segment == null) {
    return Signal.WAITING;
  }

  grid.finishSearch();
  return new Ready(segment);
}
```

### 带门的轮询

r14 写的是 `path.complete → path.sections → validateAllAndBuildFirst`，几何全部做完再扔掉后段。改后读 `complete` 就知道什么时候交付。`poll` 仍接住库异常，记录一次实际错误。记录的设备或提交错误直接失败，单点几何不可用可继续等候，带门建轨失败不能跳门。

```java
private Poll pollSegmentGoal(Pose2d pose, ChassisVelocities velocity) {
  if (!path.startStillValid(pose)) {
    return Signal.FAILED;
  }

  if (path.complete()) {
    var segment = generator.buildSegmentGoal(path, pose, velocity);
    path = null;
    return new Ready(segment);
  }

  if (grid.searching()) {
    var points = grid.takeCandidate(path.end());

    if (points != null && path.tryDetour(points)) {
      grid.finishSearch();
    }
  } else if (!path.tryDirect()) {
    grid.submit(path.end(), path.nextGoal(), path.canTraverse);
  }

  return Signal.WAITING;
}
```

`startStillValid` 只问和冻结起点的距离是否还在 5 cm 内。等路期间每拍的实测移动由 `MotionChecks.advanceMotion` 检查，交付前按实际首点重新验第一条边。漂移过大时保持原有等待或失败语义，不续期。每拍至多接一门，最后一门接好后下一拍才定时。

## 只建下一段

[GatePathBuilder](../../../src/main/java/frc/robot/pathplanning/planner/GatePathBuilder.java) 确认一段几何可走后才追加原生 `PathPoint`。每道门只另记点列下标、出门切向和来路约束。定时后直接按下标读库状态。

```java
boolean complete() {
  return !legs.isEmpty() && finish().stop();
}

Point finish() {
  return waypoints.get(connectedGates() - 1);
}
```

| 场景 | r14 | r19 |
| --- | --- | --- |
| 只有末门停车的三桩 | 16 次接门、一次定时、多圈交接再让出一拍 | 相同。每门保持全程序号，16 门连续通过，末门停稳 |
| 测试中第 1、2 门都停车 | 第一次规划建 1、2，只用 1。停车后又建 2 | 一拍接 1、下一拍交付。停稳后以实测位置和速度 `start(goal, 1, pose)`，同理只建 2 |
| 后门坐标本就封死 | 出发前拒绝 | 相同。整份编辑点与地图只在入口配对一次 |
| 第 2 段要求在很短时间内转 40 圈 | 预建第 2 段就失败，车不动 | 能走到第 1 门。第 2 段不可行时保持停车，失败退出，不发第 2 段速度，不送第 2 门事件 |

没有额外的门数和节点数上限。多停车任务共用一次启动时的两个反馈值，每次停车只生成到下一停车门的段。每段等路上限 1 s，全程 14 s。

## 保留哪一个例外

[GridSearch](../../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) 处理库的同格缓存。假设上次起点 (15.01, 1.41)，这次 (15.10, 1.50)，相差约 12.7 cm，且两点在同一格。旧代码为了刷新缓存额外提交假起点。现在只提交一次。核对同格、终点和等路期间实测漂移后，用新的实测起点接上，检查真正会走的线。跨格候选、漂移超过 5 cm 或终点差超过 1 mm 都不能交付。见[同格测试](../../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java)和[负坐标对照](../test-plan.md#把同一张地图平移一次)。

以后换搜索器，直接让新实现符合现有 `Pathfinder` 接口。跟随命令不关心哪一种搜索算法找到这条路。
