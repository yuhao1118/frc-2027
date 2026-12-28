# 先确定可走的形状，再给它分配时间

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/TrajectoryGenerator.md)

[TrajectoryGenerator](../../../src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) 接收已经选好的点。搜索不需要了解六圈，跟随也不用知道这些点从哪里来。

## 场边想让第 7 门慢一点

1. 在 Choreo 打开 `practice-three-post`。按实际门号定位编辑点。先改相应的速度或加速度上限，保留停车、方向和整圈约束。机器人读取编辑值，无需生成固定轨迹。
2. [RouteGoal.intervalLimits](../../../src/main/java/frc/robot/pathplanning/input/RouteGoal.java) 用全程下标取两端和底盘能力的交集。改一个点可能同时影响进入与离开该门的区间。首个区间的另一端是实测起步点。
3. 用 `Pathfinding/Interval` 核对建段进度，跟随时对照 `Passed`、`ReferenceSpeedMps` 和 `Drive/ExecutableVelocity`。具体区间查编辑点与底盘能力。如果速度合适但偏差大，另看[误差反馈](TunableDouble.md)。

```java
public PathConstraints intervalLimits(int index, PathConstraints drive) {
  var end = points.get(index);
  var start = points.get(Math.max(0, index - 1));
  double speed = Math.min(start.maxSpeed(), end.maxSpeed());
  double acceleration = Math.min(start.maxAccel(), end.maxAccel());

  return new PathConstraints(
      Math.min(drive.maxVelocityMPS(), speed),
      Math.min(drive.maxAccelerationMPSSq(), acceleration),
      drive.maxAngularVelocityRadPerSec(),
      drive.maxAngularAccelerationRadPerSecSq());
}
```

## 单点绕障

**r16 实现。** [r14](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java#L40-L50) 先用 `smoothIfClear`，失败时信任原折线，最后整条定时轨迹再次验线。现在接入当前位置，先生成想走的形状，验过再交给 `SpeedProfile`。平滑失败后试整条原折线，它也必须从当前实测位置出发。

```java
Optional<TrajectorySegment> buildLiveGoal(
    Translation2d[] raw, Pose2d start, ChassisVelocities velocity, Pose2d goal) {
  var positions = raw.clone();
  positions[0] = start.getTranslation();
  var points = smooth(positions);

  if (!clear(points)) {
    points.clear();

    for (var position : positions) {
      points.add(new PathPoint(position, null, goalLimits));
    }

    if (!clear(points)) {
      return Optional.empty();
    }
  }

  var last = points.getLast().position;
  var end = goal.getTranslation();

  if (!last.equals(end) && !map.isSegmentFree(last, end)) {
    return Optional.empty();
  }

  var timed = timeLiveGoal(points, start, velocity, goal);

  if (!validTrajectory(timed.path(), start, goal)) {
    return Optional.empty();
  }

  return Optional.of(TrajectorySegment.liveGoal(timed, goal, model.limits()));
}
```

`smooth` 沿用弧长等距采样和车身尺度的窗口，只返回可修改的原生 `PathPoint` 列表，保留两端。`clear` 一次顺序遍历，拒绝零长边和禁行边。若尾点和目标之间有间隙，还需核尾线。`GridSearch.coordinates` 只补库返回的真实终锚。末端偏差最多 1 mm，不能把请求目标当成库实际返回的终锚。

`timeLiveGoal` 直接接收点列，保持 `limitForBrakingAndTurns → reduceSpeedPeaks → generate`。预热从现有 24 m 合成路径取原生点，按同一约束构造独立输入给两次定时，既不查假地图，也不共享库可能改写的点。上车前依然核输出时间递增、有限速度、起终姿态。`fromPathPoints` 到定时状态保留节点坐标，[源码与十一趟对照](../research.md#一条线查了几次)支持去掉 `validTrajectory` 的逐边地图回调。每拍插值与纠偏产生了新的连线，仍由 `MotionChecks` 核实。

**行为变化可以用现有测试复现。** 原始点列 (15.1,1.5) → (14.7,2.5) → (14.9,2.7) → (15.2,4) 的原边触障。在原生成器里实测平滑后中间点约为 (14.95,2.32)、(14.99,3.15)，新线可走。允许用这条平滑线，不能退回这条原线。另一组 (5,4) → (9.8,4) → (15.2,4) 两条线都撞障，仍等待或超时。输入本身非有限、禁行点或相邻重复点，不能靠平滑掩盖。

## 三桩六圈

```java
Timed timeSection(List<PathPoint> points, Pose2d start, ChassisVelocities velocity, Point stop) {
  var profile = new SpeedProfile(points, velocity, stop.pose().getRotation(), model);
  profile.limitForBrakingAndTurns();
  var path = profile.generate(start.getRotation());

  if (stop.extraTurns() == 0) {
    return new Timed(path, Optional.empty());
  }

  var spin = solveSpin(path.getTotalTimeSeconds(), start, stop);
  applyAndCheckWheelSpeeds(path, spin);
  return new Timed(path, Optional.of(spin));
}
```

先按平移定时。普通段直接返回，额外整圈由 `solveSpin` 在这段时长内解算，随后核实旋转加平移的组合轮速。只把目标朝向归一化到 ±π 会丢掉额外整圈。`TrajectorySegment.sample` 把两者组合为跟随器需要的同一份参考。

**r16 删除 `validateAllAndBuildFirst`。** [上一版实现](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java#L51-L88) 对每一段定时，最后只返回第一段。下面一次只生成[当前停车段](RoutePlanner.md#只建下一段)。

```java
TrajectorySegment buildSegmentGoal(
    GatePathBuilder path, Pose2d start, ChassisVelocities velocity) {
  var points = path.newPoints(start);
  var stop = path.finish();
  var timed = timeSection(points, start, velocity, stop);

  if (!validTrajectory(timed.path(), start, stop.pose())
      || !respectsSegmentLimits(timed.path(), points)) {
    throw new IllegalArgumentException("invalid segment");
  }

  return TrajectorySegment.segmentGoal(timed, path.buildGates(timed.path()));
}
```

`tryDirect` 与 `tryDetour` 都先确定首尾再交给 `appendIfValid`。绕行替换两端后先排除零长末边再求方向。沿用 0.35 rad 末向和 45° 接缝约束。`newPoints` 用实测位置替换首点时，只复核变动的首边、首个转角与库需要的点数，使用 `goal.canTraverse` 把软桩也算在内。终点为门心时没有额外尾线。计时后仍检查区间限制、门位姿、通过速度及联合轮速。总预算只在[发段命令](PathfindToPose.md#等路时先停车)扣除已用时间和本段持稳，后续拍沿用同一截止时刻。
