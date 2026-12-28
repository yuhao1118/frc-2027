# 先确定可走的形状，再给它分配时间

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/TrajectoryGenerator.md)

[TrajectoryGenerator](../../../src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) 接收已经选好的点。搜索不需要了解六圈，跟随也不用知道这些点从哪里来。

## 场边想让第 7 门慢一点

1. 在 Choreo 打开 `practice-three-post`。按实际门号定位编辑点。先改相应的速度或加速度上限，保留停车、方向和整圈约束。机器人读取编辑值，无需生成固定轨迹。
2. [RouteGoal.intervalLimits](../../../src/main/java/frc/robot/pathplanning/input/RouteGoal.java) 用全程下标取两端和底盘能力的交集。改一个点可能同时影响进入与离开该门的区间。首个区间的另一端是实测起步点。
3. 用 `Pathfinding/Passed` 定位门号，比较 `Drive/RequestedVelocity`、`Drive/ExecutableVelocity` 和实测车速。改反馈看[三桩试调](TunableDouble.md)。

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

[GridSearch](../../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) 核实原始候选来自本次起点格，终锚距目标不超过 1 mm。接入实测位置后只检查要交付的线。沿弧长等距取样并平滑，若平滑切进墙角，则检查原折线，仍受阻就等下一条候选。

```java
Optional<TrajectorySegment> buildLiveGoal(
    Translation2d[] positions, Pose2d start, ChassisVelocities velocity, Pose2d goal) {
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

  var timed = timeLiveGoal(points, start, velocity, goal);

  if (!validTiming(timed)) {
    return Optional.empty();
  }

  return Optional.of(TrajectorySegment.liveGoal(timed, goal, model.limits()));
}
```

`SpeedProfile` 复用 PathPlanner 对各点的速度约束。末端反推制动，单点另削两弯之间的速度尖峰。由 `generateTrajectory` 负责时间表，检查实际时间是否可用，例如相邻点均停住时库可能给出相同时间。见[双弯对照](../research.md#双弯速度对照)。

```java
PathPlannerTrajectory timeLiveGoal(
    List<PathPoint> points, Pose2d start, ChassisVelocities velocity, Pose2d goal) {
  var profile = new SpeedProfile(points, velocity, goal.getRotation(), model);
  profile.limitForBrakingAndTurns();
  profile.reduceSpeedPeaks();
  return profile.generate(start.getRotation());
}
```

## 三桩六圈

[上一版](https://github.com/yuhao1118/frc-2027/blob/ae5e3ffca97e4ca0537e7f6f240eaecaeb99b170/src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) 把定时与旋转再包成 `Timed`。现在时间表直接用库类型。只有停车点带额外整圈时才要求解梯形角速度，并按实际车头方向检验四轮组合速度。

```java
TrajectorySegment buildSegmentGoal(
    GatePathBuilder path, Pose2d start, ChassisVelocities velocity) {
  var points = path.pointsFrom(start);
  var stop = path.finish();
  var profile = new SpeedProfile(points, velocity, stop.pose().getRotation(), model);
  profile.limitForBrakingAndTurns();
  var trajectory = profile.generate(start.getRotation());

  DoubleFunction<State> spin = null;

  if (stop.extraTurns() != 0) {
    spin = solveSpin(trajectory.getTotalTimeSeconds(), start, stop);
    applyAndCheckWheelSpeeds(trajectory, spin);
  }

  if (!validTiming(trajectory) || !respectsSegmentLimits(trajectory, points)) {
    throw new IllegalArgumentException("invalid segment");
  }

  return new TrajectorySegment(path.buildGates(trajectory), trajectory, spin);
}
```

[接门](RoutePlanner.md#带门的轮询)逐门核对净距与方向。等待期间起点有变化，`pointsFrom` 复核改变的首边和第一个转角。点序不变，每道门按点列下标取通过时刻。实际跟随时，[TrajectorySegment.sample](../../../src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) 沿用库的平移，自转角按当前相位计算。普通段直接返回库样本。总时限由[同一条命令](PathfindToPose.md#等路时先停车)负责。
