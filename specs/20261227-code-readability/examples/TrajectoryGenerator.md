# 先确定可走的形状，再给它分配时间

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/TrajectoryGenerator.md)

[TrajectoryGenerator](../../../src/main/java/frc/robot/pathplanning/planner/TrajectoryGenerator.java) 接收已经选好的点。搜索不需要了解六圈，跟随也不用知道这些点从哪里来。

## 场边想让第 7 门慢一点

1. 在 Choreo 打开 `practice-three-post`。按实际门号定位编辑点。先改相应的速度或加速度上限，保留停车、方向和整圈约束。机器人读取编辑值，无需生成固定轨迹。
2. [RouteGoal.intervalLimits](../../../src/main/java/frc/robot/pathplanning/input/RouteGoal.java) 用全程下标取两端和底盘能力的交集。改一个点可能同时影响进入与离开该门的区间。首个区间的另一端是实测起步点。
3. 用 `Pathfinding/Interval` 核对建段进度，跟随时对照 `Passed`、`ReferenceSpeedMps` 和 `Drive/ExecutableVelocity`。`SpeedLimit` 是整车上限，具体区间要查编辑点。如果速度合适但偏差大，另看[误差反馈](TunableDouble.md)。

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

```java
Timed timeLiveGoal(Translation2d[] raw, Pose2d start, ChassisVelocities velocity, Pose2d goal) {
  var positions = raw.clone();
  positions[0] = start.getTranslation();
  var points = smoothIfClear(positions);
  var profile = new SpeedProfile(points, velocity, goal.getRotation(), model);

  profile.limitForBrakingAndTurns();
  profile.reduceSpeedPeaks();
  return new Timed(profile.generate(start.getRotation()), Optional.empty());
}
```

起点用本拍实测。平滑不能切过障碍。`SpeedProfile` 使用 PathPlanner 原有的弧长和 `GeometryUtil.calculateRadius`，先落实停车、制动和弯速，再抑制单点折线的速度尖峰，最终交给原生 `generateTrajectory`。已删除与库内加速计算重叠的前向遍历。[双弯对照](../research.md#双弯速度对照)说明为什么保留另外两步。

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

`validateAllAndBuildFirst` 先核对全程可走、速度与时间预算，再交付首个停车段。后续段是预检，停车前的预测起点不能替代再次出发时的实测位置。
