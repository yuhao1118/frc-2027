# 给折线定时并检查整圈轮速

[返回方法索引](../plan.md#方法索引) · [逐拍判据](../test-plan.md#逐拍对照) · r10 设计对照，已批准

## 场边想让第 7 门慢一点

先看[当前 Choreo 约束](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/deploy/choreo/practice-three-post.traj#L24)。全程 `MaxVelocity=2.22 m/s`，末门 `StopPoint`，车头 [2160°](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/deploy/choreo/practice-three-post.traj#L22)。文件只提供编辑意图。换一个上限要用 Choreo 修改约束并重新装配。三桩的两项反馈参数不改这些约束，回放也不会重新读当前磁盘。

**先判定影响范围。** 假设第 7 门增加一个 1.80 m/s 的点上限，其他点保留 2.22 m/s，且底盘上限更高。下面用于解释现有取交集语义，未变更任务或标定值。

| 要看的位置 | 编辑约束给出的上限 | 后续影响 |
| --- | ---: | --- |
| 第 5 → 6 门 | 2.22 m/s | 下一段变慢，建轨反推与跟随制动可以更早开始 |
| 第 6 → 7 门 | 1.80 m/s | 第 7 门是区间末端 |
| 第 7 → 8 门 | 1.80 m/s | 第 7 门也是下一区间的起点 |
| 第 8 → 9 门 | 2.22 m/s | 实际恢复还取决于加速度、曲率与轮速 |

**仅改第 6 → 7 门且其他区间绝对不变** 超出当前两端共限的表达能力。本次保留这个约束，不承诺只动一段，也不为假设需求再造一种路线格式。原[读取器](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/pathloader/ChoreoPathLoader.java#L128)用含两端的下标区间逐点取最小值。对外门号从 1 起，数值编辑索引从 0 起。

<details>
<summary>展开改造前的原码 · RoutePlanner 内部的区间算法</summary>

```java
private PathConstraints intervalLimits(int index) {
  var point = request.points().get(index);
  var prior = point;
  if (index > 0) prior = request.points().get(index - 1);
  // 区间两端的编辑约束都生效，再与底盘能力取交集。
  double intervalSpeed = Math.min(prior.maxSpeed(), point.maxSpeed());
  double intervalAccel = Math.min(prior.maxAccel(), point.maxAccel());
  return new PathConstraints(
      Math.min(limits.maxVelocityMPS(), intervalSpeed),
      Math.min(limits.maxAccelerationMPSSq(), intervalAccel),
      limits.maxAngularVelocityRadPerSec(),
      limits.maxAngularAccelerationRadPerSecSq());
}
```

</details>

**改后。** 约束跟目标留在 `RouteGoal` 中。给定全程门下标和底盘能力就能复算，不需要知道接了几门、搜索线程是否在等或哪一个数组切片属于本段。算法保留。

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

追查时先看 `Pathfinding/Requirements` 确认改到哪一个点，再按 `Passed / Auto/GateIndex` 对齐 `Pathfinding/ReferenceSpeedMps`、`Drive/RequestedVelocity` 与实测。点速可能因建轨变低，跟随反馈可能使请求和参考不同。`Pathfinding/SpeedLimit` 反映底盘总能力，不能单独证明第 7 门的要求。若本段出发前已拒绝，先查 `RejectReason / GenerationError`、组合轮速和 14 s 预算。旧记录的 11.398 s 是轨迹时长，实际从请求到退出 12.638 s，余量会随新轨迹而变。

## 速度和自转

[原有两条入口](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RouteTrajectoryGenerator.java#L38) 已能一眼比较，值得保留。问题出在 `applySpinProfile` 修改完离散状态后又单独返回一个函数，下一层有可能只拿走一半。点速也有两个表示，改了 `maxV` 而忘记写回 `constraints`，库定时就看不到更低的限制。

<details>
<summary>展开改造前的原码 · RouteTrajectoryGenerator 两个入口和反推循环</summary>

```java
PathPlannerTrajectory generateLiveTrajectory(
    Translation2d[] candidate, Pose2d start, ChassisVelocities velocity, Pose2d goal, Grid map) {
  // 日志保留原候选。接入实测起点的线段已在候选检查中通过。
  var positions = candidate.clone();
  positions[0] = start.getTranslation();
  var points = smoothIfClear(positions, map);
  return new TrajectoryPipeline(points, velocity, goal.getRotation())
      .limitForBrakingAndTurns()
      .limitForAcceleration()
      .reduceSpeedPeaks()
      .generate(start.getRotation());
}

PathPlannerTrajectory generateSegmentTrajectory(
    List<PathPoint> points, Pose2d start, ChassisVelocities velocity, Rotation2d endHeading) {
  return new TrajectoryPipeline(points, velocity, endHeading)
      .limitForBrakingAndTurns()
      .generate(start.getRotation());
}
```

```java
  // 从停车点往回算。转向速度和反馈误差限制弯速，剩余附着力决定入弯前能否刹住。
  private TrajectoryPipeline limitForBrakingAndTurns() {
    double lateral = TrajectoryConstants.trackingAcceleration();
    double remaining = 0;
    double exitSpeed = 0;
    for (int i = points.size() - 2; i > 0; i--) {
      var point = points.get(i);
      double distance = points.get(i + 1).position.getDistance(point.position);
      double accel = point.constraints.maxAccelerationMPSSq();
      remaining += distance;
      point.maxV = Math.min(point.maxV, stoppingSpeed(remaining, accel));
      if (curvature[i] > 0) {
        double turnSpeed = Math.min(Math.sqrt(lateral / curvature[i]), steerRate / curvature[i]);
        point.maxV = Math.min(point.maxV, turnSpeed);
      }
      point.maxV = reachableSpeed(point.maxV, exitSpeed, distance, curvature[i], accel);
      exitSpeed = point.maxV;
    }
    return this;
  }

```

</details>

**改后采用两段直接的顺序代码和一个单次建轨对象。** `SpeedProfile` 构造时一次调用 `PathPlannerPath.fromPathPoints`，持有该路径的原生点、初速和曲率。每步只收紧上限，终步写回并定时。带门段无需加速正推与削峰。没有阶段接口、注册表或可配置排序。

[接完几何后的预检循环](RoutePlanner.md#先接几何再定时)对每个停车段调用 `timeSection`，两条入口使用[同一份 Timed 和参考采样](GatedTrajectoryFollower.md#统一采样)。

```java
Optional<TrajectorySegment> buildLiveGoal(Translation2d[] raw, Pose2d start,
    ChassisVelocities velocity, Pose2d goal) {
  var timed = timeLiveGoal(raw, start, velocity, goal);
  if (!validTrajectory(timed.path(), start, goal, map::isSegmentFree)) return Optional.empty();
  return Optional.of(TrajectorySegment.liveGoal(timed, goal, model.limits()));
}

// 预热也会调用。只有 buildLiveGoal 验完全程后，单目标才可交给命令。
Timed timeLiveGoal(Translation2d[] raw, Pose2d start,
    ChassisVelocities velocity, Pose2d goal) {
  var positions = raw.clone();
  positions[0] = start.getTranslation();
  var points = smoothIfClear(positions, map);
  var profile = new SpeedProfile(points, velocity, goal.getRotation(), model);
  profile.limitForBrakingAndTurns();
  profile.limitForAcceleration();
  profile.reduceSpeedPeaks();
  return new Timed(profile.generate(start.getRotation()), Optional.empty());
}

// 余段预检共用本方法。停车后须按实测重建，不能沿用预检结果。
Timed timeSection(List<PathPoint> points, Pose2d start,
    ChassisVelocities velocity, Point stop) {
  var profile = new SpeedProfile(points, velocity, stop.pose().getRotation(), model);
  profile.limitForBrakingAndTurns();
  var path = profile.generate(start.getRotation());
  if (stop.extraTurns() == 0) return new Timed(path, Optional.empty());
  var spin = solveSpin(path.getTotalTimeSeconds(), start, stop);
  applyAndCheckWheelSpeeds(path, spin);
  return new Timed(path, Optional.of(spin));
}
```

`model` 是只读 `TrajectoryConfig`。由装配提供车模、能力上限、最大转向速率、标称增益、朝向加速度和总预算。`goalTrackingLimits()` 只派生单目标限制。`Timed` 是 `TrajectorySegment` 的包内记录，保存原生轨迹和与之配对的自转解。生成器只负责求解和预检，不组装门表采样、预览与 `multiTurn`。单目标等距重采样后从中心向两侧累加，原顺序不变。任一段退化或碰障就整体退回已核准的接入折线。生成后仍须 `validTrajectory` 检查有限数值、严格递增且总时长为正、精确起姿、终点位置与朝向误差、全段及尾线通行，才构造 `liveGoal`。

### 如何拒绝一条外形正常的坏轨迹

同一段检查用于单目标和带门段。单目标传 `map::isSegmentFree`，带门段传 `path::canTraverse`。差异在入口显式给出。对照[原 isValidTrajectory](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L780)，不再依赖可空请求才能选择检查范围。

```java
private boolean validTrajectory(
    PathPlannerTrajectory trajectory,
    Pose2d pose,
    Pose2d goal,
    BiPredicate<Translation2d, Translation2d> allowed) {
  double lastTime = -1;
  var previous = pose.getTranslation();
  for (var state : trajectory.getStates()) {
    if (!Double.isFinite(state.timeSeconds)
        || state.timeSeconds <= lastTime
        || !Double.isFinite(state.pose.getRotation().getRadians())
        || !Double.isFinite(state.fieldSpeeds.vx)
        || !Double.isFinite(state.fieldSpeeds.vy)
        || !Double.isFinite(state.fieldSpeeds.omega)
        || !Double.isFinite(state.linearVelocity)
        || !allowed.test(previous, state.pose.getTranslation())) return false;
    lastTime = state.timeSeconds;
    previous = state.pose.getTranslation();
  }
  // 末样本仍可能与真终点有间隙，走完全部状态后还要查这条短线。
  var last = trajectory.getEndState().pose;
  return lastTime > 0
      && trajectory.getInitialPose().equals(pose)
      && previous.getDistance(goal.getTranslation()) <= GOAL_TOLERANCE_METERS
      && Math.abs(last.getRotation().minus(goal.getRotation()).getRadians()) <= 1e-6
      && allowed.test(previous, goal.getTranslation());
}
```

### 哪些点还能继续加速

```java
// SpeedProfile。倒序使用已收紧的下一点速度，不能把各点独立并行计算。
void limitForBrakingAndTurns() {
  double remaining = 0;
  double exitSpeed = 0;
  for (int i = points.size() - 2; i > 0; i--) {
    var point = points.get(i);
    double distance = points.get(i + 1).position.getDistance(point.position);
    remaining += distance;
    double accel = point.constraints.maxAccelerationMPSSq();
    double cap = Math.min(point.maxV, stoppingSpeed(remaining, accel));
    cap = Math.min(cap, turnSpeed(curvature[i]));
    point.maxV = reachableSpeed(cap, exitSpeed, distance, curvature[i], accel);
    exitSpeed = point.maxV;
  }
}
```

`turnSpeed` 对正曲率取横向加速度与轮组转向能力给出的较小上限，直线无限制。`stoppingSpeed` 留一个稳定观察窗，`reachableSpeed` 共用原纵横加速度合成公式。单目标正推从实测初速开始。削峰读取正推完成时冻结的速度平方数组，防止前一点的修改污染下一点。`generate` 只写回更低的内部点速度，起终速度继续交给库。单点纠偏余量、弯速和削峰窗统一读 `model.gains().kpXy()`。试调不能改动它们。

整圈先按平移时长减 `2 / model.gains().kpHeading()`，再检查可用时间、角加速度判别式和角速度峰值。`applyAndCheckWheelSpeeds` 在所有离散时刻写航向与角速度，再依各轮合成速度复核。`TrajectorySegment.sample` 对连续相位使用同一个 spin，保留平移。先核离散点再交付连续采样，两处不能只做一处。整圈段交付当拍只停，下一拍才算第一拍跟随。

## 预热为什么不能当作出发

[现有预热](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L204) 使用 24 m 的合成直线，目的在于触发计算，不能据此声称地图有 24 m 可通行距离。若直接改调 `buildLiveGoal`，它会按真实场地复核，可能没有可供预热的结果。保留以下调用顺序。

```java
// RoutePlanner。装配有图和搜索器时在实车与 SIM 预热，REPLAY 不调用。
public TrajectorySegment warmUp() {
  // 用接近长段的点数预热库内计算。直线只生成样本，不代表地图上的可通行距离。
  var goal = new Pose2d(24, 0, Rotation2d.ZERO);
  var stop = new Point(goal, true, true, 2, 2, 1);
  var path = GatePathBuilder.straightForWarmUp(stop, limits);
  var live = generator.timeLiveGoal(
      GridSearch.coordinates(path), Pose2d.ZERO, new ChassisVelocities(), goal);
  var segment = TrajectorySegment.liveGoal(live, goal, limits);
  generator.timeSection(path.getAllPathPoints(), Pose2d.ZERO, new ChassisVelocities(), stop);
  return segment;
}
```

`GatePathBuilder.straightForWarmUp` 仅将原合成端点、2 m/s、2 m/s² 和底盘角运动限制转换成库路径。`timeLiveGoal / timeSection` 是包内数值运算，只有预热和生成器的正式入口调用。[装配方](../plan.md#把机器人接到库上)把这段交给一个临时跟随器算一拍，规划包无需依赖跟随包。预热不改请求号，不提交 AD*，不经过底盘，不把临时参考交给命令。正式入口仍分别核对单目标轨迹和每一个停车段。
