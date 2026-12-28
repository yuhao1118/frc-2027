# 从一个命令读到发速与停车

## 一趟只调度一次

[单点](../../../src/main/java/frc/robot/commands/drive/PathfindToPose.java)和[多点](../../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java)各自实现 Commands v3 的 `Command`，独占 Drive。选目标和站点条件看[调用处](PracticeAuto.md)。

## 单点从等路到发速

`run` 先从本拍状态得出 `ready`，写启动记录。不满足条件就返回，经 `onExit` 停车。通过后从当前位姿提交目标。两个命令在提交后都调用 [DriveCommands.awaitTrajectory](../../../src/main/java/frc/robot/commands/drive/DriveCommands.java)。

## 等路时先停车

```java
var start = state.getPose();
planner.startPathSearch(start, target);
log.recordPlanning(start);
double waitUntil = checks.beginSegment(start, now, deadline);
var route =
    DriveCommands.awaitTrajectory(cycle, drive, state, planner, () -> checkMotion(waitUntil));

if (route == null) {
  return;
}
```

`awaitTrajectory` 停车后用 `cycle.yield()` 把控制权交还调度器。下一拍先核对驾驶员接管、急停、定位、运动和时限，合格才接收[本次搜索](RoutePlanner.md)。拿到 `TrajectorySegment` 的当拍即可发速。等待时限为 1 秒。

## 多点才处理停车续段

`run` 逐段提交剩余的门序。每次 `awaitTrajectory` 只取到下个停车门的路径，随后检查整趟剩余时间是否还够行驶和持稳。多圈段完成轮速预检后再让一拍，`follow` 推进本段。中途停车后从实测位置续接，门号和整趟 14 秒预算保持连续。

## 跟随时先处理这一拍

```java
var robotVelocity = step.fieldRelativeVelocity().toRobotRelative(pose.getRotation());
drive.runVelocity(robotVelocity);
```

[跟随器](GatedTrajectoryFollower.md)交付一拍的目标、速度和已过的门。[运动检查](MotionChecks.md)通过后才通知门号。已完成时直接退出，剩余运动才需要上面的坐标转换。

## 恢复后只读一次

`checkMotion` 读一次本拍时间。受到驾驶员接管、站点变化、定位失效或超时影响时，先记录原因，再返回到退出路径。

## 挂起期间取消

调度器取消后不再恢复协程。`onCancel` 记 `CANCELLED`，`onExit` 负责 `drive.stop()` 和 `planner.cancel()`。正常完成、拒绝出发和运行故障也走同一退出清理。
