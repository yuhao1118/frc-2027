# 一拍为什么还要验三条线

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/MotionChecks.md)

[MotionChecks](../../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) 只存上一拍的实测位置与参考点。机器人状态由调用方读。入口核对地图与目标后不用逐拍重验格式。每段都从当前实测点重新校验净空。等待时限取本段 1 秒和整趟剩余时间的较小值，检查失败只记退出原因，命令负责停车。

```java
public double beginSegment(Pose2d pose, double now, double deadline) {
  previous = pose.getTranslation();
  previousTarget = previous;
  return Math.min(now + PLAN_WAIT_SECONDS, deadline);
}
```

| 在什么时候 | 核对什么 | 可能遇到的情况 |
| --- | --- | --- |
| 启动 | 检查实测起点、平移和旋转速度。构造时已核目标或整份门序 | 车停在障碍里，或后续门落在禁行格 |
| 每拍实测 | 前一实测点到本拍实测点 | 位置突变越过禁区 |
| 每拍参考 | 实测点到目标，以及上一目标到本目标 | 当前点能直达，连续两参考点间的弦仍可能切角 |
| 刚过门 | 非停车门以实测速度换到场地系，再按门切向判正向 | 八字的两次通过可能方向相反 |

## 参考交付前

```java
public boolean advanceReference(Pose2d pose, ChassisVelocities measured, Step step) {
  if (step.status() == Status.TIMEOUT) {
    recordExit("TIMEOUT");
    return false;
  }

  var sample = step.reference().pose;

  if (!isFinite(sample, step.fieldRelativeVelocity())
      || step.errorMeters() > MAX_TRACKING_ERROR_METERS) {
    recordExit("FAULT");
    return false;
  }

  // 八字路线可能从反向经过同一门。通过门必须实测向前，停车门已经按低速持稳。
  var gate = step.passedGate();

  if (gate != null
      && gate.kind() != Kind.SETTLE
      && !gate.crossingForward(measured.toFieldRelative(pose.getRotation()))) {
    recordExit("FAULT");
    return false;
  }

  var target = sample.getTranslation();

  // 实测位置到参考点的连线可能切弯穿障。即使这条线安全，前后两个参考点之间也可能跨过障碍。
  if (!canTraverse(pose.getTranslation(), target) || !canTraverse(previousTarget, target)) {
    recordExit("FAULT");
    return false;
  }

  previousTarget = target;
  return true;
}
```

不再给每种拒绝分配一套枚举与日志转译。调车先看 `Pathfinding/Stage`、`Result`、`ErrorMeters`、`TargetPose` 和最新 `RobotState/Pose`，再对照 `Drive/Request` 与调度事件。通过条件不成立时同拍结束、停车，不交付本门动作。
