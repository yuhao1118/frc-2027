# 每拍采一个目标，过门只交付一次

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/GatedTrajectoryFollower.md)

[跟随器](../../../src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) 只保存当前段的相位、正在接近的门、上一拍实测与命令、纠偏和持稳起点。每开始一段就创建一次。总时限、请求号、执行结果和上层机构都不放这里。

**r16 只删一个转手。** 原先 `feedback()` 仅返回 `velocityControl.feedback()`。`follow` 把本趟不可变的 `Gains` 传入构造器后，直接把同一份值给 `log.recordFeedback`。保留实际生效值和入口调参输入两条证据。保留旧相位沿切向求进度、再按新相位采目标这两次采样。合并它们会让车在弯道用错方向或滞后一拍。

## 同一拍的数据

这是 `step(now, pose, measured)` 的开头。

```java
var gate = gates.get(gateIndex);
double dt = 0;

if (lastPose != null) {
  dt = Math.max(0, now - lastTime);
}

lastTime = now;
phase = Math.min(phase + progressStep(dt, pose, measured, gate.approach()), gate.timeSeconds());
var target = segment.sample(phase);
boolean clamped = atGate(gate);
double exitSpeed = exitSpeed(gate);
var velocity =
    velocityControl.calculate(target, pose, gate, clamped, exitSpeed, lastCommand, dt);
double error = segment.trackingError(pose.getTranslation(), target.pose().getTranslation());
```

`progressStep` 在旧相位查询切向，用实测沿线速度和领先距离限制进度。横向纠偏不能加快沿线进度。取到本拍 `target` 后，日志、跟偏和安全检查都看这个样本。到当前门就夹住相位，不能跳到下一门。

## 路线第二次经过同一个交点

- 只检查当前门，且进度必须进入这道门的提前窗口。位置落在容差区或相邻正常观测的连线穿过该区，才有资格通过。位姿突跳不算。要求朝向的门还要满足角度条件，发速满足出口限制。
- 停车门要求车速、角速度、实际位置、短时预测和朝向合格，连续持稳才结束。长时间修正不到位会超时。
- 步进后直接交付刚通过的 `Gate`，其余拍为 `null`。命令侧最后核实实测方向和净距才通知。旧版要把布尔量与门号组合后再跨文件取回同一个门。

```java
if (passedGate != null) {
  phase = gate.timeSeconds();
  gateIndex++;
  correctionSince = Double.NaN;
}

lastCommand = velocity;
lastPose = pose;
return new Step(status, velocity, sampledPhase, clamped, target, error, passedGate);
```

[速度公式](../../../src/main/java/frc/robot/pathplanning/follower/TrajectoryVelocity.java) 与相位推进分开。只改反馈读这几行，限幅与 WPILib `MathUtil.slewRateLimit` 在其后。

```java
var error = target.pose().getTranslation().minus(pose.getTranslation());
double angle = target.pose().getRotation().minus(pose.getRotation()).getRadians();
var velocity = new Translation2d(target.vx(), target.vy()).plus(error.times(feedback.kpXy()));
double omega = target.omega() + feedback.kpHeading() * angle;
```

改在线参数会影响纠偏，进度仍以标称模型为准。根图动作见[过门通知](GateEvents.md)。
