# 每拍采一个目标，过门只交付一次

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/GatedTrajectoryFollower.md)

[跟随器](../../../src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) 只保存当前段的相位、正在接近的门、上一拍实测与命令、纠偏和持稳起点。每开始一段就创建一次。总时限、请求号、执行结果和上层机构都不放这里。

每一拍只用一条新参考。上一拍算出的 `Step` 同时给出旧切线和上一次的速度指令。提前过门时相位会跳到门上，这时要重新取过门切线。跟随器从命令直接接收平移和航向的两个数。

## 同一拍的数据

这是 `step(now, pose, measured)` 的开头。

```java
var gate = segment.gates().get(gateIndex);
double dt = 0;
ChassisVelocities lastVelocity;

if (lastStep == null) {
  lastVelocity = new ChassisVelocities();
} else {
  dt = Math.max(0, now - lastTime);
  lastVelocity = lastStep.fieldRelativeVelocity();
  phase = Math.min(phase + progressStep(dt, pose, measured, gate), gate.timeSeconds());
}

var target = segment.sample(phase);
boolean clamped = atGate(gate);
double error = pose.getTranslation().getDistance(target.pose.getTranslation());
```

`progressStep` 沿旧相位切向，用实测沿线速度和领先距离限制进度。横向纠偏不能加快沿线进度。取到本拍 `target` 后，日志、跟偏和安全检查都看这个样本。到当前门就夹住相位，不能跳到下一门。

## 路线第二次经过同一个交点

- 只检查当前门，且进度必须进入这道门的提前窗口。位置落在容差区或相邻正常观测的连线穿过该区，才有资格通过。位姿突跳不算。要求朝向的门还要满足角度条件，发速满足出口限制。
- 停车门要求车速、角速度、实际位置、短时预测和朝向合格，连续持稳才结束。长时间修正不到位会超时。
- 步进后直接交付刚通过的 `Gate`，其余拍为 `null`。命令侧最后核实实测方向和净距才通知。旧版要把布尔量与门号组合后再跨文件取回同一个门。

```java
lastStep = new Step(status, velocity, phase, clamped, target, error, passedGate);
lastTime = now;
lastPosition = pose.getTranslation();

if (passedGate != null) {
  phase = gate.timeSeconds();
  gateIndex++;
  correctionSince = Double.NaN;
}

return lastStep;
```

到达停车门并满足持稳条件后，直接给零速。普通门和停车门的制动速度由 `brakingLimit` 给出。

## 统一参考与场地速度

[PoseController.calculate](../../../src/main/java/frc/robot/pathplanning/follower/PoseController.java) 接受当前位姿、原生 `PathPlannerTrajectoryState`、上拍场地速度、区间约束、当前限速和时间步长，输出 `ChassisVelocities`。调用命令在发给 Drive 前转一次车体系。

| 调用入口 | 本拍参考 | 时间步长和限速 |
| --- | --- | --- |
| `DirectDriveToPose` | 当前接近点或终点，前馈为零 | 原对位周期 10 ms，速度至多 2 m/s，加速度 3 m/s²，从当前实测车速开始 |
| `PathfindToPose` | 搜索轨迹在可达相位的采样 | 实际相位更新间隔，受底盘能力与停车制动限制 |
| `PathfindThroughPoses` | 有序门轨迹的同类采样，多圈时替换角度和角速度 | 另按过门速度和下一区间制动 |

三者都走下面的反馈计算，再用 WPILib `MathUtil.slewRateLimit` 限制合加速度。近点无需捏造一段零时长轨迹，也没有规划回退。

```java
var error = target.pose.getTranslation().minus(pose.getTranslation());
double angle = target.pose.getRotation().minus(pose.getRotation()).getRadians();
var feedforward = target.fieldSpeeds;
var velocity = new Translation2d(feedforward.vx, feedforward.vy).plus(error.times(kpXy));
double speed = velocity.getNorm();
double omega = feedforward.omega + kpHeading * angle;
```

改在线参数会影响纠偏，进度仍以标称模型为准。根图动作见[过门通知](GateEvents.md)。
