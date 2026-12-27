# 三种 Goal 共用一次采样和判门

[返回方法索引](../plan.md#方法索引) · [逐拍判据](../test-plan.md#逐拍对照) · r10 设计对照，已批准

## 统一采样

**改前。** [固定轨迹的构造器](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java#L176)负责读 Choreo 事件、翻译采样和创建控制状态。[动态的 Plan](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L89)在规划时就创建跟随器，命令经 `activePlan.follower().step(...)` 修改它。两边已有 `DoubleFunction<Reference>`，但要知道这个函数从哪儿来、谁已经走过了几道门，仍要追两套构造。

<details>
<summary>展开改造前的原码 · GatedTrajectoryFollower 构造与 Plan.nearbyGoal</summary>

```java
public GatedTrajectoryFollower(
    Trajectory<SwerveSample> trajectory, GateConfig config, Tuning tuning) {
  reference =
      time -> {
        var sample = trajectory.sampleAt(time, false).orElseThrow();
        return new Reference(
            sample.getPose(), new ChassisVelocities(sample.vx, sample.vy, sample.omega));
      };
  this.gates = config.buildGates(trajectory);
  this.tuning = tuning;
  totalTime = trajectory.getTotalTime();
  navigation = null;
}
```

```java
  static Plan nearbyGoal(Pose2d start, Pose2d goal, PathConstraints limits) {
    var stopped = new Reference(goal, new ChassisVelocities());
    return new Plan(
        new GatedTrajectoryFollower(0, goal, limits, time -> stopped),
        0,
        new Pose2d[] {start, goal},
        null,
        List.of(),
        false);
  }
```
</details>

**交给命令的只有一段。** `TrajectorySegment` 持有只读的门、预览、本段通过方向、带门任务身份和可选的已定时轨迹。私有构造，列表复制。实际轨迹预检结束后只读。原生轨迹与可选的角运动解放在包内记录 `Timed` 中，仅两种有时长的段会用到。控制侧只调用一次 `sample`。

```java
// TrajectorySegment，位置为米，三个速度分量用场地坐标系
public enum Kind { PASS, PASS_WITH_HEADING, SETTLE }
public record Gate(int number, double timeSeconds, Pose2d pose, Kind kind,
    PathConstraints approach, Optional<Rotation2d> direction) {}
public record Sample(Pose2d pose, double vx, double vy, double omega) {
  public double speed() { return Math.hypot(vx, vy); }
}
record Timed(PathPlannerTrajectory path, Optional<DoubleFunction<State>> spin) {}

static TrajectorySegment nearbyGoal(Pose2d start, Pose2d goal, PathConstraints limits) {
  var stop = new Gate(1, 0, goal, Kind.SETTLE, limits, Optional.empty());
  return new TrajectorySegment(List.of(stop), List.of(start, goal), null, null);
}

static TrajectorySegment liveGoal(Timed timed, Pose2d goal, PathConstraints limits) {
  var stop = new Gate(1, timed.path().getTotalTimeSeconds(), goal, Kind.SETTLE, limits,
      Optional.empty());
  return new TrajectorySegment(List.of(stop), poses(timed), null, timed);
}

static TrajectorySegment segmentGoal(Timed timed, List<Gate> gates,
    RouteGoal route) {
  return new TrajectorySegment(gates, poses(timed), route, timed);
}

public Sample sample(double phase) {
  if (timed == null) return new Sample(gates.getLast().pose(), 0, 0, 0);
  var point = timed.path().sample(phase);
  var speed = point.fieldSpeeds;
  if (timed.spin().isEmpty()) return new Sample(point.pose, speed.vx, speed.vy, speed.omega);
  // 不在稀疏平移节点间线性插角，自转沿用建轨时验证过的解。
  var angle = timed.spin().get().apply(phase);
  var pose = new Pose2d(point.pose.getTranslation(), new Rotation2d(angle.position));
  return new Sample(pose, speed.vx, speed.vy, angle.velocity);
}

public boolean multiTurn() {
  return timed != null && timed.spin().isPresent();
}
```

- 只有通过短线检查的近点才没有时间轨迹。建轨错误不会构造这一段。末门时刻给 `duration`，`firstNumber / stopNumber` 取首末门的全程编号。预览取离散状态。仅短线按距线段的最短距离计算跟偏。`crossingGateForward` 验同一任务实例、编号落在本段、实测速度和切向投影。
- 每门都有 `approach`。Nearby 与 Live 用完整 `navigationLimits`，带门段用相邻要求和底盘的交集，角速度、角加速度来自底盘。弯道点速和单目标参考留量不能填到门上。没有逐门自定义容差，普通门须查朝向时用 `PASS_WITH_HEADING`。
- 去掉固定事件、双构造、固定限值和中间停车分支。`GatedTrajectoryFollower(segment, model, feedback)` 用 `model.gains()` 推进相位，`new TrajectoryVelocity(feedback)` 只保存本次两项反馈增益。[两者为何分开](TunableDouble.md#试值影响哪些计算)。每段只在最后一门停车，持稳一律需要低速小圈和预测。

```java
// TrajectorySegment 内只有这里把全程门号换成本段索引。带门任务保存所有门的方向。
public boolean crossingGateForward(RouteGoal expected, int number, ChassisVelocities field) {
  if (route == null || expected != route) return false;
  int index = number - gates.getFirst().number();
  if (index < 0 || index >= gates.size()) return false;
  if (Math.hypot(field.vx, field.vy) <= SETTLE_SPEED_METERS_PER_SECOND) return false;
  var direction = gates.get(index).direction().orElseThrow();
  return field.vx * direction.getCos() + field.vy * direction.getSin() > .10;
}
```

## 一拍跟随

<details>
<summary>展开改造前的原码 · GatedTrajectoryFollower.step 全方法</summary>

```java
public Result step(double now, Pose2d pose, ChassisVelocities robotRelativeVelocity) {
  if (status != Status.RUNNING) {
    return new Result(
        status,
        new ChassisVelocities(),
        phase,
        gateIndex,
        false,
        reference.apply(phase).pose(),
        0);
  }
  double dt = 0;
  if (lastNowSet) {
    dt = Math.max(0, now - lastNow);
  }
  lastNowSet = true;
  lastNow = now;

  advancePhase(progressStep(dt, pose, robotRelativeVelocity));
  // 通过门时内部进度会前移。对外的时相、目标和速度始终对应本拍实际采样。
  double sampledPhase = phase;
  var sample = reference.apply(sampledPhase);
  boolean clampedNow = isClampedAtGate();
  // 卡在 settle 门时才按剩余距离降速（要停车）；pass 门让前馈带车流过，不降速。
  boolean convergingToStop =
      clampedNow && gateIndex < gates.size() && gates.get(gateIndex).kind() == Kind.SETTLE;

  var raw = fieldVelocity(sample, pose);
  var command = smooth(raw, convergingToStop, sample.pose(), pose, dt);

  updateTimeout(now, clampedNow);
  if (status == Status.RUNNING) {
    validateGate(now, pose, robotRelativeVelocity, command);
  }

  if (gateIndex >= gates.size()) {
    status = Status.SUCCESS;
  }
  // 终点稳定期间仍占有底盘，让轮组先执行零速度。成功后命令才交还底盘。
  boolean brakingAtEnd = settleTiming && gateIndex == gates.size() - 1;
  if (status != Status.RUNNING || brakingAtEnd) {
    command = new ChassisVelocities();
  }

  lastPose = pose;
  lastCommand = command;
  var velocity = sample.fieldSpeeds();
  return new Result(
      status,
      command,
      sampledPhase,
      gateIndex,
      clampedNow,
      sample.pose(),
      Math.hypot(velocity.vx, velocity.vy));
}
```

</details>

[原 step](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java#L209) 用门下标暗示过门。改后 `GatedTrajectoryFollower` 独占上一时刻、相位、门号、前一实测、限速历史、持稳和纠偏计时。`TrajectoryVelocity.calculate` 只计算本次速度，不推进门。返回的 [Step](MotionChecks.md#参考检查实际收到哪些量) 把已算好的目标、跟偏和过门结果一起交给命令。每个消费者读同一个样本。

```java
public Step step(double now, Pose2d pose, ChassisVelocities measured) {
  if (status != Status.RUNNING) return stoppedStep();
  var gate = gates.get(gateIndex);
  double dt = elapsed(now);
  double advance = progressStep(dt, pose, measured, gate.approach());
  phase = Math.min(phase + advance, gate.timeSeconds());

  // 判门可能把内部相位前移，检查和日志始终使用这次采样。
  double sampledPhase = phase;
  var target = segment.sample(sampledPhase);
  boolean clamped = atGate(gate);
  var exit = slowerExit(gate);
  var velocity = velocityControl.calculate(
      target, pose, gate, clamped, exit, lastCommand, dt);
  double error = segment.trackingError(pose.getTranslation(), target.pose().getTranslation());
  if (!TrajectoryVelocity.isFinite(velocity))
    return new Step(status, velocity, sampledPhase, gate.number() - 1, clamped, target, error, false);
  boolean passed = checkGate(now, pose, measured, velocity, gate, clamped, exit);

  if (status != Status.RUNNING || settleTiming) velocity = new ChassisVelocities();
  lastCommand.vx = velocity.vx;
  lastCommand.vy = velocity.vy;
  lastCommand.omega = velocity.omega;
  lastPose = pose;
  int gateNumber = gate.number() - 1;
  if (passed) gateNumber = gate.number();
  return new Step(status, velocity, sampledPhase, gateNumber, clamped, target, error, passed);
}

private boolean checkGate(double now, Pose2d pose, ChassisVelocities measured,
    ChassisVelocities velocity, Gate gate, boolean clamped, OptionalDouble exit) {
  updateTimeout(now, clamped);
  if (status == Status.TIMEOUT) return false;
  if (phase < gate.timeSeconds() - ADVANCE_WINDOW_SECONDS) return false;
  if (gate.kind() == Kind.SETTLE) {
    if (!stableAtStop(now, pose, measured, gate, clamped)) return false;
  } else if (!canPass(pose, velocity, gate, exit)) {
    return false;
  }
  phase = gate.timeSeconds();
  gateIndex++;
  settleTiming = false;
  if (gateIndex == gates.size()) status = Status.SUCCESS;
  return true;
}
```

`lastCommand` 是每个跟随器私有的 final 速度对象。项目的 `ChassisVelocities` 允许直接改字段，`calculate` 返回独立的指令，持稳清零后才把三个数写回历史。外部改写 `Step` 里的指令不能改变下次的斜坡。`elapsed` 首拍及时间倒退取零。`stoppedStep` 重读终态只返回末次相位、位姿与门号，按末次位姿构造零前馈样本，指令和跟偏清零，两个标志为假。慢出口上限 `exit` 只算一次，制动和放行都用这一值。`gateIndex` 只在内部索引本段。向外的 `gateNumber` 代表截至当前已过的全程门号，继续写原 `Auto/GateIndex`。`checkGate` 直接返回事件，无需在第二个对象上比较前后门号。

| 步骤 | 输入、计算和写入顺序 | 为什么不能合在一起 |
| --- | --- | --- |
| 推相位 | 在 dt 为正且未卡门时，先采旧相位取切向。参考速率不足 `1e-6` 用 dt。否则把实测速率和位置超前量投影到切向，增量为 `dt × clamp((沿轨速度 + 区间加速度 × dt + kpXy × 超前量) / 参考速率, 0, 1)` | 车轮未对准时需等车。再采新相位生成控制目标。两次采样用途不同 |
| 算速度 | 场地前馈加 XY 误差及最短角差反馈 → [非有限时直接返回](TunableDouble.md#试值影响哪些计算) → 取本门区间上限 → 慢出口按剩余距离提前制动，卡 SETTLE 才按距目标距离限速 → 按合向量缩速、按与上次输出的向量差限加速 → 限角加速度，再限角速度 | 保留 [smooth](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java#L324) 的计算次序。PASS 卡门时仍保留前馈。慢出口查平滑后的命令，方向另查实测速度 |
| 判门 | 先查卡门连续超出 2 s，再查 0.30 s 提前窗。PASS 查指定朝向、出口速度和位置或相邻实测连线扫过。跳变超过 0.5 m 不扫。通过才把内部相位对齐门时刻 | 同时刻的两道门也要分两拍，不能用 while 批量放行。日志要留判门前的相位和判门后的门号 |
| 持稳 | SETTLE 的位置、角度、平移和角速度都达标才计时。必须卡门并进入 `限速 × 稳定时长` 的小圈。用实测车体系速度按 `Twist2d` 推演一个稳定窗，位姿仍合格才持稳 | 末门持稳期间仍为 RUNNING，输出零，漂出重计稳定时间，纠偏时限继续。下一拍斜坡从刚输出的零起算 |

**可算出答案的反例。** [原来的提前窗用例](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/pathplanning/GatedTrajectoryFollowerTest.java#L181)靠固定时钟推进。改用一个带门的测试段，0–2 s 取 `x=0.25t²、vx=0.5t`，2 s 通过 x=1 的门，后面仍有一门。无更低出口限速。实测同向 1 m/s。依次在 t=0、1.60、1.80 传入 x=0、0.64、1，沿轨条件允许正常推进。第三次返回 `phase=1.80, gateNumber=1, gatePassed=true`，参考 x=0.81、vx=0.90，内部对齐到 2.00。下一拍能跟上时才采 2.01，落后时增量会变小。本拍 `errorMeters` 为 0.19。验障若重取 2.00 的样本，误差会变成零，检查的线段也错了。

## 只读制动上限

[原 smooth](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java#L324) 先取调参、再查动态配置、再通过门下标找下一段。现在 `slowerExit` 只在下一段确实更慢时给出上限，`calculate` 里直接使用这一个值。下面是该方法计算平移上限的部分。`limit` 来自本门 `approach`，包含底盘与区间两端的交集。制动与 `canPass` 读取相同的 `exit`，后者核对平滑后命令，允许原 1e-9 数值误差。

```java
// TrajectoryVelocity.calculate 内部。慢出口给过门速度，停车给零速，两者不能串用。
var limit = gate.approach();
double speedLimit = limit.maxVelocityMPS();
double acceleration = limit.maxAccelerationMPSSq();
if (exit.isPresent()) {
  double distance = pose.getTranslation().getDistance(gate.pose().getTranslation());
  double remaining = Math.max(0, distance - PASS_TOLERANCE_METERS);
  double speed = exit.getAsDouble();
  speedLimit = Math.min(speedLimit, Math.sqrt(speed * speed + 2 * acceleration * remaining));
}
if (clamped && gate.kind() == Kind.SETTLE) {
  double remaining = pose.getTranslation().getDistance(target.pose().getTranslation());
  speedLimit = Math.min(speedLimit, Math.sqrt(2 * acceleration * remaining));
}
```

[第 7 门降速](TrajectoryGenerator.md#场边想让第-7-门慢一点)会让第 6 门出现更慢的出口。计算反馈时仍先取本拍场地前馈和误差，再对合向量限速、限加速度。车辆接近门、命令来不及降到出口上限时，宁可不放行，不能截断速度。
