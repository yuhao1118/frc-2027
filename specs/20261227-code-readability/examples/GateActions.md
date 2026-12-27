# 过门触发一次，放行每拍重查

[回到主线](../spec.md#先读唯一的速度出口) · [检查与记录](MotionChecks.md) · [三门完整交接](PathfindToPose.md#把一趟车走完) · r10 已批准

想在第一门停下等电梯，入口在选择目标的任务。`onGate` 只提交一次请求，`releaseWhen` 回答车现在能否走，`monitor` 描述整趟怎样发现失败和撤回。具体的电梯、目标高度、门号不进库。原三桩菜单保持无机构动作。

[两项训练和 Back 怎样调度同一命令](PathfindingOpModes.md#菜单和-back-分别怎么接入) · [三桩的实际数据与净距](../plan.md#从真实输入到两种目标)

## 在启动前把动作绑到审过的门序

保留 [PathfindToPoseTest 的三门意图](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java#L124)。三桩和单点生产菜单目前都没有注册门动作。保留这项能力的依据是当前需求和命令测试。门序一旦换过，旧的动作绑定必须被拒绝。

**换一个来源，命令构造能否原样保留？** 下面用现有三门用例代替文件输入。`Point` 仍指明位姿、是否查车头、是否停车和速度、加速度上限。目标不含起点，起点在第一次调度读取。操作员选择的三桩入口无需这些测试动作。

```java
// PathfindToPoseTest.exerciseStop。仅复现用例的目标，测试设备与计时器沿用原夹具。
var first = new Point(new Pose2d(15.1, 2.5, Rotation2d.ZERO), true, true, 2, 2);
var pass = new Point(new Pose2d(15.1, 3.2, Rotation2d.ZERO), false, false, 2, 2);
var last = new Point(GOAL, true, true, 2, 2);
var goal = RouteGoal.through("wait", FieldAssembly.PRACTICE, List.of(first, pass, last));
var pathfinding = new PathfindingAssembly(drive, state, () -> Optional.of(side), () -> now, rig.planner);
command = new PathfindToPose(pathfinding, goal);
```

这里从 (15.1, 1.5) 起步，`GOAL` 为 (15.2, 4)。若改选地图终点，只替换 `goal` 为 `RouteGoal.toPose("test-goal", grid.goal())`（`grid` 是注入夹具的原图）并去掉门动作。没有新命令。两种来源共用同一组调用，由规划器判断怎样生成参考。

```java
command.actions()
    .onGate(goal, 1, actions::incrementAndGet)
    .releaseWhen(goal, 1, () -> {
      assertTrue(io.stopped);
      assertEquals(1, actions.get());
      return polls.incrementAndGet() >= 25 && release;
    })
    .onGate(goal, 2, actions::incrementAndGet)
    .onGate(goal, 3, actions::incrementAndGet)
    .monitor(() -> false, withdrawn::incrementAndGet);
```

## 交付、放行与替换

[原固定测试](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java#L172)在 `first.onGate` 里向根图请求，在 `abortWhen` 里看失败，再结束第一条命令、换等待命令、第二条命令。这里迁移“只请求一次、被替换则停止”的意图，**没有把固定路线或它的等待时限移植过来**。用上面的三门目标重演，替换计数器绑定。下文是假设另一项任务直接继承 `RobotOpMode` 的方法草稿。它在自己的 `start` 清句柄，没有继承或覆盖两项训练的 `final start`。本次不新增电梯菜单。

```java
private Action lift;

private void bindLift(RouteGoal reviewed) {
  var root = container.superstructure();
  command.actions()
      .onGate(reviewed, 1, () -> lift = root.request(Goal.UPPER))
      .releaseWhen(reviewed, 1, () -> lift != null && lift.ready())
      .monitor(() -> lift != null && lift.isFinished() && !lift.ready(), this::withdrawLift);
}

private void withdrawLift() {
  if (lift != null && !lift.isFinished()) lift.withdraw();
}

@Override
public void start() {
  super.start();
  lift = null;
  Scheduler.getDefault().schedule(command);
}
```

在构造器里 `command = new PathfindToPose(container.pathfinding(), goal)` 后调用一次 `bindLift(reviewed)`。`reviewed` 来自已核对的完整点序与约束。单独核对同名、门数，或把任何新读取的目标自动当作已核准，都不能防止动作错位。示例的 `Action`、`Goal.UPPER` 来自 [Superstructure](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/superstructure/Superstructure.java#L65)，和规划里的 `RouteGoal` 分别表示机构请求和路线要求。

| 从命令向下读 | 此时能做什么 | 哪个分支拦住发速 |
| --- | --- | --- |
| `run → followSegment → step` | 段内首次满足过门判据，给出全程门号 | 非有限、穿障、偏离、门超时均先退出 |
| `deliverGate(1) → actionAt → recordGate → action.run` | 记录 Passed 和 ActionGate 后，根图收到一次 UPPER 请求。普通通过门会先核方向 | 同拍 `hasFailed` 先于检查 SUCCESS 和速度出口，末门也执行 |
| `holdAtStop(1) → stop → canRelease` | 到达拍已停稳，停车后读取当前 `ready`。跨拍等待才用 `atStop` 复核位置、角度、线速和角速 | 未就绪便让出，整趟 14 s 继续计时。许可回调不能推进机构、重复入队或重计持稳 |
| `awaitNextCycle` | 复查当拍输入、总预算、实测线、动作失败 | 等路、等动作、跟随都查。被替换即 `ACTION_FAILED`。尚未完成且未失败则继续等 |
| 放行或撤回 | 放行当拍仍停，提交余段。抢占或失败走 `onExit → stop → planner.cancel → withdraw` | 只撤回这一趟仍未完成的请求。成功 0 次撤回，取消后由 `onCancel` 写原因 |

[替换反例](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java#L354)中旧请求变成 SUPERSEDED，新的 LOWER 仍在执行。`succeeded()` 只表示过去完成。即使曾经成功，离位或被取代也会让 `ready()` 变假。[withdraw](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/superstructure/ElevatorContext.java#L59) 只能作用于自己的句柄。任务下次启动先清旧句柄，不能把上一轮结果带到等路阶段。

## 绑定前后

<details>
<summary>展开改造前的原码 · PathfindToPose 保存了两张表和两个回调</summary>

```java
  public PathfindToPose onGate(Request reviewed, int gate, Runnable action) {
    // 绑定必须对应已审阅的完整点序和约束，不能只看同名文件或点数。
    if (!Objects.equals(task, reviewed)) throw new IllegalArgumentException("changed route");
    if (task == null
        || gate < 1
        || gate > task.points().size()
        || actions.putIfAbsent(gate, Objects.requireNonNull(action)) != null)
      throw new IllegalArgumentException("gate " + gate);
    return this;
  }

  public PathfindToPose waitAt(Request reviewed, int gate, BooleanSupplier qualified) {
    if (!Objects.equals(task, reviewed)) throw new IllegalArgumentException("changed route");
    if (task == null
        || gate < 1
        || gate > task.points().size()
        || !task.points().get(gate - 1).stop()) throw new IllegalArgumentException("stop " + gate);
    if (ready.putIfAbsent(gate, Objects.requireNonNull(qualified)) != null)
      throw new IllegalArgumentException("duplicate wait " + gate);
    return this;
  }

  public PathfindToPose monitor(BooleanSupplier failed, Runnable withdrawPending) {
    actionFailed = Objects.requireNonNull(failed);
    withdraw = Objects.requireNonNull(withdrawPending);
    return this;
  }
```

</details>

**改后整个 `pathplanning/execution/GateActions` 如下。** 方法名区分注册和运行时查询。`releaseWhen` 注册一个条件，等待和停车留在 `holdAtStop`。回调是 Java 函数，库只保存和查询绑定。哪个时刻交付由命令决定。没有第二个事件调度器。

```java
// 把一次动作和每拍查询的停车许可绑定到已核对的门序。
// 不驱动机器人，不维护过门进度。撤回与故障判断由任务提供。
package frc.robot.pathplanning.execution;

import frc.robot.pathplanning.input.RouteGoal;
import java.util.HashMap;
import java.util.Map;
import java.util.Objects;
import java.util.function.BooleanSupplier;

public final class GateActions {
  private final RouteGoal goal;
  private final Map<Integer, Runnable> actions = new HashMap<>();
  private final Map<Integer, BooleanSupplier> permissions = new HashMap<>();
  private BooleanSupplier failed = () -> false;
  private Runnable withdraw = () -> {};

  public GateActions(RouteGoal goal) {
    this.goal = goal;
  }

  public GateActions onGate(RouteGoal reviewed, int number, Runnable action) {
    checkGate(reviewed, number);
    if (actions.putIfAbsent(number, Objects.requireNonNull(action)) != null)
      throw new IllegalArgumentException("duplicate gate " + number);
    return this;
  }

  public GateActions releaseWhen(RouteGoal reviewed, int number, BooleanSupplier ready) {
    checkGate(reviewed, number);
    if (!goal.points().get(number - 1).stop()) throw new IllegalArgumentException("stop " + number);
    if (permissions.putIfAbsent(number, Objects.requireNonNull(ready)) != null)
      throw new IllegalArgumentException("duplicate wait " + number);
    return this;
  }

  private void checkGate(RouteGoal reviewed, int number) {
    if (!goal.equals(reviewed)) throw new IllegalArgumentException("changed route");
    if (!goal.requiresWaypoints() || number < 1 || number > goal.lastGateNumber())
      throw new IllegalArgumentException("gate " + number);
  }

  public GateActions monitor(BooleanSupplier failed, Runnable withdrawPending) {
    this.failed = Objects.requireNonNull(failed);
    withdraw = Objects.requireNonNull(withdrawPending);
    return this;
  }

  public Runnable actionAt(int number) {
    return actions.get(number);
  }

  public boolean canRelease(int number) {
    var ready = permissions.get(number);
    return ready == null || ready.getAsBoolean();
  }

  public boolean hasFailed() {
    return failed.getAsBoolean();
  }

  public void withdraw() {
    withdraw.run();
  }
}
```

`RouteGoal` 为不可变值，比较保留原任务的完整字段，包括点序、约束、切向、排除格和附加规则。行为函数不能按文本比较，带专属函数的任务沿用同一核准对象。门号从 1 起。拒绝单点、越界、同一门重复动作或许可、通过门等待。一次监控覆盖整趟，多个机构需要组合时由任务给一个失败条件和一次撤回。

**为什么只交付一次。** `step.gatePassed()` 是本拍刚越过门的事实。跟随器独占门下标，命令在过门事件上交付。停等循环不再调用 `step`，也不回调 `actionAt`。许可可以连续查 25 次，命令仍只有一次动作。换段沿用全程门号，重跑时重建跟随器并清本轮的请求。`GateActions` 无需复制一个 `passed` 或消耗绑定。

**新增动作的改动量。** 同一门上追加操作，改任务的回调。另一个停车门要等条件，加一次 `releaseWhen`。要让普通门停车，必须先改任务的停车标记、复核约束再绑定，不能私自阻塞通过门。新任务若要求带速接续改变整套交付语义，先重审建段和停止承诺，不向回调传 Drive。
