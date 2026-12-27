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

    if (actions.putIfAbsent(number, Objects.requireNonNull(action)) != null) {
      throw new IllegalArgumentException("duplicate gate " + number);
    }

    return this;
  }

  public GateActions releaseWhen(RouteGoal reviewed, int number, BooleanSupplier ready) {
    checkGate(reviewed, number);

    if (!goal.points().get(number - 1).stop()) {
      throw new IllegalArgumentException("stop " + number);
    }
    if (permissions.putIfAbsent(number, Objects.requireNonNull(ready)) != null) {
      throw new IllegalArgumentException("duplicate wait " + number);
    }

    return this;
  }

  private void checkGate(RouteGoal reviewed, int number) {
    // 同一门号在新路线里可能已经换了位置。动作只能绑定到编排时核对过的那条路线。
    if (!goal.equals(reviewed)) {
      throw new IllegalArgumentException("changed route");
    }
    if (!goal.requiresWaypoints() || number < 1 || number > goal.lastGateNumber()) {
      throw new IllegalArgumentException("gate " + number);
    }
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
