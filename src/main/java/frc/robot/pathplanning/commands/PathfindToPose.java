// 单目标寻路，调用方可指定每拍许可和驾驶员接管条件。
// 配置属于这一条命令。重复调度沿用配置，每次从实测位置重新出发。
package frc.robot.pathplanning.commands;

import frc.robot.pathplanning.Navigator;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.ExecutionLog.Source;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;

public final class PathfindToPose implements Command {
  private final Navigator navigator;
  private final Pose2d goal;
  public final ExecutionLog log;

  private BooleanSupplier permitted = () -> true;
  private BooleanSupplier manualOverride = () -> false;
  private boolean started;
  private boolean succeeded;

  public PathfindToPose(Navigator navigator, Pose2d goal) {
    this.navigator = navigator;
    this.goal = goal;
    log = new ExecutionLog(name(), goal, List.of());
  }

  public PathfindToPose logAs(String taskName, Source source) {
    log.setTask(taskName, source);
    return this;
  }

  public PathfindToPose onlyWhile(BooleanSupplier condition) {
    checkConfigurable();
    permitted = Objects.requireNonNull(condition);
    return this;
  }

  public PathfindToPose withManualOverride(BooleanSupplier override) {
    checkConfigurable();
    manualOverride = Objects.requireNonNull(override);
    return this;
  }

  private void checkConfigurable() {
    if (started) {
      throw new IllegalStateException("Navigation already started");
    }
  }

  @Override
  public void run(Coroutine cycle) {
    started = true;
    succeeded = false;
    log.recordRequest();
    succeeded = navigator.runTo(cycle, goal, permitted, manualOverride);
  }

  /** 最近一次实际运行是否已在终点停稳。 */
  public boolean succeeded() {
    return succeeded;
  }

  @Override
  public void onExit() {
    navigator.stop();
  }

  @Override
  public void onCancel() {
    succeeded = false;
    ExecutionLog.recordExit("CANCELLED");
  }

  @Override
  public Set<Mechanism> requirements() {
    return navigator.requirements;
  }

  @Override
  public String name() {
    return "PathfindToPose";
  }
}
