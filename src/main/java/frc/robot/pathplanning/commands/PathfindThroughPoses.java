// 固定一趟的门序、净空和通知。只有实测通过且检查合格后才通知。
// 配置属于这一条命令。重复调度沿用配置，每次从实测位置重新出发。
package frc.robot.pathplanning.commands;

import frc.robot.pathplanning.Navigator;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.ExecutionLog.Source;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.BiPredicate;
import java.util.function.BooleanSupplier;
import java.util.function.IntConsumer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public final class PathfindThroughPoses implements Command {
  private final Navigator navigator;
  private final List<Point> points;
  public final ExecutionLog log;

  private BooleanSupplier permitted = () -> true;
  private BiPredicate<Translation2d, Translation2d> extraClearance;
  private IntConsumer gateListener = number -> {};
  private boolean started;
  private boolean succeeded;

  public PathfindThroughPoses(Navigator navigator, List<Point> points) {
    this.navigator = navigator;
    this.points = List.copyOf(points);
    var goal = this.points.isEmpty() ? Pose2d.ZERO : this.points.getLast().pose();
    log = new ExecutionLog(name(), goal, this.points);
  }

  public PathfindThroughPoses logAs(String taskName, Source source) {
    log.setTask(taskName, source);
    return this;
  }

  public PathfindThroughPoses onlyWhile(BooleanSupplier condition) {
    checkConfigurable();
    permitted = Objects.requireNonNull(condition);
    return this;
  }

  public PathfindThroughPoses requireClearance(
      BiPredicate<Translation2d, Translation2d> clearance) {
    checkConfigurable();
    extraClearance = Objects.requireNonNull(clearance);
    return this;
  }

  /** 门号从 1 开始。回调在过门当拍执行，只提交请求，不阻塞底盘。 */
  public PathfindThroughPoses onGatePassed(IntConsumer listener) {
    checkConfigurable();
    gateListener = Objects.requireNonNull(listener);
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
    succeeded = navigator.runThrough(cycle, points, permitted, extraClearance, gateListener);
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
    return "PathfindThroughPoses";
  }
}
