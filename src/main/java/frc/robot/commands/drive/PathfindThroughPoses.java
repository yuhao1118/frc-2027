// 从实测位置依次过门。每段只建到下一个停车门，停稳后按新的实测位置续段。
// 只有实际通过且方向、通行检查都合格时，才向 OpMode 交付一次全程门号。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_STABLE_SECONDS;

import frc.robot.PathfindingAssembly;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import java.util.List;
import java.util.function.BiPredicate;
import java.util.function.IntConsumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Coroutine;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public final class PathfindThroughPoses extends PathfindCommand {
  private final List<Point> waypoints;
  private IntConsumer gateListener = number -> {};

  public PathfindThroughPoses(
      PathfindingAssembly robot,
      String name,
      List<Point> waypoints,
      BiPredicate<Translation2d, Translation2d> extraClearance) {
    var map = robot.planner().map();
    var checks = new MotionChecks(map, extraClearance);
    var target = waypoints.isEmpty() ? Pose2d.ZERO : waypoints.getLast().pose();

    var log = new ExecutionLog(name, target, waypoints, false);
    super(robot, checks, log, map.ready() && checks.validWaypoints(waypoints), null);
    this.waypoints = waypoints;
  }

  @Override
  boolean navigate(Coroutine cycle) {
    int stoppedAt = 0;

    while (stoppedAt < waypoints.size()) {
      planner.start(pose, waypoints, stoppedAt, checks::canTraverse);
      var route = awaitRoute(cycle);

      if (route == null) {
        return false;
      }
      if (now + route.duration() + SETTLE_STABLE_SECONDS > deadline) {
        log.recordExit("TIMEOUT");
        return false;
      }

      Logger.recordOutput("Pathfinding/Trajectory", route.poses());

      // 多圈段已经在本拍做过组合轮速预检，下一拍再开始跟随。
      if (route.multiTurn()) {
        cycle.yield();

        if (!readAndCheckMotion()) {
          return false;
        }
      }

      if (!follow(cycle, route, this::passedGate)) {
        return false;
      }

      stoppedAt = route.stopNumber();
    }

    return true;
  }

  private void passedGate(int number) {
    Logger.recordOutput("Pathfinding/Passed", number);
    gateListener.accept(number);
  }

  /** 启动前选取本趟反馈，途中停车重建轨迹仍用同一对值。 */
  public void setFeedback(double kpXy, double kpHeading) {
    this.kpXy = kpXy;
    this.kpHeading = kpHeading;
  }

  /** 由 OpMode 在调度前设置。过门当拍只提交请求，不能阻塞跟随。 */
  public void onGatePassed(IntConsumer listener) {
    gateListener = listener;
  }
}
