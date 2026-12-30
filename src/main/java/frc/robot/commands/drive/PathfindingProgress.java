// 两条寻路命令都按实测进展判断超时，按真实车速和位姿确认停稳。
// 换路保留本趟期限，落点改变或停车后漂离必须重新计时。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.PathPlannerBridge.FOLLOWER_TOLERANCE;

import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

final class PathfindingProgress {
  private final PoseState state;
  private double lastAdvance;
  private double closest = Double.POSITIVE_INFINITY;
  private double bestAngle = Double.POSITIVE_INFINITY;
  private double parkingDeadline = Double.POSITIVE_INFINITY;
  private double stableSince;
  private Pose2d parkedAt;

  PathfindingProgress(PoseState state, double now) {
    this.state = state;
    lastAdvance = now;
  }

  // 驾驶站切换目标时，同一块看板不能留着上一趟的路线或交接结果。
  static void recordGoals(String task, List<Pose2d> goals, String result) {
    Logger.recordOutput("Pathfinding/Name", task);
    Logger.recordOutput("Pathfinding/GoalPose", goals.getLast());
    Logger.recordOutput("Pathfinding/TargetPose", goals.getFirst());
    Logger.recordOutput("Pathfinding/Waypoints", goals.toArray(Pose2d[]::new));
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Route", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Passed", 0);
    Logger.recordOutput("Pathfinding/Node", "");
    Logger.recordOutput("Pathfinding/Reason", "");
    Logger.recordOutput("Pathfinding/Result", result);
  }

  static void clearPreview() {
    Logger.recordOutput("Pathfinding/Stage", "INACTIVE");
    Logger.recordOutput("Pathfinding/Name", "");
    Logger.recordOutput("Pathfinding/GoalPose", Pose2d.ZERO);
    Logger.recordOutput("Pathfinding/TargetPose", Pose2d.ZERO);
    Logger.recordOutput("Pathfinding/Waypoints", new Pose2d[0]);
  }

  static void exit(String result, String reason) {
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    Logger.recordOutput("Pathfinding/Reason", reason);
    Logger.recordOutput("Pathfinding/Result", result);
  }

  static Pose2d[] routePoses(PathPlannerPath path) {
    return path.nodes().stream().map(PathfindingProgress::poseOf).toArray(Pose2d[]::new);
  }

  static Pose2d poseOf(PathNode node) {
    var point = node.waypoint();
    return new Pose2d(point.position(), point.rotation());
  }

  static boolean stationary(ChassisVelocities speed) {
    return Math.hypot(speed.vx, speed.vy) <= .10 && Math.abs(speed.omega) <= .12;
  }

  boolean canDrive(FieldNavigationGrid grid) {
    if (RobotState.isEStopped() || !state.precise() || !Drive.finite(state.getVelocity())) {
      return false;
    }
    var pose = state.getPose();
    return grid.contains(pose.getTranslation()) && Double.isFinite(pose.getRotation().getRadians());
  }

  void update(PathFollower follower, double now) {
    var target = follower.targetPose();
    var error = target.relativeTo(state.getPose());
    var path = follower.path();
    var id = follower.targetNode().id();
    double distance = error.getTranslation().getNorm();
    double remaining = distance + path.distanceToEnd(id);
    if (remaining < closest - .01) {
      closest = remaining;
      lastAdvance = now;
    }

    // 靠近末点时原地转向也算进展，但不能延长停车期限。
    double angle = error.getRotation().getRadians();
    if (remaining <= .10 && path.outgoing(id).isEmpty()) {
      parkingDeadline = Math.min(parkingDeadline, now + 2);
      if (Math.abs(angle) < bestAngle - Math.toRadians(1)) {
        bestAngle = Math.abs(angle);
        lastAdvance = now;
      }
    }

    var speed = state.getVelocity();
    boolean aligned = Math.abs(angle) <= FOLLOWER_TOLERANCE.angleRadians();
    boolean willHold = Math.abs(angle - .10 * speed.omega) <= FOLLOWER_TOLERANCE.angleRadians();
    boolean stopped = stationary(speed) && distance <= .01 && aligned && willHold;
    if (!follower.isFinished() || !stopped) {
      parkedAt = null;
    } else if (!target.equals(parkedAt)) {
      parkedAt = target;
      stableSince = now;
    }

    String stage = follower.isFinished() ? "SETTLING" : "FOLLOWING";
    Logger.recordOutput("Pathfinding/Stage", stage);
    Logger.recordOutput("Pathfinding/TargetPose", target);
  }

  boolean timedOut(double now) {
    return now - lastAdvance >= 2 || now >= parkingDeadline;
  }

  boolean settled(double now) {
    return parkedAt != null && now - stableSince >= .10;
  }
}
