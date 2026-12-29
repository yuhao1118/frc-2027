// 一趟行驶的不可变参考。按门号报告方向和进度。
// 单点和门序都从同一条时间轨迹采样，按实测位姿判断是否到达。
package frc.robot.pathplanning.planner;

import static frc.robot.pathplanning.input.TrajectoryConfig.*;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import frc.robot.pathplanning.input.NavigationGrid;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class TrajectorySegment implements RoutePlanner.PlanningResult {
  public enum Kind {
    PASS,
    PASS_WITH_HEADING,
    SETTLE
  }

  public record Gate(
      int number,
      double timeSeconds,
      Pose2d pose,
      Kind kind,
      PathConstraints approach,
      Rotation2d direction) {
    public boolean reached(double phase) {
      return phase >= timeSeconds - 1e-6;
    }

    public double brakingLimit(Pose2d current, double error, double exitSpeed, boolean clamped) {
      double acceleration = approach.maxAccelerationMPSSq();
      double maxSpeed = approach.maxVelocityMPS();

      if (kind == Kind.SETTLE && clamped) {
        return Math.min(maxSpeed, Math.sqrt(2 * acceleration * error));
      }
      if (exitSpeed >= maxSpeed) {
        return maxSpeed;
      }

      // 进入普通门的容差区前就要满足下一区间的限速。
      double distance = current.getTranslation().getDistance(pose.getTranslation());
      double remaining = Math.max(0, distance - PASS_TOLERANCE_METERS);
      return Math.min(maxSpeed, Math.sqrt(exitSpeed * exitSpeed + 2 * acceleration * remaining));
    }

    public boolean atPass(double phase, Pose2d current, Translation2d lastPosition) {
      // 路线可能多次经过同一位置，只在本门的时间窗口内放行。
      if (kind == Kind.SETTLE || phase < timeSeconds - ADVANCE_WINDOW_SECONDS) {
        return false;
      }

      var target = pose.getTranslation();
      var position = current.getTranslation();

      // 参考还没走到时，车要沿行进方向越过目标中心线，刚进入容差区不算提前到达。
      if (!reached(phase)) {
        var offset = position.minus(target);
        var forward = new Translation2d(1, direction);
        if (offset.dot(forward) < 0) {
          return false;
        }
      }

      boolean inside = position.getDistance(target) <= PASS_TOLERANCE_METERS;

      if (kind == Kind.PASS_WITH_HEADING) {
        // 带朝向的点必须在同一次实测中同时满足位置和车头角度。
        double error = current.getRotation().minus(pose.getRotation()).getRadians();
        return inside && Math.abs(error) <= SETTLE_ANGLE_RADIANS;
      }
      if (inside) {
        return true;
      }

      // 仅限位置的门允许在两个相邻样本之间穿过，定位跳变不算通过。
      boolean shortStep =
          lastPosition != null && lastPosition.getDistance(position) <= SWEEP_MAX_STEP_METERS;
      if (!shortStep) {
        return false;
      }

      double closest = NavigationGrid.distanceToSegment(target, lastPosition, position);
      return closest <= PASS_TOLERANCE_METERS;
    }

    public boolean readyToSettle(Pose2d current, ChassisVelocities speed) {
      if (kind != Kind.SETTLE) {
        return false;
      }

      double distance = current.getTranslation().getDistance(pose.getTranslation());
      double angle = pose.getRotation().minus(current.getRotation()).getRadians();
      double drift = speed.omega * SETTLE_STABLE_SECONDS;
      boolean stopped =
          Math.hypot(speed.vx, speed.vy) <= SETTLE_SPEED_METERS_PER_SECOND
              && Math.abs(speed.omega) <= SETTLE_OMEGA_RADIANS_PER_SECOND;
      boolean aligned =
          Math.abs(angle) <= SETTLE_ANGLE_RADIANS
              && Math.abs(angle - drift) <= SETTLE_ANGLE_RADIANS;

      return stopped
          && aligned
          && distance <= SETTLE_SPEED_METERS_PER_SECOND * SETTLE_STABLE_SECONDS;
    }

    // 只取沿门切向的实测分量，横移或倒车不能算正向通过。
    public boolean crossingForward(ChassisVelocities field) {
      double forward = field.vx * direction.getCos() + field.vy * direction.getSin();
      return forward > SETTLE_SPEED_METERS_PER_SECOND;
    }
  }

  private final List<Gate> gates;
  private final PathPlannerTrajectory path;

  TrajectorySegment(List<Gate> gates, PathPlannerTrajectory path) {
    this.gates = List.copyOf(gates);
    this.path = path;
  }

  static TrajectorySegment liveGoal(
      PathPlannerTrajectory path, Pose2d goal, PathConstraints limits) {
    var stop = new Gate(1, path.getTotalTimeSeconds(), goal, Kind.SETTLE, limits, null);
    return new TrajectorySegment(List.of(stop), path);
  }

  public PathPlannerTrajectoryState sample(double phase) {
    return path.sample(phase);
  }

  public List<Gate> gates() {
    return gates;
  }

  public double duration() {
    return gates.getLast().timeSeconds();
  }

  public Pose2d[] poses() {
    return path.getStates().stream().map(state -> state.pose).toArray(Pose2d[]::new);
  }
}
