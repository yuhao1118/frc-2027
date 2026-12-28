// 一条到下个停车点的不可变参考。按全程门号报告方向和进度。
// 单点和门序都从时间轨迹采样。多圈自转单独算连续角度和角速度。
package frc.robot.pathplanning.planner;

import static frc.robot.pathplanning.input.TrajectoryConfig.*;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import frc.robot.pathplanning.input.NavigationGrid;
import java.util.List;
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile.State;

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

    public boolean canPass(
        double phase,
        Pose2d current,
        Translation2d lastPosition,
        ChassisVelocities velocity,
        double exitSpeed) {
      // 路线可能多次经过同一位置，只在本门的时间窗口内放行。
      if (kind == Kind.SETTLE || phase < timeSeconds - ADVANCE_WINDOW_SECONDS) {
        return false;
      }
      if (Math.hypot(velocity.vx, velocity.vy) > exitSpeed + 1e-9) {
        return false;
      }
      if (kind == Kind.PASS_WITH_HEADING) {
        double error = current.getRotation().minus(pose.getRotation()).getRadians();

        if (Math.abs(error) > SETTLE_ANGLE_RADIANS) {
          return false;
        }
      }

      var target = pose.getTranslation();
      var position = current.getTranslation();
      boolean inside = position.getDistance(target) <= PASS_TOLERANCE_METERS;

      if (inside) {
        return true;
      }

      // 短步可在两次采样之间穿门，定位跳变不能补算通过。
      boolean shortStep =
          lastPosition != null && lastPosition.getDistance(position) <= SWEEP_MAX_STEP_METERS;
      return shortStep
          && NavigationGrid.distanceToSegment(target, lastPosition, position)
              <= PASS_TOLERANCE_METERS;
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
  private final DoubleFunction<State> spin;

  TrajectorySegment(List<Gate> gates, PathPlannerTrajectory path, DoubleFunction<State> spin) {
    this.gates = List.copyOf(gates);
    this.path = path;
    this.spin = spin;
  }

  static TrajectorySegment liveGoal(
      PathPlannerTrajectory path, Pose2d goal, PathConstraints limits) {
    var stop = new Gate(1, path.getTotalTimeSeconds(), goal, Kind.SETTLE, limits, null);
    return new TrajectorySegment(List.of(stop), path, null);
  }

  public PathPlannerTrajectoryState sample(double phase) {
    var sample = path.sample(phase);

    if (spin == null) {
      return sample;
    }

    // 库可能直接返回原节点。沿用其平移，在副本上精确求多圈角度，避免改写原轨迹。
    var angle = spin.apply(phase);
    var target = sample.copyWithTime(phase);
    target.pose = new Pose2d(sample.pose.getTranslation(), new Rotation2d(angle.position));
    target.fieldSpeeds =
        new ChassisVelocities(sample.fieldSpeeds.vx, sample.fieldSpeeds.vy, angle.velocity);
    return target;
  }

  public boolean multiTurn() {
    return spin != null;
  }

  public List<Gate> gates() {
    return gates;
  }

  public int stopNumber() {
    return gates.getLast().number();
  }

  public double duration() {
    return gates.getLast().timeSeconds();
  }

  public Pose2d[] poses() {
    return path.getStates().stream().map(state -> state.pose).toArray(Pose2d[]::new);
  }
}
