// 一条到下个停车点的不可变参考。按全程门号报告方向和进度。
// 单点和门序都从时间轨迹采样。多圈自转单独算连续角度和角速度。
package frc.robot.pathplanning.planner;

import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_SPEED_METERS_PER_SECOND;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import java.util.List;
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile.State;

public final class TrajectorySegment {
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
