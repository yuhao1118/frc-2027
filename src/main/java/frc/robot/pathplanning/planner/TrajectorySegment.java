// 一条到下个停车点的不可变参考。按全程门号报告方向和进度。
// 单点、普通时间轨迹和整圈自转都只通过 sample 交付位置和场地速度。
package frc.robot.pathplanning.planner;

import static frc.robot.pathplanning.input.TrajectoryConfig.SETTLE_SPEED_METERS_PER_SECOND;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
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
      Optional<Rotation2d> direction) {}

  public record Sample(Pose2d pose, double vx, double vy, double omega) {
    public double speed() {
      return Math.hypot(vx, vy);
    }
  }

  record Timed(PathPlannerTrajectory path, Optional<DoubleFunction<State>> spin) {}

  private final List<Gate> gates;
  private final List<Pose2d> preview;
  private final RouteGoal route;
  private final Timed timed;

  private TrajectorySegment(List<Gate> gates, List<Pose2d> preview, RouteGoal route, Timed timed) {
    this.gates = List.copyOf(gates);
    this.preview = List.copyOf(preview);
    this.route = route;
    this.timed = timed;
  }

  static TrajectorySegment nearbyGoal(Pose2d start, Pose2d goal, PathConstraints limits) {
    var stop = new Gate(1, 0, goal, Kind.SETTLE, limits, Optional.empty());
    return new TrajectorySegment(List.of(stop), List.of(start, goal), null, null);
  }

  static TrajectorySegment liveGoal(Timed timed, Pose2d goal, PathConstraints limits) {
    var stop =
        new Gate(
            1, timed.path().getTotalTimeSeconds(), goal, Kind.SETTLE, limits, Optional.empty());
    return new TrajectorySegment(List.of(stop), poses(timed), null, timed);
  }

  static TrajectorySegment segmentGoal(Timed timed, List<Gate> gates, RouteGoal route) {
    return new TrajectorySegment(gates, poses(timed), route, timed);
  }

  public Sample sample(double phase) {
    if (timed == null) {
      return new Sample(gates.getLast().pose(), 0, 0, 0);
    }

    var point = timed.path().sample(phase);
    var speed = point.fieldSpeeds;

    if (timed.spin().isEmpty()) {
      return new Sample(point.pose, speed.vx, speed.vy, speed.omega);
    }

    // 不在稀疏平移节点间线性插角，自转沿用建轨时验证过的解。
    var angle = timed.spin().get().apply(phase);
    var pose = new Pose2d(point.pose.getTranslation(), new Rotation2d(angle.position));
    return new Sample(pose, speed.vx, speed.vy, angle.velocity);
  }

  public boolean multiTurn() {
    return timed != null && timed.spin().isPresent();
  }

  public List<Gate> gates() {
    return gates;
  }

  public int firstNumber() {
    return gates.getFirst().number();
  }

  public int stopNumber() {
    return gates.getLast().number();
  }

  public double duration() {
    return gates.getLast().timeSeconds();
  }

  public Pose2d[] poses() {
    return preview.toArray(Pose2d[]::new);
  }

  // 近点直接瞄准终点，偏差按起终点间的短线测量。
  public double trackingError(Translation2d position, Translation2d target) {
    if (timed != null) {
      return position.getDistance(target);
    }

    return NavigationGrid.distanceToSegment(position, preview.getFirst().getTranslation(), target);
  }

  // TrajectorySegment 内只有这里把全程门号换成本段索引。带门任务保存所有门的方向。
  public boolean crossingGateForward(RouteGoal expected, int number, ChassisVelocities field) {
    if (route == null || expected != route) {
      return false;
    }

    int index = number - firstNumber();

    if (index < 0 || index >= gates.size()) {
      return false;
    }
    if (Math.hypot(field.vx, field.vy) <= SETTLE_SPEED_METERS_PER_SECOND) {
      return false;
    }

    var direction = gates.get(index).direction().orElseThrow();
    return field.vx * direction.getCos() + field.vy * direction.getSin() > .10;
  }

  private static List<Pose2d> poses(Timed timed) {
    return timed.path().getStates().stream().map(s -> s.pose).toList();
  }
}
