// 三种目标都按当前位姿和一个场地参考求速度。静止目标的参考速度自然为零。
// 先叠加位姿纠偏，再按区间速度和底盘加速度限幅，平移保留合速度方向。
package frc.robot.pathplanning.follower;

import static frc.robot.pathplanning.input.TrajectoryConfig.ANGULAR_VELOCITY_LEAD_SECONDS;
import static frc.robot.pathplanning.input.TrajectoryConfig.HEADING_ACCELERATION;
import static frc.robot.pathplanning.input.TrajectoryConfig.HEADING_KP;
import static frc.robot.pathplanning.input.TrajectoryConfig.TRANSLATION_KP;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

public final class PoseController {
  private static final double MAX_LATERAL_MPS = 1;

  @AutoLog
  public static class FeedbackInputs {
    public double kpXy = TRANSLATION_KP;
    public double kpHeading = HEADING_KP;
    public double angularVelocityLeadSeconds;
  }

  // 原生 Tunable 随整车注册一次。每个控制器只保留本次出发时的快照。
  private static final TunableDouble XY = TunableDouble.create(TRANSLATION_KP);
  private static final TunableDouble HEADING = TunableDouble.create(HEADING_KP);
  private static final TunableDouble ANGULAR_VELOCITY_LEAD =
      TunableDouble.create(ANGULAR_VELOCITY_LEAD_SECONDS);

  private final FeedbackInputsAutoLogged feedback = new FeedbackInputsAutoLogged();
  private final double period;
  private PPHolonomicDriveController control;
  private boolean firstOutput;

  public PoseController(double period) {
    this.period = period;
    control = createController();
  }

  public static void publishTunables() {
    if (!Logger.hasReplaySource()) {
      Tunables.publish("Pathfinding/KpXy", XY);
      Tunables.publish("Pathfinding/KpHeading", HEADING);
      Tunables.publish("Pathfinding/AngularVelocityLeadSeconds", ANGULAR_VELOCITY_LEAD);
    }
  }

  public static void removeTunables() {
    if (!Logger.hasReplaySource()) {
      Tunables.remove("Pathfinding/KpXy");
      Tunables.remove("Pathfinding/KpHeading");
      Tunables.remove("Pathfinding/AngularVelocityLeadSeconds");
      XY.set(TRANSLATION_KP);
      HEADING.set(HEADING_KP);
      ANGULAR_VELOCITY_LEAD.set(ANGULAR_VELOCITY_LEAD_SECONDS);
    }
  }

  private PPHolonomicDriveController createController() {
    var translation = new PIDConstants(feedback.kpXy);
    var rotation = new PIDConstants(feedback.kpHeading);
    return new PPHolonomicDriveController(translation, rotation, period);
  }

  // 出发时固定本趟参数。单目标不预取角速度，回放只取日志输入。
  public boolean start(int targetCount) {
    if (!Logger.hasReplaySource()) {
      feedback.kpXy = XY.get();
      feedback.kpHeading = HEADING.get();
      feedback.angularVelocityLeadSeconds = 0;
      if (targetCount > 1) {
        feedback.angularVelocityLeadSeconds = ANGULAR_VELOCITY_LEAD.get();
      }
    }

    Logger.recordOutput("Pathfinding/KpXy", 0.);
    Logger.recordOutput("Pathfinding/KpHeading", 0.);
    Logger.recordOutput("Pathfinding/AngularVelocityLeadSeconds", 0.);
    Logger.processInputs("Pathfinding/Feedback", feedback);

    boolean translationValid = feedback.kpXy > 0 && Double.isFinite(feedback.kpXy);
    boolean headingValid = feedback.kpHeading > 0 && Double.isFinite(feedback.kpHeading);
    boolean leadValid =
        feedback.angularVelocityLeadSeconds >= 0
            && Double.isFinite(feedback.angularVelocityLeadSeconds);

    if (!translationValid || !headingValid || !leadValid) {
      return false;
    }

    control = createController();
    firstOutput = true;
    return true;
  }

  double angularVelocityLeadSeconds() {
    return feedback.angularVelocityLeadSeconds;
  }

  // 只保向时，驾驶员仍控制两个平移轴。按最短角误差限转速，再从上拍角速度限加速。
  public static double headingVelocity(double previous, double error, double maxOmega, double dt) {
    double desired = Math.clamp(HEADING_KP * error, -maxOmega, maxOmega);
    double step = HEADING_ACCELERATION * dt;
    return previous + Math.clamp(desired - previous, -step, step);
  }

  // 沿线驾驶只纠正侧偏和朝向。先给驾驶员保留纵向速度，剩余速度才可用于横移。
  public static ChassisVelocities alongLine(
      ChassisVelocities previous,
      double requested,
      Pose2d offset,
      double scale,
      PathConstraints limits,
      double dt) {
    double limit = limits.maxVelocityMPS() * scale;
    double forward = Math.clamp(requested, -limit, limit);
    double remaining = Math.sqrt(Math.max(0, limit * limit - forward * forward));
    double maxSide = Math.min(remaining, MAX_LATERAL_MPS * scale);
    double side = Math.clamp(-TRANSLATION_KP * offset.getY(), -maxSide, maxSide);
    var last = new Translation2d(previous.vx, previous.vy);
    var target = new Translation2d(forward, side);
    var velocity = MathUtil.slewRateLimit(last, target, dt, limits.maxAccelerationMPSSq());
    double angle = -offset.getRotation().getRadians();
    double omega = headingVelocity(previous.omega, angle, limits.maxAngularVelocityRadPerSec(), dt);
    return new ChassisVelocities(velocity.getX(), velocity.getY(), omega);
  }

  public ChassisVelocities calculate(
      Pose2d pose,
      PathPlannerTrajectoryState target,
      ChassisVelocities previous,
      PathConstraints limits,
      double maxSpeed,
      double dt) {
    if (firstOutput) {
      firstOutput = false;
      Logger.recordOutput("Pathfinding/KpXy", feedback.kpXy);
      Logger.recordOutput("Pathfinding/KpHeading", feedback.kpHeading);
      Logger.recordOutput(
          "Pathfinding/AngularVelocityLeadSeconds", feedback.angularVelocityLeadSeconds);
    }

    // 原生控制器已经合入轨迹前馈。限加速度时要和上拍速度用同一场地坐标系。
    var robotVelocity = control.calculateRobotRelativeSpeeds(pose, target);
    var fieldVelocity = robotVelocity.toFieldRelative(pose.getRotation());
    var velocity = new Translation2d(fieldVelocity.vx, fieldVelocity.vy);
    double speed = velocity.getNorm();
    double omega = fieldVelocity.omega;

    // 极大的在线增益可能令纠偏溢出，不能把无穷大限幅成一条有效的速度请求。
    if (!Double.isFinite(speed) || !Double.isFinite(omega)) {
      return fieldVelocity;
    }

    if (speed > maxSpeed) {
      velocity = velocity.times(maxSpeed / speed);
    }

    var ramped =
        MathUtil.slewRateLimit(
            new Translation2d(previous.vx, previous.vy),
            velocity,
            dt,
            limits.maxAccelerationMPSSq());
    double change = limits.maxAngularAccelerationRadPerSecSq() * dt;
    omega = Math.clamp(omega, previous.omega - change, previous.omega + change);
    omega =
        Math.clamp(
            omega, -limits.maxAngularVelocityRadPerSec(), limits.maxAngularVelocityRadPerSec());
    return new ChassisVelocities(ramped.getX(), ramped.getY(), omega);
  }
}
