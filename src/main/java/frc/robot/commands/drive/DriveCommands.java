// 底盘命令共用驾驶输入整形、对位限幅、稳定计时和退出结果。
// 简单的底盘动作由 Drive 的工厂提供，有状态的命令仍是独立类。
package frc.robot.commands.drive;

import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

/** 集中处理驾驶输入、坐标转换和辅助命令的速度限制。 */
public final class DriveCommands {
  private DriveCommands() {}

  /** I 是本拍有效输入，T 是当前目标。空结果表示命令已安排停车或退出，不能重用上一拍速度。 */
  interface Motion<I, T> {
    Optional<I> readInput(Pose2d pose);

    Optional<T> resolveTarget(Pose2d pose, I input);

    /** 只返回已经过安全检查的场地速度。 */
    Optional<ChassisVelocities> solveVelocity(Pose2d pose, I input, T target);

    // 导航已在输出前完成过门判定。直接对位则要先发速度，再判断是否交还。
    default void updateStatus(Pose2d pose, I input, T target) {}
  }

  static <I, T> void applyMotion(Drive drive, PoseState poseState, Motion<I, T> motion) {
    var pose = poseState.getPose();
    var input = motion.readInput(pose);
    if (input.isEmpty()) return;

    var target = motion.resolveTarget(pose, input.get());
    if (target.isEmpty()) return;

    var fieldVelocity = motion.solveVelocity(pose, input.get(), target.get());
    if (fieldVelocity.isEmpty()) return;

    drive.runVelocity(fieldVelocity.get().toRobotRelative(pose.getRotation()));
    motion.updateStatus(pose, input.get(), target.get());
  }

  public enum Completion {
    FINISH,
    HOLD
  }

  public enum Result {
    RUNNING,
    SUCCESS,
    TIMEOUT,
    CANCELLED,
    FAULT,
    MANUAL_OVERRIDE
  }

  /** 到位判定与运动限制由场景选择：settle 用于自动到位，held 用于持续对位。 */
  public record Options(
      Completion completion,
      double timeout,
      double positionTolerance,
      double angleTolerance,
      double speedTolerance,
      double omegaTolerance,
      double stableSeconds,
      double maxSpeed,
      double acceleration,
      double angularAcceleration) {
    // 调用方选择全平面或侧向的距离和速率，这里只比较四项容差。
    boolean withinTolerance(double distance, double angleError, double speed, double omega) {
      return distance <= positionTolerance
          && Math.abs(angleError) <= angleTolerance
          && speed <= speedTolerance
          && Math.abs(omega) <= omegaTolerance;
    }

    public static Options settle() {
      return new Options(
          Completion.FINISH,
          TrajectoryConstants.SETTLE_TIMEOUT_SECONDS,
          .05,
          Math.toRadians(2),
          .1,
          .15,
          .15,
          3,
          3,
          10);
    }

    public static Options held() {
      return new Options(Completion.HOLD, 5, .05, Math.toRadians(2), .1, .15, .15, 2, 3, 10);
    }
  }

  // 接管检查保留原始摇杆幅度，不用死区、平方或慢速后的速度判断意图。
  static boolean lateralOverride(DriveRequest input, Rotation2d heading, Rotation2d axis) {
    Rotation2d reference = input.forwardDirection();
    if (input.robotRelative()) {
      reference = heading;
    }
    double norm = Math.max(1, Math.hypot(input.forward(), input.left()));
    var raw = new ChassisVelocities(input.forward() / norm, input.left() / norm, 0);
    double lateral = raw.toRobotRelative(axis.minus(reference)).vy;
    return DriverControls.manualOverride(input.turn(), lateral);
  }

  static double stableSince(boolean within, double since, double now) {
    if (!within) return Double.NaN;
    if (Double.isNaN(since)) return now;
    return since;
  }

  static Result stop(Drive drive, Result result) {
    drive.stop();
    return result;
  }

  /** 手柄断连时轴值无效；有效性在输入边界一次判定。 */
  public static boolean valid(DriveRequest r) {
    return r != null && r.connected();
  }

  /** 在同一参考系内按合速度限制平移加速度，航向使用最短角误差。 */
  static ChassisVelocities ramp(
      Drive drive,
      Options options,
      ChassisVelocities previous,
      double vx,
      double vy,
      double headingError) {
    double dx = vx - previous.vx;
    double dy = vy - previous.vy;
    double delta = Math.hypot(dx, dy);
    double scale = 1;
    if (delta > 0) {
      scale = Math.min(1, options.acceleration() * drive.controlPeriod() / delta);
    }
    double omega =
        headingVelocity(drive, previous.omega, headingError, options.angularAcceleration());
    return new ChassisVelocities(previous.vx + dx * scale, previous.vy + dy * scale, omega);
  }

  /** 用最短角误差算目标角速度，先限转速，再按本命令的角加速度限制单周期变化。 */
  static double headingVelocity(
      Drive drive, double previousOmega, double headingError, double angularAcceleration) {
    double desiredOmega =
        Math.clamp(
            Drive.HEADING_KP * headingError,
            -drive.driveModel().maxOmega(),
            drive.driveModel().maxOmega());
    double maxStep = angularAcceleration * drive.controlPeriod();
    return previousOmega + Math.clamp(desiredOmega - previousOmega, -maxStep, maxStep);
  }

  /** 按机器人限制整形驾驶输入，并转换驾驶员参考坐标。 */
  public static ChassisVelocities robotRelative(
      DriveRequest r, DriveModel model, Rotation2d heading) {
    double magnitude = Math.hypot(r.forward(), r.left());
    double shaped = MathUtil.applyDeadband(Math.min(magnitude, 1), .08);
    double speedScale = r.slow() ? .25 : 1;
    double speed = shaped * shaped * model.maxVelocity() * speedScale;

    double vx = 0;
    double vy = 0;
    if (magnitude > 0) {
      vx = r.forward() / magnitude * speed;
      vy = r.left() / magnitude * speed;
    }
    double turn = MathUtil.applyDeadband(Math.clamp(r.turn(), -1, 1), .08);
    var velocity =
        new ChassisVelocities(
            vx, vy, Math.copySign(turn * turn, turn) * model.maxOmega() * speedScale);
    if (r.robotRelative()) {
      return velocity;
    }
    return velocity.toRobotRelative(heading.minus(r.forwardDirection()));
  }
}
