// 底盘命令共用的驾驶输入整形与速度限制。
// 简单的底盘动作由 Drive 的工厂提供，有状态的命令仍是独立类。
package frc.robot.commands.drive;

import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

/** 集中处理驾驶输入、坐标转换和辅助命令的速度限制。 */
public final class DriveCommands {
  private DriveCommands() {}

  /** 手柄断连时轴值无效；有效性在输入边界一次判定。 */
  public static boolean valid(DriveRequest r) {
    return r != null && r.connected();
  }

  /** 在同一参考系内按合速度限制平移加速度，航向使用最短角误差。 */
  static ChassisVelocities ramp(
      Drive drive,
      DriveToPose.Options options,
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
