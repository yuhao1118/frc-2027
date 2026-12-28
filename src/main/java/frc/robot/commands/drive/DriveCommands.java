// 底盘命令共用驾驶输入整形、对位限幅和稳定计时。
// 简单的底盘动作由 Drive 的工厂提供，有状态的命令仍是独立类。
package frc.robot.commands.drive;

import frc.robot.Constants;
import frc.robot.PathfindingAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

/** 集中处理驾驶输入、坐标转换和辅助命令的速度限制。 */
public final class DriveCommands {
  static final double ALIGN_TIMEOUT_SECONDS = 5;
  static final double STABLE_SECONDS = .15;
  static final double MAX_SPEED_MPS = 2;
  static final double ACCELERATION_MPS2 = 3;

  private DriveCommands() {}

  // 地图使用蓝方坐标。两个练习 Auto 还要遵守练习站的限制。
  static boolean canNavigate(PathfindingAssembly robot, boolean practiceOnly) {
    return robot.poseState().precise()
        && robot.alliance().get().orElse(null) == Alliance.BLUE
        && (!practiceOnly || (!RobotState.isFMSAttached() && !RobotState.isEStopped()));
  }

  // 直接对位用平面距离与速率，沿线驾驶只比较横向分量。
  static boolean withinTolerance(double distance, double angle, double speed, double omega) {
    return distance <= .05
        && Math.abs(angle) <= Math.toRadians(2)
        && speed <= .10
        && Math.abs(omega) <= .15;
  }

  // 接管检查保留原始摇杆幅度，不用死区、平方或慢速后的速度判断意图。
  static boolean lateralOverride(DriveRequest input, Rotation2d axis) {
    double norm = Math.max(1, Math.hypot(input.forward(), input.left()));
    var raw = new ChassisVelocities(input.forward() / norm, input.left() / norm, 0);
    double lateral = raw.toRobotRelative(axis.minus(input.forwardDirection())).vy;

    return DriverControls.manualOverride(input.turn(), lateral);
  }

  static double stableSince(boolean within, double since, double now) {
    if (!within) {
      return Double.NaN;
    }
    if (Double.isNaN(since)) {
      return now;
    }

    return since;
  }

  /** 在同一参考系内按合速度限制平移加速度，航向使用最短角误差。 */
  static ChassisVelocities ramp(
      Drive drive, ChassisVelocities previous, double vx, double vy, double headingError) {
    var velocity =
        MathUtil.slewRateLimit(
            new Translation2d(previous.vx, previous.vy),
            new Translation2d(vx, vy),
            Constants.LOOP_PERIOD_SECONDS,
            ACCELERATION_MPS2);
    double omega = headingVelocity(drive, previous.omega, headingError);
    return new ChassisVelocities(velocity.getX(), velocity.getY(), omega);
  }

  /** 用最短角误差算目标角速度，先限转速，再按本命令的角加速度限制单周期变化。 */
  static double headingVelocity(Drive drive, double previousOmega, double headingError) {
    double desiredOmega =
        Math.clamp(
            Drive.HEADING_KP * headingError,
            -drive.driveModel().maxOmega(),
            drive.driveModel().maxOmega());
    double maxStep = Drive.HEADING_ACCELERATION * Constants.LOOP_PERIOD_SECONDS;
    return previousOmega + Math.clamp(desiredOmega - previousOmega, -maxStep, maxStep);
  }

  /** 按机器人限制整形驾驶输入，并转换驾驶员参考坐标。 */
  public static ChassisVelocities robotRelative(
      DriveRequest r, DriveModel model, Rotation2d heading) {
    // 死区和平方曲线只作用于摇杆合量。两轴共用同一个缩放比例，斜推时方向才不会偏。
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
    return velocity.toRobotRelative(heading.minus(r.forwardDirection()));
  }
}
