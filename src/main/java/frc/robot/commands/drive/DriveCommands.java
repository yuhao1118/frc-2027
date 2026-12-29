// 底盘命令共用驾驶输入整形、坐标转换和横向接管判断。
// 简单的底盘动作由 Drive 的工厂提供，有状态的命令仍是独立类。
package frc.robot.commands.drive;

import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

public final class DriveCommands {
  private DriveCommands() {}

  // 接管检查保留原始摇杆幅度，不用死区、平方或慢速后的速度判断意图。
  static boolean lateralOverride(DriveRequest input, Rotation2d axis) {
    double norm = Math.max(1, Math.hypot(input.forward(), input.left()));
    var raw = new ChassisVelocities(input.forward() / norm, input.left() / norm, 0);
    double lateral = raw.toRobotRelative(axis.minus(input.forwardDirection())).vy;

    return DriverControls.manualOverride(input.turn(), lateral);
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
