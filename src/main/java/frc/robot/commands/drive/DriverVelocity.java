// 按机器人限制处理驾驶输入并转换驾驶员参考坐标。
// 手动与朝向辅助共用输入整形，最终轮组约束仍由 Drive 执行。
package frc.robot.commands.drive;

import frc.robot.config.RobotProfile;
import frc.robot.controls.DriverControls.DriveRequest;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

/** 手动与朝向辅助共用的输入整形：死区、平方与驾驶员参考坐标都归这里处理。 */
public final class DriverVelocity {
  private DriverVelocity() {}

  /** 手柄断连时 WPILib 轴值可能为 NaN；有效性在输入边界一次判定。 */
  public static boolean valid(DriveRequest r) {
    return r != null && r.connected();
  }

  public static ChassisVelocities robotRelative(
      DriveRequest r, RobotProfile profile, Rotation2d heading) {
    double magnitude = Math.hypot(r.forward(), r.left());
    double shaped = MathUtil.applyDeadband(Math.min(magnitude, 1), .08);
    double speedScale = 1;
    if (r.slow()) {
      speedScale = .25;
    }
    double speed = shaped * shaped * profile.drive().maxVelocity() * speedScale;
    double vx = 0;
    double vy = 0;
    if (magnitude > 0) {
      vx = r.forward() / magnitude * speed;
      vy = r.left() / magnitude * speed;
    }
    double turn = MathUtil.applyDeadband(Math.clamp(r.turn(), -1, 1), .08);
    var velocity =
        new ChassisVelocities(
            vx, vy, Math.copySign(turn * turn, turn) * profile.drive().maxOmega() * speedScale);
    if (r.robotRelative()) {
      return velocity;
    }
    return velocity.toRobotRelative(heading.minus(r.forwardDirection()));
  }
}
