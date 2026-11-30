// 底盘命令的工厂方法与驾驶输入整形工具。
// 简单命令在此构造，有状态的命令仍是独立类。
package frc.robot.commands.drive;

import frc.robot.config.RobotProfile;
import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.subsystems.drive.Drive;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

/** 驾驶请求到命令的胶水：输入整形与简单命令构造集中在这里。 */
public final class DriveCommands {
  private DriveCommands() {}

  /** 手柄断连时轴值无效；有效性在输入边界一次判定。 */
  public static boolean valid(DriveRequest r) {
    return r != null && r.connected();
  }

  /** 按机器人限制整形驾驶输入，并转换驾驶员参考坐标。 */
  public static ChassisVelocities robotRelative(
      DriveRequest r, RobotProfile profile, Rotation2d heading) {
    double magnitude = Math.hypot(r.forward(), r.left());
    double shaped = MathUtil.applyDeadband(Math.min(magnitude, 1), .08);
    double speedScale = r.slow() ? .25 : 1;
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

  /** 持有期间把四轮摆成 X 形锁定；也用作安全的自动 Hold。 */
  public static Command lockWheels(Drive drive) {
    return drive.run(drive::stopWithX).handleInterrupt(drive::stop).withName("LockWheels");
  }

  /** 短暂占用底盘，把驾驶员前方参考对齐当前朝向；不改场地位姿或 IMU。 */
  public static Command resetForward(Drive drive, DriverControls controls) {
    return drive
        .runOnce(
            () -> {
              drive.stop();
              controls.resetForward(drive.getRotation());
            })
        .withName("ResetForward");
  }
}
