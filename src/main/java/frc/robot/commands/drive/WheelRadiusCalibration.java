// 用累计轮组转数和陀螺转角计算有效轮径的标定结果。
// 原始输入时效决定样本是否可用，标定只报告结果而不修改 profile。
package frc.robot.commands.drive;

import frc.robot.subsystems.drive.Drive;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** 原始 IMU 转角与扣除耦合的电机行程；只报告测量值，不改写标定配置。 */
public final class WheelRadiusCalibration extends Command {
  private final Drive drive;
  private final DoubleSupplier clock;
  private double[] initialRotor;
  private double[] initialSteer;
  private Rotation2d lastYaw;
  private double yaw;
  private double started;
  private boolean fault;

  public WheelRadiusCalibration(Drive drive, DoubleSupplier clock) {
    this.drive = drive;
    this.clock = clock;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    initialRotor = drive.rawRotorPositions();
    initialSteer = drive.rawSteerPositions();
    lastYaw = drive.rawHeading();
    yaw = 0;
    started = clock.getAsDouble();

    // IO 未提供完整原始样本时直接判故障，后续周期不再重复判定。
    fault = initialRotor.length != 4 || initialSteer.length != 4;
  }

  @Override
  public void execute() {
    if (fault || !drive.localization().healthy()) {
      fault = true;
      drive.stop();
      return;
    }

    // 累计跨越正负 π 的增量转角，而不是直接减去初始航向。
    yaw += drive.rawHeading().minus(lastYaw).getRadians();
    lastYaw = drive.rawHeading();
    drive.runVelocity(
        new ChassisVelocities(0, 0, Math.min(.6, (clock.getAsDouble() - started) * .2)));

    // 转向转数先扣除机械耦合，剩余驱动转数再换算轮径。
    var rotor = drive.rawRotorPositions();
    var steer = drive.rawSteerPositions();
    var model = drive.profile().drive();
    double[] radius = new double[4];
    for (int i = 0; i < 4; i++) {
      double wheelRadians =
          Math.abs(
              (rotor[i] - initialRotor[i] - model.couplingRatio() * (steer[i] - initialSteer[i]))
                  / model.driveRatio()
                  * 2
                  * Math.PI);
      if (wheelRadians >= 1e-6) {
        radius[i] =
            Math.abs(yaw)
                * Math.hypot(model.wheelbaseMeters(), model.trackwidthMeters())
                / 2
                / wheelRadians;
      }
    }

    Logger.recordOutput("Calibration/WheelRadiusMeters", radius);
    Logger.recordOutput("Calibration/AccumulatedYawRadians", yaw);
  }

  @Override
  public boolean isFinished() {
    return fault || Math.abs(yaw) >= 4 * Math.PI || clock.getAsDouble() - started > 30;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    Logger.recordOutput("Calibration/Result", outcome(interrupted));
  }

  private String outcome(boolean interrupted) {
    if (interrupted) {
      return "CANCELLED";
    }
    if (fault) {
      return "FAULT";
    }
    if (Math.abs(yaw) >= 4 * Math.PI) {
      return "COMPLETE";
    }
    return "TIMEOUT";
  }
}
