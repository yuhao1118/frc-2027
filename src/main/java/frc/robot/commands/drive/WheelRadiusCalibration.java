// 用累计轮组转数和陀螺转角计算有效轮径的标定结果。
// 原始输入时效决定样本是否可用，标定只报告结果而不修改 profile。
package frc.robot.commands.drive;

import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/** 原始 IMU 转角与扣除耦合的电机行程；只报告测量值，不改写标定配置。 */
public final class WheelRadiusCalibration implements Command {
  private final Drive drive;
  private final PoseState poseState;
  private final DoubleSupplier clock;
  private double[] initialRotor;
  private double[] initialSteer;
  private Rotation2d lastYaw;
  private double yaw;
  private double started;
  private boolean fault;

  public WheelRadiusCalibration(Drive drive, PoseState poseState, DoubleSupplier clock) {
    this.drive = drive;
    this.poseState = poseState;
    this.clock = clock;
  }

  @Override
  public void run(Coroutine coroutine) {
    initialRotor = drive.rawRotorPositions();
    initialSteer = drive.rawSteerPositions();
    lastYaw = drive.rawHeading();
    yaw = 0;
    started = clock.getAsDouble();

    // IO 未提供完整原始样本时直接判故障，后续周期不再重复判定。
    fault = initialRotor.length != 4 || initialSteer.length != 4;
    while (true) {
      step();
      if (isFinished()) {
        return;
      }
      coroutine.yield();
    }
  }

  private void step() {
    if (fault || !poseState.healthy()) {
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
    var model = drive.driveModel();
    double[] radius = new double[4];
    for (int i = 0; i < 4; i++) {
      double wheelRadians =
          Math.abs(
              (rotor[i] - initialRotor[i] - model.couplingRatio() * (steer[i] - initialSteer[i]))
                  / model.driveRatio()
                  * 2
                  * Math.PI);
      if (wheelRadians >= 1e-6) {
        radius[i] = Math.abs(yaw) * model.locations().get(i).getNorm() / wheelRadians;
      }
    }

    Logger.recordOutput("Calibration/WheelRadiusMeters", radius);
    Logger.recordOutput("Calibration/AccumulatedYawRadians", yaw);
  }

  private boolean isFinished() {
    return fault || Math.abs(yaw) >= 4 * Math.PI || clock.getAsDouble() - started > 30;
  }

  @Override
  public void onExit() {
    drive.stop();
    Logger.recordOutput("Calibration/Result", outcome());
  }

  private String outcome() {
    if (fault) {
      return "FAULT";
    }
    if (Math.abs(yaw) >= 4 * Math.PI) {
      return "COMPLETE";
    }
    return "TIMEOUT";
  }

  // 被取消时覆盖结果；onExit 先于 onCancel 执行，这里最后写入结果。
  @Override
  public void onCancel() {
    Logger.recordOutput("Calibration/Result", "CANCELLED");
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "WheelRadiusCalibration";
  }
}
