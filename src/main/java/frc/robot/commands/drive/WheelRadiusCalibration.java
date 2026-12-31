// 用累计轮组转数和陀螺转角计算有效轮径的标定结果。
// 原始输入时效决定样本是否可用，标定只报告结果而不修改 profile。
package frc.robot.commands.drive;

import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.Drive.WheelSample;
import java.util.Set;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.kinematics.ChassisVelocities;

/** 原始 IMU 转角与扣除耦合的电机行程；只报告测量值，不改写标定配置。 */
public final class WheelRadiusCalibration implements Command {
  private final Drive drive;
  private final PoseState poseState;
  private final DoubleSupplier clock;
  private String result;
  private double[] radius;

  public WheelRadiusCalibration(Drive drive, PoseState poseState, DoubleSupplier clock) {
    this.drive = drive;
    this.poseState = poseState;
    this.clock = clock;
  }

  @Override
  public void run(Coroutine coroutine) {
    WheelSample initial = null;
    WheelSample last = null;
    double yaw = 0;
    double started = clock.getAsDouble();
    Logger.recordOutput("Calibration/AccumulatedYawRadians", yaw);

    while (true) {
      double now = clock.getAsDouble();
      var sample = drive.wheelSample(now);

      if (!poseState.healthy() || sample.isEmpty()) {
        record("FAULT", new double[0]);
        return;
      }

      var current = sample.get();

      if (last != null && current.time() <= last.time()) {
        record("FAULT", new double[0]);
        return;
      }
      if (now - started >= 30) {
        record("TIMEOUT", new double[0]);
        return;
      }

      if (initial == null) {
        initial = current;
      } else {
        // 累计最短角差，跨过 ±π 时也按同一方向计算行程。
        yaw += current.yaw().minus(last.yaw()).getRadians();
      }

      last = current;
      Logger.recordOutput("Calibration/AccumulatedYawRadians", yaw);
      var measured = measure(initial, current, yaw);

      if (Math.abs(yaw) >= 4 * Math.PI) {
        String status = measured.length == 4 ? "COMPLETE" : "FAULT";
        record(status, measured);
        return;
      }

      record("RUNNING", measured);
      double omega = Math.min(.6, (now - started) * .2);
      drive.runVelocity(new ChassisVelocities(0, 0, omega));
      coroutine.yield();
    }
  }

  private double[] measure(WheelSample initial, WheelSample current, double yaw) {
    var model = drive.driveModel();
    var calibration = model.module();
    var values = new double[4];

    // 原地旋转时，每个轮心走过的弧长等于车身转角乘以该轮到车心的距离。
    // 从行走电机转数中扣掉转舵带来的转数，再用弧长除以车轮转角求有效半径。
    for (int i = 0; i < 4; i++) {
      double rotor = current.rotor()[i] - initial.rotor()[i];
      double steer = current.steer()[i] - initial.steer()[i];
      double wheelRadians =
          Math.abs(
              (rotor - calibration.couplingRatio() * steer)
                  / calibration.driveRatio()
                  * 2
                  * Math.PI);

      if (!Double.isFinite(wheelRadians) || wheelRadians < 1e-6) {
        return new double[0];
      }

      values[i] = Math.abs(yaw) * model.locations().get(i).getNorm() / wheelRadians;
    }

    return values;
  }

  private void record(String state, double[] values) {
    result = state;
    radius = values;
    Logger.recordOutput("Calibration/Result", result);
    Logger.recordOutput("Calibration/WheelRadiusMeters", radius);
  }

  String result() {
    return result;
  }

  double[] radiusMeters() {
    return radius.clone();
  }

  @Override
  public void onExit() {
    drive.stop();
  }

  @Override
  public void onCancel() {
    record("CANCELLED", new double[0]);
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
