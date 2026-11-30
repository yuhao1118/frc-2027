// 将 generator 生成的四轮状态及最终轮力发布给 Phoenix DAQ。
// 请求保持不可变，不执行第二次离散化或叠加相同前馈。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.swerve.*;
import com.ctre.phoenix6.swerve.SwerveModule.*;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** 向 Phoenix DAQ 线程的不可变发布；保留 generator 的四轮目标。 */
final class PhoenixModuleRequest implements SwerveRequest {
  private final SwerveModuleVelocity[] targets;
  private final double[] x;

  private final double[] y;

  private final boolean pro;

  PhoenixModuleRequest(SwerveModuleVelocity[] targets, double[] x, double[] y, boolean pro) {
    this.targets = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      this.targets[i] = new SwerveModuleVelocity(targets[i].velocity, targets[i].angle);
    }
    this.x = x.clone();
    this.y = y.clone();
    this.pro = pro;
  }

  @Override
  public StatusCode apply(
      SwerveDrivetrain.SwerveControlParameters parameters, SwerveModule<?, ?, ?>... modules) {
    for (int i = 0; i < modules.length; i++) {
      modules[i].apply(
          new ModuleRequest()
              .withVelocity(targets[i])
              .withWheelForceFeedforwardX(x[i])
              .withWheelForceFeedforwardY(y[i])
              .withDriveRequest(DriveRequestType.Velocity)
              .withSteerRequest(SteerRequestType.Position)
              // 100 Hz 目标可能在 250 Hz 上重复：不从 DAQ dt 推断转向速度。
              .withUpdatePeriod(0)
              .withEnableFOC(pro));
    }
    return StatusCode.OK;
  }
}
