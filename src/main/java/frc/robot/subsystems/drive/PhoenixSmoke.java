// 在支持的平台执行 Phoenix 原生仿真烟测，检查设备和请求链。
// 此入口只验证模拟设备，平台原生库支持决定是否可以运行。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.config.RobotProfiles;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.SimHooks;

/** 有期限的 Windows/Linux 厂商请求烟测；这不是独立物理模型。 */
public final class PhoenixSmoke {
  private PhoenixSmoke() {}

  public static void main(String[] args) throws Exception {
    if (System.getProperty("os.name").toLowerCase().contains("mac")) {
      throw new UnsupportedOperationException(
          "Phoenix native swerve simulation unavailable on macOS");
    }
    if (!HAL.initialize()) {
      throw new IllegalStateException("HAL");
    }

    // HAL 只创建模拟设备；发送固定目标后检查原生状态，再释放请求。
    String profileId = "6766-A";
    if (args.length > 0) {
      profileId = args[0];
    }
    var profile = RobotProfiles.simulation(profileId);
    try (var nativeDrive = DriveIOPhoenix.createDrivetrain(profile)) {
      var targets = new SwerveModuleVelocity[4];
      for (int i = 0; i < 4; i++) {
        targets[i] = new SwerveModuleVelocity(.5, Rotation2d.ZERO);
      }
      nativeDrive.setControl(
          new DriveIOPhoenix.ModuleRequest(targets, new double[4], new double[4], false));

      for (int i = 0; i < 100; i++) {
        nativeDrive.updateSimState(.01, 12);
        SimHooks.stepTiming(.01);
        Thread.sleep(10);
      }

      var state = nativeDrive.getStateCopy();
      if (!Double.isFinite(state.Pose.getX()) || state.ModuleTargets.length != 4) {
        throw new IllegalStateException("Native target/state contract");
      }
      nativeDrive.setControl(new SwerveRequest.Idle());
      System.out.println("Phoenix native module request PASS: " + profile.id() + " " + state.Pose);
    }
  }
}
