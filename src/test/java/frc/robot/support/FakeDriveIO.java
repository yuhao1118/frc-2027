// 提供底盘原始输入与模块请求的测试替身。
// 只模拟 IO 快照边界，不模拟 Phoenix 内部定位融合。
package frc.robot.support;

import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIO;
import java.util.OptionalDouble;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Timer;

/** Test double for the native snapshot boundary. Deliberately does not emulate CTRE pose fusion. */
public final class FakeDriveIO implements DriveIO {
  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(DriveConfig.combatA().drive().moduleTranslations());

  public Pose2d pose = Pose2d.ZERO;
  public ChassisVelocities measuredVelocity = new ChassisVelocities();
  public ChassisVelocities requestedVelocity = new ChassisVelocities();
  public double batteryVolts = 12;
  public SwerveModuleVelocity[] targets;
  public double[] forceX;
  public double[] forceY;
  public boolean connected = true;
  public boolean odometryValid = true;
  public boolean deviceReset;
  public boolean stopped;
  public boolean locked;
  public double timestampOffset;
  public int reads;
  public int velocityWrites;
  public int movingWrites;
  public double distanceMeters;

  public int submissions;
  public final String[] limitStatus = new DriveIOInputs().limitStatus;
  public OptionalDouble driveCap;
  public OptionalDouble steerCap;

  @Override
  public void setSupplyLimits(OptionalDouble drive, OptionalDouble steer) {
    driveCap = drive;
    steerCap = steer;
    submissions++;
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    inputs.batteryVolts = batteryVolts;
    inputs.pose = pose;
    inputs.velocity = measuredVelocity;
    inputs.moduleVelocities = kinematics.toSwerveModuleVelocities(measuredVelocity);
    inputs.connected = connected;

    for (int i = 0; i < 8; i++) {
      inputs.limitStatus[i] = limitStatus[i];
      inputs.supplyValid[i] = connected;
      inputs.supplyCurrentAmps[i] = 1 + i;
    }

    inputs.odometryValid = odometryValid;
    inputs.deviceReset = deviceReset;
    inputs.timestampSeconds = Timer.getTimestamp() + timestampOffset;
    inputs.sampleTimestamps = new double[] {inputs.timestampSeconds};
    inputs.sampleYawRadians = new double[] {0};
    inputs.sampleDistancesMeters =
        new double[] {distanceMeters, distanceMeters, distanceMeters, distanceMeters};
    inputs.sampleAnglesRadians = new double[4];
    inputs.sampleValid = new boolean[] {true};
    reads++;
  }

  @Override
  public void setVelocity(ChassisVelocities velocity) {
    velocityWrites++;
    requestedVelocity = velocity;
    stopped = false;
    locked = false;
  }

  @Override
  public void setModuleTargets(SwerveModuleVelocity[] targets, double[] x, double[] y) {
    velocityWrites++;
    this.targets = targets;
    forceX = x;
    forceY = y;
    requestedVelocity = kinematics.toChassisVelocities(targets);
    for (var target : targets) {
      if (target.velocity != 0) {
        movingWrites++;
        break;
      }
    }
    stopped = false;
    locked = false;
  }

  @Override
  public void lockWheels() {
    locked = true;
    stopped = false;
    requestedVelocity = new ChassisVelocities();
  }

  @Override
  public void stop() {
    stopped = true;
    locked = false;
    requestedVelocity = new ChassisVelocities();
  }
}
