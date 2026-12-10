// 提供底盘原始输入与模块请求的测试替身。
// 只模拟 IO 快照边界，不模拟 Phoenix 内部定位融合。
package frc.robot.support;

import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.vision.VisionObservation;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Timer;

/** Test double for the native snapshot boundary. Deliberately does not emulate CTRE pose fusion. */
public final class FakeDriveIO implements DriveIO {
  public Pose2d pose = Pose2d.ZERO;
  public ChassisVelocities measuredVelocity = new ChassisVelocities();
  public ChassisVelocities requestedVelocity = new ChassisVelocities();
  public boolean connected = true;
  public boolean odometryValid = true;
  public boolean deviceReset;
  public boolean stopped;
  public boolean locked;
  public double timestampOffset;
  public int reads;
  public int resets;
  public int visionMeasurements;
  public VisionObservation lastVision;

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    inputs.pose = pose;
    inputs.velocity = measuredVelocity;
    inputs.connected = connected;
    inputs.odometryValid = odometryValid;
    inputs.deviceReset = deviceReset;
    inputs.timestampSeconds = Timer.getTimestamp() + timestampOffset;
    inputs.sampleTimestamps = new double[] {inputs.timestampSeconds};
    inputs.sampleYawRadians = new double[] {0};
    inputs.sampleDistancesMeters = new double[4];
    inputs.sampleAnglesRadians = new double[4];
    inputs.sampleValid = new boolean[] {true};
    reads++;
  }

  @Override
  public void setVelocity(ChassisVelocities velocity) {
    requestedVelocity = velocity;
    stopped = false;
    locked = false;
  }

  @Override
  public void setModuleTargets(SwerveModuleVelocity[] targets, double[] x, double[] y) {
    setVelocity(
        new SwerveDriveKinematics(DriveConfig.combatA().drive().moduleTranslations())
            .toChassisVelocities(targets));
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

  @Override
  public void resetPose(Pose2d pose) {
    this.pose = pose;
    resets++;
  }

  @Override
  public void addVisionMeasurement(
      Pose2d pose, double timestamp, double xyStdDev, double yawStdDev) {
    visionMeasurements++;
    lastVision = new VisionObservation(pose, timestamp, xyStdDev, yawStdDev, false, false);
  }
}
