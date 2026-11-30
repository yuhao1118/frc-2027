// 用独立物理模型生成与真实 IO 同形的高频轮组和 IMU 批次。
// 传感器故障独立注入，输出目标不会直接修改定位估计。
package frc.robot.subsystems.drive;

import frc.robot.config.RobotProfile;
import frc.robot.config.robots.Profiles;
import frc.robot.simulation.PhysicsWorld;
import java.util.Arrays;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.*;
import org.wpilib.system.Timer;

/** 独立 250 Hz 物理；传感器批次与 Phoenix 原生遥测同形边界。 */
public final class DriveIOSim implements DriveIO {
  private final PhysicsWorld world;
  private final DoubleSupplier clock;
  private final SwerveDriveKinematics kinematics;
  private final RobotProfile profile;
  private final double samplingHz;
  private boolean initialized;
  private SwerveModuleVelocity[] targets = new SwerveModuleVelocity[0];

  public DriveIOSim() {
    this(Profiles.primary(), Timer::getTimestamp, 6766);
  }

  public DriveIOSim(RobotProfile profile, DoubleSupplier clock, long seed) {
    this(new PhysicsWorld(profile, seed), profile, clock);
  }

  public DriveIOSim(PhysicsWorld world, RobotProfile profile, DoubleSupplier clock) {
    this(world, profile, clock, profile.drive().odometryHz());
  }

  public DriveIOSim(
      PhysicsWorld world, RobotProfile profile, DoubleSupplier clock, double samplingHz) {
    if (samplingHz != 100 && samplingHz != 250) {
      throw new IllegalArgumentException("Sampling frequency");
    }
    this.world = world;
    this.profile = profile;
    this.clock = clock;
    this.samplingHz = samplingHz;
    kinematics = new SwerveDriveKinematics(profile.drive().moduleTranslations());
  }

  public PhysicsWorld world() {
    return world;
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    double now = clock.getAsDouble();
    if (!initialized) {
      if (now > .05) {
        world.place(world.pose(), now - .01);
      }
      initialized = true;
    }
    double period = 1 / samplingHz;
    int count = Math.min(256, Math.max(0, (int) Math.floor((now - world.time() + 1e-9) / period)));
    sampleBatch(inputs, period, count);
    copyState(inputs, period, count);
    Logger.recordOutput("Simulation/GroundTruth", world.pose());
    Logger.recordOutput("Simulation/TrueVelocity", world.velocity());
    Logger.recordOutput("Simulation/PhysicsSteps", world.steps());
    Logger.recordOutput("Simulation/Faults", world.faults().toString());
  }

  private void sampleBatch(DriveIOInputs inputs, double period, int count) {
    inputs.sampleTimestamps = new double[count];
    inputs.sampleYawRadians = new double[count];
    inputs.sampleValid = new boolean[count];
    inputs.sampleRawValid = new boolean[count];
    inputs.sampleDistancesMeters = new double[count * 4];
    inputs.sampleAnglesRadians = new double[count * 4];
    inputs.sampleDriveRotorRotations = new double[count * 4];
    inputs.sampleSteerRotations = new double[count * 4];
    inputs.sampleSignalTimestamps = new double[count * 9];
    var faults = world.faults();

    for (int s = 0; s < count; s++) {
      // 低频传感器采样仍用至少 250 Hz 的独立物理子步积分。
      int substeps = (int) Math.ceil(period / .004);
      for (int step = 0; step < substeps; step++) {
        world.step(period / substeps);
      }
      inputs.sampleTimestamps[s] = world.time();
      inputs.sampleYawRadians[s] = world.gyro();
      inputs.sampleValid[s] =
          !faults.driveDisconnected() && !faults.gyroDisconnected() && !faults.deviceReset();
      inputs.sampleRawValid[s] = inputs.sampleValid[s];

      // 批次按 sample-major 展开，同一采样固定 FL、FR、BL、BR 顺序。
      var positions = world.sensorPositions();
      for (int m = 0; m < 4; m++) {
        int k = s * 4 + m;
        inputs.sampleDistancesMeters[k] = positions[m].distance;
        inputs.sampleAnglesRadians[k] = positions[m].angle.getRadians();
        inputs.sampleDriveRotorRotations[k] =
            positions[m].distance
                    / (2 * Math.PI * profile.drive().wheelRadiusMeters())
                    * profile.drive().driveRatio()
                + positions[m].angle.getRotations() * profile.drive().couplingRatio();
        inputs.sampleSteerRotations[k] = positions[m].angle.getRotations();
      }
      Arrays.fill(inputs.sampleSignalTimestamps, s * 9, s * 9 + 9, world.time());
    }
  }

  private void copyState(DriveIOInputs inputs, double period, int count) {
    var f = world.faults();
    inputs.modulePositions = world.sensorPositions();
    inputs.moduleVelocities = world.sensorVelocities();
    inputs.velocity = kinematics.toChassisVelocities(inputs.moduleVelocities);
    double yaw = world.pose().getRotation().getRadians();
    if (count > 0) {
      yaw = inputs.sampleYawRadians[count - 1];
    }
    inputs.rawHeading = new Rotation2d(yaw);
    inputs.timestampSeconds = world.time();
    inputs.moduleTargets = targets;
    inputs.backend = "IndependentForcePhysics";
    inputs.connected = !f.driveDisconnected();
    inputs.odometryValid = !f.gyroDisconnected();
    inputs.deviceReset = f.deviceReset();
    inputs.odometryPeriodSeconds = period;
    inputs.odometryFrequencyHz = 1 / period;
    inputs.successfulDaqs += count;
    inputs.batteryVolts = world.batteryVolts();
    inputs.driveVolts = world.driveVolts();
    inputs.driveCurrentAmps = world.driveAmps();
  }

  @Override
  public void setVelocity(ChassisVelocities requested) {
    setModuleTargets(kinematics.toSwerveModuleVelocities(requested), new double[4], new double[4]);
  }

  @Override
  public void setModuleTargets(SwerveModuleVelocity[] targets, double[] forceX, double[] forceY) {
    this.targets = targets.clone();
    world.setTargets(targets, forceX, forceY);
  }

  @Override
  public void lockWheels() {
    var locations = profile.drive().moduleTranslations();
    var lock = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      lock[i] = new SwerveModuleVelocity(0, locations[i].getAngle().orElseThrow());
    }
    setModuleTargets(lock, new double[4], new double[4]);
  }

  @Override
  public void stop() {
    world.stop();
    targets = new SwerveModuleVelocity[0];
  }

  @Override
  public void characterize(double volts, boolean steer) {
    world.characterize(volts, steer);
  }
}
