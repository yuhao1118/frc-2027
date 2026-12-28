// 底盘的位姿估计器：按传感器采样时刻积分里程计，并按曝光时刻融合视觉观测。
// 由 Drive 创建并在主线程使用，提供当前和历史位姿，不融合 Phoenix 内部估计。
package frc.robot.subsystems.drive;

import frc.robot.robotstate.PoseState.Quality;
import frc.robot.robotstate.PoseState.Snapshot;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import frc.robot.subsystems.drive.FieldPoseConfirmation.Decision;
import frc.robot.subsystems.vision.VisionObservation;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.VecBuilder;

final class DrivePoseEstimator {
  private static final double VISION_FRESH_SECONDS = .5;
  private static final double ODOMETRY_TIMEOUT_SECONDS = .1;
  private static final double MAX_RECHECK_GAP_SECONDS = .5;

  record FusionParameters(double odometryXY, double odometryYaw) {}

  private static final FusionParameters NOISE = new FusionParameters(.02, .01);
  private final FieldPoseConfirmation confirmation = new FieldPoseConfirmation();
  private final SwerveDrivePoseEstimator fused;
  private final SwerveDriveOdometry odometry;
  private final TimeInterpolatableBuffer<Pose2d> history =
      TimeInterpolatableBuffer.createBuffer(1.5);
  private final DoubleSupplier clock;
  private final BooleanSupplier disabled;

  private SwerveModulePosition[] positions = zeroPositions();
  private Rotation2d heading = Rotation2d.ZERO;
  private ChassisVelocities velocity = new ChassisVelocities();
  private double timestamp = Double.NEGATIVE_INFINITY;

  private double resetTime = Double.NEGATIVE_INFINITY;
  private double lastVision = Double.NEGATIVE_INFINITY;
  private boolean healthy;
  private String confirmedByThisCycle;
  private int rejectedSamples;
  private int acceptedVision;

  DrivePoseEstimator(DriveConfig config, DoubleSupplier clock, BooleanSupplier disabled) {
    this.clock = clock;
    this.disabled = disabled;
    var kinematics = new SwerveDriveKinematics(config.drive().moduleTranslations());
    fused =
        new SwerveDrivePoseEstimator(
            kinematics,
            heading,
            positions,
            Pose2d.ZERO,
            VecBuilder.fill(NOISE.odometryXY(), NOISE.odometryXY(), NOISE.odometryYaw()),
            VecBuilder.fill(.1, .1, 1e6));
    odometry = new SwerveDriveOdometry(kinematics, heading, positions);
  }

  /** 先收完整批次，再用最后一个有效采样的时间判断本周期能否驾驶。 */
  void update(DriveIOInputs inputs) {
    confirmedByThisCycle = null;
    velocity = inputs.velocity;
    double now = clock.getAsDouble();
    boolean connected = inputs.connected && inputs.odometryValid && !inputs.deviceReset;

    if (!consistentBatchShape(inputs)) {
      connected = false;
      rejectedSamples++;
    } else if (connected) {
      updateSamples(inputs, now);
    } else {
      rejectedSamples += inputs.sampleTimestamps.length;
    }

    double age = now - timestamp;
    healthy = connected && age >= -.01 && age < ODOMETRY_TIMEOUT_SECONDS;

    if (!healthy) {
      interruptHistory(
          connected && age >= ODOMETRY_TIMEOUT_SECONDS && age < MAX_RECHECK_GAP_SECONDS);
    }

    Logger.recordOutput("Drive/FusionParameters", NOISE);
    Logger.recordOutput("Drive/RejectedSamples", rejectedSamples);
    Logger.recordOutput("Drive/AcceptedVision", acceptedVision);
  }

  /** 同一次曝光只查一次历史。确认依据用融合前的估计，各相机按自己的标准差修正。 */
  void addVisionObservation(List<VisionObservation> exposure) {
    double time = exposure.getFirst().timestampSeconds();
    var historical = samplePose(time);

    if (historical.isEmpty()) {
      for (var observation : exposure) {
        recordOutsideHistory(observation);
      }

      return;
    }

    var decision = Decision.FUSE_ONLY;
    double age = clock.getAsDouble() - time;

    if (age >= 0 && age < VISION_FRESH_SECONDS) {
      decision = confirmation.observe(exposure, historical.get(), disabled.getAsBoolean());
    }

    if (decision.initialize()) {
      reset(decision.confirmedBy().pose());
    }

    for (var observation : exposure) {
      // 初始化已重置历史。同组其余相机只参与互证，不能再用旧曝光修正新位置。
      if (!decision.initialize()) {
        fuseObservation(observation);
      } else if (observation != decision.confirmedBy()) {
        recordOutsideHistory(observation);
        continue;
      }

      acceptedVision++;

      if (observation == decision.confirmedBy()) {
        recordDecision(observation.source(), decision.reason());
        confirmedByThisCycle = observation.source();
      } else {
        recordDecision(observation.source(), "Accepted");
      }
    }

    lastVision = Math.max(lastVision, time);
    Logger.recordOutput("Drive/AcceptedVision", acceptedVision);
  }

  void reset(Pose2d pose) {
    fused.resetPosition(heading, positions, pose);
    odometry.resetPosition(heading, positions, pose);
    resetTime = clock.getAsDouble();
    confirmation.confirm();
    history.clear();
    lastVision = Double.NEGATIVE_INFINITY;
  }

  Snapshot current() {
    return new Snapshot(
        fused.getEstimatedPosition(),
        new ChassisVelocities(velocity.vx, velocity.vy, velocity.omega),
        timestamp,
        healthy,
        healthy && confirmation.isConfirmed(),
        odometry.getPose(),
        quality());
  }

  boolean healthy() {
    return healthy;
  }

  // WPILib 会把越界查询夹到首末点。相机要用曝光当时的历史，不能借最近的一帧。
  Optional<Pose2d> samplePose(double time) {
    var samples = history.getInternalBuffer();

    if (samples.isEmpty() || time < samples.firstKey() || time > samples.lastKey()) {
      return Optional.empty();
    }

    return history.getSample(time);
  }

  // VISION 表示近期接纳过视觉观测。精确对位看快照的 precise，健康的里程计也能维持已确认的场地基准。
  private Quality quality() {
    if (!healthy) {
      return Quality.UNAVAILABLE;
    }
    if (clock.getAsDouble() - lastVision < VISION_FRESH_SECONDS) {
      return Quality.VISION;
    }
    if (confirmation.isConfirmed()) {
      return Quality.SEEDED;
    }

    return Quality.ODOMETRY;
  }

  private void interruptHistory(boolean canRecheck) {
    confirmation.interrupt(canRecheck);
    lastVision = Double.NEGATIVE_INFINITY;
    history.clear();
  }

  /** 各样本数组长度应该一致；这是真实和仿真 IO 的保证，回放日志不一定满足。 */
  private static boolean consistentBatchShape(DriveIOInputs inputs) {
    int n = inputs.sampleTimestamps.length;
    return inputs.sampleYawRadians.length == n
        && inputs.sampleValid.length == n
        && inputs.sampleDistancesMeters.length == n * 4
        && inputs.sampleAnglesRadians.length == n * 4;
  }

  private void updateSamples(DriveIOInputs inputs, double now) {
    for (int s = 0; s < inputs.sampleTimestamps.length; s++) {
      double time = inputs.sampleTimestamps[s];

      if (!inputs.sampleValid[s] || time <= timestamp || time < resetTime || time > now + .01) {
        rejectedSamples++;
        continue;
      }

      // 一批新样本可能掩盖中间的缺口。禁止在缺口两端插值，显式重置从新基准算起。
      double gap = time - Math.max(timestamp, resetTime);

      if (gap >= ODOMETRY_TIMEOUT_SECONDS) {
        interruptHistory(gap < MAX_RECHECK_GAP_SECONDS);
      }

      positions = moduleSample(inputs, s);
      heading = new Rotation2d(inputs.sampleYawRadians[s]);
      timestamp = time;
      var estimate = fused.updateWithTime(time, heading, positions);
      odometry.update(heading, positions);
      history.addSample(time, estimate);
    }
  }

  private static SwerveModulePosition[] moduleSample(DriveIOInputs inputs, int index) {
    var sample = new SwerveModulePosition[4];

    for (int module = 0; module < 4; module++) {
      int k = index * 4 + module;
      sample[module] =
          new SwerveModulePosition(
              inputs.sampleDistancesMeters[k], new Rotation2d(inputs.sampleAnglesRadians[k]));
    }

    return sample;
  }

  /** 同一次曝光里的各个观测分别使用自己的平移和航向标准差。 */
  private void fuseObservation(VisionObservation observation) {
    // IMU 辅助求解的视觉航向与陀螺仪相关，只融合平移。
    double yawStdDev = 1e6;

    if (observation.hasHeading()) {
      yawStdDev = observation.yawStdDev();
    }

    fused.addVisionMeasurement(
        observation.pose(),
        observation.timestampSeconds(),
        VecBuilder.fill(observation.xyStdDev(), observation.xyStdDev(), yawStdDev));
  }

  private void recordOutsideHistory(VisionObservation observation) {
    if (observation.timestampSeconds() < resetTime) {
      recordDecision(observation.source(), "BeforeReset");
    } else {
      recordDecision(observation.source(), "NoOdometryHistory");
    }
  }

  private void recordDecision(String source, String reason) {
    // 同一相机一次可能交付多帧，后续帧不能覆盖本周期建立基准的原因。
    if (!source.equals(confirmedByThisCycle)) {
      Logger.recordOutput("Drive/Vision/" + source + "/Decision", reason);
    }
  }

  private static SwerveModulePosition[] zeroPositions() {
    return new SwerveModulePosition[] {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
  }
}
