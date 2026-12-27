// 底盘的位姿估计器：按传感器采样时刻积分里程计，并按曝光时刻融合视觉观测。
// 由 Drive 创建并在主线程使用，提供当前和历史位姿，不融合 Phoenix 内部估计。
package frc.robot.subsystems.drive;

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
import org.wpilib.math.interpolation.Interpolatable;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.VecBuilder;

/**
 * 底盘的位姿估计器：当前和历史位姿从这里查询。只在主线程访问，不读硬件。
 *
 * <p>轮组批次取自 {@link Drive} 本周期已记录的输入；视觉观测由 {@link Drive#addVisionObservation} 转入。融合在这里完成。
 */
final class DrivePoseEstimator {
  /** 里程计过程噪声是固定值；视觉标准差由观测携带，不另设全局倍率。 */
  record FusionParameters(double odometryXY, double odometryYaw) {
    static FusionParameters defaults() {
      return new FusionParameters(.02, .01);
    }
  }

  record Snapshot(
      Pose2d pose,
      ChassisVelocities velocity,
      double timestamp,
      DriveStateSnapshot.Quality quality) {}

  private static final double VISION_FRESH_SECONDS = .5;
  private static final double ODOMETRY_TIMEOUT_SECONDS = .1;
  private static final double MAX_RECHECK_GAP_SECONDS = .5;

  private final FieldPoseConfirmation confirmation = new FieldPoseConfirmation();
  private final SwerveDrivePoseEstimator fused;
  private final SwerveDriveOdometry odometry;
  private final TimeInterpolatableBuffer<Pose2d> history =
      TimeInterpolatableBuffer.createBuffer(1.5);
  private final TimeInterpolatableBuffer<Rotation2d> headingHistory =
      TimeInterpolatableBuffer.createBuffer(1.5);
  private final DoubleSupplier clock;
  private final BooleanSupplier disabled;
  private final FusionParameters parameters = FusionParameters.defaults();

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
            VecBuilder.fill(
                parameters.odometryXY(), parameters.odometryXY(), parameters.odometryYaw()),
            VecBuilder.fill(.1, .1, 1e6));
    odometry = new SwerveDriveOdometry(kinematics, heading, positions);
  }

  /** 送入一个控制周期的轮组批次：按采样时刻积分里程计，并刷新健康状态。 */
  void update(DriveIOInputs inputs) {
    confirmedByThisCycle = null;
    velocity = inputs.velocity;
    healthy = inputs.connected && inputs.odometryValid && !inputs.deviceReset;
    double now = clock.getAsDouble();

    if (consistentBatchShape(inputs)) {
      updateSamples(inputs, now);
    } else {
      // 各样本数组长度应该一致：真实和仿真 IO 保证这一点，回放日志不一定，这里直接判为不可用。
      healthy = false;
      rejectedSamples++;
    }

    // 超过 100 ms 没有新采样就判为失联，停车而不是向前推算。
    double age = now - timestamp;
    boolean connected = healthy;
    healthy = connected && age >= -.01 && age < ODOMETRY_TIMEOUT_SECONDS;

    if (!healthy) {
      interruptHistory(
          connected && age >= ODOMETRY_TIMEOUT_SECONDS && age < MAX_RECHECK_GAP_SECONDS);
    }

    log();
  }

  String addVisionObservation(VisionObservation observation) {
    return addVisionObservation(List.of(observation));
  }

  /** 同一曝光共用一次历史查询和许可判断，随后逐相机记录本次融合结果。 */
  String addVisionObservation(List<VisionObservation> exposure) {
    double time = exposure.getFirst().timestampSeconds();

    if (time < resetTime) {
      return reject(exposure, "BeforeReset");
    }

    var historical = samplePose(time);

    if (historical.isEmpty()) {
      return reject(exposure, "NoOdometryHistory");
    }

    var decision = Decision.FUSE_ONLY;
    double age = clock.getAsDouble() - time;

    if (age >= 0 && age < VISION_FRESH_SECONDS) {
      decision = confirmation.observe(exposure, historical.get(), disabled.getAsBoolean());
    }

    if (decision.initialize()) {
      initializeFromVision(exposure, decision);
    } else {
      fuseExposure(exposure, decision);
    }

    lastVision = Math.max(lastVision, time);
    log();
    return decision.reason();
  }

  void reset(Pose2d pose) {
    fused.resetPosition(heading, positions, pose);
    odometry.resetPosition(heading, positions, pose);
    resetTime = clock.getAsDouble();
    confirmation.confirm();
    history.clear();
    headingHistory.clear();
    lastVision = Double.NEGATIVE_INFINITY;
  }

  Snapshot current() {
    return new Snapshot(
        fused.getEstimatedPosition(),
        new ChassisVelocities(velocity.vx, velocity.vy, velocity.omega),
        timestamp,
        quality());
  }

  boolean healthy() {
    return healthy;
  }

  boolean precise() {
    // 航向独立和观测新鲜都不能单独证明当前场地位置可信。
    return healthy && confirmation.isConfirmed();
  }

  Optional<Pose2d> samplePose(double time) {
    return sample(history, time);
  }

  Optional<Rotation2d> sampleHeading(double time) {
    return sample(headingHistory, time);
  }

  /** 只靠轮组和陀螺仪积分出的位姿，随快照交给 PoseState 作对照。 */
  Pose2d odometryPose() {
    return odometry.getPose();
  }

  // VISION 表示近期接纳过视觉观测。精确对位看 precise()，健康的里程计也能维持已确认的场地基准。
  private DriveStateSnapshot.Quality quality() {
    if (!healthy) {
      return DriveStateSnapshot.Quality.UNAVAILABLE;
    }
    if (clock.getAsDouble() - lastVision < VISION_FRESH_SECONDS) {
      return DriveStateSnapshot.Quality.VISION;
    }
    if (confirmation.isConfirmed()) {
      return DriveStateSnapshot.Quality.SEEDED;
    }

    return DriveStateSnapshot.Quality.ODOMETRY;
  }

  private void interruptHistory(boolean canRecheck) {
    confirmation.interrupt(canRecheck);
    lastVision = Double.NEGATIVE_INFINITY;
    history.clear();
    headingHistory.clear();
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

      if (!healthy
          || !inputs.sampleValid[s]
          || time <= timestamp
          || time < resetTime
          || time > now + .01) {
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
      fused.updateWithTime(time, heading, positions);
      odometry.update(heading, positions);
      history.addSample(time, fused.getEstimatedPosition());
      headingHistory.addSample(time, fused.getEstimatedPosition().getRotation());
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

  /** 超出历史范围或失联时返回空，由调用方处理。 */
  private <T extends Interpolatable<T>> Optional<T> sample(
      TimeInterpolatableBuffer<T> buffer, double time) {
    var values = buffer.getInternalBuffer();

    if (!healthy || values.isEmpty() || time < values.firstKey() || time > values.lastKey()) {
      return Optional.empty();
    }

    return buffer.getSample(time);
  }

  private String reject(List<VisionObservation> exposure, String reason) {
    for (var observation : exposure) {
      recordDecision(observation.source(), reason);
    }

    return reason;
  }

  private void initializeFromVision(List<VisionObservation> exposure, Decision decision) {
    var seed = decision.confirmedBy();
    reset(seed.pose());
    acceptedVision++;
    recordDecision(seed.source(), decision.reason());
    confirmedByThisCycle = seed.source();

    // 重置已清空历史。其他相机参与了交叉检查，但不能再用重置前的曝光修正新位置。
    for (var observation : exposure) {
      if (observation != seed) {
        String reason = "NoOdometryHistory";

        if (observation.timestampSeconds() < resetTime) {
          reason = "BeforeReset";
        }

        recordDecision(observation.source(), reason);
      }
    }
  }

  private void fuseExposure(List<VisionObservation> exposure, Decision decision) {
    for (var observation : exposure) {
      fuseObservation(observation);
      acceptedVision++;

      if (observation == decision.confirmedBy()) {
        recordDecision(observation.source(), decision.reason());
        confirmedByThisCycle = observation.source();
      } else {
        recordDecision(observation.source(), "Accepted");
      }
    }
  }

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

    // 视觉修正立即反映在 current()。采样历史只在 updateSamples 写入，保留当时的估计。
  }

  /** 融合过程的诊断。位姿本身的状态日志由 PoseState 在收到快照时记录。 */
  private void log() {
    Logger.recordOutput("Drive/FusionParameters", parameters);
    Logger.recordOutput("Drive/RejectedSamples", rejectedSamples);
    Logger.recordOutput("Drive/AcceptedVision", acceptedVision);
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
