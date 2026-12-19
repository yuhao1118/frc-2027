// 底盘的位姿估计器：按传感器采样时刻积分里程计，并按曝光时刻融合视觉观测。
// 由 Drive 创建并在主线程使用，提供当前和历史位姿，不融合 Phoenix 内部估计。
package frc.robot.subsystems.drive;

import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import frc.robot.subsystems.vision.VisionObservation;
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

  private enum FieldReference {
    UNKNOWN,
    ESTABLISHED,
    INTERRUPTED
  }

  // 复核比较同一曝光时刻的位姿。赛前练习阈值，实车须复测。
  private static final double VISION_FRESH_SECONDS = .5;
  private static final double RECHECK_DISTANCE_METERS = .10;
  private static final double RECHECK_ANGLE_RADIANS = Math.toRadians(5);
  private static final double ODOMETRY_TIMEOUT_SECONDS = .1;
  private static final double MAX_RECHECK_GAP_SECONDS = .5;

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
  private FieldReference reference = FieldReference.UNKNOWN;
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

  private void interruptHistory(boolean canRecheck) {
    if (!canRecheck) {
      reference = FieldReference.UNKNOWN;
    } else if (reference == FieldReference.ESTABLISHED) {
      reference = FieldReference.INTERRUPTED;
    }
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

  /** 送入一条合格的视觉观测并按曝光时刻融合；返回接受结果或拒绝原因。 */
  String addVisionObservation(VisionObservation observation) {
    double time = observation.timestampSeconds();
    String rejection = observationRejection(observation);
    if (!rejection.isEmpty()) {
      return decision(observation.source(), rejection);
    }

    // 视觉按曝光时刻融合，需要该时刻的历史估计；超出历史范围则无法应用该观测。
    var historical = samplePose(time);
    if (historical.isEmpty()) {
      return decision(observation.source(), "NoOdometryHistory");
    }

    boolean freshMultiTag =
        observation.suitableForInitialization()
            && clock.getAsDouble() - time < VISION_FRESH_SECONDS;
    String acceptance = "Accepted";
    if (freshMultiTag && reference != FieldReference.ESTABLISHED && disabled.getAsBoolean()) {
      reset(observation.pose());
      acceptance = "InitialMultiTagSeed";
    } else {
      // 在融合前复核。即使通过，运行中也只做加权修正，不跳到相机给出的位置。
      if (freshMultiTag
          && reference == FieldReference.INTERRUPTED
          && agreesWithHistory(historical.get(), observation.pose())) {
        reference = FieldReference.ESTABLISHED;
        acceptance = "MultiTagReconfirmed";
      }
      fuseObservation(observation);
    }
    lastVision = time;
    acceptedVision++;
    log();
    return decision(observation.source(), acceptance);
  }

  /** 帧质量与逐相机顺序由 Vision 筛选；这里保留定位 reset 时间边界。 */
  private String observationRejection(VisionObservation observation) {
    double time = observation.timestampSeconds();
    if (time < resetTime) {
      return "BeforeReset";
    }
    return "";
  }

  private static boolean agreesWithHistory(Pose2d estimated, Pose2d measured) {
    double distance = measured.getTranslation().getDistance(estimated.getTranslation());
    double angle = measured.getRotation().minus(estimated.getRotation()).getRadians();
    return distance <= RECHECK_DISTANCE_METERS && Math.abs(angle) <= RECHECK_ANGLE_RADIANS;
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

    // 不回填历史缓冲：history/headingHistory 由 updateSamples 每采样 O(1) 追加，记录的是
    // 处理时刻位姿（含此前已应用的视觉修正）。addVisionMeasurement 后不再逐点重同步——
    // 历史查询返回处理时刻位姿，与 254/6766 一致。
    // current() 仍走 fused.getEstimatedPosition()，反映最新视觉修正。
  }

  void reset(Pose2d pose) {
    fused.resetPosition(heading, positions, pose);
    odometry.resetPosition(heading, positions, pose);
    resetTime = clock.getAsDouble();
    history.clear();
    headingHistory.clear();
    lastVision = Double.NEGATIVE_INFINITY;
    reference = FieldReference.ESTABLISHED;
  }

  Snapshot current() {
    return new Snapshot(
        fused.getEstimatedPosition(),
        new ChassisVelocities(velocity.vx, velocity.vy, velocity.omega),
        timestamp,
        quality());
  }

  private DriveStateSnapshot.Quality quality() {
    if (!healthy) {
      return DriveStateSnapshot.Quality.UNAVAILABLE;
    }
    if (clock.getAsDouble() - lastVision < VISION_FRESH_SECONDS) {
      return DriveStateSnapshot.Quality.VISION;
    }
    if (reference == FieldReference.ESTABLISHED) {
      return DriveStateSnapshot.Quality.SEEDED;
    }
    return DriveStateSnapshot.Quality.ODOMETRY;
  }

  boolean healthy() {
    return healthy;
  }

  boolean precise() {
    // 航向独立和观测新鲜都不能单独证明当前场地位置可信。
    return healthy && reference == FieldReference.ESTABLISHED;
  }

  Optional<Pose2d> samplePose(double time) {
    return sample(history, time);
  }

  Optional<Rotation2d> sampleHeading(double time) {
    return sample(headingHistory, time);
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

  /** 只靠轮组和陀螺仪积分出的位姿，随快照交给 PoseState 作对照。 */
  Pose2d odometryPose() {
    return odometry.getPose();
  }

  /** 融合过程的诊断。位姿本身的状态日志由 PoseState 在收到快照时记录。 */
  private void log() {
    Logger.recordOutput("Drive/FusionParameters", parameters);
    Logger.recordOutput("Drive/RejectedSamples", rejectedSamples);
    Logger.recordOutput("Drive/AcceptedVision", acceptedVision);
  }

  private String decision(String source, String reason) {
    Logger.recordOutput("Drive/Vision/" + source + "/Decision", reason);
    return reason;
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
