// 按传感器采样时刻积分里程计，并按曝光时刻融合视觉观测。
// 为控制提供唯一位姿、历史和预测，不融合 Phoenix 内部估计。
package frc.robot.localization;

import frc.robot.config.RobotProfile;
import frc.robot.subsystems.drive.DriveIO.DriveIOInputs;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.interpolation.Interpolatable;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.*;
import org.wpilib.math.linalg.VecBuilder;

/** 控制位姿的唯一权威：当前、历史与预测都从这里查询。仅主线程访问，不读硬件。 */
public final class Localization {
  /** 融合增益由 Drive 装配时注入，回放可用不同倍率重算。 */
  public record FusionParameters(double odometryXY, double odometryYaw, double visionScale) {
    public static FusionParameters defaults() {
      return new FusionParameters(.08, .04, 1);
    }
  }

  public enum Quality {
    UNAVAILABLE,
    ODOMETRY,
    SEEDED,
    VISION
  }

  public record Snapshot(
      Pose2d pose, ChassisVelocities velocity, double timestamp, Quality quality) {}

  public record Prediction(Pose2d pose, double horizon, double inputAge) {}

  private final SwerveDrivePoseEstimator fused;
  private final SwerveDriveOdometry odometry;
  private final TimeInterpolatableBuffer<Pose2d> history =
      TimeInterpolatableBuffer.createBuffer(1.5);
  private final TimeInterpolatableBuffer<Rotation2d> headingHistory =
      TimeInterpolatableBuffer.createBuffer(1.5);
  private final HashMap<String, Double> lastCamera = new HashMap<>();
  private final DoubleSupplier clock;
  private final FusionParameters parameters;
  private SwerveModulePosition[] positions = zeroPositions();
  private Rotation2d heading = Rotation2d.ZERO;
  private ChassisVelocities velocity = new ChassisVelocities();
  private double timestamp = Double.NEGATIVE_INFINITY;
  private double resetTime = Double.NEGATIVE_INFINITY;
  private double lastVision = Double.NEGATIVE_INFINITY;
  private boolean healthy;
  private boolean seeded;
  private int rejectedSamples;
  private int acceptedVision;

  public Localization(RobotProfile profile, DoubleSupplier clock) {
    this(profile, clock, FusionParameters.defaults());
  }

  public Localization(RobotProfile profile, DoubleSupplier clock, FusionParameters parameters) {
    this.clock = clock;
    this.parameters = parameters;
    var kinematics = new SwerveDriveKinematics(profile.drive().moduleTranslations());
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

  public void update(DriveIOInputs inputs) {
    velocity = inputs.velocity;
    healthy = inputs.connected && inputs.odometryValid && !inputs.deviceReset;
    double now = clock.getAsDouble();
    if (consistentBatchShape(inputs)) {
      updateSamples(inputs, now);
    } else {
      // 批次形状是 IO 契约：真实/仿真 IO 保证一致，回放日志可能畸形，此处 fail-closed。
      healthy = false;
      rejectedSamples++;
    }

    // 输入时效：超过 100 ms 没有可用采样就判为失联，停止输出而不是外推。
    healthy &= now - timestamp >= -.01 && now - timestamp < .1;
    if (!healthy) {
      history.clear();
      headingHistory.clear();
    }
    log();
  }

  /** 各样本数组长度必须一致；这是 IO 边界构造保证，回放日志未必满足。 */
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

      // sampleValid 已由 IO 边界折叠全部数据质量；此处只负责时间对齐语义。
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

  public String observe(VisionObservation observation, boolean disabled) {
    double time = observation.timestampSeconds();
    String rejection = observationRejection(observation);
    if (!rejection.isEmpty()) {
      return decision(observation.source(), rejection);
    }

    // 残差必须与曝光时刻的估计比较，避免相机延迟造成假离群。
    var historical = samplePose(time);
    if (historical.isEmpty()) {
      return decision(observation.source(), "NoOdometryHistory");
    }
    if (Math.abs(velocity.omega) > 6) {
      return decision(observation.source(), "FastRotation");
    }
    boolean bootstrap = canInitialize(observation, disabled);
    String outlier = outlierRejection(observation, historical.get(), bootstrap);
    if (!outlier.isEmpty()) {
      return decision(observation.source(), outlier);
    }

    // 可初始化的多标签观测用于播种，其余合格观测更新现有估计。
    String acceptance = "Accepted";
    if (bootstrap) {
      reset(observation.pose());
      acceptance = "InitialMultiTagSeed";
    } else {
      fuseObservation(observation);
    }
    seeded |= observation.hasHeading();
    lastVision = time;
    acceptedVision++;
    log();
    return decision(observation.source(), acceptance);
  }

  /** 帧质量已在 Vision 边界筛过；这里只保留时间对齐与来源顺序语义。 */
  private String observationRejection(VisionObservation observation) {
    double time = observation.timestampSeconds();
    if (time <= lastCamera.getOrDefault(observation.source(), Double.NEGATIVE_INFINITY)) {
      return "OutOfOrder";
    }
    lastCamera.put(observation.source(), time);
    if (time < resetTime) {
      return "BeforeReset";
    }
    if (clock.getAsDouble() - time > .4) {
      return "Stale";
    }
    return "";
  }

  private boolean canInitialize(VisionObservation observation, boolean disabled) {
    return !seeded
        && disabled
        && observation.hasHeading()
        && observation.suitableForInitialization()
        && Math.abs(velocity.omega) < .2
        && Math.hypot(velocity.vx, velocity.vy) < .1;
  }

  private String outlierRejection(
      VisionObservation observation, Pose2d historical, boolean bootstrap) {
    double residual = historical.getTranslation().getDistance(observation.pose().getTranslation());
    Logger.recordOutput(
        "Localization/Vision/" + observation.source() + "/ResidualMeters", residual);
    if (!bootstrap && residual > Math.max(.5, 4 * observation.xyStdDev())) {
      return "TranslationOutlier";
    }
    if (!bootstrap
        && observation.hasHeading()
        && Math.abs(observation.pose().getRotation().minus(historical.getRotation()).getRadians())
            > Math.PI / 4) {
      return "HeadingOutlier";
    }
    return "";
  }

  private void fuseObservation(VisionObservation observation) {
    // IMU 辅助求解的视觉航向与陀螺仪相关，只融合平移。
    double yawStdDev = 1e6;
    if (observation.hasHeading()) {
      yawStdDev = observation.yawStdDev() * parameters.visionScale();
    }
    fused.addVisionMeasurement(
        observation.pose(),
        observation.timestampSeconds(),
        VecBuilder.fill(
            observation.xyStdDev() * parameters.visionScale(),
            observation.xyStdDev() * parameters.visionScale(),
            yawStdDev));

    // 估计器修正后回填历史缓冲，历史查询才能反映视觉修正。
    var historyTimes = new ArrayList<>(history.getInternalBuffer().keySet());
    for (double t : historyTimes) {
      fused
          .sampleAt(t)
          .ifPresent(
              p -> {
                history.addSample(t, p);
                headingHistory.addSample(t, p.getRotation());
              });
    }
  }

  public void reset(Pose2d pose) {
    fused.resetPosition(heading, positions, pose);
    odometry.resetPosition(heading, positions, pose);
    resetTime = clock.getAsDouble();
    history.clear();
    headingHistory.clear();
    lastVision = Double.NEGATIVE_INFINITY;
    seeded = true;
  }

  public Snapshot current() {
    return new Snapshot(
        fused.getEstimatedPosition(),
        new ChassisVelocities(velocity.vx, velocity.vy, velocity.omega),
        timestamp,
        quality());
  }

  private Quality quality() {
    if (!healthy) {
      return Quality.UNAVAILABLE;
    }
    if (clock.getAsDouble() - lastVision < .5) {
      return Quality.VISION;
    }
    if (seeded) {
      return Quality.SEEDED;
    }
    return Quality.ODOMETRY;
  }

  public boolean healthy() {
    return healthy;
  }

  public boolean precise() {
    return healthy && (seeded || clock.getAsDouble() - lastVision < .5);
  }

  public Optional<Pose2d> samplePose(double time) {
    return sample(history, time);
  }

  public Optional<Rotation2d> sampleHeading(double time) {
    return sample(headingHistory, time);
  }

  /** 历史越界或失联返回缺值，由调用方决定降级行为。 */
  private <T extends Interpolatable<T>> Optional<T> sample(
      TimeInterpolatableBuffer<T> buffer, double time) {
    var values = buffer.getInternalBuffer();
    if (!healthy || values.isEmpty() || time < values.firstKey() || time > values.lastKey()) {
      return Optional.empty();
    }
    return buffer.getSample(time);
  }

  public Optional<Prediction> predict(double horizon) {
    double age = clock.getAsDouble() - timestamp;
    if (!healthy || horizon < 0 || horizon > .25 || age > .1) {
      return Optional.empty();
    }
    // 恒定速度的 SE(2) 短时外推；预测不写回估计器。
    var prediction =
        new Prediction(
            current()
                .pose()
                .plus(
                    new Twist2d(
                            velocity.vx * horizon, velocity.vy * horizon, velocity.omega * horizon)
                        .exp()),
            horizon,
            age);
    Logger.recordOutput("Localization/PredictedPose", prediction.pose());
    Logger.recordOutput("Localization/PredictionHorizonSeconds", horizon);
    Logger.recordOutput("Localization/PredictionInputAgeSeconds", age);
    return Optional.of(prediction);
  }

  public Pose2d odometryPose() {
    return odometry.getPose();
  }

  private void log() {
    Logger.recordOutput("Localization/FusionParameters", parameters);
    Logger.recordOutput("Localization/FusedPose", current().pose());
    Logger.recordOutput("Localization/OdometryOnly", odometryPose());
    Logger.recordOutput("Localization/Quality", current().quality().name());
    Logger.recordOutput("Localization/RejectedSamples", rejectedSamples);
    Logger.recordOutput("Localization/AcceptedVision", acceptedVision);
  }

  private String decision(String source, String reason) {
    Logger.recordOutput("Localization/Vision/" + source + "/Decision", reason);
    return reason;
  }

  public static SwerveModulePosition[] zeroPositions() {
    return new SwerveModulePosition[] {
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition(),
      new SwerveModulePosition()
    };
  }
}
