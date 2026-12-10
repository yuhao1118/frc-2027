// 按传感器采样时刻积分里程计，并按曝光时刻融合视觉观测。
// 为控制提供唯一位姿、历史和预测，不融合 Phoenix 内部估计。
package frc.robot.localization;

import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DrivetrainObservation;
import frc.robot.subsystems.vision.VisionObservation;
import java.util.Optional;
import java.util.function.BooleanSupplier;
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

/**
 * 控制位姿的统一来源：当前、历史和预测都从这里查询。只在主线程访问，不读硬件。
 *
 * <p>由 RobotContainer 创建并交给底盘与视觉：两者读取输入时分别送入各自包内定义的 {@link DrivetrainObservation} 和 {@link
 * VisionObservation}，融合在这里完成。
 */
public final class Localization {
  /** 里程计过程噪声在构造时传入；视觉标准差由观测携带，不另设全局倍率。 */
  public record FusionParameters(double odometryXY, double odometryYaw) {
    public static FusionParameters defaults() {
      return new FusionParameters(.02, .01);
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
  private final DoubleSupplier clock;
  private final BooleanSupplier disabled;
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

  public Localization(DriveConfig config, DoubleSupplier clock, BooleanSupplier disabled) {
    this(config, clock, disabled, FusionParameters.defaults());
  }

  public Localization(
      DriveConfig config,
      DoubleSupplier clock,
      BooleanSupplier disabled,
      FusionParameters parameters) {
    this.clock = clock;
    this.disabled = disabled;
    this.parameters = parameters;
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
  public void addDrivetrainObservation(DrivetrainObservation observation) {
    velocity = observation.velocity();
    healthy = observation.connected() && observation.odometryValid() && !observation.deviceReset();
    double now = clock.getAsDouble();
    if (consistentBatchShape(observation)) {
      updateSamples(observation, now);
    } else {
      // 各样本数组长度应该一致：真实和仿真 IO 保证这一点，回放日志不一定，这里直接判为不可用。
      healthy = false;
      rejectedSamples++;
    }

    // 超过 100 ms 没有新采样就判为失联，停车而不是向前推算。
    healthy &= now - timestamp >= -.01 && now - timestamp < .1;
    if (!healthy) {
      history.clear();
      headingHistory.clear();
    }
    log();
  }

  /** 各样本数组长度应该一致；这是真实和仿真 IO 的保证，回放日志不一定满足。 */
  private static boolean consistentBatchShape(DrivetrainObservation observation) {
    int n = observation.sampleTimestamps().length;
    return observation.sampleYawRadians().length == n
        && observation.sampleValid().length == n
        && observation.sampleDistancesMeters().length == n * 4
        && observation.sampleAnglesRadians().length == n * 4;
  }

  private void updateSamples(DrivetrainObservation observation, double now) {
    for (int s = 0; s < observation.sampleTimestamps().length; s++) {
      double time = observation.sampleTimestamps()[s];
      if (!healthy
          || !observation.sampleValid()[s]
          || time <= timestamp
          || time < resetTime
          || time > now + .01) {
        rejectedSamples++;
        continue;
      }

      // sampleValid 已在 IO 层判定过数据质量，这里只处理时间对齐。
      positions = moduleSample(observation, s);
      heading = new Rotation2d(observation.sampleYawRadians()[s]);
      timestamp = time;
      fused.updateWithTime(time, heading, positions);
      odometry.update(heading, positions);
      history.addSample(time, fused.getEstimatedPosition());
      headingHistory.addSample(time, fused.getEstimatedPosition().getRotation());
    }
  }

  private static SwerveModulePosition[] moduleSample(DrivetrainObservation observation, int index) {
    var sample = new SwerveModulePosition[4];
    for (int module = 0; module < 4; module++) {
      int k = index * 4 + module;
      sample[module] =
          new SwerveModulePosition(
              observation.sampleDistancesMeters()[k],
              new Rotation2d(observation.sampleAnglesRadians()[k]));
    }
    return sample;
  }

  /** 送入一条合格的视觉观测并按曝光时刻融合；返回接受结果或拒绝原因。 */
  public String addVisionObservation(VisionObservation observation) {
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

    // 首次多标签观测用来初始化位姿，其余合格观测更新当前估计。
    boolean bootstrap = canInitialize(observation);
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

  /** 帧质量与逐相机顺序由 Vision 筛选；这里保留定位 reset 时间边界。 */
  private String observationRejection(VisionObservation observation) {
    double time = observation.timestampSeconds();
    if (time < resetTime) {
      return "BeforeReset";
    }
    return "";
  }

  private boolean canInitialize(VisionObservation observation) {
    return !seeded && disabled.getAsBoolean() && observation.suitableForInitialization();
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

  /** 超出历史范围或失联时返回空，由调用方处理。 */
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
    // 按当前速度做短时位姿预测，结果不写回估计器。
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
