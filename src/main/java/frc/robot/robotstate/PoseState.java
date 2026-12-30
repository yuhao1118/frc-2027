// 位姿状态：机器人的全局状态之一，只接收 Drive 发布的快照，提供位姿、速度、健康状态和预测。
// 不是机构，不读硬件；融合在 Drive 的位姿估计器里完成，位姿的状态日志在这里发布。
package frc.robot.robotstate;

import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * 位姿状态：位姿、速度和定位健康状态的唯一读取入口。
 *
 * <p>状态由 Drive 每周期发布一次，这里保存最新一份，提供查询和短时预测，并把位姿的状态日志记录在 {@code RobotState/Pose/} 下。融合过程的诊断日志留在
 * {@code Drive/}。
 */
public final class PoseState {
  public enum Quality {
    UNAVAILABLE,
    ODOMETRY,
    SEEDED,
    VISION
  }

  /** 最新轮组采样时刻和车体速度随融合结果一次交付。近期有视觉不代表已取得精定位许可。 */
  public record Snapshot(
      Pose2d pose,
      ChassisVelocities velocity,
      double timestamp,
      boolean healthy,
      boolean precise,
      Pose2d odometryPose,
      Quality quality) {}

  /** 预测的最长前瞻时间。 */
  private static final double MAX_PREDICTION_SECONDS = .25;

  /** 最新状态超过这个年龄就不再预测。 */
  private static final double MAX_INPUT_AGE_SECONDS = .1;

  private final DoubleSupplier clock;
  private DoubleFunction<Optional<Pose2d>> history = time -> Optional.empty();

  // 尚未收到快照时的读数：位姿与速度为零、不可用；时间戳为负无穷，预测因此返回空。
  private Snapshot latest =
      new Snapshot(
          Pose2d.ZERO,
          new ChassisVelocities(),
          Double.NEGATIVE_INFINITY,
          false,
          false,
          Pose2d.ZERO,
          Quality.UNAVAILABLE);

  public PoseState(DoubleSupplier clock) {
    this.clock = clock;
  }

  /** Drive 每周期发布一次；这是位姿状态唯一的来源。收到后记录位姿的状态日志。 */
  public void accept(Snapshot snapshot) {
    accept(snapshot, time -> Optional.empty());
  }

  public void accept(Snapshot snapshot, DoubleFunction<Optional<Pose2d>> history) {
    this.history = history;
    latest = snapshot;
    Logger.recordOutput("RobotState/Pose/FusedPose", snapshot.pose());
    Logger.recordOutput("RobotState/Pose/OdometryOnly", snapshot.odometryPose());
    Logger.recordOutput("RobotState/Pose/Quality", snapshot.quality().name());
    Logger.recordOutput("RobotState/Pose/Healthy", snapshot.healthy());
    Logger.recordOutput("RobotState/Pose/Precise", snapshot.precise());
  }

  /** 曝光时间限于本次已发布的历史，不外推，也不跨越位姿重置。 */
  public Optional<Pose2d> getPoseAt(double captureTime) {
    if (!Double.isFinite(captureTime) || captureTime > latest.timestamp()) {
      return Optional.empty();
    }
    return history.apply(captureTime);
  }

  public Pose2d getPose() {
    return latest.pose();
  }

  public Rotation2d getRotation() {
    return latest.pose().getRotation();
  }

  public ChassisVelocities getVelocity() {
    return latest.velocity();
  }

  /** 位姿估计可用：设备已连接，轮组采样新鲜且有效。 */
  public boolean healthy() {
    return latest.healthy();
  }

  /** 精确对位许可要求里程计健康且已建立场地基准，不能只凭近期的视觉帧放行。 */
  public boolean precise() {
    return latest.precise();
  }

  /** 预测“当前时刻 + 前瞻时间”的位姿：按最新速度做恒定速度积分，输入年龄计入外推时间。 结果不写回状态；不可用、前瞻越界或输入过期时返回空。 */
  public Optional<Pose2d> predict(double horizon) {
    double age = clock.getAsDouble() - latest.timestamp();

    if (!latest.healthy()
        || horizon < 0
        || horizon > MAX_PREDICTION_SECONDS
        || age > MAX_INPUT_AGE_SECONDS) {
      return Optional.empty();
    }

    // 从最新采样时刻外推到“当前时刻 + 前瞻时间”。
    var motion = latest.velocity().toTwist2d(age + horizon);
    var predicted = latest.pose().plus(motion.exp());

    Logger.recordOutput("RobotState/Pose/PredictedPose", predicted);
    Logger.recordOutput("RobotState/Pose/PredictionHorizonSeconds", horizon);
    Logger.recordOutput("RobotState/Pose/PredictionInputAgeSeconds", age);

    return Optional.of(predicted);
  }
}
