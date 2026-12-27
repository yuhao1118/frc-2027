// 位姿状态：机器人的全局状态之一，只接收 Drive 发布的快照，提供位姿、速度、健康状态和预测。
// 不是机构，不读硬件；融合在 Drive 的位姿估计器里完成，位姿的状态日志在这里发布。
package frc.robot.robotstate;

import frc.robot.subsystems.drive.DriveStateSnapshot;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * 位姿状态：位姿、速度和定位健康状态的唯一读取入口。
 *
 * <p>状态由 Drive 每周期发布一次，这里保存最新一份，提供查询和短时预测，并把位姿的状态日志记录在 {@code RobotState/Pose/} 下。融合过程的诊断日志留在
 * {@code Drive/}。
 */
public final class PoseState {
  /** 预测的最长前瞻时间。 */
  private static final double MAX_PREDICTION_SECONDS = .25;

  /** 最新状态超过这个年龄就不再预测。 */
  private static final double MAX_INPUT_AGE_SECONDS = .1;

  private final DoubleSupplier clock;

  // 尚未收到快照时的读数：位姿与速度为零、不可用；时间戳为负无穷，预测因此返回空。
  private DriveStateSnapshot latest =
      new DriveStateSnapshot(
          Pose2d.ZERO,
          new ChassisVelocities(),
          Double.NEGATIVE_INFINITY,
          false,
          false,
          Pose2d.ZERO,
          DriveStateSnapshot.Quality.UNAVAILABLE);

  public PoseState(DoubleSupplier clock) {
    this.clock = clock;
  }

  /** Drive 每周期发布一次；这是位姿状态唯一的来源。收到后记录位姿的状态日志。 */
  public void accept(DriveStateSnapshot snapshot) {
    latest = snapshot;
    Logger.recordOutput("RobotState/Pose/FusedPose", snapshot.pose());
    Logger.recordOutput("RobotState/Pose/OdometryOnly", snapshot.odometryPose());
    Logger.recordOutput("RobotState/Pose/Quality", snapshot.quality().name());
    Logger.recordOutput("RobotState/Pose/Healthy", snapshot.healthy());
    Logger.recordOutput("RobotState/Pose/Precise", snapshot.precise());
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
    double time = age + horizon;
    var velocity = latest.velocity();
    var twist = new Twist2d(velocity.vx * time, velocity.vy * time, velocity.omega * time);
    var predicted = latest.pose().plus(twist.exp());

    Logger.recordOutput("RobotState/Pose/PredictedPose", predicted);
    Logger.recordOutput("RobotState/Pose/PredictionHorizonSeconds", horizon);
    Logger.recordOutput("RobotState/Pose/PredictionInputAgeSeconds", age);

    return Optional.of(predicted);
  }
}
