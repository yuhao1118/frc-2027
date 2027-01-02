// 车辆检测器每拍交付一组场地中心及其曝光时刻，导航桥接层每拍读取同一份快照。
// 按连续三次单车曝光估算场地速度。视觉决定观测有效期，导航负责预测和净空。
package frc.robot.robotstate;

import frc.robot.lib.vision.ObjectObservation;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Translation2d;

public final class ObstacleState {
  private static final double MAX_FRAME_GAP_SECONDS = .12;
  private static final double MAX_SPEED_METERS_PER_SECOND = 5.5;
  private static final double ASSOCIATION_TOLERANCE_METERS = .05;

  public record Snapshot(double captureTime, List<Translation2d> centers) {
    public static final Snapshot EMPTY = new Snapshot(Double.NaN, List.of());

    public Snapshot {
      centers = List.copyOf(centers);
    }
  }

  private Snapshot previous = Snapshot.EMPTY;
  private Snapshot latest = Snapshot.EMPTY;
  private Translation2d fieldVelocity = Translation2d.ZERO;

  public void accept(ObjectObservation observation) {
    var centers =
        observation.centers().stream().map(p -> p.getTranslation().toTranslation2d()).toList();
    accept(new Snapshot(observation.captureTime(), centers));
  }

  public void accept(Snapshot snapshot) {
    // 同一曝光会连续发布多拍，只在换帧时推进历史。
    if (!snapshot.equals(latest)) {
      fieldVelocity = estimateVelocity(previous, latest, snapshot);
      previous = latest;
      latest = snapshot;
    }
    Logger.recordOutput(
        "RobotState/Obstacles/Centers", snapshot.centers().toArray(Translation2d[]::new));
    Logger.recordOutput("RobotState/Obstacles/CaptureTime", snapshot.captureTime());
  }

  public Snapshot getSnapshot() {
    return latest;
  }

  /** 单车在场地坐标系下的估计速度（m/s）。无法估速时返回零向量。 */
  public Translation2d getFieldVelocity() {
    return fieldVelocity;
  }

  private static Translation2d estimateVelocity(Snapshot first, Snapshot middle, Snapshot last) {
    var firstStep = displacement(first, middle);
    var secondStep = displacement(middle, last);
    // 两段都要可信且大致同向。静止、反向或无效的位移不参与外推。
    if (firstStep.dot(secondStep) <= 0) {
      return Translation2d.ZERO;
    }

    // 按实测帧间隔估速，避免高帧率被固定时长挡住。整段估速不叠加单帧误差余量。
    double span = last.captureTime() - first.captureTime();
    var velocity = firstStep.plus(secondStep).div(span);
    if (velocity.getNorm() > MAX_SPEED_METERS_PER_SECOND) {
      return Translation2d.ZERO;
    }
    return velocity;
  }

  private static Translation2d displacement(Snapshot from, Snapshot to) {
    double dt = to.captureTime() - from.captureTime();
    if (from.centers().size() != 1
        || to.centers().size() != 1
        || !(dt > 0 && dt <= MAX_FRAME_GAP_SECONDS)) {
      return Translation2d.ZERO;
    }
    // 没有车辆 ID，按最高车速和投影误差判断相邻两帧是否可能是同一辆车。
    var delta = to.centers().getFirst().minus(from.centers().getFirst());
    if (delta.getNorm() > MAX_SPEED_METERS_PER_SECOND * dt + ASSOCIATION_TOLERANCE_METERS) {
      return Translation2d.ZERO;
    }
    return delta;
  }
}
