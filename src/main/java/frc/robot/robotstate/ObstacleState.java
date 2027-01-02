// 车辆检测器每拍交付一组场地中心及其曝光时刻，导航桥接层每拍读取同一份快照。
// 只用连续三次单车曝光估计运动。视觉决定观测有效期，导航负责车身净空。
package frc.robot.robotstate;

import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Translation2d;

public final class ObstacleState {
  public record Snapshot(double captureTime, List<Translation2d> centers) {
    public static final Snapshot EMPTY = new Snapshot(Double.NaN, List.of());

    public Snapshot {
      centers = List.copyOf(centers);
    }
  }

  private Snapshot previous = Snapshot.EMPTY;
  private Translation2d predictedDisplacement = Translation2d.ZERO;
  private Snapshot latest = Snapshot.EMPTY;

  public void accept(Snapshot snapshot) {
    // 同一曝光会连续发布多拍，只在换帧时推进历史。
    if (!snapshot.equals(latest)) {
      predictedDisplacement = predictDisplacement(previous, latest, snapshot);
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

  /** 从曝光时刻向前预测 100 ms。重复读取同一帧不会把终点继续往前推。 */
  public Translation2d getPredictedDisplacement() {
    return predictedDisplacement;
  }

  private static Translation2d predictDisplacement(Snapshot first, Snapshot middle, Snapshot last) {
    var firstStep = displacement(first, middle);
    var secondStep = displacement(middle, last);
    double span = last.captureTime() - first.captureTime();
    // 两段都要可信且大致同向。静止、反向或无效的位移不参与外推。
    if (span < .08 || firstStep.dot(secondStep) <= 0) {
      return Translation2d.ZERO;
    }

    var velocity = firstStep.plus(secondStep).div(span);
    return velocity.times(.10);
  }

  private static Translation2d displacement(Snapshot from, Snapshot to) {
    double dt = to.captureTime() - from.captureTime();
    if (from.centers().size() != 1 || to.centers().size() != 1 || !(dt > 0 && dt <= .12)) {
      return Translation2d.ZERO;
    }
    // 没有车辆 ID，跳变超过 5.5 m/s 加 5 cm 误差余量时不关联。
    var delta = to.centers().getFirst().minus(from.centers().getFirst());
    if (delta.getNorm() > 5.5 * dt + .05) {
      return Translation2d.ZERO;
    }
    return delta;
  }
}
