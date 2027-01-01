// 车辆检测器每拍交付一组场地中心及其曝光时刻，导航桥接层每拍读取同一份快照。
// 这里只保存并记录当前观测。有效期由视觉负责，车身净空由导航负责。
package frc.robot.robotstate;

import frc.robot.lib.vision.ObjectObservation;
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

  private Snapshot latest = Snapshot.EMPTY;

  public void accept(ObjectObservation observation) {
    var centers =
        observation.centers().stream().map(p -> p.getTranslation().toTranslation2d()).toList();
    accept(new Snapshot(observation.captureTime(), centers));
  }

  public void accept(Snapshot snapshot) {
    latest = snapshot;
    Logger.recordOutput(
        "RobotState/Obstacles/Centers", snapshot.centers().toArray(Translation2d[]::new));
    Logger.recordOutput("RobotState/Obstacles/CaptureTime", snapshot.captureTime());
  }

  public Snapshot getSnapshot() {
    return latest;
  }
}
