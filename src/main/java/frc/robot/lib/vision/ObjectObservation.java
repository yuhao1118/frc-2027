// 同一次曝光投影出的场地中心。空组表示当前没有可用观测。
// 镜头独立发布，如何使用这组位置由接收方决定。
package frc.robot.lib.vision;

import java.util.List;
import org.wpilib.math.geometry.Translation2d;

public record ObjectObservation(double captureTime, List<Translation2d> centers) {
  public static final ObjectObservation EMPTY = new ObjectObservation(Double.NaN, List.of());

  public ObjectObservation {
    centers = List.copyOf(centers);
  }
}
