// 用同一份实体轮廓与标签坐标记录场地图层。只在装配后写出一次，场地本身不依赖日志。
// 预留图层写空数组，切换不同年份时避免显示上一张地图的残留。
package combata.logging;

import java.util.List;
import layout.ArenaLayout;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;

public final class FieldLog {
  private FieldLog() {}

  public static void record(ArenaLayout layout, Field field) {
    Logger.recordOutput("Simulation/Arena/Boundary", layout.boundary());
    Logger.recordOutput(
        "Simulation/Arena/Tags",
        field.getTags().stream().map(t -> t.getPose()).toArray(Pose3d[]::new));
    Logger.recordOutput(
        "Simulation/Arena/TagIds", field.getTags().stream().mapToInt(t -> t.getID()).toArray());
    publish("Solid", layout.solids(), 24);
    publish("Mark", layout.markings(), 12);
    Logger.recordOutput("Simulation/Arena/RampOutline", layout.rampOutline());
    Logger.recordOutput("Simulation/ImpactCar/Pose", new Pose2d[0]);
    Logger.recordOutput("Simulation/ImpactCar/Pose3d", new Pose3d[0]);
    Logger.recordOutput("Simulation/ImpactCar/Bumper", new Translation2d[0]);
  }

  private static void publish(String key, List<Translation2d[]> layers, int size) {
    if (layers.size() > size) {
      throw new IllegalStateException("请同步增加布局预留图层 " + key);
    }

    for (int i = 0; i < size; i++) {
      Translation2d[] layer = new Translation2d[0];

      if (i < layers.size()) {
        layer = layers.get(i);
      }

      Logger.recordOutput("Simulation/Arena/" + key + i, layer);
    }
  }
}
