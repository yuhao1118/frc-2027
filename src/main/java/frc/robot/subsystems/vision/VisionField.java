// 读取场地边界与标签位置，供帧筛选及观测偏差判断使用。
// 使用标准场地 JSON，练习场布局不代表正式赛季场地。
package frc.robot.subsystems.vision;

import java.io.IOException;
import java.nio.file.Path;
import java.util.HashSet;
import java.util.Set;
import org.wpilib.fields.Field;

/** 读取标准场地/标签 JSON，也用于配置 Limelight 的场地图。 */
public record VisionField(double length, double width, Set<Integer> tagIds) {
  public VisionField {
    tagIds = Set.copyOf(tagIds);
    if (!Double.isFinite(length)
        || !Double.isFinite(width)
        || length <= 0
        || width <= 0
        || tagIds.isEmpty()
        || tagIds.stream().anyMatch(id -> id <= 0)) {
      throw new IllegalArgumentException("Field dimensions and tag IDs must be configured");
    }
  }

  public static VisionField load(Path path) throws IOException {
    return fromField(Field.loadFromFile(path));
  }

  public static VisionField fromField(Field field) {
    Set<Integer> ids = new HashSet<>();
    for (var tag : field.getTags()) {
      ids.add(tag.getID());
    }
    return new VisionField(field.getFieldLength(), field.getFieldWidth(), ids);
  }
}
