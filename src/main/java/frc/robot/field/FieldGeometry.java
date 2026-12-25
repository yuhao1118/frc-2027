// 提供场地标签、边界和线段距离查询，统一使用装配好的原生布局。
// 视觉读取与观测筛选只消费这些几何查询，不另存一份场地模型。
package frc.robot.field;

import java.util.Set;
import java.util.stream.Collectors;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Translation2d;

/** 基于共享布局的场地几何查询，不修改布局或坐标原点。 */
public final class FieldGeometry {
  private FieldGeometry() {}

  public static Set<Integer> tagIds(Field field) {
    return field.getTags().stream().map(tag -> tag.getID()).collect(Collectors.toUnmodifiableSet());
  }

  public static boolean contains(Field field, double x, double y, double margin) {
    return x >= -margin
        && y >= -margin
        && x <= field.getFieldLength() + margin
        && y <= field.getFieldWidth() + margin;
  }

  /** 点到有限线段的最短距离。两端几乎重合时直接用起点，避免除以极小的长度平方。 */
  public static double distanceToSegment(Translation2d point, Translation2d a, Translation2d b) {
    double dx = b.getX() - a.getX();
    double dy = b.getY() - a.getY();
    double lenSq = dx * dx + dy * dy;
    if (lenSq <= 1e-6) {
      return point.getDistance(a);
    }
    double t = ((point.getX() - a.getX()) * dx + (point.getY() - a.getY()) * dy) / lenSq;
    t = Math.clamp(t, 0, 1);
    var closest = new Translation2d(a.getX() + t * dx, a.getY() + t * dy);
    return point.getDistance(closest);
  }
}
