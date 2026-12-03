// 提供场地标签集合和边界判断，统一使用装配好的原生布局。
// 视觉读取与观测筛选只消费这些几何查询，不另存一份场地模型。
package frc.robot.field;

import java.util.Set;
import java.util.stream.Collectors;
import org.wpilib.fields.Field;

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
}
