// 提供场地标签集合和边界判断，统一使用装配好的原生布局。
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

  /** reef 中心：蓝方直接用常量，红方按共享 Field 场长镜像 X（定位一直蓝坐标）。 */
  public static Translation2d reefCenter(Field field, boolean red) {
    if (red) {
      return new Translation2d(
          field.getFieldLength() - FieldConstants.BLUE_REEF_CENTER.getX(),
          FieldConstants.BLUE_REEF_CENTER.getY());
    }
    return FieldConstants.BLUE_REEF_CENTER;
  }
}
