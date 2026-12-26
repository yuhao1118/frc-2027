// 存放场地尺寸、布局来源和公共目标点位，供视觉、命令与 OpMode 共用。
// 点位采用固定蓝方场地坐标，联盟变换由 FieldTransforms 处理；默认场地与部署清单共用选择。
package frc.robot.field;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.util.Properties;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** A/B 共用场地常量；蓝方固定坐标，红方由 FieldTransforms 换边。 */
public final class FieldConstants {
  private FieldConstants() {}

  public static final String DEFAULT_FIELD = defaultField();

  private static String defaultField() {
    var settings = new Properties();
    try (var in = FieldConstants.class.getResourceAsStream("/fields/field.properties")) {
      if (in == null) throw new IllegalStateException("缺少场地选择");
      settings.load(in);
      var world = settings.getProperty("world");
      if (!"practice".equals(world)) Season.forWorld(world);
      return world;
    } catch (IOException failure) {
      throw new UncheckedIOException("无法读取默认场地", failure);
    }
  }

  // 驾驶对位练习点；红方由 FieldTransforms 换边得到。
  public static final double PRACTICE_APPROACH_METERS = 0.60;
  public static final Pose2d ALIGN_PRACTICE_POSE = new Pose2d(3, 3, Rotation2d.ZERO);
}
