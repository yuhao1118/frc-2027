// 机器人和桌面默认读取同一个构建选择，桌面覆盖只影响本次仿真。
// 场地布局、换边和目标由 FieldDefinition 按场地名读取。
package frc.robot.field;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.util.Properties;

public final class FieldConstants {
  private FieldConstants() {}

  public static final String DEFAULT_FIELD;
  public static final String ROBOT_COURSE;

  static {
    var settings = new Properties();

    try (var in = FieldConstants.class.getResourceAsStream("/fields/field.properties")) {
      if (in == null) {
        throw new IllegalStateException("缺少场地选择");
      }

      settings.load(in);
      var world = settings.getProperty("world");

      if (world == null) {
        throw new IllegalStateException("缺少默认场地 world");
      }

      DEFAULT_FIELD = world;
      ROBOT_COURSE = settings.getProperty("robotCourse", "");
    } catch (IOException failure) {
      throw new UncheckedIOException("无法读取默认场地", failure);
    }
  }
}
