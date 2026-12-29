// 从构建选择或日志中的场地名确定 WPILib 版型和 Choreo 换边方式。
// 机器人和仿真各自加载 Field。地图校验点只用于开局核对原图。
package frc.robot.field;

import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import java.io.IOException;
import java.io.InputStream;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.util.Properties;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Translation2d;

public final class FieldDefinition {
  private static FieldDefinition selected;
  private final Fields wpilib;

  private FieldDefinition(Fields wpilib) {
    this.wpilib = wpilib;
  }

  public static FieldDefinition selected() {
    if (selected == null) {
      var settings = new Properties();

      try (var input = openResource("/fields/field.properties")) {
        settings.load(input);
      } catch (IOException error) {
        throw new UncheckedIOException(error);
      }

      selected = forWorld(settings.getProperty("world", ""));
    }

    return selected;
  }

  public static FieldDefinition forWorld(String world) {
    return switch (world) {
      case "practice" -> new FieldDefinition(null);
      case "2024" -> new FieldDefinition(Fields.FRC_2024_CRESCENDO);
      case "2025" -> new FieldDefinition(Fields.FRC_2025_REEFSCAPE_WELDED);
      case "2026" -> new FieldDefinition(Fields.FRC_2026_REBUILT_WELDED);
      default -> throw new IllegalArgumentException("未知场地 " + world);
    };
  }

  public boolean practice() {
    return wpilib == null;
  }

  public String world() {
    if (practice()) {
      return "practice";
    }

    return wpilib.season;
  }

  public String layoutId() {
    if (practice()) {
      return FieldAssembly.PRACTICE;
    }

    return wpilib.name();
  }

  /** 模拟相机和机器人定位分别加载，避免共享可变的原生场地。 */
  public Field loadField() {
    if (!practice()) {
      return Field.loadField(wpilib);
    }

    try {
      var field = Field.loadFromResource("/fieldmap/practice/practice-v3.json");
      checkLayout(field);
      return field;
    } catch (IOException error) {
      throw new UncheckedIOException("无法读取练习场布局", error);
    }
  }

  void checkLayout(Field field) {
    require("frc".equals(field.program) && !field.getTags().isEmpty(), "缺少 FRC 场地标签");

    if (practice()) {
      require(
          FieldAssembly.PRACTICE.equals(field.getName()) && "training".equals(field.season),
          "练习场布局与版型不符");
      return;
    }

    require(
        wpilib.name.equals(field.getName())
            && wpilib.season.equals(field.season)
            && wpilib.length == field.getFieldLength()
            && wpilib.width == field.getFieldWidth(),
        "场地布局与版型不符 " + layoutId());
  }

  Flipper flipper(Field field) {
    double length = field.getFieldLength();
    double width = field.getFieldWidth();

    if (wpilib == Fields.FRC_2024_CRESCENDO) {
      return Flipper.mirroredX(length, width);
    }

    return Flipper.rotatedAround(length, width);
  }

  // 部署图和包内原图可能一起放错。用场上已知的走廊和障碍独立核对。
  void checkGrid(FieldGrid map, double node) {
    if (practice()) {
      require(node == .20, "nodeSizeMeters");
      require(
          map.isCellFree(new Translation2d(5, 4)) && map.isCellFree(new Translation2d(9.8, 4)),
          "练习场走廊");
      require(
          !map.isCellFree(new Translation2d(8.25, 4))
              && !map.isCellFree(new Translation2d(11.5, 4))
              && !map.isCellFree(new Translation2d(13.5, 4))
              && !map.isCellFree(new Translation2d(12, 7.15)),
          "练习场障碍");
      return;
    }

    require(node == .30, "nodeSizeMeters");
    require(map.isCellFree(new Translation2d(2.25, 4.05)), "年度场地起点");
    var stage = new Translation2d(3.2, 4.105);
    var reef = new Translation2d(4.49, 4.03);

    switch (wpilib) {
      case FRC_2024_CRESCENDO ->
          require(map.isCellFree(reef) && !map.isCellFree(stage), "2024 场地特征格");
      case FRC_2025_REEFSCAPE_WELDED ->
          require(!map.isCellFree(reef) && !map.isCellFree(stage), "2025 场地特征格");
      case FRC_2026_REBUILT_WELDED ->
          require(
              map.isCellFree(stage) && !map.isCellFree(new Translation2d(4.62, 4.04)),
              "2026 场地特征格");
      default -> throw new IllegalArgumentException("没有校验点 " + layoutId());
    }
  }

  String gridJson() throws IOException {
    try (var input = openResource("/fieldmap/" + world() + "/navgrid.json")) {
      return new String(input.readAllBytes(), StandardCharsets.UTF_8);
    }
  }

  private static InputStream openResource(String path) {
    var input = FieldDefinition.class.getResourceAsStream(path);
    require(input != null, "缺少场地资源 " + path);
    return input;
  }

  static void require(boolean valid, String reason) {
    if (!valid) {
      throw new IllegalArgumentException(reason);
    }
  }
}
