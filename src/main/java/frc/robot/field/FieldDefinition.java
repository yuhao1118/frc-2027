// 选定本队使用的场地版型。训练场和官方场地都从原生 Field 资源加载。
// 机器人和仿真分别持有布局，回放只用这份清单核对日志里的版型。
package frc.robot.field;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.util.Properties;
import java.util.function.Predicate;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;

public enum FieldDefinition {
  PRACTICE("practice-v3"),
  CRESCENDO(Fields.FRC_2024_CRESCENDO),
  REEFSCAPE(Fields.FRC_2025_REEFSCAPE_WELDED),
  REBUILT(Fields.FRC_2026_REBUILT_WELDED);

  private final String world;
  private final String layoutId;
  private final String resource;
  private final Predicate<Field> matchesLayout;

  FieldDefinition(String practiceId) {
    world = "practice";
    layoutId = practiceId;
    resource = "/fieldmap/" + world + "/" + practiceId + ".json";
    matchesLayout = field -> practiceId.equals(field.getName()) && "training".equals(field.season);
  }

  FieldDefinition(Fields source) {
    world = source.season;
    // 枚举名用于日志，JSON 里的可读名称用来区分同年不同围栏版型。
    layoutId = source.name();
    resource = Fields.BASE_RESOURCE_DIR + source.resourceFile;
    matchesLayout =
        field ->
            source.name.equals(field.getName())
                && source.season.equals(field.season)
                && source.length == field.getFieldLength()
                && source.width == field.getFieldWidth();
  }

  public static FieldDefinition selected() {
    var settings = new Properties();
    try (var input = FieldDefinition.class.getResourceAsStream("/fields/field.properties")) {
      if (input == null) {
        throw new IllegalStateException("缺少场地选择 /fields/field.properties");
      }
      settings.load(input);
    } catch (IOException error) {
      throw new UncheckedIOException("无法读取场地选择", error);
    }

    return forWorld(settings.getProperty("world", ""));
  }

  public static FieldDefinition forWorld(String world) {
    for (var definition : values()) {
      if (definition.world.equals(world)) {
        return definition;
      }
    }
    throw new IllegalArgumentException("未知场地 " + world);
  }

  public String world() {
    return world;
  }

  public String layoutId() {
    return layoutId;
  }

  public Field loadField() {
    try {
      return checked(Field.loadFromResource(resource));
    } catch (IOException error) {
      throw new UncheckedIOException(resource, error);
    }
  }

  Field checked(Field field) {
    if (field == null
        || !"frc".equals(field.program)
        || field.getTags().isEmpty()
        || !matchesLayout.test(field)) {
      throw new IllegalArgumentException("场地布局与版型不符 " + layoutId);
    }
    return field;
  }
}
