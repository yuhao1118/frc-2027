// 选定本队使用的场地版型。训练场和官方场地都从原生 Field 资源加载。
// 机器人和仿真分别持有布局，回放只用这份清单核对日志里的版型。
package frc.robot.field;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.util.Properties;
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

  FieldDefinition(String practiceId) {
    world = "practice";
    layoutId = practiceId;
    resource = "/fieldmap/" + world + "/" + practiceId + ".json";
  }

  FieldDefinition(Fields source) {
    world = source.season;
    layoutId = source.name();
    resource = Fields.BASE_RESOURCE_DIR + source.resourceFile;
  }

  public static FieldDefinition selected() {
    var settings = new Properties();
    try (var input = FieldDefinition.class.getResourceAsStream("/fields/field.properties")) {
      if (input == null) {
        throw new IllegalStateException(
            "Missing field selection resource /fields/field.properties");
      }
      settings.load(input);
    } catch (IOException error) {
      throw new UncheckedIOException("Failed to read /fields/field.properties", error);
    }

    return forWorld(settings.getProperty("world", ""));
  }

  public static FieldDefinition forWorld(String world) {
    for (var definition : values()) {
      if (definition.world.equals(world)) {
        return definition;
      }
    }
    throw new IllegalArgumentException("Unknown field: " + world);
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
    if (field == null || !"frc".equals(field.program) || field.getTags().isEmpty()) {
      throw new IllegalArgumentException("Expected an FRC field with AprilTags for " + layoutId);
    }
    return field;
  }
}
