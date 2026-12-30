// 启动时恢复或选定布局，按同一场地选图。坏图保留原因，布局仍可用于定位。
// 真实运行核对部署文件，回放按日志里的本场原图装配同一个原生寻路器。
package frc.robot.field;

import com.google.gson.JsonParseException;
import frc.robot.Constants.Mode;
import io.avaje.jsonb.Jsonb;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.fields.Field;
import org.wpilib.system.Filesystem;

public final class FieldAssembly {
  private static final String FILE = "pathplanner/navgrid.json";
  private final FieldDefinition definition;
  private final Field field;

  FieldAssembly(Startup inputs) {
    definition = inputs.definition;
    field = inputs.field;
  }

  public static FieldAssembly start(Mode mode) {
    var inputs = new Startup();

    if (mode != Mode.REPLAY) {
      inputs.read(FieldDefinition.selected());
    }

    Logger.processInputs("Field", inputs);
    return new FieldAssembly(inputs);
  }

  static final class Startup implements LoggableInputs {
    FieldDefinition definition;
    Field field;
    private String json;

    void read(FieldDefinition selected) {
      definition = selected;
      field = selected.loadField();
      json = field.getJson();
    }

    @Override
    public void toLog(LogTable table) {
      table.put("World", definition.world());
      table.put("LayoutId", definition.layoutId());
      table.put("Definition", json);
    }

    @Override
    public void fromLog(LogTable table) {
      definition = FieldDefinition.forWorld(table.get("World", ""));
      if (!definition.layoutId().equals(table.get("LayoutId", ""))) {
        throw new IllegalArgumentException(
            "Field/LayoutId does not match world " + definition.world());
      }

      // Jsonb 解码不会把原文存回 Field，回放重记时仍用源日志的字符串。
      json = table.get("Definition", "");
      Field decoded;
      try {
        decoded = Jsonb.instance().type(Field.class).fromJson(json);
      } catch (RuntimeException error) {
        throw new IllegalArgumentException("Failed to parse Field/Definition", error);
      }
      field = definition.checked(decoded);
    }
  }

  public FieldNavigationGrid loadGrid(Mode mode) {
    var inputs = new MapInputsAutoLogged();
    Path path = null;

    if (mode != Mode.REPLAY) {
      path = Filesystem.getDeployDirectory().toPath().resolve(FILE);
      Logger.recordOutput("Pathfinding/MapFile", path.toAbsolutePath().toString());
      inputs.read(definition.world(), path);
    }

    Logger.processInputs("Pathfinding/Map", inputs);
    var map = validate(inputs, path);
    Logger.recordOutput("Pathfinding/MapReady", map.ready());
    Logger.recordOutput("Pathfinding/MapError", map.error());

    return map;
  }

  @AutoLog
  public static class MapInputs {
    public String json = "";
    public boolean matched;
    public String readError = "";

    void read(String world, Path path) {
      String resource = "/fieldmap/" + world + "/navgrid.json";
      try (var source = FieldAssembly.class.getResourceAsStream(resource)) {
        json = Files.readString(path);
        if (source == null) {
          readError = "Missing bundled map " + resource;
          return;
        }
        matched = json.equals(new String(source.readAllBytes(), StandardCharsets.UTF_8));
      } catch (IOException failure) {
        readError = failure.toString();
      }
    }
  }

  FieldNavigationGrid validate(MapInputs inputs, Path path) {
    String context = definition.layoutId() + " " + FILE + " ";
    if (!inputs.readError.isEmpty()) {
      return FieldNavigationGrid.unavailable(context + inputs.readError);
    }
    if (!inputs.matched) {
      return FieldNavigationGrid.unavailable(context + "Deployed map does not match bundled map");
    }

    try {
      if (path != null) {
        return FieldNavigationGrid.parse(inputs.json, field, path);
      }
      // GridPathfinder 只接收文件，回放必须使用日志内的原文。
      var temporary = Files.createTempFile("pathplanner-", ".json");
      try {
        Files.writeString(temporary, inputs.json);
        return FieldNavigationGrid.parse(inputs.json, field, temporary);
      } finally {
        Files.deleteIfExists(temporary);
      }
    } catch (JsonParseException | IOException failure) {
      return FieldNavigationGrid.unavailable(context + failure.getMessage());
    }
  }

  public FieldDefinition definition() {
    return definition;
  }

  public Field field() {
    return field;
  }
}
