// 启动时恢复或选定布局，按同一场地选图。坏图保留原因，布局仍可用于定位。
// Choreo 按本场尺寸换边，关闭时恢复原变换。
package frc.robot.field;

import choreo.util.ChoreoAllianceFlipUtil;
import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import com.google.gson.JsonParseException;
import frc.robot.Constants.Mode;
import frc.robot.pathplanning.input.NavigationGrid;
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
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Filesystem;

public final class FieldAssembly implements AutoCloseable {
  private static final String FILE = "pathplanner/navgrid.json";
  private final FieldDefinition definition;
  private final Field field;
  private final Flipper previous;

  FieldAssembly(Startup inputs) {
    definition = inputs.definition;
    field = inputs.field;
    double length = field.getFieldLength();
    double width = field.getFieldWidth();
    previous = ChoreoAllianceFlipUtil.getFlipper();
    var flipper =
        switch (definition) {
          case CRESCENDO -> Flipper.mirroredX(length, width);
          default -> Flipper.rotatedAround(length, width);
        };
    ChoreoAllianceFlipUtil.setFlipper(flipper);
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
        throw new IllegalArgumentException("Field/LayoutId 与场地不符 " + definition.world());
      }

      // Jsonb 解码不会把原文存回 Field，回放重记时仍用源日志的字符串。
      json = table.get("Definition", "");
      Field decoded;
      try {
        decoded = Jsonb.instance().type(Field.class).fromJson(json);
      } catch (RuntimeException error) {
        throw new IllegalArgumentException("Field/Definition 无法解析", error);
      }
      field = definition.checked(decoded);
    }
  }

  public NavigationGrid loadGrid(Mode mode) {
    var inputs = new MapInputsAutoLogged();

    if (mode != Mode.REPLAY) {
      var path = Filesystem.getDeployDirectory().toPath().resolve(FILE);
      Logger.recordOutput("Pathfinding/MapFile", path.toAbsolutePath().toString());
      inputs.read(definition.world(), path);
    }

    Logger.processInputs("Pathfinding/Map", inputs);
    var map = validate(inputs);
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
          readError = "缺少包内原图 " + resource;
          return;
        }
        matched = json.equals(new String(source.readAllBytes(), StandardCharsets.UTF_8));
      } catch (IOException failure) {
        readError = failure.toString();
      }
    }
  }

  NavigationGrid validate(MapInputs inputs) {
    String context = definition.layoutId() + " " + FILE + " ";
    if (!inputs.readError.isEmpty()) {
      return NavigationGrid.unavailable(context + inputs.readError);
    }
    if (!inputs.matched) {
      return NavigationGrid.unavailable(context + "部署图与原图不符");
    }

    try {
      return NavigationGrid.parse(
          inputs.json, field.getFieldLength(), field.getFieldWidth(), Translation2d.ZERO);
    } catch (JsonParseException failure) {
      return NavigationGrid.unavailable(context + failure.getMessage());
    }
  }

  public FieldDefinition definition() {
    return definition;
  }

  public Field field() {
    return field;
  }

  @Override
  public void close() {
    ChoreoAllianceFlipUtil.setFlipper(previous);
  }
}
