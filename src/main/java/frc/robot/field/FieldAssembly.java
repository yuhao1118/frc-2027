// 启动时恢复或选定布局，再读取导航地图。地图失败只关闭寻路。
// Choreo 按本场尺寸换边，关闭时恢复原变换。
package frc.robot.field;

import static frc.robot.field.FieldDefinition.require;

import choreo.util.ChoreoAllianceFlipUtil;
import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import frc.robot.Constants.Mode;
import io.avaje.jsonb.Jsonb;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.fields.Field;
import org.wpilib.system.Filesystem;

public final class FieldAssembly implements AutoCloseable {
  public static final String PRACTICE = "practice-v3";
  private static final String FILE = "pathplanner/navgrid.json";
  private final FieldDefinition definition;
  private final Field field;
  private final Flipper previous;

  FieldAssembly(Startup inputs) {
    definition = inputs.definition;
    field = inputs.field;
    previous = ChoreoAllianceFlipUtil.getFlipper();
    ChoreoAllianceFlipUtil.setFlipper(definition.flipper(field));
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
      require(definition.layoutId().equals(table.get("LayoutId", "")), "场地版型不符");
      json = table.get("Definition", "");
      require(json.stripLeading().startsWith("{"), "Field/Definition 缺少原生 Field JSON，请用源日志对应的程序回放");

      // 直接从记录解码，避免回放时读取本机选场和标签文件。
      field = Jsonb.instance().type(Field.class).fromJson(json);
      definition.checkLayout(field);
    }
  }

  public FieldGrid loadGrid(Mode mode) {
    var inputs = new MapInputsAutoLogged();

    if (mode != Mode.REPLAY) {
      var path = Filesystem.getDeployDirectory().toPath().resolve(FILE);
      Logger.recordOutput("Pathfinding/MapFile", path.toAbsolutePath().toString());
      inputs.read(definition, path);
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

    void read(FieldDefinition layout, Path path) {
      try {
        json = Files.readString(path);
        matched = json.equals(layout.gridJson());
      } catch (IOException | RuntimeException failure) {
        readError = failure.toString();
      }
    }
  }

  FieldGrid validate(MapInputs inputs) {
    try {
      require(inputs.readError.isEmpty(), inputs.readError);
      require(inputs.matched, "navgrid identity");
      return FieldGrid.parse(definition, field, inputs.json);
    } catch (RuntimeException failure) {
      return FieldGrid.unavailable(definition.layoutId() + " " + FILE + " " + failure.getMessage());
    }
  }

  public Field field() {
    return field;
  }

  @Override
  public void close() {
    ChoreoAllianceFlipUtil.setFlipper(previous);
  }
}
