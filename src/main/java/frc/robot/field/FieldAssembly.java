// 启动时恢复或选定布局，再读取导航地图。地图失败只关闭寻路。
// Choreo 按本场尺寸换边，关闭时恢复原变换。
package frc.robot.field;

import static frc.robot.field.FieldDefinition.require;

import choreo.util.ChoreoAllianceFlipUtil;
import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import frc.robot.Constants.Mode;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Optional;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Filesystem;

public final class FieldAssembly implements AutoCloseable {
  public static final String PRACTICE = "practice-v3";
  private static final String FILE = "pathplanner/navgrid.json";
  private final FieldDefinition definition;
  private final Field field;
  private final Flipper previous;

  FieldAssembly(FieldDefinition definition) {
    this.definition = definition;
    field = definition.loadField();
    previous = ChoreoAllianceFlipUtil.getFlipper();
    ChoreoAllianceFlipUtil.setFlipper(definition.flipper(field));
  }

  public static FieldAssembly start(Mode mode) {
    var inputs = new Startup();

    if (mode != Mode.REPLAY) {
      inputs.definition = FieldDefinition.selected();
    }

    Logger.processInputs("Field", inputs);
    return new FieldAssembly(inputs.definition);
  }

  static final class Startup implements LoggableInputs {
    FieldDefinition definition;

    @Override
    public void toLog(LogTable table) {
      table.put("World", definition.world());
      table.put("LayoutId", definition.layoutId());
      table.put("Definition", definition.source());
    }

    @Override
    public void fromLog(LogTable table) {
      definition = new FieldDefinition(table.get("World", ""), table.get("Definition", ""));
      require(definition.layoutId().equals(table.get("LayoutId", "")), "场地版型不符");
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
        matched =
            json.equals(
                FieldDefinition.readResource("/navigation/" + layout.world() + "/navgrid.json"));
      } catch (IOException | RuntimeException failure) {
        readError = failure.toString();
      }
    }
  }

  FieldGrid validate(MapInputs inputs) {
    var goal = Pose2d.ZERO;

    try {
      require(inputs.readError.isEmpty(), inputs.readError);
      require(inputs.matched, "navgrid identity");
      var data = definition.navigation();
      goal = data.goal();

      return FieldGrid.parse(
          definition.layoutId(), field.getFieldLength(), field.getFieldWidth(), data, inputs.json);
    } catch (RuntimeException failure) {
      return FieldGrid.unavailable(
          goal, definition.layoutId() + " " + FILE + " " + failure.getMessage());
    }
  }

  public Optional<Pose2d> alignmentPose() {
    return definition.alignmentPose();
  }

  public double approachMeters() {
    return definition.approachMeters();
  }

  public Field field() {
    return field;
  }

  @Override
  public void close() {
    ChoreoAllianceFlipUtil.setFlipper(previous);
  }
}
