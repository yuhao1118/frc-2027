// 场地的标准 PathPlanner 栅格与蓝方目标。开局记录原图，回放只从日志重建。
// 栅格已经包含车身余量。机器人只检查车心路径，不读取物理场地或仿真真值。
package frc.robot.field;

import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import com.google.gson.Strictness;
import frc.robot.Constants.Mode;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Filesystem;

public final class NavigationMap {
  private static final String FILE = "pathplanner/navgrid.json";
  private static final double FIELD_TOLERANCE = .002;
  private final Pose2d goal;
  private final double node;
  private final boolean[][] occupied;
  private final String error;

  private NavigationMap(Pose2d goal, double node, boolean[][] occupied, String error) {
    this.goal = goal;
    this.node = node;
    this.occupied = occupied;
    this.error = error;
  }

  static final class Inputs implements LoggableInputs {
    String layoutId = "";
    String json = "";
    String readError = "";

    void read(String id, Path path) {
      layoutId = id;
      try {
        json = Files.readString(path);
      } catch (IOException failure) {
        readError = failure.toString();
      }
    }

    @Override
    public void toLog(LogTable table) {
      table.put("LayoutId", layoutId);
      table.put("Json", json);
      table.put("ReadError", readError);
    }

    @Override
    public void fromLog(LogTable table) {
      layoutId = table.get("LayoutId", "");
      json = table.get("Json", "");
      readError = table.get("ReadError", "");
    }
  }

  public static NavigationMap load(Mode mode, FieldAssembly layout) {
    if ((mode != Mode.SIM && mode != Mode.REPLAY) || !layout.supportsNavigation()) {
      return unavailable(Pose2d.ZERO, "UNSUPPORTED_LAYOUT");
    }
    var inputs = new Inputs();
    if (mode == Mode.SIM) {
      var path = Filesystem.getDeployDirectory().toPath().resolve(FILE);
      Logger.recordOutput("Pathfinding/MapFile", path.toAbsolutePath().toString());
      inputs.read(layout.layoutId(), path);
    }
    Logger.processInputs("Pathfinding/Map", inputs);
    var map = validate(layout, inputs);
    Logger.recordOutput("Pathfinding/MapReady", map.ready());
    Logger.recordOutput("Pathfinding/MapError", map.error());
    return map;
  }

  private static NavigationMap unavailable(Pose2d goal, String error) {
    return new NavigationMap(goal, 0, new boolean[0][], error);
  }

  static NavigationMap validate(FieldAssembly layout, Inputs inputs) {
    var id = layout.layoutId();
    boolean practice = id.equals(FieldAssembly.PRACTICE);
    var goal = new Pose2d(7.25, 4.05, Rotation2d.ZERO);
    double node = .30;
    if (practice) {
      goal = new Pose2d(15.2, 4, Rotation2d.ZERO);
      node = .20;
    }
    try {
      require(
          layout.supportsNavigation() && id.equals(inputs.layoutId), "LayoutId " + inputs.layoutId);
      require(inputs.readError.isEmpty(), inputs.readError);
      var gson = new GsonBuilder().setStrictness(Strictness.STRICT).create();
      var root = gson.fromJson(inputs.json, JsonObject.class);
      require(root != null && root.has("field_size"), "missing field_size");
      var size = root.getAsJsonObject("field_size");
      double length = number(size, "x");
      double width = number(size, "y");
      require(
          Math.abs(length - layout.field().getFieldLength()) <= FIELD_TOLERANCE
              && Math.abs(width - layout.field().getFieldWidth()) <= FIELD_TOLERANCE,
          "field_size");
      require(number(root, "nodeSizeMeters") == node, "nodeSizeMeters");
      int rows = (int) Math.ceil(width / node);
      int columns = (int) Math.ceil(length / node);
      var grid = readGrid(root.getAsJsonArray("grid"), rows, columns);
      var map = new NavigationMap(goal, node, grid, "");
      require(map.open(goal.getTranslation()), "blocked goal");
      if (practice) {
        require(
            map.open(5, 4)
                && map.open(9.8, 4)
                && !map.open(8.25, 4)
                && !map.open(11.5, 4)
                && !map.open(13.5, 4)
                && !map.open(12, 7.15),
            "practice island, posts or ramp");
      } else {
        require(map.open(2.25, 4.05), "blocked season start");
        switch (Season.forLayout(id)) {
          case CRESCENDO -> require(!map.open(3.2, 4.105) && map.open(4.49, 4.03), "Stage");
          case REEFSCAPE -> require(!map.open(4.49, 4.03) && !map.open(3.2, 4.105), "Reef");
          case REBUILT -> require(!map.open(4.62, 4.04) && map.open(3.2, 4.105), "Hub");
        }
      }
      return map;
    } catch (JsonParseException
        | IllegalArgumentException
        | IllegalStateException
        | ClassCastException failure) {
      return unavailable(goal, id + " " + FILE + " " + failure.getMessage());
    }
  }

  private static double number(JsonObject object, String key) {
    JsonElement value = object.get(key);
    require(value != null && value.isJsonPrimitive() && value.getAsJsonPrimitive().isNumber(), key);
    double n = value.getAsDouble();
    require(Double.isFinite(n) && n > 0, key);
    return n;
  }

  private static boolean[][] readGrid(JsonArray grid, int rows, int columns) {
    require(grid != null && grid.size() == rows, "grid height");
    var cells = new boolean[rows][columns];
    for (int y = 0; y < rows; y++) {
      var row = grid.get(y).getAsJsonArray();
      require(row.size() == columns, "grid width at row " + y);
      for (int x = 0; x < columns; x++) {
        var cell = row.get(x).getAsJsonPrimitive();
        require(cell.isBoolean(), "non-boolean cell");
        cells[y][x] = cell.getAsBoolean();
        if (x == 0 || x == columns - 1 || y == 0 || y == rows - 1) {
          require(cells[y][x], "open boundary");
        }
      }
    }
    return cells;
  }

  private static void require(boolean valid, String reason) {
    if (!valid) throw new IllegalArgumentException(reason);
  }

  public String error() {
    return error;
  }

  public boolean ready() {
    return error.isEmpty();
  }

  public Pose2d goal() {
    return goal;
  }

  private int cell(double value) {
    return (int) Math.floor(value / node);
  }

  public boolean sameCell(Translation2d a, Translation2d b) {
    return cell(a.getX()) == cell(b.getX()) && cell(a.getY()) == cell(b.getY());
  }

  /** 只为横穿场地的搜索保留角点余量。单个占用格须同时暴露水平和竖直边。 直接遍历空格去重，平墙与整条通道不再膨胀。运行时仍使用原图校验。 */
  public List<Translation2d> cornerMargins() {
    var points = new ArrayList<Translation2d>();
    for (int y = 1; y < occupied.length - 1; y++) {
      for (int x = 1; x < occupied[y].length - 1; x++) {
        if (occupied[y][x]) continue;
        if (exposed(x - 1, y) || exposed(x + 1, y)) {
          points.add(new Translation2d((x + .5) * node, (y + .5) * node));
        }
      }
    }
    return List.copyOf(points);
  }

  private boolean exposed(int x, int y) {
    return occupied[y][x] && (!occupied[y - 1][x] || !occupied[y + 1][x]);
  }

  public boolean open(Translation2d point) {
    return open(point.getX(), point.getY());
  }

  private boolean open(double x, double y) {
    return ready()
        && x >= 0
        && y >= 0
        && cell(y) < occupied.length
        && cell(x) < occupied[0].length
        && !occupied[cell(y)][cell(x)];
  }

  /** 连线在 X、Y 投影内的每个占用格，还需在连线法向上与线段分离。擦过格角也拒绝。 */
  public boolean clear(Translation2d a, Translation2d b) {
    if (!open(a) || !open(b)) return false;
    double dx = b.getX() - a.getX();
    double dy = b.getY() - a.getY();
    double extent = node * (Math.abs(dx) + Math.abs(dy)) / 2;
    int left = (int) Math.ceil(Math.min(a.getX(), b.getX()) / node) - 1;
    int bottom = (int) Math.ceil(Math.min(a.getY(), b.getY()) / node) - 1;
    int right = cell(Math.max(a.getX(), b.getX()));
    int top = cell(Math.max(a.getY(), b.getY()));
    for (int y = bottom; y <= top; y++) {
      for (int x = left; x <= right; x++) {
        if (!occupied[y][x]) continue;
        double cx = (x + .5) * node - a.getX();
        double cy = (y + .5) * node - a.getY();
        if (Math.abs(dx * cy - dy * cx) <= extent + 1e-12) return false;
      }
    }
    return true;
  }
}
