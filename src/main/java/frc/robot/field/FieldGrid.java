// 将部署地图解析成只读栅格，核对实际尺寸、围栏和已知通行点。
// 规划和跟随共用这里的格子及线段相交判断。
package frc.robot.field;

import static frc.robot.field.FieldDefinition.require;

import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.Strictness;
import frc.robot.field.FieldDefinition.Navigation;
import frc.robot.pathplanning.input.NavigationGrid;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public final class FieldGrid implements NavigationGrid {
  // 仅绕桩时使用练习区边线与软桩。0.90 m 方车取外接半径，再留 5 cm 净距。
  private static final double POST_CLEARANCE = Math.hypot(.45, .45) + .05;
  private static final double FIELD_TOLERANCE = .002;
  private final String layoutId;
  private final Navigation definition;
  private final Pose2d goal;
  private final boolean[][] occupied;
  private final String error;
  private final double node;

  private FieldGrid(
      String layoutId, Navigation definition, Pose2d goal, boolean[][] occupied, String error) {
    this.layoutId = layoutId;
    this.definition = definition;
    this.goal = goal;
    this.occupied = occupied;
    this.error = error;

    if (definition == null) {
      node = 0;
    } else {
      node = definition.nodeMeters();
    }
  }

  static FieldGrid unavailable(Pose2d goal, String error) {
    return new FieldGrid("", null, goal, new boolean[0][], error);
  }

  static FieldGrid parse(
      String layoutId, double fieldLength, double fieldWidth, Navigation data, String json) {
    double node = data.nodeMeters();
    var gson = new GsonBuilder().setStrictness(Strictness.STRICT).create();
    var root = gson.fromJson(json, JsonObject.class);

    require(root != null && root.has("field_size"), "missing field_size");
    var size = root.getAsJsonObject("field_size");
    double length = number(size, "x");
    double width = number(size, "y");

    require(
        Math.abs(length - fieldLength) <= FIELD_TOLERANCE
            && Math.abs(width - fieldWidth) <= FIELD_TOLERANCE,
        "field_size");
    require(number(root, "nodeSizeMeters") == node, "nodeSizeMeters");
    int rows = (int) Math.ceil(width / node);
    int columns = (int) Math.ceil(length / node);
    var grid = readGrid(root.getAsJsonArray("grid"), rows, columns);
    var map = new FieldGrid(layoutId, data, data.goal(), grid, "");

    require(map.isCellFree(data.goal().getTranslation()), "blocked goal");

    // 部署图与源图可能一起放错，用本次记录的已知通行点和障碍点核对。
    for (var point : data.open()) {
      require(inField(point, length, width) && map.isCellFree(point), "open");
    }

    for (var point : data.blocked()) {
      require(inField(point, length, width) && !map.isCellFree(point), "blocked");
    }

    return map;
  }

  private static boolean inField(Translation2d point, double length, double width) {
    return point.getX() >= 0 && point.getX() < length && point.getY() >= 0 && point.getY() < width;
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

  public boolean matches(String id) {
    return ready() && layoutId.equals(id);
  }

  /** 地图可用时读取本次的场地几何。 */
  public Navigation definition() {
    return definition;
  }

  /** 额外的绕桩条件。普通单点和手动驾驶不布桩。 */
  public boolean clearsPosts(Translation2d a, Translation2d b) {
    if (!insidePostArea(a) || !insidePostArea(b)) {
      return false;
    }

    for (var post : definition.posts()) {
      if (NavigationGrid.distanceToSegment(post, a, b) < POST_CLEARANCE + definition.postRadius()) {
        return false;
      }
    }

    return true;
  }

  private boolean insidePostArea(Translation2d point) {
    var bounds = definition.bounds();

    return point.getX() >= bounds.get(0) + POST_CLEARANCE
        && point.getY() >= bounds.get(1) + POST_CLEARANCE
        && point.getX() <= bounds.get(2) - POST_CLEARANCE
        && point.getY() <= bounds.get(3) - POST_CLEARANCE;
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

  public boolean sharesGridCell(Translation2d a, Translation2d b) {
    return cell(a.getX()) == cell(b.getX()) && cell(a.getY()) == cell(b.getY());
  }

  public int rows() {
    return occupied.length;
  }

  public int columns() {
    if (!ready()) {
      return 0;
    }

    return occupied[0].length;
  }

  public Translation2d cellCenter(int column, int row) {
    return new Translation2d((column + .5) * node, (row + .5) * node);
  }

  public boolean isCellFree(int column, int row) {
    return row >= 0 && row < rows() && column >= 0 && column < columns() && !occupied[row][column];
  }

  public boolean isCellFree(Translation2d point) {
    return isCellFree(cell(point.getX()), cell(point.getY()));
  }

  /** 连线在 X、Y 投影内的每个占用格，还需在连线法向上与线段分离。擦过格角也拒绝。 */
  public boolean isSegmentFree(Translation2d a, Translation2d b) {
    if (!isCellFree(a) || !isCellFree(b)) {
      return false;
    }

    double dx = b.getX() - a.getX();
    double dy = b.getY() - a.getY();

    // 沿线段法向 (−dy, dx) 投影，extent 是方格投影宽度的一半。
    double extent = node * (Math.abs(dx) + Math.abs(dy)) / 2;

    // 端点恰落在网格线上时，两侧的格子都要查，所以左边和下边要包含前一格。
    int left = (int) Math.ceil(Math.min(a.getX(), b.getX()) / node) - 1;
    int bottom = (int) Math.ceil(Math.min(a.getY(), b.getY()) / node) - 1;
    int right = cell(Math.max(a.getX(), b.getX()));
    int top = cell(Math.max(a.getY(), b.getY()));

    for (int y = bottom; y <= top; y++) {
      for (int x = left; x <= right; x++) {
        if (!occupied[y][x]) {
          continue;
        }

        double cx = (x + .5) * node - a.getX();
        double cy = (y + .5) * node - a.getY();

        if (Math.abs(dx * cy - dy * cx) <= extent + 1e-12) {
          return false;
        }
      }
    }

    return true;
  }
}
