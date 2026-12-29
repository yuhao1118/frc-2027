// 从 PathPlanner 的 navgrid.json 读取车心禁入格，供规划、跟随和直接试车共用。
// 原点是格图左下角。格子下标使用图内坐标，调用方使用场地坐标。
package frc.robot.pathplanning.input;

import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import com.google.gson.JsonPrimitive;
import com.google.gson.Strictness;
import org.wpilib.math.geometry.Translation2d;

public final class NavigationGrid {
  // 原图与布局的场长、场宽可能相差 1 mm。
  private static final double FIELD_TOLERANCE = .002;
  private final Translation2d origin;
  private final double node;
  private final boolean[][] occupied;
  private final String error;

  private NavigationGrid(Translation2d origin, double node, boolean[][] occupied, String error) {
    this.origin = origin;
    this.node = node;
    this.occupied = occupied;
    this.error = error;
  }

  public static NavigationGrid unavailable(String error) {
    return new NavigationGrid(Translation2d.ZERO, 0, new boolean[0][], error);
  }

  public static NavigationGrid parse(
      String json, double fieldLength, double fieldWidth, Translation2d origin) {
    var gson = new GsonBuilder().setStrictness(Strictness.STRICT).create();
    var root = gson.fromJson(json, JsonObject.class);
    if (root == null || !(root.get("field_size") instanceof JsonObject size)) {
      throw new JsonParseException("field_size");
    }

    double length = number(size, "x");
    double width = number(size, "y");
    boolean matchesField =
        Math.abs(length - fieldLength) <= FIELD_TOLERANCE
            && Math.abs(width - fieldWidth) <= FIELD_TOLERANCE;
    require(matchesField, "field_size");

    double node = number(root, "nodeSizeMeters");
    require(node >= .01 && node <= 1, "nodeSizeMeters");
    int rows = (int) Math.ceil(width / node);
    int columns = (int) Math.ceil(length / node);
    var cells = readGrid(root.get("grid"), rows, columns);
    return new NavigationGrid(origin, node, cells, "");
  }

  private static double number(JsonObject object, String key) {
    var value = object.get(key);
    require(value instanceof JsonPrimitive primitive && primitive.isNumber(), key);
    double n = value.getAsDouble();
    require(Double.isFinite(n) && n > 0, key);
    return n;
  }

  private static boolean[][] readGrid(JsonElement grid, int rows, int columns) {
    if (!(grid instanceof JsonArray lines) || lines.size() != rows) {
      throw new JsonParseException("grid height");
    }

    var cells = new boolean[rows][columns];
    for (int y = 0; y < rows; y++) {
      if (!(lines.get(y) instanceof JsonArray row) || row.size() != columns) {
        throw new JsonParseException("grid width at row " + y);
      }

      for (int x = 0; x < columns; x++) {
        var cell = row.get(x);
        require(
            cell instanceof JsonPrimitive primitive && primitive.isBoolean(), "non-boolean cell");
        cells[y][x] = cell.getAsBoolean();
        if (x == 0 || x == columns - 1 || y == 0 || y == rows - 1) {
          require(cells[y][x], "open boundary");
        }
      }
    }
    return cells;
  }

  private static void require(boolean valid, String reason) {
    if (!valid) {
      throw new JsonParseException(reason);
    }
  }

  public String error() {
    return error;
  }

  public boolean ready() {
    return occupied.length > 0;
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
    return new Translation2d(
        (column + .5) * node + origin.getX(), (row + .5) * node + origin.getY());
  }

  private int cell(double coordinate) {
    return (int) Math.floor(coordinate / node);
  }

  private double localX(Translation2d point) {
    return point.getX() - origin.getX();
  }

  private double localY(Translation2d point) {
    return point.getY() - origin.getY();
  }

  public boolean sharesGridCell(Translation2d a, Translation2d b) {
    return cell(localX(a)) == cell(localX(b)) && cell(localY(a)) == cell(localY(b));
  }

  public boolean isCellFree(int column, int row) {
    boolean inBounds = row >= 0 && row < rows() && column >= 0 && column < columns();
    return inBounds && !occupied[row][column];
  }

  public boolean isCellFree(Translation2d point) {
    return isCellFree(cell(localX(point)), cell(localY(point)));
  }

  /** 连线在 X、Y 投影内的每个占用格，还需在连线法向上与线段分离。擦过格角也拒绝。 */
  public boolean isSegmentFree(Translation2d a, Translation2d b) {
    double ax = localX(a);
    double ay = localY(a);
    double bx = localX(b);
    double by = localY(b);
    if (!isCellFree(cell(ax), cell(ay)) || !isCellFree(cell(bx), cell(by))) {
      return false;
    }

    double dx = bx - ax;
    double dy = by - ay;

    // 沿线段法向 (−dy, dx) 投影，extent 是方格投影宽度的一半。
    double extent = node * (Math.abs(dx) + Math.abs(dy)) / 2;

    // 端点恰落在网格线上时，两侧的格子都要查，所以左边和下边要包含前一格。
    int left = (int) Math.ceil(Math.min(ax, bx) / node) - 1;
    int bottom = (int) Math.ceil(Math.min(ay, by) / node) - 1;
    int right = cell(Math.max(ax, bx));
    int top = cell(Math.max(ay, by));

    for (int y = bottom; y <= top; y++) {
      for (int x = left; x <= right; x++) {
        if (!occupied[y][x]) {
          continue;
        }

        double cx = (x + .5) * node - ax;
        double cy = (y + .5) * node - ay;
        if (Math.abs(dx * cy - dy * cx) <= extent + 1e-12) {
          return false;
        }
      }
    }
    return true;
  }

  /** 点到有限线段的最短距离。两端几乎重合时直接用起点，避免除以极小的长度平方。 */
  public static double distanceToSegment(Translation2d point, Translation2d a, Translation2d b) {
    var segment = b.minus(a);
    double lengthSquared = segment.getSquaredNorm();

    if (lengthSquared <= 1e-6) {
      return point.getDistance(a);
    }

    double projection = point.minus(a).dot(segment) / lengthSquared;
    return point.getDistance(a.interpolate(b, Math.clamp(projection, 0, 1)));
  }
}
