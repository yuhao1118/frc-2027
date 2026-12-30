// 选中场地的车心禁行格。启动时逐格核对 PathPlanner 的实际读图结果。
// 行驶检查沿用原生通行判断，另查端点恰好压到禁区边角的情况。
package frc.robot.field;

import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import com.google.gson.JsonPrimitive;
import com.google.gson.Strictness;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import com.pathplanner.lib.pathfinding.GridPathfinder;
import java.nio.file.Path;
import java.util.List;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public final class FieldNavigationGrid {
  private final Field field;
  private final GridPathfinder finder;
  private final double size;
  private final int columns;
  private final int rows;
  private final String error;

  private FieldNavigationGrid(
      Field field, GridPathfinder finder, double size, int columns, int rows, String error) {
    this.field = field;
    this.finder = finder;
    this.size = size;
    this.columns = columns;
    this.rows = rows;
    this.error = error;
  }

  public static FieldNavigationGrid unavailable(String error) {
    return new FieldNavigationGrid(null, null, 0, 0, 0, error);
  }

  static FieldNavigationGrid parse(String json, Field field, Path file) {
    var gson = new GsonBuilder().setStrictness(Strictness.STRICT).create();
    var root = gson.fromJson(json, JsonObject.class);
    if (root == null || !(root.get("field_size") instanceof JsonObject dimensions)) {
      throw new JsonParseException("field_size");
    }
    double length = number(dimensions, "x");
    double width = number(dimensions, "y");
    require(
        Math.abs(length - field.getFieldLength()) < 1e-6
            && Math.abs(width - field.getFieldWidth()) < 1e-6,
        "field_size");

    double size = number(root, "nodeSizeMeters");
    require(size >= .01 && size <= 1, "nodeSizeMeters");
    int columns = (int) Math.ceil(length / size);
    int rows = (int) Math.ceil(width / size);
    var expected = readGrid(root.get("grid"), rows, columns);
    // 原生视线模式在交接半径内会跳过 canAdvance。即使离拐角很近也要能直达下一点。
    var finder =
        new GridPathfinder(file.toFile()) {
          @Override
          public boolean useLineOfSightHandoffs(Translation2d target) {
            return false;
          }
        };
    var map = new FieldNavigationGrid(field, finder, size, columns, rows, "");
    map.checkLoaded(expected);
    return map;
  }

  // 上游读图失败时会静默提供一张空场。不能仅凭构造成功就允许车辆出发。
  private void checkLoaded(boolean[][] expected) {
    for (int y = 0; y < rows; y++) {
      for (int x = 0; x < columns; x++) {
        if (isCellFree(cellCenter(x, y)) == expected[y][x]) {
          throw new JsonParseException("PathPlanner grid mismatch at " + x + "," + y);
        }
      }
    }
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
    return finder != null;
  }

  /** 一个场地一个实例。只允许当前占用 Drive 的命令在主线程提交搜索。 */
  public GridPathfinder pathfinder() {
    if (!ready()) {
      throw new IllegalStateException(error);
    }
    return finder;
  }

  /** 只用于栅格搜索返回的线性路线。把拐角交接从默认 25 cm 收至 10 cm，保留原终点容差。 */
  public static PathPlannerPath withShortHandoffs(PathPlannerPath route) {
    var nodes = route.nodes();
    if (nodes.size() <= 2) {
      return route;
    }
    var points = nodes.stream().map(PathNode::waypoint).toList();
    return PathPlannerPath.fromWaypoints(
        points, new DistanceTransition(.10), nodes.getLast().endTolerance());
  }

  public boolean contains(Translation2d point) {
    return ready() && FieldGeometry.contains(field, point.getX(), point.getY(), 0);
  }

  Translation2d cellCenter(int column, int row) {
    return new Translation2d((column + .5 - columns * .5) * size, (row + .5 - rows * .5) * size);
  }

  private double index(double meters, int count) {
    double value = meters / size + count * .5;
    // 十进制格距在边界会差几个 ulp，与原生 NavGrid 的取整方式保持一致。
    double line = Math.rint(value);
    if (Math.abs(value - line) <= 4 * Math.ulp(1.0) * count) {
      return line;
    }
    return value;
  }

  public boolean isCellFree(Translation2d point) {
    return ready() && finder.canAdvance(point, point, point);
  }

  public boolean isSegmentFree(Translation2d a, Translation2d b) {
    return ready() && finder.canAdvance(a, a, b) && clearEndpoint(a) && clearEndpoint(b);
  }

  private boolean clearEndpoint(Translation2d point) {
    double x = index(point.getX(), columns);
    double y = index(point.getY(), rows);
    int column = (int) x;
    int row = (int) y;
    if (x == column && !isCellFree(cellCenter(column - 1, row))) {
      return false;
    }
    if (y == row && !isCellFree(cellCenter(column, row - 1))) {
      return false;
    }
    return x != column || y != row || isCellFree(cellCenter(column - 1, row - 1));
  }

  /** 偏离有效段或无法直达当前目标时，需要重新接入。 */
  public boolean canFollow(Translation2d position, List<Pose2d> segment, double maxDeviation) {
    var start = segment.getFirst().getTranslation();
    var end = segment.getLast().getTranslation();
    return distanceToSegment(position, start, end) <= maxDeviation && isSegmentFree(position, end);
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
