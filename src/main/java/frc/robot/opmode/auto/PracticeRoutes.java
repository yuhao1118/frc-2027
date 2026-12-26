// 三桩使用过门方向、软桩净距和搜索提示，固定科目使用已求解的标准轨迹。
// Utility 和工厂共用同一组驾驶站名称，文件名只供装配预热。
package frc.robot.opmode.auto;

import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldAssembly.Grid;
import frc.robot.field.FieldGeometry;
import frc.robot.pathplanning.RoutePlanner.Point;
import frc.robot.pathplanning.RoutePlanner.Request;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.function.BiPredicate;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public final class PracticeRoutes {
  public static final String THREE_POST = "practice-three-post";
  public static final String DOUBLE_EIGHT = "course-double-eight";
  public static final String SPRINT = "course-sprint";
  public static final String SLALOM = "course-slalom";
  public static final String OBSTACLE = "practice-obstacle";
  static final Map<String, String> STANDARD =
      Map.of(
          DOUBLE_EIGHT, "practice-v3-6766-a-standard-double-eight",
          SPRINT, "practice-v3-6766-a-standard-sprint",
          SLALOM, "practice-v3-6766-a-standard-slalom",
          OBSTACLE, "practice-v3-6766-a-standard-obstacle");

  private PracticeRoutes() {}

  // 仅三桩布置软桩。0.90 m 方形练习车取外接半径，再保留 5 cm 净距。
  private static final double CLEARANCE_METERS = Math.hypot(.45, .45) + .05;

  /** 由 AutoFactory 传入已匹配的完整训练图。搜索按格心避桩，连续轨迹仍按整条线段校验。 */
  public static Request threePost(Grid grid, List<Point> gates) {
    var data = grid.definition();
    var posts = data.posts();
    if (posts.size() != 3 || gates.isEmpty() || data.directions().size() != gates.size())
      return new Request(THREE_POST, "", List.of());

    var bounds = data.bounds();
    var tangents = data.directions().stream().map(Rotation2d::fromDegrees).toList();
    double radius = CLEARANCE_METERS + data.postRadius();
    BiPredicate<Translation2d, Translation2d> clear =
        (a, b) -> {
          // 两端都在练习矩形内时，线段只需再查软桩。
          if (!inside(a, bounds) || !inside(b, bounds)) return false;
          for (var post : posts) {
            if (FieldGeometry.distanceToSegment(post, a, b) < radius) return false;
          }
          return true;
        };
    var excluded = new ArrayList<Translation2d>();
    for (int row = 1; row < grid.rows() - 1; row++) {
      for (int col = 1; col < grid.columns() - 1; col++) {
        if (!grid.isCellFree(col, row)) continue;
        var center = grid.cellCenter(col, row);
        if (!clear.test(center, center)) excluded.add(center);
      }
    }
    return new Request(THREE_POST, FieldAssembly.PRACTICE, gates, tangents, excluded, clear);
  }

  private static boolean inside(Translation2d point, List<Double> bounds) {
    return point.getX() >= bounds.get(0) + CLEARANCE_METERS
        && point.getY() >= bounds.get(1) + CLEARANCE_METERS
        && point.getX() <= bounds.get(2) - CLEARANCE_METERS
        && point.getY() <= bounds.get(3) - CLEARANCE_METERS;
  }
}
