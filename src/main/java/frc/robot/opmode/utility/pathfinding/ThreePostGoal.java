// 用练习场的桩位、方向和 Choreo 编辑点构建三桩目标。
// 搜索时排除离桩太近的格心。两个安全格心之间的连线仍可能擦桩，所以建轨和行驶时还要查整段。
package frc.robot.opmode.utility.pathfinding;

import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldAssembly.Grid;
import frc.robot.pathplanning.input.ChoreoWaypoints;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BiPredicate;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public final class ThreePostGoal {
  public static final String NAME = "practice-three-post";

  // 仅三桩布置软桩。0.90 m 方形练习车取外接半径，再保留 5 cm 净距。
  private static final double CLEARANCE_METERS = Math.hypot(.45, .45) + .05;

  private ThreePostGoal() {}

  public static RouteGoal load(Grid grid, ChoreoWaypoints editor) {
    var unavailable = RouteGoal.through(NAME, "", List.of());

    if (!grid.matches(FieldAssembly.PRACTICE)) {
      return unavailable;
    }

    var gates = editor.load(NAME);
    var field = grid.definition();

    if (gates.isEmpty() || field.posts().size() != 3 || field.directions().size() != gates.size()) {
      return unavailable;
    }

    var tangents = field.directions().stream().map(Rotation2d::fromDegrees).toList();
    BiPredicate<Translation2d, Translation2d> clear =
        (a, b) -> {
          if (!inside(a, field.bounds()) || !inside(b, field.bounds())) {
            return false;
          }

          for (var post : field.posts()) {
            if (NavigationGrid.distanceToSegment(post, a, b)
                < CLEARANCE_METERS + field.postRadius()) {
              return false;
            }
          }

          return true;
        };
    return RouteGoal.through(
        NAME, FieldAssembly.PRACTICE, gates, tangents, excludedCells(grid, clear), clear);
  }

  private static List<Translation2d> excludedCells(
      Grid grid, BiPredicate<Translation2d, Translation2d> clear) {
    var excluded = new ArrayList<Translation2d>();

    for (int row = 1; row < grid.rows() - 1; row++) {
      for (int col = 1; col < grid.columns() - 1; col++) {
        if (!grid.isCellFree(col, row)) {
          continue;
        }

        var center = grid.cellCenter(col, row);

        if (!clear.test(center, center)) {
          excluded.add(center);
        }
      }
    }

    return excluded;
  }

  private static boolean inside(Translation2d point, List<Double> bounds) {
    return point.getX() >= bounds.get(0) + CLEARANCE_METERS
        && point.getY() >= bounds.get(1) + CLEARANCE_METERS
        && point.getX() <= bounds.get(2) - CLEARANCE_METERS
        && point.getY() <= bounds.get(3) - CLEARANCE_METERS;
  }
}
