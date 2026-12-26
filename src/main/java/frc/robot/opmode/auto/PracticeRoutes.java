// 装配三桩的过门方向、软桩净距和搜索提示，登记固定练习名称与跟随上限。
// Schema 1 用同一个驾驶站名称跑两档，只在回放这些日志时读原来的选择输入。
package frc.robot.opmode.auto;

import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldAssembly.Grid;
import frc.robot.field.FieldGeometry;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.pathplanning.RoutePlanner.Point;
import frc.robot.pathplanning.RoutePlanner.Request;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BiPredicate;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public final class PracticeRoutes {
  static final String THREE_POST = "practice-three-post";
  static final String DOUBLE_EIGHT = "course-double-eight";
  static final String SPRINT = "course-sprint";
  static final String SLALOM = "course-slalom";
  static final String OBSTACLE = "practice-obstacle";
  static final String OPEN_DOUBLE_EIGHT = "open-double-eight";
  static final String OPEN_SPRINT = "open-sprint";
  static final String OPEN_SLALOM = "open-slalom";

  record Route(String menu, String file, boolean open) {
    Tuning limits() {
      var standard = TrajectoryConstants.followerTuning();
      if (!open) return standard;
      return new Tuning(
          standard.kpXy(),
          standard.kpHeading(),
          DriveConfig.combatA().drive().maxVelocity(),
          5,
          standard.angularAccelRadiansPerSecondSquared(),
          standard.advanceWindowSeconds(),
          standard.correctionTimeoutSeconds(),
          standard.sweepMaxStepMeters());
    }
  }

  static final List<Route> STANDARD =
      List.of(
          new Route(DOUBLE_EIGHT, "practice-v3-6766-a-standard-double-eight", false),
          new Route(SPRINT, "practice-v3-6766-a-standard-sprint", false),
          new Route(SLALOM, "practice-v3-6766-a-standard-slalom", false),
          new Route(OBSTACLE, "practice-v3-6766-a-standard-obstacle", false));

  static final List<Route> OPEN =
      List.of(
          new Route(OPEN_DOUBLE_EIGHT, "practice-v3-6766-a-open-double-eight", true),
          new Route(OPEN_SPRINT, "practice-v3-6766-a-open-sprint", true),
          new Route(OPEN_SLALOM, "practice-v3-6766-a-open-slalom", true));

  private PracticeRoutes() {}

  // 仅三桩布置软桩。0.90 m 方形练习车取外接半径，再保留 5 cm 净距。
  private static final double CLEARANCE_METERS = Math.hypot(.45, .45) + .05;

  /** 在预热时组装一次。搜索按格心避桩，连续轨迹仍按整条线段校验。 */
  public static Request threePost(Grid grid, List<Point> gates) {
    if (!grid.matches(FieldAssembly.PRACTICE, "") || gates.size() != 8)
      return new Request(THREE_POST, "", List.of());
    var data = grid.definition();
    var bounds = data.bounds();
    var posts = data.posts();
    if (bounds.size() != 4
        || posts.size() != 3
        || !(data.postRadius() > 0)
        || data.directions().size() != gates.size()) return new Request(THREE_POST, "", List.of());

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

  /** 旧日志中的 free 同时提供赛季样例，all 只提供四条标准路线。 */
  static final class Legacy implements LoggableInputs {
    private String selection;
    private String pace;

    static Legacy read() {
      var inputs = new Legacy();
      Logger.processInputs("Course", inputs);
      return inputs;
    }

    boolean includesExamples() {
      return "free".equals(selection);
    }

    List<Route> routes() {
      if (selection == null || !("standard".equals(pace) || "open".equals(pace)))
        throw incompatible();
      if (selection.equals("all") || includesExamples()) {
        if (!pace.equals("standard")) throw incompatible();
        return STANDARD;
      }
      var menu = "course-" + selection;
      var available = STANDARD;
      if (pace.equals("open")) available = OPEN;
      for (var route : available) {
        if (route.menu().equals(menu) || route.menu().equals("open-" + selection)) {
          return List.of(new Route(menu, route.file(), route.open()));
        }
      }
      throw incompatible();
    }

    private static IllegalArgumentException incompatible() {
      return new IllegalArgumentException("练习车型、路线或档位无法还原，请用 d714a99 回放原日志");
    }

    @Override
    public void fromLog(LogTable table) {
      if (!table.get("Vehicle", "").equals("6766-a")) throw incompatible();
      selection = table.get("RouteSet", "");
      pace = table.get("Pace", "");
    }

    @Override
    public void toLog(LogTable table) {}
  }
}
