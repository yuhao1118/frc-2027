// 管理一次异步搜索的起终点和障碍提示，按拍读取原生候选。
// 只在调度前取候选，按原始坐标复核，回放不碰搜索器。
package frc.robot.pathplanning.planner;

import static frc.robot.pathplanning.input.TrajectoryConfig.GOAL_TOLERANCE_METERS;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinder;
import frc.robot.pathplanning.input.NavigationGrid;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BiPredicate;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

final class GridSearch {
  static final double MAX_START_DRIFT_METERS = .05;
  private static final Translation2d[] EMPTY = new Translation2d[0];

  @AutoLog
  public static class PathInputs {
    public Translation2d[] points = EMPTY;
    public String error = "";
  }

  private final NavigationGrid map;
  private final PathConstraints limits;
  private final Pathfinder search;
  private final PathInputsAutoLogged inputs = new PathInputsAutoLogged();
  private final List<Translation2d> margins = new ArrayList<>();
  private final List<Translation2d> exclusions = new ArrayList<>();
  private Translation2d searchStart;
  private Pose2d searchGoal;
  private String submitError = "";

  GridSearch(NavigationGrid map, PathConstraints limits, Pathfinder search) {
    this.map = map;
    this.limits = limits;
    this.search = search;

    if (map.ready()) {
      collectSearchHints();
    }
  }

  // 一段里的所有门共用一份障碍。回放仅消费当拍候选，不访问搜索器。
  void prepare(BiPredicate<Translation2d, Translation2d> canTraverse) {
    exclusions.clear();

    if (search == null || canTraverse == null) {
      return;
    }

    for (int row = 1; row < map.rows() - 1; row++) {
      for (int col = 1; col < map.columns() - 1; col++) {
        var center = map.cellCenter(col, row);

        if (map.isCellFree(col, row) && !canTraverse.test(center, center)) {
          exclusions.add(center);
        }
      }
    }
  }

  void submit(Translation2d position, Pose2d target) {
    searchStart = position;
    searchGoal = target;

    if (search == null) {
      return;
    }

    var guards = new ArrayList<Pair<Translation2d, Translation2d>>();

    for (var cell : margins) {
      addObstacle(guards, cell);
    }
    for (var cell : exclusions) {
      addObstacle(guards, cell);
    }

    try {
      search.setDynamicObstacles(guards, searchStart);
      search.setStartPosition(searchStart);
      search.setGoalPosition(target.getTranslation());
    } catch (RuntimeException failure) {
      // 提交失败也必须在下一次输入采集时记录，保证回放在同一拍获知。
      submitError = failure.toString();
    }
  }

  // 两端相同表示单格。起终点只受原图和连续几何约束，不能被额外提示封死。
  private void addObstacle(List<Pair<Translation2d, Translation2d>> guards, Translation2d cell) {
    if (!map.sharesGridCell(cell, searchStart)
        && !map.sharesGridCell(cell, searchGoal.getTranslation())) {
      guards.add(Pair.of(cell, cell));
    }
  }

  void readInputs() {
    inputs.points = EMPTY;
    inputs.error = submitError;

    try {
      boolean canRead = search != null && searching() && inputs.error.isEmpty();

      if (canRead && search.isNewPathAvailable()) {
        var end = new GoalEndState(0, searchGoal.getRotation());
        var path = search.getCurrentPath(limits, end);

        if (path != null) {
          inputs.points = coordinates(path);
        }
      }
    } catch (RuntimeException failure) {
      inputs.error = failure.toString();
    }

    Logger.processInputs("Pathfinding/Inputs", inputs);
  }

  // PathPlanner 会省略与前一点相距不超过 1 cm 的末端采样。把库返回的真实终锚一并记录，
  // 保留原始采样并检查末段。不能用本次请求的目标补点，否则会把旧候选误认成新路径。
  static Translation2d[] coordinates(PathPlannerPath path) {
    var points = new ArrayList<Translation2d>(path.numPoints() + 1);

    for (var point : path.getAllPathPoints()) {
      points.add(point.position);
    }

    if (!points.isEmpty() && !path.getWaypoints().isEmpty()) {
      var anchor = path.getWaypoints().getLast().anchor();
      double gap = points.getLast().getDistance(anchor);

      if (gap > 1e-6 && gap <= .01) {
        points.add(anchor);
      }
    }

    return points.toArray(Translation2d[]::new);
  }

  boolean searching() {
    return searchStart != null;
  }

  Pose2d goal() {
    return searchGoal;
  }

  boolean hasInputError() {
    return !inputs.error.isEmpty();
  }

  // LocalADStar 只在起点换格时更新坐标。同格候选直接接到实测位置，接入后的线由建轨方验。
  Translation2d[] candidateFrom(Translation2d current) {
    var points = inputs.points;

    if (points.length < 2 || !searching()) {
      return null;
    }

    boolean sameStart =
        map.sharesGridCell(searchStart, points[0])
            && current.getDistance(searchStart) <= MAX_START_DRIFT_METERS;
    double goalError = searchGoal.getTranslation().getDistance(points[points.length - 1]);

    if (!sameStart || goalError > GOAL_TOLERANCE_METERS) {
      return null;
    }

    for (var point : points) {
      if (!Double.isFinite(point.getX()) || !Double.isFinite(point.getY())) {
        return null;
      }
    }

    // 回放输入保留原始点列。只有用于建轨的副本换成实际的两个端点。
    var joined = points.clone();
    joined[0] = current;
    joined[joined.length - 1] = searchGoal.getTranslation();
    return joined;
  }

  void finishSearch() {
    searchStart = null;
    searchGoal = null;
    submitError = "";
  }

  // 开局只扫描原图，任务附加的排除格在提交搜索时叠加。
  private void collectSearchHints() {
    for (int row = 1; row < map.rows() - 1; row++) {
      for (int col = 1; col < map.columns() - 1; col++) {
        if (map.isCellFree(col, row) && needsCornerMargin(col, row)) {
          margins.add(map.cellCenter(col, row));
        }
      }
    }
  }

  // 只引导搜索绕开墙角。平墙不外扩，三行窄通道也不能被上下两侧同时挤占。
  private boolean needsCornerMargin(int x, int y) {
    for (int side = -1; side <= 1; side += 2) {
      int column = x + side;

      if (!map.isCellFree(column, y)
          && (map.isCellFree(column, y - 1) || map.isCellFree(column, y + 1))) {
        return true;
      }

      int row = y + side;

      if (map.isCellFree(x, row)) {
        continue;
      }

      boolean corner = map.isCellFree(x - 1, row) || map.isCellFree(x + 1, row);
      if (!corner) {
        continue;
      }

      boolean roomAcross =
          map.isCellFree(x, y - side)
              && map.isCellFree(x, y - 2 * side)
              && map.isCellFree(x, y - 3 * side);
      if (roomAcross) {
        return true;
      }
    }

    return false;
  }
}
