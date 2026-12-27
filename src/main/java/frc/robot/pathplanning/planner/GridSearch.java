// 管理一次异步搜索的起终点、障碍提示和输入窗口。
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
import java.util.Optional;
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
    public int request;
    public int interval;
    public boolean newPath;
    public Translation2d[] points = EMPTY;
    public String error = "";
  }

  enum Rejection {
    EMPTY_PATH,
    WRONG_START,
    START_DRIFT,
    WRONG_GOAL,
    BLOCKED_CONNECTION,
    DUPLICATE_POINT,
    BLOCKED_PATH,
    BLOCKED_JOIN
  }

  private final NavigationGrid map;
  private final PathConstraints limits;
  private final Pathfinder search;
  private final PathInputsAutoLogged inputs = new PathInputsAutoLogged();
  private final List<Translation2d> margins = new ArrayList<>();
  private Translation2d searchStart;
  private Pose2d searchGoal;
  private boolean startRefreshAttempted;
  private String submitError = "";

  GridSearch(NavigationGrid map, PathConstraints limits, Pathfinder search) {
    this.map = map;
    this.limits = limits;
    this.search = search;

    if (map.ready()) {
      collectSearchHints();
    }
  }

  void submit(Translation2d position, Pose2d target, List<Translation2d> exclusions) {
    startRefreshAttempted = false;
    searchStart = position;
    searchGoal = target;

    if (search == null) {
      return;
    }

    var guards = new ArrayList<Pair<Translation2d, Translation2d>>();
    addSearchObstacles(guards, margins);
    addSearchObstacles(guards, exclusions);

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
  private void addSearchObstacles(
      List<Pair<Translation2d, Translation2d>> guards, List<Translation2d> cells) {
    var goal = searchGoal.getTranslation();

    for (var cell : cells) {
      if (map.sharesGridCell(cell, searchStart) || map.sharesGridCell(cell, goal)) {
        continue;
      }

      guards.add(Pair.of(cell, cell));
    }
  }

  void readInputs(int request, int interval) {
    clearInputs();
    long before = System.nanoTime();

    if (search != null) {
      inputs.request = request;
      inputs.interval = interval;

      if (searching()) {
        readSearchResult();
      }
    }

    Logger.processInputs("Pathfinding/Inputs", inputs);

    // 库本身没有编号。带门候选还要匹配本次回放的请求与门号。
    if (interval != 0
        && inputs.newPath
        && (inputs.request != request || inputs.interval != interval)) {
      inputs.error = "candidate window";
    }

    if (searching()) {
      Logger.recordOutput("Pathfinding/ReceiveMs", (System.nanoTime() - before) / 1e6);
    }
  }

  private void readSearchResult() {
    if (!submitError.isEmpty()) {
      inputs.error = submitError;
      return;
    }

    try {
      if (!search.isNewPathAvailable()) {
        return;
      }

      inputs.newPath = true;
      var path = search.getCurrentPath(limits, new GoalEndState(0, searchGoal.getRotation()));

      if (path != null) {
        inputs.points = coordinates(path);
      }
    } catch (RuntimeException failure) {
      inputs.error = failure.toString();
    }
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

  boolean hasCandidate() {
    return inputs.newPath;
  }

  Translation2d[] takeCandidate() {
    inputs.newPath = false;
    return inputs.points;
  }

  // 单目标接当拍实测，绕障接上个门。两端都要从本次提交重新核对。
  Optional<Rejection> checkCandidate(
      Translation2d[] points,
      Translation2d current,
      BiPredicate<Translation2d, Translation2d> allowed) {
    if (points.length < 2) {
      return Optional.of(Rejection.EMPTY_PATH);
    }
    if (!map.isCellFree(points[0]) || !map.sharesGridCell(searchStart, points[0])) {
      return Optional.of(Rejection.WRONG_START);
    }

    boolean withinStartTolerance = current.getDistance(searchStart) <= MAX_START_DRIFT_METERS;

    if (points[0].getDistance(searchStart) > .10) {
      // LocalADStar 同格时不更新精确起点。刷新后仍拒绝旧候选，不重置请求号和计时。
      if (withinStartTolerance) {
        refreshStaleStart();
      }

      return Optional.of(Rejection.WRONG_START);
    }

    if (!withinStartTolerance) {
      return Optional.of(Rejection.START_DRIFT);
    }

    var goal = searchGoal.getTranslation();
    var last = points[points.length - 1];

    if (!map.isCellFree(last) || goal.getDistance(last) > GOAL_TOLERANCE_METERS) {
      return Optional.of(Rejection.WRONG_GOAL);
    }
    if (!allowed.test(current, points[0]) || !allowed.test(last, goal)) {
      return Optional.of(Rejection.BLOCKED_CONNECTION);
    }

    for (int i = 1; i < points.length; i++) {
      if (points[i].getDistance(points[i - 1]) < 1e-6) {
        return Optional.of(Rejection.DUPLICATE_POINT);
      }
      if (!allowed.test(points[i - 1], points[i])) {
        return Optional.of(Rejection.BLOCKED_PATH);
      }
    }

    // 建轨时会用接入点替换第 0 个采样点，这里要查替换后到第 1 个点的新连线。
    if (current.getDistance(points[1]) < 1e-6 || !allowed.test(current, points[1])) {
      return Optional.of(Rejection.BLOCKED_JOIN);
    }

    return Optional.empty();
  }

  private void refreshStaleStart() {
    var goal = searchGoal.getTranslation();

    if (search == null || startRefreshAttempted || map.sharesGridCell(searchStart, goal)) {
      return;
    }

    startRefreshAttempted = true;

    try {
      // 借已知可用的目标格切换缓存，随即恢复本次请求的两个端点。
      search.setStartPosition(goal);
      search.setStartPosition(searchStart);
      search.setGoalPosition(goal);
    } catch (RuntimeException failure) {
      submitError = failure.toString();
    }
  }

  void finishSearch() {
    searchStart = null;
    searchGoal = null;
    submitError = "";
    clearInputs();
  }

  private void clearInputs() {
    inputs.request = 0;
    inputs.interval = 0;
    inputs.newPath = false;
    inputs.points = EMPTY;
    inputs.error = "";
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

  // 只在凸角的外法向留一格搜索余量，不能把整面平墙往外推。
  private boolean needsCornerMargin(int x, int y) {
    if (besideCorner(x - 1, y) || besideCorner(x + 1, y)) {
      return true;
    }

    return verticalMargin(x, y, -1) || verticalMargin(x, y, 1);
  }

  private boolean besideCorner(int x, int y) {
    return !map.isCellFree(x, y) && (map.isCellFree(x, y - 1) || map.isCellFree(x, y + 1));
  }

  // 上下各占一格会把三行窄通道挤成一行。对面至少还有三格空间才加纵向余量。
  private boolean verticalMargin(int x, int y, int side) {
    int row = y + side;

    if (map.isCellFree(x, row)) {
      return false;
    }
    if (!map.isCellFree(x - 1, row) && !map.isCellFree(x + 1, row)) {
      return false;
    }

    for (int step = 1; step <= 3; step++) {
      if (!map.isCellFree(x, y - step * side)) {
        return false;
      }
    }

    return true;
  }
}
