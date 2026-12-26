// 两种 v3 入口共用一个 PathPlanner 搜索实例。后台只做官方 AD* 搜索。
// 主线程按周期记录原始点，校验后重建时间轨迹。回放走相同校验和建轨，不启动搜索。
package frc.robot.pathplanning;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.path.RotationTarget;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.pathfinding.LocalADStar;
import com.pathplanner.lib.pathfinding.Pathfinder;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import frc.robot.Constants.Mode;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldAssembly.Grid;
import frc.robot.field.FieldGeometry;
import frc.robot.pathplanning.GatedTrajectoryFollower.Gate;
import frc.robot.pathplanning.GatedTrajectoryFollower.Kind;
import frc.robot.pathplanning.GatedTrajectoryFollower.Reference;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tolerance;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.util.Pair;

public final class RoutePlanner {
  public record Point(Pose2d pose, boolean face, boolean stop, double maxSpeed, double maxAccel) {}

  /** 起点不在任务表里，启动时才由 PoseState 提供。 */
  public record Request(String name, String layout, List<Point> points, boolean local) {
    public Request {
      points = List.copyOf(points);
    }

    public Pose2d goal() {
      if (points.isEmpty()) return Pose2d.ZERO;
      return points.getLast().pose();
    }
  }

  private final PathConstraints limits;
  private final double steerRate;

  public PathConstraints limits() {
    return limits;
  }

  private static final Translation2d[] EMPTY = new Translation2d[0];
  private static final double GOAL_TOLERANCE = .001;
  private static final double MAX_START_DRIFT_METERS = .05;

  // 0.90 m 方形练习车的外接半径，加独立验收要求的 5 cm。
  private static final double EDGE = Math.hypot(.45, .45) + .05;
  // 短程停车时还要留出 5 cm 定位误差，规划时再留出允许的跟偏距离。
  private static final double SHORT_BRAKING_INSET = EDGE + .05;
  private static final double SHORT_PLANNING_INSET =
      SHORT_BRAKING_INSET + TrajectoryConstants.MAX_TRACKING_ERROR_METERS;

  // 构造即启动 daemon，库没有关闭 API。每个 SIM 进程只装载一张地图。
  private static final class Search {
    static final Pathfinder INSTANCE = new LocalADStar();
  }

  @AutoLog
  public static class PathInputs {
    public int request;
    public int interval;
    public boolean newPath;
    public Translation2d[] points = EMPTY;
    public String error = "";
  }

  public record Plan(GatedTrajectoryFollower follower, double duration, Pose2d[] poses) {
    /** 就近停车直接以终点作参考，按偏离短线段的距离保护，避免把剩余距离误判为偏差。 */
    public double trackingError(Translation2d position, Translation2d target) {
      if (duration > 0) return position.getDistance(target);
      return FieldGeometry.distanceToSegment(position, poses[0].getTranslation(), target);
    }

    public static Plan settle(Pose2d start, Pose2d goal, PathConstraints limits) {
      var stopped = new Reference(goal, new ChassisVelocities());
      return new Plan(
          new GatedTrajectoryFollower(0, goal, limits, time -> stopped),
          0,
          new Pose2d[] {start, goal});
    }
  }

  private final Grid map;
  private final RobotConfig config;
  private final Pathfinder search;
  private GoalEndState end;
  private Pose2d destination;
  private Request task;
  private int first;
  private int next;
  private Translation2d origin;
  private Rotation2d tangent;
  private final List<PathPoint> samples = new ArrayList<>();
  private final List<Integer> anchors = new ArrayList<>();
  private final List<Rotation2d> crossingDirections = new ArrayList<>();
  private final double[] bounds;
  private final double[] directions;
  private final double exclusion;
  private final List<Translation2d> restrictedCells = new ArrayList<>();
  private final List<Translation2d> margins = new ArrayList<>();
  private final PathInputsAutoLogged inputs = new PathInputsAutoLogged();
  private Translation2d start;
  private int requestId;
  private String rejected = "";
  private boolean startRefreshAttempted;
  private String submitError = "";

  public static RoutePlanner create(Mode mode, FieldAssembly layout, Drive drive) {
    var map = FieldAssembly.loadGrid(mode, layout);
    Pathfinder search = null;
    if (map.ready() && mode == Mode.SIM) search = Search.INSTANCE;
    var planner = new RoutePlanner(map, drive.driveModel(), search);
    if (search != null) planner.warmUp();
    return planner;
  }

  // 预热时间参数化和跟随，不提交搜索或运动请求。
  private void warmUp() {
    var goal = new Pose2d(1, 0, Rotation2d.ZERO);
    var path =
        new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(Pose2d.ZERO, goal),
            limits,
            null,
            new GoalEndState(0, goal.getRotation()));
    var trajectory = path.generateTrajectory(new ChassisVelocities(), Rotation2d.ZERO, config);
    plan(trajectory, goal).follower().step(0, Pose2d.ZERO, new ChassisVelocities());
  }

  RoutePlanner(Grid map, DriveModel drive, Pathfinder search) {
    this.map = map;
    config = Drive.robotConfig(drive);
    var capability = TrajectoryConstants.navigationLimits(drive, config);
    limits =
        new PathConstraints(
            capability.maxVelocityMPS(),
            accelerationLimit(capability.maxAccelerationMPSSq()),
            capability.maxAngularVelocityRadPerSec(),
            capability.maxAngularAccelerationRadPerSecSq());
    steerRate = drive.maxSteerRate();
    this.search = search;
    end = new GoalEndState(0, map.goal().getRotation());
    destination = map.goal();
    bounds = map.bounds();
    directions = map.directions();
    exclusion = EDGE + map.postRadius();
    if (map.ready()) collectSearchHints();
  }

  // 短程按能验证的制动能力同时限制加速和减速，避免直道出口需要瞬时急刹。
  private double accelerationLimit(double available) {
    if (!map.shortCourse()) return available;
    return Math.min(available, map.braking().decelerationMetersPerSecondSquared());
  }

  // 开局按行扫描一次。两类提示分开保存，只有局部路线才限制在练习区内。
  private void collectSearchHints() {
    for (int row = 1; row < map.rows() - 1; row++) {
      for (int col = 1; col < map.columns() - 1; col++) {
        if (!map.isCellFree(col, row)) continue;
        var center = map.cellCenter(col, row);
        if (needsCornerMargin(col, row)) margins.add(center);
        if (map.practice() && !insideCourse(center)) restrictedCells.add(center);
      }
    }
  }

  // 只在凸角的外法向留一格搜索余量，不能把整面平墙往外推。
  private boolean needsCornerMargin(int x, int y) {
    if (besideCorner(x - 1, y) || besideCorner(x + 1, y)) return true;
    // 短程扣除车身和跟偏余量后，岛南侧只有一行通道。不能再把它设成禁行。
    if (map.shortCourse()) return false;
    return verticalMargin(x, y, -1) || verticalMargin(x, y, 1);
  }

  private boolean besideCorner(int x, int y) {
    return !map.isCellFree(x, y) && (map.isCellFree(x, y - 1) || map.isCellFree(x, y + 1));
  }

  // 上下各占一格会把三行窄通道挤成一行。对面至少还有三格空间才加纵向余量。
  private boolean verticalMargin(int x, int y, int side) {
    int row = y + side;
    if (map.isCellFree(x, row)) return false;
    if (!map.isCellFree(x - 1, row) && !map.isCellFree(x + 1, row)) return false;
    for (int step = 1; step <= 3; step++) {
      if (!map.isCellFree(x, y - step * side)) return false;
    }
    return true;
  }

  private boolean insideBounds(Translation2d point, double inset) {
    return point.getX() >= bounds[0] + inset
        && point.getY() >= bounds[1] + inset
        && point.getX() <= bounds[2] - inset
        && point.getY() <= bounds[3] - inset;
  }

  private boolean insideCourse(Translation2d center) {
    if (map.shortCourse()) return insideBounds(center, SHORT_PLANNING_INSET);
    if (!insideBounds(center, EDGE)) return false;
    for (var post : map.posts()) {
      if (post.getDistance(center) < exclusion) return false;
    }
    return true;
  }

  public Grid map() {
    return map;
  }

  public int requestId() {
    return requestId;
  }

  public String rejected() {
    return rejected;
  }

  /** 先清空上次的输入窗口。编号只供日志关联，不代表库返回了本次的结果。 */
  public void planToGoal(Translation2d position, boolean nearby) {
    cancel();
    requestId++;
    rejected = "";
    if (nearby) return;
    submit(position, map.goal());
  }

  private void submit(Translation2d position, Pose2d target) {
    startRefreshAttempted = false;
    start = position;
    destination = target;
    end = new GoalEndState(0, target.getRotation());
    if (search == null) return;
    var guards = new ArrayList<Pair<Translation2d, Translation2d>>();
    var goal = target.getTranslation();
    addSearchObstacles(guards, margins, start, goal);
    if (map.shortCourse() || task != null && task.local()) {
      addSearchObstacles(guards, restrictedCells, start, goal);
    }

    try {
      search.setDynamicObstacles(guards, start);
      search.setStartPosition(start);
      search.setGoalPosition(goal);
    } catch (RuntimeException failure) {
      // 提交失败也必须在下一次输入采集时记录，保证回放在同一拍获知。
      submitError = failure.toString();
    }
  }

  // 两端相同表示单格。起终点只受原图和连续几何约束，不能被额外提示封死。
  private void addSearchObstacles(
      List<Pair<Translation2d, Translation2d>> guards,
      List<Translation2d> cells,
      Translation2d start,
      Translation2d goal) {
    for (var cell : cells) {
      if (map.sharesGridCell(cell, start) || map.sharesGridCell(cell, goal)) continue;
      guards.add(Pair.of(cell, cell));
    }
  }

  public void cancel() {
    task = null;
    samples.clear();
    anchors.clear();
    crossingDirections.clear();
    start = null;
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

  /** 在发布位姿后、调度前调用一次。非等待期也要记录空值，避免回放沿用上次的候选。 */
  public void readInputs() {
    if (!map.ready()) return;
    clearInputs();
    long before = System.nanoTime();
    if (task != null && search != null) {
      inputs.request = requestId;
      inputs.interval = next + 1;
    }
    if (start != null && search != null) {
      try {
        if (!submitError.isEmpty()) {
          inputs.error = submitError;
        } else if (search.isNewPathAvailable()) {
          inputs.newPath = true;
          var path = search.getCurrentPath(limits, end);
          if (path != null) {
            inputs.points = coordinates(path);
          }
        }
      } catch (RuntimeException failure) {
        inputs.error = failure.toString();
      }
    }
    Logger.processInputs("Pathfinding/Inputs", inputs);
    // 编号只校验回放输入窗口。无编号的库结果还必须通过当前区间的真实端点和整段检查。
    if (task != null
        && inputs.newPath
        && (inputs.request != requestId || inputs.interval != next + 1)) {
      inputs.error = "candidate window";
    }
    if (start != null) Logger.recordOutput("Pathfinding/ReceiveMs", elapsedMs(before));
  }

  // PathPlanner 会省略与前一点相距不超过 1 cm 的末端采样。把库返回的真实终锚一并记录，
  // 保留原始采样并检查末段。不能用本次请求的目标补点，否则会把旧候选误认成新路径。
  static Translation2d[] coordinates(PathPlannerPath path) {
    var points = new ArrayList<Translation2d>(path.numPoints() + 1);
    for (var point : path.getAllPathPoints()) points.add(point.position);
    if (!points.isEmpty() && !path.getWaypoints().isEmpty()) {
      var anchor = path.getWaypoints().getLast().anchor();
      double gap = points.getLast().getDistance(anchor);
      if (gap > 1e-6 && gap <= .01) points.add(anchor);
    }
    return points.toArray(Translation2d[]::new);
  }

  public boolean failed() {
    return !inputs.error.isEmpty();
  }

  /** 只交出首条合格路径。被拒绝时仍在等路，后续改进可能合格。 */
  public Optional<Plan> tryBuildPlan(Pose2d pose, ChassisVelocities velocity) {
    if (task != null) return advanceRoute(pose, velocity);
    if (start == null || !inputs.newPath || failed()) return Optional.empty();
    inputs.newPath = false;
    long before = System.nanoTime();
    String issue = checkCandidateAndRefreshStaleStart(pose.getTranslation());
    Logger.recordOutput("Pathfinding/ValidateMs", elapsedMs(before));
    if (!issue.isEmpty()) {
      rejected = issue;
      return Optional.empty();
    }
    long build = System.nanoTime();
    try {
      var points = new ArrayList<PathPoint>(inputs.points.length);
      points.add(new PathPoint(pose.getTranslation()));
      for (int i = 1; i < inputs.points.length; i++) points.add(new PathPoint(inputs.points[i]));
      var trajectory = generate(points, pose, velocity);
      if (!validTrajectory(trajectory, pose)) {
        rejected = "INVALID_TRAJECTORY";
        return Optional.empty();
      }
      var accepted = plan(trajectory, map.goal());
      start = null;
      return Optional.of(accepted);
    } catch (RuntimeException failure) {
      rejected = "GENERATION_FAILED";
      Logger.recordOutput("Pathfinding/GenerationError", failure.toString());
      return Optional.empty();
    } finally {
      Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(build));
    }
  }

  // 库的时间参数化读取 constraints。把曲率计算出的更低上限回填给同一条路径。
  private PathPlannerTrajectory generate(
      List<PathPoint> points, Pose2d pose, ChassisVelocities velocity) {
    var path =
        PathPlannerPath.fromPathPoints(
            points, limits, new GoalEndState(0, destination.getRotation()));
    constrainBrakingAndTurns(points);
    for (int i = 1; i < points.size() - 1; i++) {
      var point = points.get(i);
      var limit = point.constraints;
      if (point.maxV < limit.maxVelocityMPS()) {
        point.constraints =
            new PathConstraints(
                point.maxV,
                limit.maxAccelerationMPSSq(),
                limit.maxAngularVelocityRadPerSec(),
                limit.maxAngularAccelerationRadPerSecSq());
      }
    }
    return path.generateTrajectory(velocity, pose.getRotation(), config);
  }

  // 终点前给制动响应留一个停车观察窗口。解 v²/(2a) + vT ≤ 剩余弧长，
  // 只在停车距离不足时提前减速，普通经过门不额外停车。
  static double stoppingSpeed(double remaining, double acceleration) {
    double reserve = acceleration * TrajectoryConstants.SETTLE_STABLE_SECONDS;
    return Math.sqrt(reserve * reserve + 2 * acceleration * remaining) - reserve;
  }

  // 库的曲率速度只约束向心加速度。弯中须在反馈响应时间内守住过点横向误差，
  // 且进弯前要能用剩余附着力制动。直线曲率为零，不设巡航档位。
  private void constrainBrakingAndTurns(List<PathPoint> points) {
    double response = 1 / Drive.TRANSLATION_KP;
    double lateral = 2 * TrajectoryConstants.PASS_TOLERANCE_METERS / (response * response);
    double exitSpeed = 0;
    double remaining = 0;
    for (int i = points.size() - 2; i > 0; i--) {
      var point = points.get(i);
      var before = points.get(i - 1).position;
      var after = points.get(i + 1).position;
      var entering = point.position.minus(before);
      var leaving = after.minus(point.position);
      double turn =
          leaving.getAngle().orElseThrow().minus(entering.getAngle().orElseThrow()).getRadians();
      double curvature = 2 * Math.abs(Math.sin(turn)) / before.getDistance(after);

      double accel = point.constraints.maxAccelerationMPSSq();
      double distance = leaving.getNorm();
      remaining += distance;
      point.maxV = Math.min(point.maxV, stoppingSpeed(remaining, accel));
      if (curvature > 0) {
        double turnSpeed = Math.min(Math.sqrt(lateral / curvature), steerRate / curvature);
        point.maxV = Math.min(point.maxV, turnSpeed);
      }

      if (map.shortCourse()) {
        point.maxV = maxShortCourseSpeed(point.position, leaving.div(distance), point.maxV);
      }
      if (point.maxV > exitSpeed) {
        double entrySpeed = brakingSpeed(exitSpeed, distance, curvature, accel);
        point.maxV = Math.min(point.maxV, entrySpeed);
      }
      exitSpeed = point.maxV;
    }
  }

  // 规划限速和运行中停车检查共用同一模型。先计响应期间的行程，再按匀减速停车。
  double brakingDistance(double speed) {
    if (!map.shortCourse()) return Double.POSITIVE_INFINITY;
    var braking = map.braking();
    double responseDistance = speed * braking.responseSeconds();
    double decelerationDistance =
        speed * speed / (2 * braking.decelerationMetersPerSecondSquared());
    return responseDistance + decelerationDistance;
  }

  // 只在建轨时求沿当前行进方向能安全刹停的最高速度。终点及路径仍需通过原图。
  private double maxShortCourseSpeed(Translation2d from, Translation2d direction, double upper) {
    double lower = 0;
    for (int i = 0; i < 12; i++) {
      double speed = (lower + upper) / 2;
      // 还要给跟随器留下修正沿程误差的时间。实际停车判据仍按同一个制动模型。
      double reserve = speed / Drive.TRANSLATION_KP;
      var stop = from.plus(direction.times(brakingDistance(speed) + reserve));
      if (insideBounds(stop, SHORT_PLANNING_INSET) && map.isSegmentFree(from, stop)) lower = speed;
      else upper = speed;
    }
    return lower;
  }

  public boolean canBrake(Translation2d from, ChassisVelocities velocity) {
    if (!map.shortCourse()) return true;
    double speed = Math.hypot(velocity.vx, velocity.vy);
    if (!Double.isFinite(speed) || !insideBounds(from, SHORT_BRAKING_INSET)) return false;
    if (speed < 1e-6) return map.isCellFree(from);
    var travel = new Translation2d(velocity.vx, velocity.vy).times(brakingDistance(speed) / speed);
    var stop = from.plus(travel);
    return insideBounds(stop, SHORT_BRAKING_INSET) && map.isSegmentFree(from, stop);
  }

  // 同时满足向心和制动需求，解 (κv²)² + ((v² - 出弯速度²) / 2s)² ≤ a²。
  private static double brakingSpeed(
      double exitSpeed, double distance, double curvature, double accel) {
    double exitSquared = exitSpeed * exitSpeed;
    double twiceDistance = 2 * distance;
    double bend = curvature * twiceDistance;
    double available = twiceDistance * accel;
    double root =
        (1 + bend * bend) * available * available - bend * bend * exitSquared * exitSquared;
    double allowed = (exitSquared + Math.sqrt(Math.max(0, root))) / (1 + bend * bend);
    return Math.sqrt(allowed);
  }

  private Plan plan(PathPlannerTrajectory trajectory, Pose2d goal) {
    var stop =
        new Gate(
            trajectory.getTotalTimeSeconds(),
            Kind.SETTLE,
            goal,
            TrajectoryConstants.gateConfig().defaultSettle());
    return plan(trajectory, List.of(stop));
  }

  private Plan plan(PathPlannerTrajectory trajectory, List<Gate> gates) {
    double duration = trajectory.getTotalTimeSeconds();
    var follower =
        new GatedTrajectoryFollower(
            duration,
            gates,
            limits,
            time -> {
              var sample = trajectory.sample(time);
              return new Reference(sample.pose, sample.fieldSpeeds);
            });
    var poses = trajectory.getStates().stream().map(state -> state.pose).toArray(Pose2d[]::new);
    return new Plan(follower, duration, poses);
  }

  private String checkCandidateAndRefreshStaleStart(Translation2d current) {
    var issue = checkPoints(inputs.points, current);
    // LocalADStar 同格时不更新精确起点。只在确实收到同格旧起点时刷新一次。
    // 仍拒绝这条候选，后续异步结果逐条校验。不能重置请求号、计时或车辆位置。
    if (issue.equals("WRONG_START")
        && search != null
        && !startRefreshAttempted
        && map.sharesGridCell(start, inputs.points[0])
        && current.getDistance(start) <= MAX_START_DRIFT_METERS
        && !map.sharesGridCell(start, destination.getTranslation())) {
      startRefreshAttempted = true;
      try {
        // 借已知可用的目标格切换缓存，随即恢复本次请求的两个端点。
        search.setStartPosition(destination.getTranslation());
        search.setStartPosition(start);
        search.setGoalPosition(destination.getTranslation());
      } catch (RuntimeException failure) {
        submitError = failure.toString();
      }
    }
    return issue;
  }

  private String checkPoints(Translation2d[] points, Translation2d current) {
    if (points.length < 2) return "EMPTY_PATH";
    if (!map.isCellFree(points[0])
        || !map.sharesGridCell(start, points[0])
        || points[0].getDistance(start) > .10) {
      return "WRONG_START";
    }
    if (current.getDistance(start) > MAX_START_DRIFT_METERS) return "START_DRIFT";
    var goal = destination.getTranslation();
    var last = points[points.length - 1];
    if (!map.isCellFree(last) || goal.getDistance(last) > GOAL_TOLERANCE) return "WRONG_GOAL";
    if (!map.isSegmentFree(current, points[0]) || !map.isSegmentFree(last, goal))
      return "BLOCKED_CONNECTION";
    for (int i = 1; i < points.length; i++) {
      if (points[i].getDistance(points[i - 1]) < 1e-6) return "DUPLICATE_POINT";
      if (!map.isSegmentFree(points[i - 1], points[i])) return "BLOCKED_PATH";
    }
    if (current.getDistance(points[1]) < 1e-6 || !map.isSegmentFree(current, points[1]))
      return "BLOCKED_JOIN";
    return "";
  }

  private boolean validTrajectory(PathPlannerTrajectory trajectory, Pose2d pose) {
    double lastTime = -1;
    var previous = pose.getTranslation();
    for (var state : trajectory.getStates()) {
      if (!Double.isFinite(state.timeSeconds)
          || state.timeSeconds <= lastTime
          || !Double.isFinite(state.pose.getRotation().getRadians())
          || !Double.isFinite(state.fieldSpeeds.vx)
          || !Double.isFinite(state.fieldSpeeds.vy)
          || !Double.isFinite(state.fieldSpeeds.omega)
          || !Double.isFinite(state.linearVelocity)
          || !canBrake(state.pose.getTranslation(), state.fieldSpeeds)
          || !canTraverse(task, previous, state.pose.getTranslation())) return false;
      lastTime = state.timeSeconds;
      previous = state.pose.getTranslation();
    }
    var goal = destination;
    var last = trajectory.getEndState().pose;
    return lastTime > 0
        && trajectory.getInitialPose().equals(pose)
        && previous.getDistance(goal.getTranslation()) <= GOAL_TOLERANCE
        && Math.abs(last.getRotation().minus(goal.getRotation()).getRadians()) <= 1e-6
        && map.isSegmentFree(previous, goal.getTranslation());
  }

  public boolean canTraverse(Request request, Translation2d a, Translation2d b) {
    if (!map.isSegmentFree(a, b)) return false;
    if (map.shortCourse()) {
      return request == null
          && insideBounds(a, SHORT_PLANNING_INSET)
          && insideBounds(b, SHORT_PLANNING_INSET);
    }
    if (request == null || !request.local()) return true;
    // 矩形内两点的连线仍在矩形内，但可能从桩中间穿过。
    if (!map.practice() || !insideBounds(a, EDGE) || !insideBounds(b, EDGE)) return false;
    for (var post : map.posts()) {
      if (FieldGeometry.distanceToSegment(post, a, b) < exclusion) return false;
    }
    return true;
  }

  public boolean ready(Request request) {
    if (request.points().isEmpty()
        || request.points().size() > 32
        || !request.points().getLast().stop()) return false;
    if (map.shortCourse() || !map.matches(request.layout())) return false;
    if (request.local() && (!map.practice() || directions.length != request.points().size()))
      return false;
    for (var point : request.points()) {
      var position = point.pose().getTranslation();
      if (!canTraverse(request, position, position)
          || !Double.isFinite(point.pose().getRotation().getRadians())
          || !(point.maxSpeed() > 0)
          || !(point.maxAccel() > 0)
          || !Double.isFinite(point.maxSpeed())
          || !Double.isFinite(point.maxAccel())
          || (point.stop() && !point.face())) return false;
    }
    return true;
  }

  /** 一次预检整条路线。停车等待后只从当前实测位置重新规划剩余部分。 */
  public void planRoute(Request request, int offset, Translation2d position) {
    cancel();
    if (offset == 0) requestId++;
    task = request;
    first = offset;
    next = offset;
    origin = position;
    tangent = null;
    rejected = "";
    samples.add(new PathPoint(position));
  }

  public boolean invalidSection() {
    return task != null && start == null && !rejected.isEmpty();
  }

  public boolean advancing(Request request, int index, ChassisVelocities field) {
    if (Math.hypot(field.vx, field.vy) <= TrajectoryConstants.SETTLE_SPEED_METERS_PER_SECOND)
      return false;
    if (request != task || index < first || index - first >= crossingDirections.size())
      return false;
    var direction = crossingDirections.get(index - first);
    return field.vx * direction.getCos() + field.vy * direction.getSin() > .10;
  }

  private Optional<Plan> advanceRoute(Pose2d pose, ChassisVelocities velocity) {
    if (failed() || invalidSection()) return Optional.empty();
    if (origin.getDistance(pose.getTranslation()) > MAX_START_DRIFT_METERS
        || !canTraverse(task, origin, pose.getTranslation())) {
      rejected = "START_DRIFT";
      return Optional.empty();
    }
    try {
      if (next == task.points().size()) {
        long before = System.nanoTime();
        var plan = buildSections(pose, velocity);
        Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(before));
        return Optional.of(plan);
      }

      var point = task.points().get(next);
      long before = System.nanoTime();
      if (!connectWaypoint(point)) return Optional.empty();

      rejected = "";
      anchors.add(samples.size() - 1);
      crossingDirections.add(tangent);
      if (point.face())
        samples.getLast().rotationTarget = new RotationTarget(next, point.pose().getRotation());
      if (point.stop()) tangent = null;
      Logger.recordOutput("Pathfinding/ValidateMs", elapsedMs(before));
      Logger.recordOutput("Pathfinding/Interval", ++next);
    } catch (RuntimeException failure) {
      start = null;
      rejected = "INVALID_SECTION_" + Math.min(next + 1, task.points().size());
      Logger.recordOutput("Pathfinding/GenerationError", failure.toString());
    }
    return Optional.empty();
  }

  // 先尝试平滑直连。需要绕障时提交搜索，后续周期再检查候选。
  private boolean connectWaypoint(Point point) {
    var from = samples.getLast().position;
    if (start == null) {
      if (curve(from, point.pose().getTranslation(), point)) return true;
      submit(from, point.pose());
      return false;
    }

    if (!inputs.newPath) return false;
    inputs.newPath = false;
    rejected = checkCandidateAndRefreshStaleStart(from);
    if (!rejected.isEmpty()) return false;
    if (!detour(inputs.points, point)) {
      rejected = "BLOCKED_JOIN_" + (next + 1);
      return false;
    }
    start = null;
    return true;
  }

  private Rotation2d exitDirection(Translation2d from, Translation2d to, Point point) {
    if (task.local()) return Rotation2d.fromDegrees(directions[next]);
    if (point.stop()) return to.minus(from).getAngle().orElseThrow();
    var after = task.points().get(next + 1).pose().getTranslation();
    return after.minus(from).getAngle().orElseThrow();
  }

  // 普通门两侧共用切向。路径切向独立于轮组平移时车头的朝向。
  private boolean curve(Translation2d from, Translation2d to, Point point) {
    double length = from.getDistance(to);
    if (length < .04) return false;
    var incoming = tangent;
    if (incoming == null) incoming = to.minus(from).getAngle().orElseThrow();
    var outgoing = exitDirection(from, to, point);
    for (double scale : new double[] {.39, .26, .15}) {
      double arm = length * scale;
      var begin = new Waypoint(null, from, from.plus(new Translation2d(arm, incoming)));
      var finish = new Waypoint(to.minus(new Translation2d(arm, outgoing)), to, null);
      var path =
          new PathPlannerPath(
              List.of(begin, finish),
              limits,
              null,
              new GoalEndState(0, point.pose().getRotation()));
      var positions = coordinates(path);
      if (positions.length >= 2
          && positions[positions.length - 1].getDistance(to) < 1e-6
          && append(positions, point)) {
        tangent = outgoing;
        return true;
      }
    }
    return false;
  }

  private boolean detour(Translation2d[] candidate, Point point) {
    var positions = candidate.clone();
    positions[0] = samples.getLast().position;
    positions[positions.length - 1] = point.pose().getTranslation();
    var outgoing =
        exitDirection(positions[positions.length - 2], positions[positions.length - 1], point);
    if (!point.stop() || task.local()) {
      var actual =
          positions[positions.length - 1]
              .minus(positions[positions.length - 2])
              .getAngle()
              .orElseThrow();
      if (Math.abs(actual.minus(outgoing).getRadians()) > .35) return false;
    }
    if (!append(positions, point)) return false;
    tangent = outgoing;
    return true;
  }

  private boolean append(Translation2d[] positions, Point point) {
    if (samples.size() + positions.length > 512) return false;
    var last = samples.getLast().position;
    var previous = tangent;
    for (int i = 1; i < positions.length; i++) {
      var delta = positions[i].minus(last);
      if (delta.getNorm() < 1e-6 || !canTraverse(task, last, positions[i])) return false;
      if (previous != null
          && Math.abs(delta.getAngle().orElseThrow().minus(previous).getRadians()) > Math.PI / 4)
        return false;
      previous = delta.getAngle().orElseThrow();
      last = positions[i];
    }
    var limit = intervalLimits(next);
    for (int i = 1; i < positions.length; i++)
      samples.add(new PathPoint(positions[i], null, limit));
    return true;
  }

  // 限制区间包括相邻两端。跟随时按门序使用同一要求，不把局部曲率上限当成任务限速。
  private PathConstraints intervalLimits(int index) {
    var point = task.points().get(index);
    var prior = point;
    if (index > 0) prior = task.points().get(index - 1);
    // 区间两端的编辑约束都生效，再与底盘能力取交集。
    double intervalSpeed = Math.min(prior.maxSpeed(), point.maxSpeed());
    double intervalAccel = Math.min(prior.maxAccel(), point.maxAccel());
    return new PathConstraints(
        Math.min(limits.maxVelocityMPS(), intervalSpeed),
        Math.min(limits.maxAccelerationMPSSq(), intervalAccel),
        limits.maxAngularVelocityRadPerSec(),
        limits.maxAngularAccelerationRadPerSecSq());
  }

  private boolean withinLimits(PathPlannerTrajectory trajectory, List<PathPoint> points) {
    var states = trajectory.getStates();
    if (states.size() != points.size()) return false;
    for (int i = 1; i < states.size(); i++) {
      var previous = states.get(i - 1);
      var current = states.get(i);
      var limit = points.get(i).constraints;
      double seconds = current.timeSeconds - previous.timeSeconds;
      if (current.linearVelocity > limit.maxVelocityMPS() + 1e-6
          || Math.abs(current.fieldSpeeds.omega) > limit.maxAngularVelocityRadPerSec() + 1e-6)
        return false;
      if (limit.maxAccelerationMPSSq() < limits.maxAccelerationMPSSq()
          && Math.abs(current.linearVelocity - previous.linearVelocity)
              > limit.maxAccelerationMPSSq() * seconds + 1e-6) return false;
    }
    return true;
  }

  private Plan buildSections(Pose2d pose, ChassisVelocities velocity) {
    Plan current = null;
    int from = 0;
    int initialGate = 0;
    double total = 0;
    for (int i = 0; i < anchors.size(); i++) {
      var point = task.points().get(first + i);
      if (!point.stop()) continue;
      destination = point.pose();
      var points = new ArrayList<>(samples.subList(from, anchors.get(i) + 1));
      points.set(0, new PathPoint(pose.getTranslation()));
      if (points.size() < 3 || !canTraverse(task, pose.getTranslation(), points.get(1).position))
        throw new IllegalArgumentException("join");
      var trajectory = generate(points, pose, velocity);
      if (!validTrajectory(trajectory, pose) || !withinLimits(trajectory, points))
        throw new IllegalArgumentException("invalid trajectory at " + (first + i + 1));

      var gates = sectionGates(trajectory, initialGate, i, from);
      double duration = trajectory.getTotalTimeSeconds();
      total += duration + TrajectoryConstants.SETTLE_STABLE_SECONDS;
      if (total > 14) throw new IllegalArgumentException("route duration");

      // 预检所有停车段，只执行第一段。其余段等停车后按实测位置重建。
      if (current == null) current = plan(trajectory, gates);
      from = anchors.get(i);
      initialGate = i + 1;
      pose = destination;
      velocity = new ChassisVelocities();
    }
    if (current == null) throw new IllegalStateException("no final gate");
    return current;
  }

  private List<Gate> sectionGates(
      PathPlannerTrajectory trajectory, int initialGate, int finalGate, int sampleOffset) {
    var states = trajectory.getStates();
    var gates = new ArrayList<Gate>();
    for (int j = initialGate; j <= finalGate; j++) {
      var required = task.points().get(first + j);
      var state = states.get(anchors.get(j) - sampleOffset);
      var tolerance = TrajectoryConstants.gateConfig().defaultSettle();
      var kind = Kind.SETTLE;
      if (required.face()
          && Math.abs(state.pose.getRotation().minus(required.pose().getRotation()).getRadians())
              > TrajectoryConstants.SETTLE_ANGLE_RADIANS)
        throw new IllegalArgumentException("heading " + (first + j + 1));
      if (!required.stop()) {
        if (state.linearVelocity <= .1)
          throw new IllegalArgumentException("stopped at pass " + (first + j + 1));
        kind = Kind.PASS;
        double angle = 0;
        if (required.face()) angle = TrajectoryConstants.SETTLE_ANGLE_RADIANS;
        tolerance = new Tolerance(TrajectoryConstants.PASS_TOLERANCE_METERS, angle, 0, 0, 0);
      }
      gates.add(
          new Gate(state.timeSeconds, kind, required.pose(), tolerance, intervalLimits(first + j)));
    }
    return gates;
  }

  private static double elapsedMs(long start) {
    return (System.nanoTime() - start) / 1e6;
  }
}
