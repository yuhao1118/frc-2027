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
import frc.robot.pathplanning.GatedTrajectoryFollower.Gate;
import frc.robot.pathplanning.GatedTrajectoryFollower.Kind;
import frc.robot.pathplanning.GatedTrajectoryFollower.Reference;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tolerance;
import frc.robot.subsystems.drive.Drive;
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

  private static final PathConstraints CONSTRAINTS =
      new PathConstraints(
          TrajectoryConstants.PATHFIND_REFERENCE_SPEED,
          TrajectoryConstants.PATHFIND_REFERENCE_ACCELERATION,
          TrajectoryConstants.PATHFIND_OMEGA,
          TrajectoryConstants.PATHFIND_ANGULAR_ACCELERATION);
  private static final Translation2d[] EMPTY = new Translation2d[0];
  private static final double GOAL_TOLERANCE = .001;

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
      return GatedTrajectoryFollower.pointToSegmentDistance(
          position, poses[0].getTranslation(), target);
    }

    public static Plan settle(Pose2d start, Pose2d goal) {
      var stopped = new Reference(goal, new ChassisVelocities());
      return new Plan(
          new GatedTrajectoryFollower(0, goal, time -> stopped), 0, new Pose2d[] {start, goal});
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
  private final List<Translation2d> posts = new ArrayList<>();
  private double[] bounds = {};
  private double[] directions = {};
  private double exclusion;
  private List<Translation2d> restrictedCells = List.of();
  // 0.90 m 方形练习车的外接半径，加独立验收要求的 5 cm。
  private static final double EDGE = Math.hypot(.45, .45) + .05;
  private final List<Translation2d> margins;
  private final PathInputsAutoLogged inputs = new PathInputsAutoLogged();
  private Translation2d start;
  private int requestId;
  private String rejected = "";
  private String submitError = "";

  public static RoutePlanner create(Mode mode, FieldAssembly layout, Drive drive) {
    var map = FieldAssembly.loadGrid(mode, layout);
    if (!map.ready()) return new RoutePlanner(map, null, null);
    var model = Drive.robotConfig(drive.driveModel());
    if (mode == Mode.REPLAY) return new RoutePlanner(map, model, null);
    // 只在装配时加载轨迹采样与跟随所需的类，避免首次接收候选占用大半个周期。
    // 这段局部坐标下的试算立即丢弃。它不调用 AD*、不访问 Drive，也不产生请求。
    warmUp(model);
    return new RoutePlanner(map, model, Search.INSTANCE);
  }

  private static void warmUp(RobotConfig model) {
    var goal = new Pose2d(1, 0, Rotation2d.ZERO);
    var path =
        new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(Pose2d.ZERO, goal),
            CONSTRAINTS,
            null,
            new GoalEndState(0, goal.getRotation()));
    var trajectory = path.generateTrajectory(new ChassisVelocities(), Rotation2d.ZERO, model);
    plan(trajectory, goal).follower().step(0, Pose2d.ZERO, new ChassisVelocities());
  }

  RoutePlanner(Grid map, RobotConfig config, Pathfinder search) {
    this.map = map;
    this.config = config;
    this.search = search;
    end = new GoalEndState(0, map.goal().getRotation());
    margins = map.cornerMargins();
    destination = map.goal();
    if (map.practice()) {
      bounds = map.dimensions("bounds");
      directions = map.dimensions("directions");
      exclusion = EDGE + map.dimensions("postRadius")[0];
      var centers = map.dimensions("posts");
      for (int i = 0; i < centers.length; i += 2)
        posts.add(new Translation2d(centers[i], centers[i + 1]));
      restrictedCells = map.excludedCells(bounds, EDGE, posts, exclusion);
    }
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
  public void begin(Translation2d position, boolean nearby) {
    cancel();
    requestId++;
    rejected = "";
    if (nearby) return;
    submit(position, map.goal());
  }

  private void submit(Translation2d position, Pose2d target) {
    start = position;
    destination = target;
    end = new GoalEndState(0, target.getRotation());
    if (search == null) return;
    try {
      // 只在提交时设置静态凸角余量，点对两端重合表示单格。端点所在格始终留给原图判断。
      var guards = new ArrayList<Pair<Translation2d, Translation2d>>();
      for (var point : margins) {
        if (!map.sameCell(point, start) && !map.sameCell(point, destination.getTranslation())) {
          guards.add(Pair.of(point, point));
        }
      }
      if (task != null && task.local()) {
        for (var cell : restrictedCells) {
          if (!map.sameCell(cell, start) && !map.sameCell(cell, target.getTranslation()))
            guards.add(Pair.of(cell, cell));
        }
      }
      search.setDynamicObstacles(guards, start);
      search.setStartPosition(start);
      search.setGoalPosition(destination.getTranslation());
    } catch (RuntimeException failure) {
      // 提交失败也必须在下一次输入采集时记录，保证回放在同一拍获知。
      submitError = failure.toString();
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
          var path = search.getCurrentPath(CONSTRAINTS, end);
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
  public Optional<Plan> accept(Pose2d pose, ChassisVelocities velocity) {
    if (task != null) return advance(pose, velocity);
    if (start == null || !inputs.newPath || failed()) return Optional.empty();
    inputs.newPath = false;
    long before = System.nanoTime();
    String issue = checkPoints(inputs.points, pose.getTranslation());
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
      if (!valid(trajectory, pose)) {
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
            points, CONSTRAINTS, new GoalEndState(0, destination.getRotation()));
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

  private static Plan plan(PathPlannerTrajectory trajectory, Pose2d goal) {
    var states = trajectory.getStates();
    var poses = new Pose2d[states.size()];
    for (int i = 0; i < poses.length; i++) poses[i] = states.get(i).pose;
    double duration = trajectory.getTotalTimeSeconds();
    var follower =
        new GatedTrajectoryFollower(
            duration,
            goal,
            time -> {
              var sample = trajectory.sample(time);
              return new Reference(sample.pose, sample.fieldSpeeds);
            });
    return new Plan(follower, duration, poses);
  }

  private String checkPoints(Translation2d[] points, Translation2d current) {
    if (points.length < 2) return "EMPTY_PATH";
    if (!map.open(points[0])
        || !map.sameCell(start, points[0])
        || points[0].getDistance(start) > .10) {
      return "WRONG_START";
    }
    if (current.getDistance(start) > .05) return "START_DRIFT";
    var goal = destination.getTranslation();
    var last = points[points.length - 1];
    if (!map.open(last) || goal.getDistance(last) > GOAL_TOLERANCE) return "WRONG_GOAL";
    if (!map.clear(current, points[0]) || !map.clear(last, goal)) return "BLOCKED_CONNECTION";
    for (int i = 1; i < points.length; i++) {
      if (points[i].getDistance(points[i - 1]) < 1e-6) return "DUPLICATE_POINT";
      if (!map.clear(points[i - 1], points[i])) return "BLOCKED_PATH";
    }
    if (current.getDistance(points[1]) < 1e-6 || !map.clear(current, points[1]))
      return "BLOCKED_JOIN";
    return "";
  }

  private boolean valid(PathPlannerTrajectory trajectory, Pose2d pose) {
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
          || !clear(task, previous, state.pose.getTranslation())) return false;
      lastTime = state.timeSeconds;
      previous = state.pose.getTranslation();
    }
    var goal = destination;
    var last = trajectory.getEndState().pose;
    return lastTime > 0
        && trajectory.getInitialPose().equals(pose)
        && previous.getDistance(goal.getTranslation()) <= GOAL_TOLERANCE
        && Math.abs(last.getRotation().minus(goal.getRotation()).getRadians()) <= 1e-6
        && map.clear(previous, goal.getTranslation());
  }

  public boolean clear(Request request, Translation2d a, Translation2d b) {
    if (!map.clear(a, b)) return false;
    if (request == null || !request.local()) return true;
    if (bounds.length != 4) return false;
    if (Math.min(a.getX(), b.getX()) < bounds[0] + EDGE
        || Math.max(a.getX(), b.getX()) > bounds[2] - EDGE
        || Math.min(a.getY(), b.getY()) < bounds[1] + EDGE
        || Math.max(a.getY(), b.getY()) > bounds[3] - EDGE) return false;
    for (var post : posts)
      if (GatedTrajectoryFollower.pointToSegmentDistance(post, a, b) < exclusion) return false;
    return true;
  }

  public boolean ready(Request request) {
    if (request.points().isEmpty()
        || request.points().size() > 32
        || !request.points().getLast().stop()) return false;
    if (!map.matches(request.layout())) return false;
    if (request.local() && (!map.practice() || directions.length != request.points().size()))
      return false;
    for (var point : request.points()) {
      var position = point.pose().getTranslation();
      if (!clear(request, position, position)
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
  public void begin(Request request, int offset, Translation2d position) {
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

  private Optional<Plan> advance(Pose2d pose, ChassisVelocities velocity) {
    if (failed() || invalidSection()) return Optional.empty();
    if (origin.getDistance(pose.getTranslation()) > .05
        || !clear(task, origin, pose.getTranslation())) {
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
      var from = samples.getLast().position;
      var to = point.pose().getTranslation();
      long before = System.nanoTime();
      if (start == null) {
        if (!curve(from, to, point)) {
          submit(from, point.pose());
          return Optional.empty();
        }
      } else {
        if (!inputs.newPath) return Optional.empty();
        inputs.newPath = false;
        String issue = checkPoints(inputs.points, from);
        if (!issue.isEmpty()) {
          rejected = issue;
          return Optional.empty();
        }
        if (!detour(inputs.points, point)) {
          rejected = "BLOCKED_JOIN_" + (next + 1);
          return Optional.empty();
        }
        start = null;
      }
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
              CONSTRAINTS,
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
      if (delta.getNorm() < 1e-6 || !clear(task, last, positions[i])) return false;
      if (previous != null
          && Math.abs(delta.getAngle().orElseThrow().minus(previous).getRadians()) > Math.PI / 4)
        return false;
      previous = delta.getAngle().orElseThrow();
      last = positions[i];
    }
    var prior = point;
    if (next > 0) prior = task.points().get(next - 1);
    var limit =
        new PathConstraints(
            Math.min(CONSTRAINTS.maxVelocityMPS(), Math.min(prior.maxSpeed(), point.maxSpeed())),
            Math.min(
                CONSTRAINTS.maxAccelerationMPSSq(), Math.min(prior.maxAccel(), point.maxAccel())),
            CONSTRAINTS.maxAngularVelocityRadPerSec(),
            CONSTRAINTS.maxAngularAccelerationRadPerSecSq());
    for (int i = 1; i < positions.length; i++)
      samples.add(new PathPoint(positions[i], null, limit));
    return true;
  }

  private static boolean withinLimits(PathPlannerTrajectory trajectory, List<PathPoint> points) {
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
      if (limit.maxAccelerationMPSSq() < CONSTRAINTS.maxAccelerationMPSSq()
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
      if (points.size() < 3 || !clear(task, pose.getTranslation(), points.get(1).position))
        throw new IllegalArgumentException("join");
      var trajectory = generate(points, pose, velocity);
      if (!valid(trajectory, pose) || !withinLimits(trajectory, points))
        throw new IllegalArgumentException("invalid trajectory at " + (first + i + 1));
      var states = trajectory.getStates();
      var gates = new ArrayList<Gate>();
      for (int j = initialGate; j <= i; j++) {
        var required = task.points().get(first + j);
        var state = states.get(anchors.get(j) - from);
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
        gates.add(new Gate(state.timeSeconds, kind, required.pose(), tolerance));
      }
      double duration = trajectory.getTotalTimeSeconds();
      total += duration + TrajectoryConstants.SETTLE_STABLE_SECONDS;
      if (total > 14) throw new IllegalArgumentException("route duration");
      if (current == null) {
        var follower =
            new GatedTrajectoryFollower(
                duration,
                gates,
                time -> {
                  var sample = trajectory.sample(time);
                  return new Reference(sample.pose, sample.fieldSpeeds);
                });
        current =
            new Plan(
                follower,
                duration,
                states.stream().map(state -> state.pose).toArray(Pose2d[]::new));
      }
      from = anchors.get(i);
      initialGate = i + 1;
      pose = destination;
      velocity = new ChassisVelocities();
    }
    if (current == null) throw new IllegalStateException("no final gate");
    return current;
  }

  private static double elapsedMs(long start) {
    return (System.nanoTime() - start) / 1e6;
  }
}
