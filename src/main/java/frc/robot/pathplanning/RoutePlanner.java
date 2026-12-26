// 两种 v3 入口共用一个 PathPlanner 搜索实例。后台只做官方 AD* 搜索。
// 主线程按周期记录原始点，校验后重建时间轨迹。回放走相同校验和建轨，不启动搜索。
package frc.robot.pathplanning;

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
import java.util.function.BiPredicate;
import java.util.function.DoubleFunction;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile.State;
import org.wpilib.util.Pair;

public final class RoutePlanner {
  public record Point(
      Pose2d pose, boolean face, boolean stop, double maxSpeed, double maxAccel, int extraTurns) {
    public Point(Pose2d pose, boolean face, boolean stop, double maxSpeed, double maxAccel) {
      this(pose, face, stop, maxSpeed, maxAccel, 0);
    }
  }

  /** 起点在启动时由 PoseState 提供。切向按门排列，排除格只提示搜索，线段还须逐段通过检查。 */
  public record Request(
      String name,
      String layout,
      List<Point> points,
      List<Rotation2d> tangents,
      List<Translation2d> excludedCells,
      BiPredicate<Translation2d, Translation2d> allowsSegment) {
    public Request {
      points = List.copyOf(points);
      tangents = List.copyOf(tangents);
      excludedCells = List.copyOf(excludedCells);
    }

    public Request(String name, String layout, List<Point> points) {
      this(name, layout, points, List.of(), List.of(), (a, b) -> true);
    }

    public Pose2d goal() {
      if (points.isEmpty()) return Pose2d.ZERO;
      return points.getLast().pose();
    }
  }

  private static final Translation2d[] EMPTY = new Translation2d[0];
  private static final double GOAL_TOLERANCE_METERS = .001;
  private static final double MAX_START_DRIFT_METERS = .05;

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

  /** 交给命令的当前停车段。跟随器独占本段进度，过门方向按本段编号。 */
  public record Plan(
      GatedTrajectoryFollower follower,
      double duration,
      Pose2d[] poses,
      Request route,
      List<Rotation2d> crossingDirections,
      boolean multiTurn) {
    public Plan {
      crossingDirections = List.copyOf(crossingDirections);
    }

    static Plan nearbyGoal(Pose2d start, Pose2d goal, PathConstraints limits) {
      var stopped = new Reference(goal, new ChassisVelocities());
      return new Plan(
          new GatedTrajectoryFollower(0, goal, limits, time -> stopped),
          0,
          new Pose2d[] {start, goal},
          null,
          List.of(),
          false);
    }

    static Plan liveGoal(PathPlannerTrajectory trajectory, Pose2d goal, PathConstraints limits) {
      var stop = Gate.finalStop(trajectory.getTotalTimeSeconds(), goal);
      return fromTrajectory(trajectory, List.of(stop), limits, null, List.of(), null);
    }

    static Plan segmentGoal(
        PathPlannerTrajectory trajectory,
        List<Gate> gates,
        PathConstraints limits,
        Request route,
        List<Rotation2d> directions,
        DoubleFunction<State> spin) {
      // 后续停车段只做预检，实际方向要等停车后从实测位置重建。
      return fromTrajectory(
          trajectory, gates, limits, route, directions.subList(0, gates.size()), spin);
    }

    private static Plan fromTrajectory(
        PathPlannerTrajectory trajectory,
        List<Gate> gates,
        PathConstraints limits,
        Request route,
        List<Rotation2d> directions,
        DoubleFunction<State> spin) {
      double duration = trajectory.getTotalTimeSeconds();
      var follower =
          new GatedTrajectoryFollower(
              duration,
              gates,
              limits,
              time -> {
                var sample = trajectory.sample(time);
                if (spin == null) return new Reference(sample.pose, sample.fieldSpeeds);
                // 每拍按跟随相位计算车头与角速度，避免稀疏平移节点间的线性插角。
                var angle = spin.apply(time);
                var pose = new Pose2d(sample.pose.getTranslation(), new Rotation2d(angle.position));
                var linear = sample.fieldSpeeds;
                return new Reference(
                    pose, new ChassisVelocities(linear.vx, linear.vy, angle.velocity));
              });
      var poses = trajectory.getStates().stream().map(state -> state.pose).toArray(Pose2d[]::new);
      return new Plan(follower, duration, poses, route, directions, spin != null);
    }

    /** 就近停车直接以终点作参考，偏差按到短线段的距离计算。 */
    public double trackingError(Translation2d position, Translation2d target) {
      if (duration > 0) return position.getDistance(target);
      return FieldGeometry.distanceToSegment(position, poses[0].getTranslation(), target);
    }

    public boolean crossingGateForward(Request request, int index, ChassisVelocities field) {
      if (request != route || index < 0 || index >= crossingDirections.size()) return false;
      if (Math.hypot(field.vx, field.vy) <= TrajectoryConstants.SETTLE_SPEED_METERS_PER_SECOND)
        return false;
      var direction = crossingDirections.get(index);
      return field.vx * direction.getCos() + field.vy * direction.getSin() > .10;
    }
  }

  private final Grid map;
  private final PathConstraints limits;
  private final RouteTrajectoryGenerator trajectories;
  private final Pathfinder search;
  private final PathInputsAutoLogged inputs = new PathInputsAutoLogged();
  private final List<Translation2d> margins = new ArrayList<>();
  private Translation2d searchStart;
  private Pose2d searchGoal;
  private int requestId;
  private String rejected = "";
  private boolean startRefreshAttempted;
  private String submitError = "";

  private RouteDraft draft;

  public static RoutePlanner create(Mode mode, FieldAssembly layout, Drive drive) {
    var map = FieldAssembly.loadGrid(mode, layout);
    Pathfinder search = null;
    if (map.ready() && mode == Mode.SIM) search = Search.INSTANCE;
    var planner = new RoutePlanner(map, drive.driveModel(), search);
    if (search != null) planner.warmUp();
    return planner;
  }

  RoutePlanner(Grid map, DriveModel drive, Pathfinder search) {
    this.map = map;
    var config = Drive.robotConfig(drive);
    limits = TrajectoryConstants.navigationLimits(drive, config);
    trajectories = new RouteTrajectoryGenerator(config, limits, drive.maxSteerRate());
    this.search = search;
    if (map.ready()) collectSearchHints();
  }

  // 用同一条合成直线预热单目标和带自转的分段建轨，不提交搜索或运动请求。
  private void warmUp() {
    // 用接近长段的点数预热库内计算。直线只生成样本，不代表地图上的可通行距离。
    var goal = new Pose2d(24, 0, Rotation2d.ZERO);
    var stop = new Point(goal, true, true, 2, 2, 1);
    var path =
        new PathPlannerPath(
            PathPlannerPath.waypointsFromPoses(Pose2d.ZERO, goal),
            new PathConstraints(
                stop.maxSpeed(),
                stop.maxAccel(),
                limits.maxAngularVelocityRadPerSec(),
                limits.maxAngularAccelerationRadPerSecSq()),
            null,
            new GoalEndState(0, goal.getRotation()));
    var trajectory =
        trajectories.generateLiveTrajectory(
            coordinates(path), Pose2d.ZERO, new ChassisVelocities(), goal, map);
    Plan.liveGoal(trajectory, goal, limits)
        .follower()
        .step(0, Pose2d.ZERO, new ChassisVelocities());

    var segment =
        trajectories.generateSegmentTrajectory(
            path.getAllPathPoints(), Pose2d.ZERO, new ChassisVelocities(), goal.getRotation());
    trajectories.applySpinProfile(segment, Pose2d.ZERO, stop);
  }

  public PathConstraints limits() {
    return limits;
  }

  public Grid map() {
    return map;
  }

  public int requestId() {
    return requestId;
  }

  public String rejectionReason() {
    return rejected;
  }

  public boolean canTraverse(Request request, Translation2d a, Translation2d b) {
    if (!map.isSegmentFree(a, b)) return false;
    return request == null || request.allowsSegment().test(a, b);
  }

  public boolean isValidRequest(Request request) {
    if (request.points().isEmpty()
        || request.points().size() > 32
        || !request.points().getLast().stop()) return false;
    if (!map.matches(request.layout())) return false;
    if (!request.tangents().isEmpty() && request.tangents().size() != request.points().size())
      return false;
    for (var direction : request.tangents()) {
      if (!Double.isFinite(direction.getRadians())) return false;
    }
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

  /** 近目标当场交付，不提交搜索。 */
  public Plan startNearbyGoal(Pose2d pose, Pose2d goal) {
    beginRequest(0);
    return Plan.nearbyGoal(pose, goal, limits);
  }

  public void startLiveGoal(Translation2d position, Pose2d goal) {
    beginRequest(0);
    submitSearch(position, goal);
  }

  /** 停车等待后只从实测位置重新规划余段，沿用整条路线的请求号。 */
  public void startSegmentGoal(Request request, int passedGates, Translation2d position) {
    beginRequest(passedGates);
    draft = new RouteDraft(request, passedGates, position);
  }

  private void beginRequest(int passedGates) {
    cancel();
    if (passedGates == 0) requestId++;
    rejected = "";
  }

  /** 在发布位姿后、调度前调用一次。非等待期也要记录空值，避免回放沿用上次的候选。 */
  public void readInputs() {
    if (!map.ready()) return;
    clearInputs();
    long before = System.nanoTime();
    if (draft != null && search != null) {
      inputs.request = requestId;
      inputs.interval = draft.nextGate + 1;
    }
    if (searchStart != null && search != null) readSearchResult();
    Logger.processInputs("Pathfinding/Inputs", inputs);
    // 编号只校验回放输入窗口。无编号的库结果还必须通过当前区间的真实端点和整段检查。
    if (draft != null
        && inputs.newPath
        && (inputs.request != requestId || inputs.interval != draft.nextGate + 1)) {
      inputs.error = "candidate window";
    }
    if (searchStart != null) Logger.recordOutput("Pathfinding/ReceiveMs", elapsedMs(before));
  }

  /** 单目标只取第一条合格候选。多点每拍接入一个门，接完后预检所有停车段。 */
  public Optional<Plan> pollPlan(Pose2d pose, ChassisVelocities velocity) {
    if (searchFailed()) return Optional.empty();
    if (draft != null) return draft.pollSegmentGoal(pose, velocity);
    return pollLiveGoal(pose, velocity);
  }

  public boolean searchFailed() {
    return !inputs.error.isEmpty();
  }

  public boolean segmentFailed() {
    return draft != null && searchStart == null && !rejected.isEmpty();
  }

  public void cancel() {
    draft = null;
    searchStart = null;
    submitError = "";
    clearInputs();
  }

  private Optional<Plan> pollLiveGoal(Pose2d pose, ChassisVelocities velocity) {
    if (searchStart == null || !inputs.newPath) return Optional.empty();

    long before = System.nanoTime();
    String issue = consumeCandidate(pose.getTranslation(), null);
    Logger.recordOutput("Pathfinding/ValidateMs", elapsedMs(before));
    if (!issue.isEmpty()) {
      rejected = issue;
      return Optional.empty();
    }

    long build = System.nanoTime();
    try {
      var trajectory =
          trajectories.generateLiveTrajectory(inputs.points, pose, velocity, searchGoal, map);
      if (!isValidTrajectory(trajectory, pose, searchGoal, null)) {
        rejected = "INVALID_TRAJECTORY";
        return Optional.empty();
      }
      var accepted = Plan.liveGoal(trajectory, searchGoal, limits);
      searchStart = null;
      return Optional.of(accepted);
    } catch (RuntimeException failure) {
      rejected = "GENERATION_FAILED";
      Logger.recordOutput("Pathfinding/GenerationError", failure.toString());
      return Optional.empty();
    } finally {
      Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(build));
    }
  }

  // 仅在多点任务中存在。等待绕障时保留当前门。停车后按实测位置另建草稿。
  private final class RouteDraft {
    private final Request request;
    private final int firstGate;
    private final Translation2d routeStart;
    private final List<PathPoint> samples = new ArrayList<>();
    private final List<Integer> anchors = new ArrayList<>();
    private final List<Rotation2d> crossingDirections = new ArrayList<>();
    private int nextGate;
    private Rotation2d tangent;

    RouteDraft(Request request, int passedGates, Translation2d position) {
      this.request = request;
      firstGate = passedGates;
      nextGate = passedGates;
      routeStart = position;
      samples.add(new PathPoint(position));
    }

    private Optional<Plan> pollSegmentGoal(Pose2d pose, ChassisVelocities velocity) {
      if (segmentFailed()) return Optional.empty();
      if (routeStart.getDistance(pose.getTranslation()) > MAX_START_DRIFT_METERS
          || !canTraverse(request, routeStart, pose.getTranslation())) {
        rejected = "START_DRIFT";
        return Optional.empty();
      }
      try {
        long before = System.nanoTime();
        if (nextGate < request.points().size()) {
          if (connectNextGate()) {
            Logger.recordOutput("Pathfinding/ValidateMs", elapsedMs(before));
            Logger.recordOutput("Pathfinding/Interval", nextGate);
          }
          return Optional.empty();
        }
        var plan = preflightSegments(pose, velocity);
        Logger.recordOutput("Pathfinding/GenerateMs", elapsedMs(before));
        return Optional.of(plan);
      } catch (RuntimeException failure) {
        searchStart = null;
        rejected = "INVALID_SECTION_" + Math.min(nextGate + 1, request.points().size());
        Logger.recordOutput("Pathfinding/GenerationError", failure.toString());
      }
      return Optional.empty();
    }

    private boolean connectNextGate() {
      var point = request.points().get(nextGate);
      if (!appendGatePath(point)) return false;
      rejected = "";
      anchors.add(samples.size() - 1);
      crossingDirections.add(tangent);
      if (point.face())
        samples.getLast().rotationTarget = new RotationTarget(nextGate, point.pose().getRotation());
      if (point.stop()) tangent = null;
      nextGate++;
      return true;
    }

    // 先尝试平滑直连。需要绕障时提交搜索，后续周期再检查候选。
    private boolean appendGatePath(Point point) {
      var from = samples.getLast().position;
      if (searchStart == null) {
        if (appendDirectCurve(from, point)) return true;
        submitSearch(from, point.pose());
        return false;
      }

      if (!inputs.newPath) return false;
      rejected = consumeCandidate(from, request);
      if (!rejected.isEmpty()) return false;
      if (!appendSearchDetour(inputs.points, point)) {
        rejected = "BLOCKED_JOIN_" + (nextGate + 1);
        return false;
      }
      searchStart = null;
      return true;
    }

    private Rotation2d gateTangent(Translation2d from, Translation2d to, Point point) {
      if (!request.tangents().isEmpty()) return request.tangents().get(nextGate);
      if (point.stop()) return to.minus(from).getAngle().orElseThrow();
      var after = request.points().get(nextGate + 1).pose().getTranslation();
      return after.minus(from).getAngle().orElseThrow();
    }

    // 普通门两侧共用切向。路径切向独立于轮组平移时车头的朝向。
    private boolean appendDirectCurve(Translation2d from, Point point) {
      var to = point.pose().getTranslation();
      double length = from.getDistance(to);
      if (length < .04) return false;
      var incoming = tangent;
      if (incoming == null) incoming = to.minus(from).getAngle().orElseThrow();
      var outgoing = gateTangent(from, to, point);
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
            && appendValidatedSegment(positions, point)) {
          tangent = outgoing;
          return true;
        }
      }
      return false;
    }

    private boolean appendSearchDetour(Translation2d[] candidate, Point point) {
      var positions = candidate.clone();
      positions[0] = samples.getLast().position;
      positions[positions.length - 1] = point.pose().getTranslation();
      var outgoing =
          gateTangent(positions[positions.length - 2], positions[positions.length - 1], point);
      if (!point.stop() || !request.tangents().isEmpty()) {
        var actual =
            positions[positions.length - 1]
                .minus(positions[positions.length - 2])
                .getAngle()
                .orElseThrow();
        if (Math.abs(actual.minus(outgoing).getRadians()) > .35) return false;
      }
      if (!appendValidatedSegment(positions, point)) return false;
      tangent = outgoing;
      return true;
    }

    private boolean appendValidatedSegment(Translation2d[] positions, Point point) {
      if (samples.size() + positions.length > 512) return false;
      var last = samples.getLast().position;
      var previous = tangent;
      for (int i = 1; i < positions.length; i++) {
        var delta = positions[i].minus(last);
        if (delta.getNorm() < 1e-6 || !canTraverse(request, last, positions[i])) return false;
        if (previous != null
            && Math.abs(delta.getAngle().orElseThrow().minus(previous).getRadians()) > Math.PI / 4)
          return false;
        previous = delta.getAngle().orElseThrow();
        last = positions[i];
      }
      var limit = intervalLimits(nextGate);
      for (int i = 1; i < positions.length; i++)
        samples.add(new PathPoint(positions[i], null, limit));
      return true;
    }

    // 限制区间包括相邻两端。跟随时按门序使用同一要求，不把局部曲率上限当成任务限速。
    private PathConstraints intervalLimits(int index) {
      var point = request.points().get(index);
      var prior = point;
      if (index > 0) prior = request.points().get(index - 1);
      // 区间两端的编辑约束都生效，再与底盘能力取交集。
      double intervalSpeed = Math.min(prior.maxSpeed(), point.maxSpeed());
      double intervalAccel = Math.min(prior.maxAccel(), point.maxAccel());
      return new PathConstraints(
          Math.min(limits.maxVelocityMPS(), intervalSpeed),
          Math.min(limits.maxAccelerationMPSSq(), intervalAccel),
          limits.maxAngularVelocityRadPerSec(),
          limits.maxAngularAccelerationRadPerSecSq());
    }

    // 先预检余下所有停车段，仅交付第一段。
    private Plan preflightSegments(Pose2d pose, ChassisVelocities velocity) {
      Plan current = null;
      int from = 0;
      int initialGate = 0;
      double total = 0;
      for (int i = 0; i < anchors.size(); i++) {
        var point = request.points().get(firstGate + i);
        if (!point.stop()) continue;
        var stop = point.pose();
        var points = new ArrayList<>(samples.subList(from, anchors.get(i) + 1));
        points.set(0, new PathPoint(pose.getTranslation()));
        if (points.size() < 3
            || !canTraverse(request, pose.getTranslation(), points.get(1).position))
          throw new IllegalArgumentException("join");
        var trajectory =
            trajectories.generateSegmentTrajectory(points, pose, velocity, stop.getRotation());
        var spin = trajectories.applySpinProfile(trajectory, pose, point);
        if (!isValidTrajectory(trajectory, pose, stop, request)
            || !respectsSegmentLimits(trajectory, points))
          throw new IllegalArgumentException("invalid trajectory at " + (firstGate + i + 1));

        var gates = buildSegmentGates(trajectory, initialGate, i, from);
        double duration = trajectory.getTotalTimeSeconds();
        total += duration + TrajectoryConstants.SETTLE_STABLE_SECONDS;
        if (total > 14) throw new IllegalArgumentException("route duration");

        if (current == null)
          current = Plan.segmentGoal(trajectory, gates, limits, request, crossingDirections, spin);
        from = anchors.get(i);
        initialGate = i + 1;
        pose = stop;
        velocity = new ChassisVelocities();
      }
      if (current == null) throw new IllegalStateException("no final gate");
      return current;
    }

    private boolean respectsSegmentLimits(
        PathPlannerTrajectory trajectory, List<PathPoint> points) {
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

    private List<Gate> buildSegmentGates(
        PathPlannerTrajectory trajectory, int initialGate, int finalGate, int sampleOffset) {
      var states = trajectory.getStates();
      var gates = new ArrayList<Gate>();
      var defaults = TrajectoryConstants.gateConfig();
      for (int j = initialGate; j <= finalGate; j++) {
        var required = request.points().get(firstGate + j);
        var state = states.get(anchors.get(j) - sampleOffset);
        var tolerance = defaults.defaultSettle();
        var kind = Kind.SETTLE;
        if (required.face()
            && Math.abs(state.pose.getRotation().minus(required.pose().getRotation()).getRadians())
                > TrajectoryConstants.SETTLE_ANGLE_RADIANS)
          throw new IllegalArgumentException("heading " + (firstGate + j + 1));
        if (!required.stop()) {
          if (state.linearVelocity <= .1)
            throw new IllegalArgumentException("stopped at pass " + (firstGate + j + 1));
          kind = Kind.PASS;
          tolerance = defaults.defaultPass();
          if (required.face())
            tolerance =
                new Tolerance(
                    TrajectoryConstants.PASS_TOLERANCE_METERS,
                    TrajectoryConstants.SETTLE_ANGLE_RADIANS,
                    0,
                    0,
                    0);
        }
        gates.add(
            new Gate(
                state.timeSeconds,
                kind,
                required.pose(),
                tolerance,
                intervalLimits(firstGate + j)));
      }
      return gates;
    }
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
        if (map.isCellFree(col, row) && needsCornerMargin(col, row))
          margins.add(map.cellCenter(col, row));
      }
    }
  }

  // 只在凸角的外法向留一格搜索余量，不能把整面平墙往外推。
  private boolean needsCornerMargin(int x, int y) {
    if (besideCorner(x - 1, y) || besideCorner(x + 1, y)) return true;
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

  private void submitSearch(Translation2d position, Pose2d target) {
    startRefreshAttempted = false;
    searchStart = position;
    searchGoal = target;
    if (search == null) return;
    var guards = new ArrayList<Pair<Translation2d, Translation2d>>();
    var goal = target.getTranslation();
    addSearchObstacles(guards, margins, searchStart, goal);
    if (draft != null) addSearchObstacles(guards, draft.request.excludedCells(), searchStart, goal);

    try {
      search.setDynamicObstacles(guards, searchStart);
      search.setStartPosition(searchStart);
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
      Translation2d searchStart,
      Translation2d goal) {
    for (var cell : cells) {
      if (map.sharesGridCell(cell, searchStart) || map.sharesGridCell(cell, goal)) continue;
      guards.add(Pair.of(cell, cell));
    }
  }

  private void readSearchResult() {
    if (!submitError.isEmpty()) {
      inputs.error = submitError;
      return;
    }
    try {
      if (!search.isNewPathAvailable()) return;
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
    for (var point : path.getAllPathPoints()) points.add(point.position);
    if (!points.isEmpty() && !path.getWaypoints().isEmpty()) {
      var anchor = path.getWaypoints().getLast().anchor();
      double gap = points.getLast().getDistance(anchor);
      if (gap > 1e-6 && gap <= .01) points.add(anchor);
    }
    return points.toArray(Translation2d[]::new);
  }

  // 每条候选只消费一次。单目标接实测位置，多点绕障接上个门。
  private String consumeCandidate(Translation2d current, Request request) {
    inputs.newPath = false;
    var points = inputs.points;
    if (points.length < 2) return "EMPTY_PATH";
    if (!map.isCellFree(points[0]) || !map.sharesGridCell(searchStart, points[0]))
      return "WRONG_START";
    boolean withinStartTolerance = current.getDistance(searchStart) <= MAX_START_DRIFT_METERS;
    if (points[0].getDistance(searchStart) > .10) {
      // LocalADStar 同格时不更新精确起点。刷新后仍拒绝旧候选，不重置请求号和计时。
      if (withinStartTolerance) refreshStaleStart();
      return "WRONG_START";
    }
    if (!withinStartTolerance) return "START_DRIFT";
    var goal = searchGoal.getTranslation();
    var last = points[points.length - 1];
    if (!map.isCellFree(last) || goal.getDistance(last) > GOAL_TOLERANCE_METERS)
      return "WRONG_GOAL";
    if (!canTraverse(request, current, points[0]) || !canTraverse(request, last, goal))
      return "BLOCKED_CONNECTION";
    for (int i = 1; i < points.length; i++) {
      if (points[i].getDistance(points[i - 1]) < 1e-6) return "DUPLICATE_POINT";
      if (!canTraverse(request, points[i - 1], points[i])) return "BLOCKED_PATH";
    }
    if (current.getDistance(points[1]) < 1e-6 || !canTraverse(request, current, points[1]))
      return "BLOCKED_JOIN";
    return "";
  }

  private void refreshStaleStart() {
    var goal = searchGoal.getTranslation();
    if (search == null || startRefreshAttempted || map.sharesGridCell(searchStart, goal)) return;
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

  private boolean isValidTrajectory(
      PathPlannerTrajectory trajectory, Pose2d pose, Pose2d goal, Request request) {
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
          || !canTraverse(request, previous, state.pose.getTranslation())) return false;
      lastTime = state.timeSeconds;
      previous = state.pose.getTranslation();
    }
    var last = trajectory.getEndState().pose;
    return lastTime > 0
        && trajectory.getInitialPose().equals(pose)
        && previous.getDistance(goal.getTranslation()) <= GOAL_TOLERANCE_METERS
        && Math.abs(last.getRotation().minus(goal.getRotation()).getRadians()) <= 1e-6
        && canTraverse(request, previous, goal.getTranslation());
  }

  private static double elapsedMs(long start) {
    return (System.nanoTime() - start) / 1e6;
  }
}
