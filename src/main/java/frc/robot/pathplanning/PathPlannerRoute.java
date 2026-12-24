// 两种 v3 入口共用一个 PathPlanner 搜索实例。后台只做官方 AD* 搜索。
// 主线程按周期记录原始点，校验后重建时间轨迹。回放走相同校验和建轨，不启动搜索。
package frc.robot.pathplanning;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.pathfinding.LocalADStar;
import com.pathplanner.lib.pathfinding.Pathfinder;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import frc.robot.Constants.Mode;
import frc.robot.field.FieldAssembly;
import frc.robot.field.NavigationMap;
import frc.robot.pathplanning.GatedTrajectoryFollower.Reference;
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

public final class PathPlannerRoute {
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

  private final NavigationMap map;
  private final RobotConfig config;
  private final Pathfinder search;
  private final GoalEndState end;
  private final List<Translation2d> margins;
  private final PathInputsAutoLogged inputs = new PathInputsAutoLogged();
  private Translation2d start;
  private int requestId;
  private String rejected = "";
  private String submitError = "";

  public static PathPlannerRoute create(Mode mode, FieldAssembly layout, Drive drive) {
    var map = NavigationMap.load(mode, layout);
    if (!map.ready()) return new PathPlannerRoute(map, null, null);
    var model = Drive.robotConfig(drive.driveModel());
    if (mode == Mode.REPLAY) return new PathPlannerRoute(map, model, null);
    // 只在装配时加载轨迹采样与跟随所需的类，避免首次接收候选占用大半个周期。
    // 这段局部坐标下的试算立即丢弃。它不调用 AD*、不访问 Drive，也不产生请求。
    warmUp(model);
    return new PathPlannerRoute(map, model, Search.INSTANCE);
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

  PathPlannerRoute(NavigationMap map, RobotConfig config, Pathfinder search) {
    this.map = map;
    this.config = config;
    this.search = search;
    end = new GoalEndState(0, map.goal().getRotation());
    margins = map.cornerMargins();
  }

  public NavigationMap map() {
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
    start = position;
    if (search == null) return;
    try {
      // 只在提交时设置静态凸角余量，点对两端重合表示单格。端点所在格始终留给原图判断。
      var guards = new ArrayList<Pair<Translation2d, Translation2d>>();
      for (var point : margins) {
        if (!map.sameCell(point, start) && !map.sameCell(point, map.goal().getTranslation())) {
          guards.add(Pair.of(point, point));
        }
      }
      search.setDynamicObstacles(guards, start);
      search.setStartPosition(start);
      search.setGoalPosition(map.goal().getTranslation());
    } catch (RuntimeException failure) {
      // 提交失败也必须在下一次输入采集时记录，保证回放在同一拍获知。
      submitError = failure.toString();
    }
  }

  public void cancel() {
    start = null;
    submitError = "";
    clearInputs();
  }

  private void clearInputs() {
    inputs.newPath = false;
    inputs.points = EMPTY;
    inputs.error = "";
  }

  /** 在发布位姿后、调度前调用一次。非等待期也要记录空值，避免回放沿用上次的候选。 */
  public void readInputs() {
    if (!map.ready()) return;
    clearInputs();
    long before = System.nanoTime();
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
      var path = PathPlannerPath.fromPathPoints(points, CONSTRAINTS, end);
      // 库已在 fromPathPoints 按曲率算出 maxV。当前版本的建轨只读逐点 constraints，
      // 把同一限值交给它做前后向速度规划，末点由 GoalEndState 单独负责。
      for (int i = 1; i < points.size() - 1; i++) {
        var point = points.get(i);
        if (point.maxV < CONSTRAINTS.maxVelocityMPS()) {
          point.constraints =
              new PathConstraints(
                  point.maxV,
                  CONSTRAINTS.maxAccelerationMPSSq(),
                  CONSTRAINTS.maxAngularVelocityRadPerSec(),
                  CONSTRAINTS.maxAngularAccelerationRadPerSecSq());
        }
      }
      var trajectory = path.generateTrajectory(velocity, pose.getRotation(), config);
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
    var goal = map.goal().getTranslation();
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
          || !map.clear(previous, state.pose.getTranslation())) return false;
      lastTime = state.timeSeconds;
      previous = state.pose.getTranslation();
    }
    var goal = map.goal();
    var last = trajectory.getEndState().pose;
    return lastTime > 0
        && trajectory.getInitialPose().equals(pose)
        && previous.getDistance(goal.getTranslation()) <= GOAL_TOLERANCE
        && Math.abs(last.getRotation().minus(goal.getRotation()).getRadians()) <= 1e-6
        && map.clear(previous, goal.getTranslation());
  }

  private static double elapsedMs(long start) {
    return (System.nanoTime() - start) / 1e6;
  }
}
