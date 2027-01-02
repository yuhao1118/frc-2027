// 用本车实测输入和轮组输出装配原生 Commands v3。
// 直接对位读跟随速度。自动路径的四轮目标和轮力已经由库生成。
package frc.robot.pathplanning;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.commandsv3.PathPlannerCommands;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.PathFollowerGains;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.Waypoint;
import frc.robot.Constants;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Coroutine;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.util.Pair;

public final class PathPlannerBridge implements AutoCloseable {
  public static final EndTolerance DEFAULT_STOP_TOLERANCE =
      new EndTolerance(.01, Math.toRadians(1.5));
  public static final double DEFAULT_STOP_TIMEOUT_SECONDS = 2.0;
  public static final double STALL_TIMEOUT_SECONDS = 2.0;
  private static final double STOP_STABILITY_SECONDS = .10;

  // 两车都按 913.872 mm 方形的外接半径，再留净距和投影误差。
  private static final double CLEARANCE = Math.hypot(.913872, .913872) + .05 + .30;
  private static final double MOTION_MARGIN = .15;
  private static final double OBSTACLE_PREDICTION_SECONDS = .10;
  private final ObstacleState obstacles;

  private final AutoBindings bindings = new AutoBindings();
  private final Drive drive;
  private final PoseState poseState;
  private final Field field;
  private final FieldNavigationGrid grid;
  private final DoubleSupplier clock;
  private final PathConstraints limits;
  private final TunableDouble translationKp = Tunables.addDouble("Pathfinding/KpXy", 5);
  private final TunableDouble headingKp = Tunables.addDouble("Pathfinding/KpHeading", 5);

  public PathPlannerBridge(
      Drive drive,
      PoseState poseState,
      ObstacleState obstacles,
      Field field,
      FieldNavigationGrid grid,
      DoubleSupplier clock) {
    this.drive = drive;
    this.poseState = poseState;
    this.obstacles = obstacles;
    this.field = field;
    this.grid = grid;
    this.clock = clock;
    limits = calculateNavigationLimits(drive);
  }

  /** 障碍是场地状态。每拍随视觉更新，空列表只撤销动态占用。 */
  public void updateDynamicObstacles() {
    if (!grid.ready()) {
      return;
    }

    var boxes = new ArrayList<Pair<Translation2d, Translation2d>>();
    var corners = new ArrayList<Translation2d>();
    // 从曝光时刻起算。每侧保留低速运动余量，预测位移更大时只向前扩。
    var offset = obstacles.getFieldVelocity().times(OBSTACLE_PREDICTION_SECONDS);
    var lower =
        new Translation2d(
            Math.min(-MOTION_MARGIN, offset.getX()) - CLEARANCE,
            Math.min(-MOTION_MARGIN, offset.getY()) - CLEARANCE);
    var upper =
        new Translation2d(
            Math.max(MOTION_MARGIN, offset.getX()) + CLEARANCE,
            Math.max(MOTION_MARGIN, offset.getY()) + CLEARANCE);
    for (var center : obstacles.getSnapshot().centers()) {
      var min = center.plus(lower);
      var max = center.plus(upper);
      boxes.add(new Pair<>(min, max));
      corners.add(min);
      corners.add(max);
    }
    grid.pathfinder().setDynamicObstacles(boxes, poseState.getPose().getTranslation());
    Logger.recordOutput("Pathfinding/DynamicObstacles", corners.toArray(Translation2d[]::new));
  }

  public Drive drive() {
    return drive;
  }

  public PoseState poseState() {
    return poseState;
  }

  public Field field() {
    return field;
  }

  public FieldNavigationGrid grid() {
    return grid;
  }

  public PathConstraints pathConstraints() {
    return limits;
  }

  /** 单点被占时由原生搜索器选择附近的可达落点。 */
  public boolean checkStart(
      Pose2d goal, Optional<PathFollowerGains> gains, BooleanSupplier mayDrive) {
    return checkStart(goal != null && isValidPose(goal), gains, mayDrive);
  }

  /** 动态目标由 Motion 首拍读取并校验，此处只检查发车条件。 */
  public boolean checkLiveStart(Optional<PathFollowerGains> gains, BooleanSupplier mayDrive) {
    return checkStart(true, gains, mayDrive);
  }

  /** 点列即使只有一个点，也必须经过指定位置。 */
  public boolean checkStart(
      List<Pose2d> poses, Optional<PathFollowerGains> gains, BooleanSupplier mayDrive) {
    boolean clear =
        !poses.isEmpty()
            && poses.stream().allMatch(p -> isValidPose(p) && grid.isCellFree(p.getTranslation()));
    return checkStart(clear, gains, mayDrive);
  }

  // 每次只报告第一个发车故障。许可要等前面的检查通过后再读。
  private boolean checkStart(
      boolean validTargets, Optional<PathFollowerGains> gains, BooleanSupplier mayDrive) {
    if (!grid.ready()) {
      recordExit("FAULT", "MAP_UNAVAILABLE");
    } else if (!validTargets) {
      recordExit("FAULT", "INVALID_GOAL");
    } else if (!grid.isCellFree(poseState.getPose().getTranslation())) {
      recordExit("FAULT", "START_BLOCKED");
    } else if (!isStationary()) {
      recordExit("FAULT", "START_MOVING");
    } else if (gains.isEmpty()) {
      recordExit("FAULT", "INVALID_GAINS");
    } else if (!mayDrive.getAsBoolean()) {
      recordExit("FAULT", "NOT_PERMITTED");
    } else {
      return true;
    }
    return false;
  }

  public boolean isValidPose(Pose2d pose) {
    return grid.contains(pose.getTranslation()) && Double.isFinite(pose.getRotation().getRadians());
  }

  public boolean hasValidPoseAndVelocity() {
    return poseState.precise()
        && isValidPose(poseState.getPose())
        && Drive.finite(poseState.getVelocity());
  }

  public boolean isStationary() {
    var speed = poseState.getVelocity();
    return Math.hypot(speed.vx, speed.vy) <= .10 && Math.abs(speed.omega) <= .12;
  }

  /** 原生跟随器已发零速。漂离时重新计算连续停稳时间，截止时间不变。 */
  public boolean awaitStop(
      Coroutine cycle,
      Pose2d goal,
      double timeoutSeconds,
      BooleanSupplier mayDrive,
      EndTolerance tolerance) {
    Logger.recordOutput("Pathfinding/Stage", "SETTLING");
    double deadline = clock.getAsDouble() + timeoutSeconds;
    double stableSince = Double.NaN;
    while (mayDrive.getAsBoolean()) {
      double now = clock.getAsDouble();
      if (now >= deadline) {
        recordExit("TIMEOUT", "NOT_SETTLED");
        return false;
      }
      if (!withinStopTolerance(goal, tolerance)) {
        stableSince = Double.NaN;
      } else if (Double.isNaN(stableSince)) {
        stableSince = now;
      } else if (now - stableSince >= STOP_STABILITY_SECONDS) {
        recordExit("SUCCESS", "SETTLED");
        return true;
      }
      cycle.yield();
    }
    recordExit("FAULT", "UNSAFE");
    return false;
  }

  public static boolean withinTolerance(Pose2d error, EndTolerance tolerance) {
    return error.getTranslation().getNorm() <= tolerance.distanceMeters()
        && Math.abs(error.getRotation().getRadians()) <= tolerance.angleRadians();
  }

  /** 本拍已在停车范围内，按当前角速度外推到稳定窗口末端也不会偏出航向容差。 */
  private boolean withinStopTolerance(Pose2d goal, EndTolerance tolerance) {
    var error = goal.relativeTo(poseState.getPose());
    double angle = error.getRotation().getRadians();
    double predicted = angle - STOP_STABILITY_SECONDS * poseState.getVelocity().omega;
    return withinTolerance(error, tolerance)
        && Math.abs(predicted) <= tolerance.angleRadians()
        && isStationary();
  }

  /** 导航沿用原有的制动余量，距离留一半给撤速后的滑移，航向不变。 */
  public static EndTolerance followerTolerance(EndTolerance stop) {
    return new EndTolerance(stop.distanceMeters() / 2, stop.angleRadians());
  }

  /** 交接距离只影响中间点，未指定时沿用库默认值。 */
  public static PathPlannerPath buildPath(
      List<Pose2d> poses,
      PathConstraints constraints,
      DistanceTransition handoff,
      EndTolerance stopTolerance) {
    var tolerance = followerTolerance(stopTolerance);
    var waypoints =
        poses.stream()
            .map(p -> Waypoint.pose(p.getTranslation(), p.getRotation(), constraints))
            .toList();
    if (handoff == null) {
      return PathPlannerPath.fromWaypoints(waypoints, tolerance);
    }
    return PathPlannerPath.fromWaypoints(waypoints, handoff, tolerance);
  }

  /** 只指定平移上限时，沿用本车的角速度和角加速度。 */
  public PathConstraints constraintsForSpeed(double metersPerSecond) {
    if (metersPerSecond <= 0 || !Double.isFinite(metersPerSecond)) {
      throw new IllegalArgumentException("Speed limit must be finite and positive");
    }
    return new PathConstraints(
        Math.min(limits.maxVelocityMPS(), metersPerSecond),
        limits.maxAngularVelocityRadPerSec(),
        limits.maxAngularAccelerationRadPerSecSq());
  }

  /** 单轴上限由轮速、地面摩擦和轮力共同决定。组合运动仍由轮组生成器约束。 */
  private static PathConstraints calculateNavigationLimits(Drive drive) {
    var limits = drive.limits();
    var config = drive.getRobotConfig();
    var module = config.moduleConfig;
    double motorTorque = module.driveMotor.getTorque(module.driveCurrentLimit) - module.torqueLoss;
    double wheelForce = Math.min(config.maxTorqueFriction, motorTorque) / module.wheelRadiusMeters;
    double maxSpeed = Math.min(limits.maxVelocity(), module.maxDriveVelocityMPS);
    double maxOmega = limits.maxOmega();
    double totalTorque = 0;
    for (double pivotDistance : config.modulePivotDistance) {
      maxOmega = Math.min(maxOmega, module.maxDriveVelocityMPS / pivotDistance);
      totalTorque += wheelForce * pivotDistance;
    }
    return new PathConstraints(maxSpeed, maxOmega, totalTorque / config.MOI);
  }

  /** 命令只在启动时取一次。调参输入由 AdvantageKit 原生 Tunable 后端记录和恢复。 */
  public Optional<PathFollowerGains> readFollowerGains() {
    double xy = translationKp.get();
    double heading = headingKp.get();
    Logger.recordOutput("Pathfinding/KpXy", xy);
    Logger.recordOutput("Pathfinding/KpHeading", heading);
    boolean validXY = xy > 0 && Double.isFinite(xy);
    boolean validHeading = heading > 0 && Double.isFinite(heading);
    if (!validXY || !validHeading) {
      return Optional.empty();
    }
    return Optional.of(
        new PathFollowerGains(
            new PIDConstants(xy, 0, 0),
            PathFollowerGains.DEFAULT.crossTrack(),
            new PIDConstants(heading, 0, 0)));
  }

  /** 绑定本次调度的输出许可和增益。具体运动由调用方通过 PathPlannerCommands 选择。 */
  public PathPlannerCommands createCommands(
      Coroutine cycle, PathFollowerGains gains, BooleanSupplier mayDrive) {
    var scheduler = cycle.scheduler();
    var owner = scheduler.currentCommand();
    int runId = scheduler.runId(owner);
    var config =
        SwerveDriveConfig.builder(drive.getRobotConfig())
            .odometry(poseState::getPose, drive::resetPose)
            .robotRelativeSpeeds(poseState::getVelocity)
            .moduleVelocities(drive::moduleVelocities)
            .output(
                setpoint -> {
                  // 子命令可能在外层取消后才发出最后一次轮组请求，不能覆盖停车或接管。
                  if (scheduler.runId(owner) == runId && mayDrive.getAsBoolean()) {
                    drive.runSetpoint(setpoint);
                  }
                })
            .maxSteerVelocity(drive.limits().maxSteerRate())
            .loopPeriod(Constants.LOOP_PERIOD_SECONDS)
            .followerGains(gains)
            .build();
    return new PathPlannerCommands(config, bindings, drive);
  }

  /** 按住对位还需按手柄限加速度，直接取跟随器的车体速度。 */
  public PathFollower createFollower(PathPlannerPath path, PathFollowerGains gains) {
    var robotConfig = drive.getRobotConfig();
    return new PathFollower(
        path,
        poseState.getPose(),
        poseState.getVelocity(),
        bindings::condition,
        bindings.pathEvents(),
        gains,
        Constants.LOOP_PERIOD_SECONDS,
        robotConfig.maxBrakingAcceleration(),
        robotConfig.moduleConfig,
        drive.limits().maxSteerRate());
  }

  public static void recordGoals(String task, List<Pose2d> goals, String stage) {
    var goal = goals.isEmpty() ? Pose2d.ZERO : goals.getLast();
    Logger.recordOutput("Pathfinding/Name", task);
    Logger.recordOutput("Pathfinding/GoalPose", goal);
    Logger.recordOutput("Pathfinding/Waypoints", goals.toArray(Pose2d[]::new));
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Stage", stage);
    String reason = goals.isEmpty() && stage.equals("PREVIEW") ? "INVALID_GOAL" : "";
    Logger.recordOutput("Pathfinding/Reason", reason);
    String result = stage.equals("FOLLOWING") ? "RUNNING" : "";
    Logger.recordOutput("Pathfinding/Result", result);
  }

  public static void recordExit(String result, String reason) {
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    Logger.recordOutput("Pathfinding/Reason", reason);
    Logger.recordOutput("Pathfinding/Result", result);
  }

  @Override
  public void close() {
    translationKp.close();
    headingKp.close();
  }
}
