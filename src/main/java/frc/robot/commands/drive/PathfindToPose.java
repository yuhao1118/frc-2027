// 蓝方自动与按住 Back 共用的 v3 底盘命令。冻结本次起点，只接收一条通过检查的路径。
// 等路、跟随、终点纠偏都有时限。失败和取消交还底盘，不重置定位，不直线兜底。
package frc.robot.commands.drive;

import frc.robot.controls.DriverControls;
import frc.robot.field.NavigationMap;
import frc.robot.pathplanning.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.PathPlannerRoute;
import frc.robot.pathplanning.PathPlannerRoute.Plan;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class PathfindToPose implements Command {
  public static final String AUTO_NAME = "practice-pathfind";
  private static final double WAIT_SECONDS = 1;
  private static final double TOTAL_SECONDS = 14;
  private static final double NEARBY_METERS = .40;
  private static final double MAX_ERROR_METERS = .25;

  public enum Result {
    RUNNING,
    SUCCESS,
    TIMEOUT,
    CANCELLED,
    MANUAL_OVERRIDE,
    FAULT
  }

  public enum Reason {
    NONE,
    UNKNOWN_ALLIANCE,
    RED_ALLIANCE,
    MAP_UNAVAILABLE,
    POSE_NOT_PRECISE,
    INVALID_STATE,
    MOVING,
    BLOCKED_START,
    BLOCKED_SHORT_SEGMENT,
    SEARCH_ERROR,
    PLAN_TIMEOUT,
    TOTAL_TIMEOUT,
    GATE_TIMEOUT,
    BLOCKED_MOTION,
    TRACKING_ERROR,
    MANUAL_OVERRIDE,
    DISABLED,
    RELEASED,
    DISCONNECTED,
    LOCKED,
    ASSIST_CONFLICT,
    INTERRUPTED
  }

  private final Drive drive;
  private final PoseState state;
  private final Supplier<Optional<Alliance>> alliance;
  private final DoubleSupplier clock;
  private final PathPlannerRoute planner;
  private final NavigationMap map;
  private final DriverControls controls;
  private Result result;
  private Reason reason;
  private double started;
  private Translation2d previous;
  private Translation2d previousTarget;
  private Plan plan;
  private boolean previewing;

  public PathfindToPose(
      Drive drive,
      PoseState state,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock,
      PathPlannerRoute planner) {
    this(drive, state, alliance, clock, planner, null);
  }

  public PathfindToPose(
      Drive drive,
      PoseState state,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock,
      PathPlannerRoute planner,
      DriverControls controls) {
    this.drive = drive;
    this.state = state;
    this.alliance = alliance;
    this.clock = clock;
    this.planner = planner;
    map = planner.map();
    this.controls = controls;
  }

  public Reason readiness() {
    var problem = ongoingIssue();
    if (problem != Reason.NONE) return problem;
    var speed = state.getVelocity();
    if (Math.hypot(speed.vx, speed.vy) > TrajectoryConstants.SETTLE_SPEED_METERS_PER_SECOND
        || Math.abs(speed.omega) > TrajectoryConstants.SETTLE_OMEGA_RADIANS_PER_SECOND) {
      return Reason.MOVING;
    }
    var start = state.getPose().getTranslation();
    if (!map.open(start)) return Reason.BLOCKED_START;
    var goal = map.goal().getTranslation();
    if (start.getDistance(goal) <= NEARBY_METERS && !map.clear(start, goal)) {
      return Reason.BLOCKED_SHORT_SEGMENT;
    }
    return Reason.NONE;
  }

  private Reason ongoingIssue() {
    if (controls != null && controls.manualOverride()) return Reason.MANUAL_OVERRIDE;
    var side = alliance.get();
    if (side.isEmpty()) return Reason.UNKNOWN_ALLIANCE;
    if (side.get() != Alliance.BLUE) return Reason.RED_ALLIANCE;
    if (!map.ready()) return Reason.MAP_UNAVAILABLE;
    if (!state.precise()) return Reason.POSE_NOT_PRECISE;
    if (!finite(state.getPose(), state.getVelocity())) return Reason.INVALID_STATE;
    return Reason.NONE;
  }

  private static boolean finite(Pose2d pose, ChassisVelocities speed) {
    return Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians())
        && Double.isFinite(speed.vx)
        && Double.isFinite(speed.vy)
        && Double.isFinite(speed.omega);
  }

  public void preview() {
    if (!previewing) {
      Logger.recordOutput("Pathfinding/Trajectory", new Pose2d[0]);
      Logger.recordOutput("Pathfinding/TargetPose", map.goal());
    }
    previewing = true;
    Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
    Logger.recordOutput("Pathfinding/PreviewPose", state.getPose());
    logReadiness(readiness());
    resetAuto();
  }

  public void clearPreview() {
    if (!previewing) return;
    previewing = false;
    Logger.recordOutput("Pathfinding/Stage", "INACTIVE");
    Logger.recordOutput("Pathfinding/Ready", false);
    Logger.recordOutput("Pathfinding/ReadyReason", "");
    Logger.recordOutput("Pathfinding/TargetPose", Pose2d.ZERO);
    Logger.recordOutput("Auto/Name", "");
    Logger.recordOutput("Auto/TargetPose", Pose2d.ZERO);
  }

  private void logReadiness(Reason problem) {
    Logger.recordOutput("Pathfinding/MapReady", map.ready());
    Logger.recordOutput("Pathfinding/GoalPose", map.goal());
    Logger.recordOutput("Pathfinding/Ready", problem == Reason.NONE);
    Logger.recordOutput("Pathfinding/ReadyReason", problem.name());
    Logger.recordOutput("Pathfinding/RequestId", planner.requestId());
  }

  private void resetAuto() {
    Logger.recordOutput("Auto/Name", AUTO_NAME);
    Logger.recordOutput("Auto/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Auto/TrajectoryName", "");
    Logger.recordOutput("Auto/Duration", 0.);
    Logger.recordOutput("Auto/Gates", 0);
    Logger.recordOutput("Auto/PreviewRejected", "");
    Logger.recordOutput("Auto/RedRejected", alliance.get().orElse(null) == Alliance.RED);
    Logger.recordOutput("Auto/TargetPose", map.goal());
    Logger.recordOutput("Auto/Phase", 0.);
    Logger.recordOutput("Auto/GateIndex", 0);
    Logger.recordOutput("Auto/Clamped", false);
    Logger.recordOutput("Auto/Status", "");
    Logger.recordOutput("Auto/SpeedLimit", TrajectoryConstants.PATHFIND_SPEED);
    Logger.recordOutput("Auto/AccelerationLimit", TrajectoryConstants.PATHFIND_ACCELERATION);
  }

  @Override
  public void run(Coroutine coroutine) {
    long begin = System.nanoTime();
    previewing = false;
    plan = null;
    result = Result.RUNNING;
    reason = Reason.NONE;
    started = clock.getAsDouble();
    var pose = state.getPose();
    previous = pose.getTranslation();
    previousTarget = previous;
    var problem = readiness();
    logReadiness(problem);
    Logger.recordOutput("Pathfinding/StartPose", pose);
    Logger.recordOutput("Pathfinding/TargetPose", pose);
    Logger.recordOutput("Pathfinding/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/ErrorMeters", 0.);
    Logger.recordOutput("Pathfinding/WaitSeconds", 0.);
    Logger.recordOutput("Pathfinding/RejectReason", "");
    Logger.recordOutput("Pathfinding/GenerationError", "");
    Logger.recordOutput("Pathfinding/SubmitMs", 0.);
    Logger.recordOutput("Pathfinding/ReceiveMs", 0.);
    Logger.recordOutput("Pathfinding/StepMs", 0.);
    Logger.recordOutput("Pathfinding/ValidateMs", 0.);
    Logger.recordOutput("Pathfinding/GenerateMs", 0.);
    if (controls == null) {
      Logger.recordOutput("Pathfinding/Source", "AUTO");
      resetAuto();
    } else {
      Logger.recordOutput("Pathfinding/Source", "TELEOP");
    }
    logResult();
    if (problem != Reason.NONE) {
      reject(problem);
      return;
    }
    boolean nearby = previous.getDistance(map.goal().getTranslation()) <= NEARBY_METERS;
    planner.begin(previous, nearby);
    Logger.recordOutput("Pathfinding/SubmitMs", (System.nanoTime() - begin) / 1e6);
    Logger.recordOutput("Pathfinding/RequestId", planner.requestId());
    if (nearby) {
      follow(Plan.settle(pose, map.goal()));
    } else {
      drive.stop();
      Logger.recordOutput("Pathfinding/Stage", "WAITING");
      coroutine.yield();
    }
    while (result == Result.RUNNING) {
      long before = System.nanoTime();
      step(clock.getAsDouble());
      Logger.recordOutput("Pathfinding/StepMs", (System.nanoTime() - before) / 1e6);
      if (result == Result.RUNNING) coroutine.yield();
    }
  }

  private void step(double now) {
    var problem = ongoingIssue();
    if (problem != Reason.NONE) {
      reject(problem);
      return;
    }
    double elapsed = now - started;
    if (elapsed >= TOTAL_SECONDS) {
      finish(Result.TIMEOUT, Reason.TOTAL_TIMEOUT);
      return;
    }
    var pose = state.getPose();
    var position = pose.getTranslation();
    if (!map.clear(previous, position)) {
      finish(Result.FAULT, Reason.BLOCKED_MOTION);
      return;
    }
    previous = position;
    if (plan == null) {
      Logger.recordOutput("Pathfinding/WaitSeconds", elapsed);
      if (elapsed >= WAIT_SECONDS) {
        finish(Result.TIMEOUT, Reason.PLAN_TIMEOUT);
        return;
      }
      if (planner.failed()) {
        finish(Result.FAULT, Reason.SEARCH_ERROR);
        return;
      }
      var candidate = planner.accept(pose, state.getVelocity());
      Logger.recordOutput("Pathfinding/RejectReason", planner.rejected());
      if (candidate.isEmpty()) {
        drive.stop();
        return;
      }
      follow(candidate.get());
    }

    var output = plan.follower().step(now, pose, state.getVelocity());
    if (!finite(output.target(), output.fieldRelativeVelocity())) {
      finish(Result.FAULT, Reason.INVALID_STATE);
      return;
    }
    var target = output.target().getTranslation();
    double error = plan.trackingError(position, target);
    Logger.recordOutput("Pathfinding/TargetPose", output.target());
    Logger.recordOutput("Pathfinding/ErrorMeters", error);
    if (controls == null) {
      Logger.recordOutput("Auto/Phase", output.phaseSeconds());
      Logger.recordOutput("Auto/GateIndex", output.gateIndex());
      Logger.recordOutput("Auto/Clamped", output.clamped());
      Logger.recordOutput("Auto/Status", output.status().name());
      Logger.recordOutput("Auto/TargetPose", output.target());
    }
    if (!map.clear(position, target) || !map.clear(previousTarget, target)) {
      finish(Result.FAULT, Reason.BLOCKED_MOTION);
      return;
    }
    previousTarget = target;
    if (error > MAX_ERROR_METERS) {
      finish(Result.FAULT, Reason.TRACKING_ERROR);
      return;
    }
    if (output.status() == Status.TIMEOUT) {
      finish(Result.TIMEOUT, Reason.GATE_TIMEOUT);
    } else if (output.status() == Status.SUCCESS) {
      finish(Result.SUCCESS, Reason.NONE);
    } else {
      String stage = "FOLLOWING";
      if (output.clamped()) stage = "SETTLING";
      Logger.recordOutput("Pathfinding/Stage", stage);
      drive.runVelocity(output.fieldRelativeVelocity().toRobotRelative(pose.getRotation()));
    }
  }

  private void follow(Plan accepted) {
    plan = accepted;
    Logger.recordOutput("Pathfinding/Trajectory", plan.poses());
    if (controls == null) {
      Logger.recordOutput("Auto/Trajectory", plan.poses());
      Logger.recordOutput("Auto/Duration", plan.duration());
      Logger.recordOutput("Auto/Gates", 1);
    }
  }

  private void reject(Reason issue) {
    if (issue == Reason.MANUAL_OVERRIDE) finish(Result.MANUAL_OVERRIDE, issue);
    else finish(Result.FAULT, issue);
  }

  private void finish(Result status, Reason issue) {
    result = status;
    reason = issue;
    drive.stop();
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    logResult();
  }

  @Override
  public void onExit() {
    planner.cancel();
    drive.stop();
    if (controls != null && (controls.pathfindHeld() || controls.alignmentHeld())) {
      controls.suppressAssist();
    }
  }

  @Override
  public void onCancel() {
    if (result != Result.RUNNING) return;
    result = Result.CANCELLED;
    reason = cancellation();
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    logResult();
  }

  private Reason cancellation() {
    if (!RobotState.isEnabled()) return Reason.DISABLED;
    if (controls == null) return Reason.INTERRUPTED;
    if (!controls.connected()) return Reason.DISCONNECTED;
    if (controls.xLock()) return Reason.LOCKED;
    if (controls.alignmentHeld()) return Reason.ASSIST_CONFLICT;
    if (!controls.pathfindHeld()) return Reason.RELEASED;
    return Reason.INTERRUPTED;
  }

  private void logResult() {
    Logger.recordOutput("Pathfinding/Result", result.name());
    Logger.recordOutput("Pathfinding/Reason", reason.name());
    if (controls == null) {
      Logger.recordOutput("Auto/Result", result.name());
      Logger.recordOutput("Auto/Reason", reason.name());
    }
  }

  public Result result() {
    return result;
  }

  public Reason reason() {
    return reason;
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "PathfindToPose";
  }
}
