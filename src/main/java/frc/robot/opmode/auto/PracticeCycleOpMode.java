// 训练场联动示例。导航到原工位，可选近场追球，停稳后按本次反馈依次升降。
// 行驶和升降中都检查许可。失位、取消或故障时撤回本次未完成的请求。
package frc.robot.opmode.auto;

import static org.wpilib.units.Units.Seconds;

import frc.robot.Robot;
import frc.robot.commands.drive.DirectDriveToPose;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.field.FieldConstants;
import frc.robot.field.FieldDefinition;
import frc.robot.opmode.RobotOpMode;
import frc.robot.superstructure.Superstructure.Action;
import frc.robot.superstructure.Superstructure.Goal;
import frc.robot.superstructure.Superstructure.Status;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeCycleOpMode.NAME)
public final class PracticeCycleOpMode extends RobotOpMode {
  public static final String NAME = "practice-cycle";
  private final Pose2d station = FieldConstants.goal(container.fieldDefinition());
  private final PathfindToPose navigation =
      new PathfindToPose(container.pathPlanner())
          .withGoalPose(station)
          .logAs(NAME)
          .onlyWhile(
              () -> canRunCycle() && container.superstructure().unavailableReason().equals("NONE"));
  private Action action;

  public PracticeCycleOpMode(Robot robot) {
    super(robot);
  }

  @Override
  public void disabledPeriodic() {
    navigation.recordPreview();
  }

  @Override
  public void start() {
    super.start();
    var cycle =
        Command.requiring(container.drive())
            .executing(this::run)
            .whenCanceled(() -> Logger.recordOutput("PracticeCycle/Result", "CANCELLED"))
            .whenExited(this::withdraw)
            .named(NAME);
    Scheduler.getDefault().schedule(cycle);
  }

  private void run(Coroutine cycle) {
    var superstructure = container.superstructure();
    var clock = container.now();
    Logger.recordOutput("PracticeCycle/Stage", "RESET");
    Logger.recordOutput("PracticeCycle/Result", "RUNNING");
    Logger.recordOutput("PracticeCycle/Ready", "");

    // 等待根图完成复位。其他故障和练习许可丢失都立即退出。
    while (canRunCycle() && superstructure.unavailableReason().equals("RESETTING")) {
      container.drive().stop();
      cycle.yield();
    }
    if (!canRunCycle()) {
      Logger.recordOutput("PracticeCycle/Result", "NOT_PERMITTED");
      return;
    }
    String blockedBy = superstructure.unavailableReason();
    if (!blockedBy.equals("NONE")) {
      Logger.recordOutput("PracticeCycle/Result", blockedBy);
      return;
    }

    Logger.recordOutput("PracticeCycle/Stage", "NAVIGATE");
    if (!cycle.await(navigation).successful() || !navigation.succeeded()) {
      Logger.recordOutput("PracticeCycle/Result", "NAVIGATION_FAILED");
      return;
    }

    Pose2d parkedAt = station;
    if (container.gamePieceState().getGround().isPresent()) {
      if (!canMoveElevator(station)) {
        Logger.recordOutput("PracticeCycle/Result", "NOT_AT_STATION");
        return;
      }
      var target = new PickupTarget();
      var bridge = container.pathPlanner();
      var track =
          new DirectDriveToPose(bridge, clock)
              .withGoalPose(target::read)
              .withPathConstraints(bridge.constraintsForSpeed(.60));
      Logger.recordOutput("PracticeCycle/Stage", "TRACK");
      var scheduler = cycle.scheduler();
      cycle.fork(track);
      // 跟踪提前结束也要唤醒父协程。到位信号只在保持命令运行时有效。
      var wait =
          cycle.waitUntil(
              () ->
                  !scheduler.isScheduledOrRunning(track)
                      || (track.atGoal() && canMoveElevator(target.goal)),
              Seconds.of(5));
      boolean arrived = !wait.timedOut() && track.atGoal();
      scheduler.cancel(track);
      if (!arrived) {
        Logger.recordOutput(
            "PracticeCycle/Result", target.locked == null ? "NO_TARGET" : "TRACK_FAILED");
        return;
      }
      // 子命令退出后再确认一次。交接后球可能被机构挡住，只继续检查冻结的停车点。
      var confirmed = target.read();
      if (confirmed.isEmpty() || !canMoveElevator(confirmed.get())) {
        Logger.recordOutput("PracticeCycle/Result", "TARGET_LOST");
        return;
      }
      parkedAt = confirmed.get();
    }

    for (var goal : List.of(Goal.UPPER, Goal.LOWER)) {
      if (!canMoveElevator(parkedAt)) {
        Logger.recordOutput("PracticeCycle/Result", "NOT_AT_STATION");
        return;
      }
      action = superstructure.request(goal);
      Logger.recordOutput("PracticeCycle/Stage", goal.name());
      // 只给接收请求限时，运动超时由电梯自己处理。
      double acceptBy = clock.getAsDouble() + .25;
      while (!action.isFinished()) {
        if (action.status() == Status.PENDING && clock.getAsDouble() >= acceptBy) {
          Logger.recordOutput("PracticeCycle/Result", "PENDING_TIMEOUT");
          return;
        }
        cycle.yield();
        if (!canMoveElevator(parkedAt)) {
          Logger.recordOutput("PracticeCycle/Result", "LOST_PERMISSION");
          return;
        }
      }
      if (!action.ready()) {
        Logger.recordOutput("PracticeCycle/Result", action.blockedBy());
        return;
      }
      Logger.recordOutput("PracticeCycle/Ready", goal.name());
    }
    Logger.recordOutput("PracticeCycle/Stage", "COMPLETE");
    Logger.recordOutput("PracticeCycle/Result", "SUCCESS");
  }

  // 每次启动只锁一颗。工位前的短通道已知净空，目标按工位朝向留出车心到球心的距离。
  private final class PickupTarget {
    private Translation2d locked;
    private double captureTime = Double.NEGATIVE_INFINITY;
    private Pose2d goal;

    Optional<Pose2d> read() {
      var pose = container.poseState();
      var frame = container.gamePieceState().getGround().orElseThrow();
      if (!canRunCycle()
          || !container.superstructure().unavailableReason().equals("NONE")
          || !pose.precise()
          || pose.getPoseAt(frame.captureTime()).isEmpty()
          || frame.centers().isEmpty()
          || pose.getPose().getTranslation().getDistance(station.getTranslation()) > .50) {
        return Optional.empty();
      }
      if (frame.captureTime() != captureTime) {
        var candidates =
            frame.centers().stream()
                .map(p -> p.toPose2d().relativeTo(station).getTranslation())
                .toList();
        var match = match(candidates);
        if (match == null) {
          return Optional.empty();
        }
        locked = match;
        captureTime = frame.captureTime();
        var offset = new Translation2d(match.getX() - .85, match.getY());
        goal =
            new Pose2d(
                station.getTranslation().plus(offset.rotateBy(station.getRotation())),
                station.getRotation());
        Logger.recordOutput(
            "PracticeCycle/LockedFuel",
            station.getTranslation().plus(match.rotateBy(station.getRotation())));
      }
      if (!container
          .pathPlanner()
          .grid()
          .isSegmentFree(pose.getPose().getTranslation(), goal.getTranslation())) {
        return Optional.empty();
      }
      return Optional.of(goal);
    }

    private Translation2d match(List<Translation2d> candidates) {
      var reference = locked;
      if (reference == null) {
        reference =
            candidates.stream()
                .filter(this::inWindow)
                .min(
                    Comparator.comparingDouble((Translation2d p) -> Math.abs(p.getY()))
                        .thenComparingDouble(Translation2d::getX)
                        .thenComparingDouble(Translation2d::getY))
                .orElse(null);
        if (reference == null) {
          return null;
        }
      }

      Translation2d unique = null;
      for (var point : candidates) {
        if (point.getDistance(reference) > .15) {
          continue;
        }
        if (unique != null || !inWindow(point)) {
          return null;
        }
        unique = point;
      }
      return unique;
    }

    private boolean inWindow(Translation2d p) {
      return p.getX() >= .90 && p.getX() <= 1.10 && Math.abs(p.getY()) <= .30;
    }
  }

  private boolean canRunCycle() {
    return container.fieldDefinition() == FieldDefinition.PRACTICE
        && container.alliance().isPresent()
        && !RobotState.isFMSAttached()
        && !RobotState.isEStopped();
  }

  private boolean canMoveElevator(Pose2d parkedAt) {
    var pose = container.poseState();
    var error = pose.getPose().relativeTo(parkedAt);
    var speed = pose.getVelocity();
    boolean inPosition = error.getTranslation().getNorm() <= .03;
    boolean aligned = Math.abs(error.getRotation().getDegrees()) <= 1.5;
    boolean stopped = Math.hypot(speed.vx, speed.vy) <= .10 && Math.abs(speed.omega) <= .12;
    boolean available = container.superstructure().unavailableReason().equals("NONE");
    boolean parked = pose.precise() && inPosition && aligned && stopped;
    return canRunCycle() && available && parked;
  }

  private void withdraw() {
    if (action != null && !action.isFinished()) {
      action.withdraw();
    }
    action = null;
    container.drive().stop();
  }

  @Override
  public void close() {
    navigation.clearPreview();
  }
}
