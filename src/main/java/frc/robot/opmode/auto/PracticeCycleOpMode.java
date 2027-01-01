// 训练场联动示例。导航到原工位后，依次等待上升和下降的本次到位反馈。
// 行驶和升降中都检查许可。失位、取消或故障时撤回本次未完成的请求。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.field.FieldConstants;
import frc.robot.field.FieldDefinition;
import frc.robot.opmode.RobotOpMode;
import frc.robot.superstructure.Superstructure.Action;
import frc.robot.superstructure.Superstructure.Goal;
import frc.robot.superstructure.Superstructure.Status;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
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

    for (var goal : List.of(Goal.UPPER, Goal.LOWER)) {
      if (!canMoveElevator()) {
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
        if (!canMoveElevator()) {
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

  private boolean canRunCycle() {
    return container.fieldDefinition() == FieldDefinition.PRACTICE
        && container.alliance().isPresent()
        && !RobotState.isFMSAttached()
        && !RobotState.isEStopped();
  }

  private boolean canMoveElevator() {
    var pose = container.poseState();
    var error = pose.getPose().relativeTo(station);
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
