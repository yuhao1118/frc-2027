// 只在蓝方训练场演示到站后依次升降电梯。机构仍由已有根图控制。
// 每拍复核工位和本次请求，失位、失准或被替换时退出，不补发动作。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.field.FieldConstants;
import frc.robot.field.FieldDefinition;
import frc.robot.opmode.RobotOpMode;
import frc.robot.robotstate.PoseState;
import frc.robot.superstructure.Superstructure.Action;
import frc.robot.superstructure.Superstructure.Goal;
import frc.robot.superstructure.Superstructure.Status;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeCycleOpMode.NAME)
public final class PracticeCycleOpMode extends RobotOpMode {
  public static final String NAME = "practice-cycle";
  private final Pose2d station;
  private final PathfindToPose navigation;
  private Action action;

  public PracticeCycleOpMode(Robot robot) {
    super(robot);
    station = FieldConstants.goal(container.fieldDefinition());
    navigation =
        new PathfindToPose(
                container.drive(),
                container.poseState(),
                container.navigationGrid(),
                station,
                container.now())
            .logAs(NAME, "AUTONOMOUS")
            .onlyWhile(this::permitted);
  }

  static boolean canPractice(FieldDefinition field, Optional<Alliance> alliance) {
    return field == FieldDefinition.PRACTICE
        && alliance.orElse(null) == Alliance.BLUE
        && !RobotState.isFMSAttached()
        && !RobotState.isEStopped();
  }

  private boolean permitted() {
    return canPractice(container.fieldDefinition(), container.alliance())
        && container.superstructure().unavailableReason().equals("NONE");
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
    Logger.recordOutput("PracticeCycle/Stage", "RESET");
    Logger.recordOutput("PracticeCycle/Result", "RUNNING");
    Logger.recordOutput("PracticeCycle/Ready", "");
    // 电梯由根图启动复位并负责超时。只有正常复位可以等待，其他故障直接退出。
    while (canPractice(container.fieldDefinition(), container.alliance())
        && container.superstructure().unavailableReason().equals("RESETTING")) {
      container.drive().stop();
      cycle.yield();
    }
    Logger.recordOutput("PracticeCycle/Stage", "NAVIGATE");
    if (!permitted() || !cycle.await(navigation).successful() || !navigation.succeeded()) {
      Logger.recordOutput("PracticeCycle/Result", "NAVIGATION_FAILED");
      return;
    }

    if (move(cycle, Goal.UPPER) && move(cycle, Goal.LOWER)) {
      Logger.recordOutput("PracticeCycle/Stage", "COMPLETE");
      Logger.recordOutput("PracticeCycle/Result", "SUCCESS");
    }
  }

  private boolean move(Coroutine cycle, Goal goal) {
    if (!permitted() || !parked(container.poseState(), station, .03)) {
      Logger.recordOutput("PracticeCycle/Result", "NOT_AT_STATION");
      return false;
    }

    action = container.superstructure().request(goal);
    Logger.recordOutput("PracticeCycle/Stage", goal.name());
    double start = container.now().getAsDouble();
    while (waiting(action, container.now().getAsDouble() - start)) {
      cycle.yield();
      if (!permitted() || !parked(container.poseState(), station, .03)) {
        Logger.recordOutput("PracticeCycle/Result", "LOST_PERMISSION");
        return false;
      }
    }
    if (!action.ready()) {
      String reason = action.blockedBy();
      if (action.status() == Status.PENDING) {
        reason = "PENDING_TIMEOUT";
      }
      Logger.recordOutput("PracticeCycle/Result", reason);
      return false;
    }
    Logger.recordOutput("PracticeCycle/Ready", goal.name());
    return true;
  }

  // 只给根图接收请求的过程限时。动作开始后由机构本身判到位和超时。
  static boolean waiting(Action action, double seconds) {
    if (action.status() == Status.PENDING) {
      return seconds < .25;
    }
    return !action.isFinished();
  }

  static boolean parked(PoseState state, Pose2d station, double radius) {
    var error = state.getPose().relativeTo(station);
    var speed = state.getVelocity();
    return state.precise()
        && error.getTranslation().getNorm() <= radius
        && Math.abs(error.getRotation().getDegrees()) <= 1.5
        && Math.hypot(speed.vx, speed.vy) <= .10
        && Math.abs(speed.omega) <= .12;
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
