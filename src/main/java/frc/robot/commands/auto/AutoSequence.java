// Choreo 原生跟随的自动命令：轨迹段串接 + 终点到位，联盟用 mirrorY 镜像。
// 取消或故障时释放子命令并停车；不预校验、不显式时钟，回放走 AdvantageKit 原生。
package frc.robot.commands.auto;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.commands.drive.DriveToPose;
import frc.robot.subsystems.drive.Drive;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;

/** Choreo 原生跟随：轨迹段串接，末段后 DriveToPose 到位；联盟镜像用 mirrorY。 */
public final class AutoSequence extends Command {
  public enum Result {
    RUNNING,
    SUCCESS,
    TIMEOUT,
    CANCELLED,
    FAULT,
    UNKNOWN_ALLIANCE
  }

  private final Drive drive;
  private final String name;
  private final boolean continuous;
  private final Supplier<Optional<Boolean>> alliance;
  private final boolean resetStart;

  private final List<Command> segments = new ArrayList<>();
  private AutoRoutine routine;
  private Command routineCommand;
  private DriveToPose settle;
  private Pose2d finalPose;
  private int index;
  private boolean settling;
  private Result result = Result.RUNNING;

  public AutoSequence(
      Drive drive,
      String name,
      boolean continuous,
      Supplier<Optional<Boolean>> alliance,
      boolean resetStart) {
    this.drive = drive;
    this.name = name;
    this.continuous = continuous;
    this.alliance = alliance;
    this.resetStart = resetStart;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    result = Result.RUNNING;
    settling = false;
    index = 0;
    settle = null;
    segments.clear();
    var red = alliance.get();
    if (red.isEmpty()) {
      finish(Result.UNKNOWN_ALLIANCE);
      return;
    }
    try {
      buildChain(red.get());
    } catch (RuntimeException e) {
      finish(Result.FAULT);
    }
  }

  /** 按 continuous 取整条或两段，红方用 AutoTrajectory.mirrorY 镜像。 */
  private void buildChain(boolean red) {
    var factory =
        new AutoFactory(
            drive::getPose,
            drive::resetPose,
            drive::followTrajectory,
            false,
            drive,
            AutoSequence::logTrajectory);
    routine = factory.newRoutine("Auto-" + name);
    routineCommand = routine.cmd();
    routineCommand.initialize();

    int firstIndex = continuous ? 0 : -1;
    var first = mirror(segment(routine, firstIndex), red);
    segments.add(first.cmd());
    var last = first;
    if (continuous) {
      var second = mirror(segment(routine, 1), red);
      segments.add(second.cmd());
      last = second;
    }
    if (resetStart) {
      drive.resetPose(first.getInitialPose().orElseThrow());
    }
    finalPose = last.getFinalPose().orElseThrow();
    segments.get(0).initialize();
  }

  private static AutoTrajectory mirror(AutoTrajectory trajectory, boolean red) {
    if (red) {
      return trajectory.mirrorY();
    }
    return trajectory;
  }

  private AutoTrajectory segment(AutoRoutine routine, int splitIndex) {
    // splitIndex < 0 表示整条轨迹；否则取该分段。
    if (splitIndex < 0) {
      return routine.trajectory(name);
    }
    return routine.trajectory(name, splitIndex);
  }

  @Override
  public void execute() {
    if (result != Result.RUNNING) {
      return;
    }
    routineCommand.execute();
    if (settling) {
      runSettle();
      return;
    }
    var current = segments.get(index);
    current.execute();
    if (current.isFinished()) {
      current.end(false);
      index++;
      if (index >= segments.size()) {
        startSettle();
      } else {
        segments.get(index).initialize();
      }
    }
  }

  private void startSettle() {
    settling = true;
    settle =
        new DriveToPose(
            drive, () -> finalPose, DriveToPose.Options.settle(), Timer::getTimestamp, () -> false);
    settle.initialize();
  }

  private void runSettle() {
    settle.execute();
    if (!settle.isFinished()) {
      return;
    }
    var outcome = settle.result();
    settle.end(false);
    settle = null;
    finish(
        switch (outcome) {
          case SUCCESS -> Result.SUCCESS;
          case TIMEOUT -> Result.TIMEOUT;
          default -> Result.FAULT;
        });
  }

  private void finish(Result value) {
    result = value;
    drive.stop();
    Logger.recordOutput("Auto/Result", value.name());
  }

  @Override
  public boolean isFinished() {
    return result != Result.RUNNING;
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted && result == Result.RUNNING) {
      result = Result.CANCELLED;
    }
    for (var segment : segments) {
      segment.end(true);
    }
    segments.clear();
    if (settle != null) {
      settle.end(true);
      settle = null;
    }
    if (routineCommand != null) {
      routineCommand.end(true);
      routineCommand = null;
    }
    drive.stop();
    Logger.recordOutput("Auto/Result", result.name());
  }

  private static void logTrajectory(Trajectory<SwerveSample> trajectory, Boolean starting) {
    var poses = trajectory.samples().stream().map(SwerveSample::getPose).toArray(Pose2d[]::new);
    Logger.recordOutput("Auto/Trajectory", poses);
    Logger.recordOutput("Auto/TrajectoryActive", starting);
  }
}
