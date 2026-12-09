// 过点门控轨迹跟随的自动命令：加载一条 Choreo 轨迹，按 pass/settle 门验收推进。
// 联盟变换由 field 包处理；取消或故障停车，回放走 AdvantageKit 原生。
package frc.robot.commands.drive;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.field.FieldTransforms;
import frc.robot.pathplanning.GatedTrajectoryFollower;
import frc.robot.pathplanning.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.Alliance;

/** 单条轨迹的过点门控跟随；普通路段按时间跟随，门处验收后才推进参考进度。 */
public final class FollowTrajectory extends Command {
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
  private final Supplier<Optional<Trajectory<SwerveSample>>> trajectorySupplier;
  private final Supplier<Optional<Alliance>> alliance;
  private final boolean resetStart;
  private final DoubleSupplier clock;

  private Trajectory<SwerveSample> trajectory;
  private GatedTrajectoryFollower follower;
  private Result result = Result.RUNNING;

  public FollowTrajectory(
      Drive drive,
      String name,
      Supplier<Optional<Trajectory<SwerveSample>>> trajectorySupplier,
      Supplier<Optional<Alliance>> alliance,
      boolean resetStart,
      DoubleSupplier clock) {
    this.drive = drive;
    this.name = name;
    this.trajectorySupplier = trajectorySupplier;
    this.alliance = alliance;
    this.resetStart = resetStart;
    this.clock = clock;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    result = Result.RUNNING;
    follower = null;
    trajectory = null;
    var known = alliance.get();
    if (known.isEmpty()) {
      finish(Result.UNKNOWN_ALLIANCE);
      return;
    }
    var loaded = trajectorySupplier.get().orElse(null);
    if (loaded == null) {
      finish(Result.FAULT);
      return;
    }
    trajectory = FieldTransforms.forAlliance(loaded, known.get() == Alliance.RED);
    follower =
        new GatedTrajectoryFollower(
            trajectory, TrajectoryConstants.gateConfig(), TrajectoryConstants.followerTuning());
    if (resetStart) {
      drive.resetPose(trajectory.getInitialPose(false).orElseThrow());
    }
    Logger.recordOutput("Auto/Trajectory", trajectory.getPoses());
    Logger.recordOutput("Auto/Name", name);
  }

  @Override
  public void execute() {
    if (follower == null) {
      return;
    }
    if (result != Result.RUNNING) {
      return;
    }

    var res = follower.step(clock.getAsDouble(), drive.getPose(), drive.getVelocity());
    // 算法输出场地相对速度，按实际车头方向转 robot-relative 交给底盘。
    drive.runVelocity(res.fieldRelativeVelocity().toRobotRelative(drive.getRotation()));
    Logger.recordOutput("Auto/Phase", res.phaseSeconds());
    Logger.recordOutput("Auto/GateIndex", res.gateIndex());
    Logger.recordOutput("Auto/Clamped", res.clamped());
    Logger.recordOutput("Auto/Status", res.status().name());
    Logger.recordOutput(
        "Auto/TargetPose", trajectory.sampleAt(res.phaseSeconds(), false).orElseThrow().getPose());
    if (res.status() == Status.SUCCESS) {
      finish(Result.SUCCESS);
    } else if (res.status() == Status.TIMEOUT) {
      finish(Result.TIMEOUT);
    }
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

  public Result result() {
    return result;
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted && result == Result.RUNNING) {
      result = Result.CANCELLED;
    }
    drive.stop();
    Logger.recordOutput("Auto/Result", result.name());
  }
}
