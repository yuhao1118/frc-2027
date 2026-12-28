// 保留驾驶员平移输入，同时保持按下瞬间的场地朝向。
// 朝向控制读取底盘位姿估计，转向接管或位姿估计不可用时释放辅助。
package frc.robot.commands.drive;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;

import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.pathplanning.follower.PoseController;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;

public final class DriveWithHeading implements Command {
  private final Drive drive;
  private final PoseState poseState;
  private final Supplier<DriveRequest> request;

  public DriveWithHeading(Drive drive, PoseState poseState, Supplier<DriveRequest> request) {
    this.drive = drive;
    this.poseState = poseState;
    this.request = request;
  }

  @Override
  public void run(Coroutine cycle) {
    var heading = poseState.getRotation();
    double omega = poseState.getVelocity().omega;
    double maxOmega = drive.driveModel().maxOmega();
    Logger.recordOutput("HeadingAssist/Target", heading);

    while (true) {
      var input = request.get();

      if (!input.connected() || !poseState.healthy()) {
        Logger.recordOutput("HeadingAssist/Result", "InvalidInput");
        return;
      }

      if (Math.abs(input.turn()) > .15) {
        Logger.recordOutput("HeadingAssist/Result", "ManualOverride");
        return;
      }

      var rotation = poseState.getRotation();
      var velocity = DriveCommands.robotRelative(input, drive.driveModel(), rotation);
      double error = heading.minus(rotation).getRadians();
      omega = PoseController.headingVelocity(omega, error, maxOmega, LOOP_PERIOD_SECONDS);
      velocity.omega = omega;
      drive.runVelocity(velocity);
      Logger.recordOutput("HeadingAssist/ErrorRadians", error);
      Logger.recordOutput("HeadingAssist/Result", "Running");
      cycle.yield();
    }
  }

  @Override
  public void onExit() {
    drive.stop();
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "DriveWithHeading";
  }
}
