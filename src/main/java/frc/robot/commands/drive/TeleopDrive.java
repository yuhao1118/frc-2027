// 作为底盘默认命令，将驾驶意图转换成机器人坐标速度请求。
// 输入整形由 DriveCommands 共用，轮速和轮力约束由 Drive 处理。
package frc.robot.commands.drive;

import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Set;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;

/** 底盘默认命令：驾驶员意图到机器人坐标速度的转换在这里，不在机构内。 */
public final class TeleopDrive implements Command {
  private final Drive drive;
  private final PoseState poseState;
  private final Supplier<DriveRequest> requestSupplier;

  public TeleopDrive(Drive drive, PoseState poseState, Supplier<DriveRequest> requestSupplier) {
    this.drive = drive;
    this.poseState = poseState;
    this.requestSupplier = requestSupplier;
  }

  @Override
  public void run(Coroutine coroutine) {
    drive.stop();

    while (true) {
      step();
      coroutine.yield();
    }
  }

  // 每周期读取一份已记录的驾驶请求；不是遥控使能或手柄断连时停车。
  private void step() {
    var request = requestSupplier.get();

    if (!RobotState.isTeleopEnabled() || !DriveCommands.valid(request)) {
      drive.stop();
      return;
    }

    drive.runVelocity(
        DriveCommands.robotRelative(request, drive.driveModel(), poseState.getRotation()));
  }

  @Override
  public void onExit() {
    drive.stop();
  }

  // 默认命令取最低优先级，任何占用底盘的命令都能接管。
  @Override
  public int priority() {
    return Command.LOWEST_PRIORITY;
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }

  @Override
  public String name() {
    return "TeleopDrive";
  }
}
