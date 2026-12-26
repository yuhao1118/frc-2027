// 桌面专用的三个闭环响应入口，不进入实车包。
// 与电压辨识分开选择，每次只安排本次动作。
package frc.robot.opmode.utility;

import frc.robot.Robot;
import frc.robot.commands.drive.DriveResponse;
import frc.robot.commands.drive.DriveResponse.Maneuver;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Utility;

public abstract class ResponseOpModes extends RobotOpMode {
  private final Maneuver maneuver;

  private ResponseOpModes(Robot robot, Maneuver maneuver) {
    super(robot);
    this.maneuver = maneuver;
  }

  @Override
  public final void start() {
    super.start();
    Scheduler.getDefault()
        .schedule(
            new DriveResponse(
                maneuver,
                container.drive(),
                container.poseState(),
                container.navigationGrid(),
                container.now()));
  }

  @Utility(name = "SteerResponse", group = "Response")
  public static final class Steer extends ResponseOpModes {
    public Steer(Robot robot) {
      super(robot, Maneuver.STEER);
    }
  }

  @Utility(name = "DriveResponseForward", group = "Response")
  public static final class Forward extends ResponseOpModes {
    public Forward(Robot robot) {
      super(robot, Maneuver.FORWARD);
    }
  }

  @Utility(name = "DriveResponseReverse", group = "Response")
  public static final class Reverse extends ResponseOpModes {
    public Reverse(Robot robot) {
      super(robot, Maneuver.REVERSE);
    }
  }
}
