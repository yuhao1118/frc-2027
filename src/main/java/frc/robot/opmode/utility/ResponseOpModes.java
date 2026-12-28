// 三个独立的底盘闭环响应入口，运行条件与停车检查由 DriveResponse 负责。
// 与电压辨识分开选择，每次只安排本次动作。
package frc.robot.opmode.utility;

import frc.robot.Robot;
import frc.robot.commands.drive.DriveResponse;
import frc.robot.commands.drive.DriveResponse.Maneuver;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Utility;

public abstract class ResponseOpModes extends RobotOpMode {
  public static final String STEER = "SteerResponse";
  public static final String FORWARD = "DriveResponseForward";
  public static final String REVERSE = "DriveResponseReverse";

  private final Maneuver maneuver;

  private ResponseOpModes(Robot robot, Maneuver maneuver) {
    super(robot);
    this.maneuver = maneuver;
  }

  @Override
  public final void start() {
    super.start();
    var response =
        new DriveResponse(
            maneuver,
            container.drive(),
            container.poseState(),
            container.navigationGrid()::isPracticeSegmentFree,
            container.now());
    Scheduler.getDefault().schedule(response);
  }

  @Utility(name = STEER, group = "Response")
  public static final class Steer extends ResponseOpModes {
    public Steer(Robot robot) {
      super(robot, Maneuver.STEER);
    }
  }

  @Utility(name = FORWARD, group = "Response")
  public static final class Forward extends ResponseOpModes {
    public Forward(Robot robot) {
      super(robot, Maneuver.FORWARD);
    }
  }

  @Utility(name = REVERSE, group = "Response")
  public static final class Reverse extends ResponseOpModes {
    public Reverse(Robot robot) {
      super(robot, Maneuver.REVERSE);
    }
  }
}
