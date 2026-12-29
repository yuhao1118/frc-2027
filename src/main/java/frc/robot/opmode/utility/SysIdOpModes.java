// 八项电压辨识只共享装配。名称保留，每次启动只调度所选轴和方向。
// 工具仍由 RobotOpMode 安装根图，退出交还 Drive，不自动串联下一项。
package frc.robot.opmode.utility;

import frc.robot.Robot;
import frc.robot.commands.drive.CharacterizeDrive;
import frc.robot.commands.drive.CharacterizeDrive.Options;
import frc.robot.commands.drive.CharacterizeDrive.Options.Axis;
import frc.robot.commands.drive.CharacterizeDrive.Options.Direction;
import frc.robot.commands.drive.CharacterizeDrive.Options.Mode;
import frc.robot.opmode.RobotOpMode;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Utility;

public abstract class SysIdOpModes extends RobotOpMode {
  private final Options options;

  private SysIdOpModes(Robot robot, Options options) {
    super(robot);
    this.options = options;
  }

  @Override
  public final void start() {
    super.start();
    Scheduler.getDefault()
        .schedule(
            new CharacterizeDrive(
                container.drive(), container.poseState(), container.now(), options));
  }

  @Utility(name = "SysIdDriveQuasistaticForward", group = "SysId")
  public static final class DriveQuasistaticForward extends SysIdOpModes {
    public DriveQuasistaticForward(Robot robot) {
      super(robot, new Options(Mode.QUASISTATIC, Axis.DRIVE, Direction.FORWARD));
    }
  }

  @Utility(name = "SysIdDriveQuasistaticReverse", group = "SysId")
  public static final class DriveQuasistaticReverse extends SysIdOpModes {
    public DriveQuasistaticReverse(Robot robot) {
      super(robot, new Options(Mode.QUASISTATIC, Axis.DRIVE, Direction.REVERSE));
    }
  }

  @Utility(name = "SysIdDriveDynamicForward", group = "SysId")
  public static final class DriveDynamicForward extends SysIdOpModes {
    public DriveDynamicForward(Robot robot) {
      super(robot, new Options(Mode.DYNAMIC, Axis.DRIVE, Direction.FORWARD));
    }
  }

  @Utility(name = "SysIdDriveDynamicReverse", group = "SysId")
  public static final class DriveDynamicReverse extends SysIdOpModes {
    public DriveDynamicReverse(Robot robot) {
      super(robot, new Options(Mode.DYNAMIC, Axis.DRIVE, Direction.REVERSE));
    }
  }

  @Utility(name = "SysIdSteerQuasistaticForward", group = "SysId")
  public static final class SteerQuasistaticForward extends SysIdOpModes {
    public SteerQuasistaticForward(Robot robot) {
      super(robot, new Options(Mode.QUASISTATIC, Axis.STEER, Direction.FORWARD));
    }
  }

  @Utility(name = "SysIdSteerQuasistaticReverse", group = "SysId")
  public static final class SteerQuasistaticReverse extends SysIdOpModes {
    public SteerQuasistaticReverse(Robot robot) {
      super(robot, new Options(Mode.QUASISTATIC, Axis.STEER, Direction.REVERSE));
    }
  }

  @Utility(name = "SysIdSteerDynamicForward", group = "SysId")
  public static final class SteerDynamicForward extends SysIdOpModes {
    public SteerDynamicForward(Robot robot) {
      super(robot, new Options(Mode.DYNAMIC, Axis.STEER, Direction.FORWARD));
    }
  }

  @Utility(name = "SysIdSteerDynamicReverse", group = "SysId")
  public static final class SteerDynamicReverse extends SysIdOpModes {
    public SteerDynamicReverse(Robot robot) {
      super(robot, new Options(Mode.DYNAMIC, Axis.STEER, Direction.REVERSE));
    }
  }
}
