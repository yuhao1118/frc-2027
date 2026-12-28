// 单点 Auto 和 Back 共用这里的停车位置，按实际地图实时绕障。
// 训练场停到绿色停车框，年度场地使用同一个跨障目标。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.field.FieldAssembly;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.input.NavigationGrid;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeNavigateToGoalOpMode.NAME)
public final class PracticeNavigateToGoalOpMode extends RobotOpMode {
  public static final String NAME = "practice-pathfind";

  private final PathfindToPose command;

  public PracticeNavigateToGoalOpMode(Robot robot) {
    super(robot);
    command = new PathfindToPose(container.pathfinding(), NAME, target(container.navigationGrid()));
    command.requirePracticeStation();
  }

  public static Pose2d target(NavigationGrid map) {
    if (map.matches(FieldAssembly.PRACTICE)) {
      return new Pose2d(15.2, 4.0, Rotation2d.ZERO);
    }

    return new Pose2d(7.25, 4.05, Rotation2d.ZERO);
  }

  @Override
  public void disabledPeriodic() {
    command.preview();
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.clearPreview();
  }
}
