// 从当前实测位置驶向地图指定的单点。
// 完整练习场、短程和年度场地共用这个 Auto，目标由所选地图提供。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = PracticeNavigateToGoalOpMode.NAME)
public final class PracticeNavigateToGoalOpMode extends PracticePathfindingOpMode {
  public static final String NAME = "practice-pathfind";

  public PracticeNavigateToGoalOpMode(Robot robot) {
    super(robot, robot.container().mapGoal());
  }
}
