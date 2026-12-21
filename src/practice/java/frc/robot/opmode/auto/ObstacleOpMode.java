// 南区自动障碍训练。用同一条 Choreo 轨迹过中门、绕柱、停车。
// 与北区标准科目共用一份标签和原生驾驶站选路。
package frc.robot.opmode.auto;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;

@Autonomous(name = ObstacleOpMode.NAME)
public final class ObstacleOpMode extends CourseOpMode {
  static final String NAME = "practice-obstacle";

  public ObstacleOpMode(Robot robot) {
    super(robot, NAME);
  }
}
