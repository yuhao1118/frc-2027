// 自动障碍训练。用同一条 Choreo 轨迹绕岛、穿门、绕柱、停车。
// 与三项底盘考试共用一份标签和原生驾驶站选路。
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
