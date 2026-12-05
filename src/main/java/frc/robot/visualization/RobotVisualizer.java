// 纯计算/输出：从已记录的 Elevator 输入快照算 5 项 robot-relative 组件位姿并发布。
// 不消费 modulePositions/FusedPose/Localization；机身移动由 AS base 位姿带动整套组件。
package frc.robot.visualization;

import frc.robot.subsystems.elevator.Elevator;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * afterScheduler 末端调用；REPLAY 同路径从恢复输入重算。
 *
 * <p>组件位姿是绝对 robot-relative（不乘机身 Pose3d），AdvantageScope 以 base 位姿作父变换。
 */
public final class RobotVisualizer {
  // 电梯架与主臂的安装基准；侧面机构用独立绝对位姿，不随高度变化。
  private static final Translation3d ELEVATOR_MOUNT = new Translation3d(-0.18, 0, 0.10);
  private static final Translation3d ARM_OFFSET = new Translation3d(0.0889, 0, 0.22225);
  private static final Translation3d SIDE_MECHANISM = new Translation3d(-0.3302, 0, 0.17145);
  private static final Rotation3d IDENTITY = new Rotation3d();

  private final Elevator elevator;

  public RobotVisualizer(Elevator elevator) {
    this.elevator = elevator;
  }

  /** 算 5 项纯 robot-relative Pose3d[]（model_0..4）并发布到 Robot/Components。 */
  public void update() {
    // 只读本周期已 processInputs 的电梯高度快照，不读 goal、不读 NT 计算值。
    Logger.recordOutput("Robot/Components", computeComponents(elevator.positionMeters()));
  }

  // 纯函数：从电梯高度算 5 项绝对 robot-relative 组件位姿（不乘机身 Pose3d）。
  // AS 以 base 位姿作父变换；component4 侧面机构绝对，不随高度变化。
  static Pose3d[] computeComponents(double h) {
    Pose3d[] components = new Pose3d[5];
    components[0] = new Pose3d(ELEVATOR_MOUNT, IDENTITY);
    components[1] = new Pose3d(ELEVATOR_MOUNT.plus(new Translation3d(0, 0, h / 2)), IDENTITY);
    components[2] = new Pose3d(ELEVATOR_MOUNT.plus(new Translation3d(0, 0, h)), IDENTITY);
    components[3] =
        new Pose3d(ELEVATOR_MOUNT.plus(ARM_OFFSET.plus(new Translation3d(0, 0, h))), IDENTITY);
    // 侧面机构绝对位姿，不随电梯高度变化。
    components[4] = new Pose3d(SIDE_MECHANISM, IDENTITY);
    return components;
  }
}
