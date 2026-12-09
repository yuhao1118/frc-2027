// 纯计算/输出：从已记录的 Elevator 输入快照算 9 项 robot-relative 组件位姿并发布。
// 装配关系沿用 1778 展示模型；本工程没有手臂和 intake 机构，这两组部件固定在收起位，只有电梯随高度运动。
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
 * <p>9 项 Pose3d[] 对应 model_0..8：电梯底座、一级、滑块、手臂支架、intake 侧板、手臂近端轮组、intake 滚筒、intake
 * 居中滚筒、手臂远端轮组。组件位姿是绝对 robot-relative（不乘机身 Pose3d），AdvantageScope 以 base 位姿作父变换。
 */
public final class RobotVisualizer {
  // 电梯 datum 在机器人原点；下面是手臂与 intake 的装配点，以及各滚轮相对各自装配点的偏移（米）。
  private static final Translation3d ARM_MOUNT = new Translation3d(0.0889, 0, 0.22225);
  private static final Translation3d INTAKE_MOUNT = new Translation3d(0.3302, 0, 0.17145);
  private static final Translation3d ARM_ROLLER_NEAR_OFFSET =
      new Translation3d(0.0597035382, 0, 0.5334);
  private static final Translation3d ARM_ROLLER_FAR_OFFSET =
      new Translation3d(0.2451235382, 0, 0.5334);
  private static final Translation3d INTAKE_ROLLER_OFFSET =
      new Translation3d(-0.163213577526087, 0, 0.25552038606502103);
  private static final Translation3d INTAKE_CENTERING_OFFSET =
      new Translation3d(-0.014559346073914015, 0, 0.23578457422380306);
  private static final Rotation3d IDENTITY = new Rotation3d();

  private final Elevator elevator;

  public RobotVisualizer(Elevator elevator) {
    this.elevator = elevator;
  }

  /** 算 9 项纯 robot-relative Pose3d[]（model_0..8）并发布到 Robot/Components。 */
  public void update() {
    // 只读本周期已 processInputs 的电梯高度快照，不读 goal、不读 NT 计算值。
    Logger.recordOutput("Robot/Components", computeComponents(elevator.positionMeters()));
  }

  // 纯函数：从电梯高度算 9 项绝对 robot-relative 组件位姿（不乘机身 Pose3d）。
  // 手臂竖直向上、intake 收起时各组件旋转都是 identity，raw 轴转由 assets config 处理。
  static Pose3d[] computeComponents(double h) {
    Pose3d[] components = new Pose3d[9];
    // 电梯底座固定在原点，一级升到 h/2，滑块升到 h。
    components[0] = new Pose3d();
    components[1] = new Pose3d(new Translation3d(0, 0, h / 2), IDENTITY);
    components[2] = new Pose3d(new Translation3d(0, 0, h), IDENTITY);
    // 手臂支架装在滑块上，两组轮组跟着支架一起升降。
    Translation3d armMount = ARM_MOUNT.plus(new Translation3d(0, 0, h));
    components[3] = new Pose3d(armMount, IDENTITY);
    components[4] = new Pose3d(INTAKE_MOUNT, IDENTITY);
    components[5] = new Pose3d(armMount.plus(ARM_ROLLER_NEAR_OFFSET), IDENTITY);
    components[6] = new Pose3d(INTAKE_MOUNT.plus(INTAKE_ROLLER_OFFSET), IDENTITY);
    components[7] = new Pose3d(INTAKE_MOUNT.plus(INTAKE_CENTERING_OFFSET), IDENTITY);
    components[8] = new Pose3d(armMount.plus(ARM_ROLLER_FAR_OFFSET), IDENTITY);
    return components;
  }
}
