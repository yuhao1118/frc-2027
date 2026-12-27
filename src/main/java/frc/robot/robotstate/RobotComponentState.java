// 机器人组件状态：机器人的全局状态之一，按电梯高度组装 9 项机器人坐标系下的组件位姿，供 AdvantageScope 显示机器人关节。
// 不是机构，不读硬件；每周期由容器更新一次。装配关系沿用 1778 展示模型。
// 组件位姿不乘机身位姿；机身移动由 AdvantageScope 的 base 位姿带动整套组件。
package frc.robot.robotstate;

import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * 机器人组件状态：9 项组件位姿（model_0..8），保存最新一份并发布到 {@code RobotState/RobotComponents}，供 AdvantageScope
 * 显示机器人关节。
 *
 * <p>9 项依次是：电梯底座、一级、滑块、手臂支架、intake 侧板、手臂近端轮组、intake 滚筒、intake 居中滚筒、手臂远端轮组。 组件位姿是绝对
 * robot-relative（不乘机身 Pose3d），AdvantageScope 以 base 位姿作父变换。本工程没有手臂和 intake
 * 机构，这两组部件固定在收起位，只有电梯随高度运动。
 */
public final class RobotComponentState {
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

  private final DoubleSupplier elevatorHeightMeters;

  // 尚未更新时的组件位姿：按电梯高度 0 组装。
  private Pose3d[] components = computeComponents(0);

  public RobotComponentState(DoubleSupplier elevatorHeightMeters) {
    this.elevatorHeightMeters = elevatorHeightMeters;
  }

  /** 每周期输出阶段调用一次：按本周期已记录的电梯高度组装组件位姿，保存并发布。 */
  public void update() {
    // 只读本周期已 processInputs 的电梯高度快照，不读 goal、不读 NT 计算值。
    components = computeComponents(elevatorHeightMeters.getAsDouble());
    Logger.recordOutput("RobotState/RobotComponents", components);
  }

  /** 9 项组件位姿（机器人坐标，model_0..8）的副本。 */
  public Pose3d[] getComponents() {
    return components.clone();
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
