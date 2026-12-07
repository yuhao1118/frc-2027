// 纯计算/输出：从已记录的 Elevator/Arm/Intake 输入快照算 8 项 robot-relative 组件位姿并发布。
// 不消费 modulePositions/FusedPose；机身移动由 AS base 位姿带动整套组件。
package frc.robot.visualization;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * afterScheduler 末端调用；REPLAY 同路径从恢复输入重算。
 *
 * <p>8 项 Pose3d[] 对应 model_0..7：固定电梯架、一级、二级、arm、intake、arm roller、intake roller、 intake
 * centering。组件位姿是绝对 robot-relative（不乘机身 Pose3d），AS 以 base 位姿作父变换。
 */
public final class RobotVisualizer {
  // 电梯 datum X=0/Y=0（移除旧 ELEVATOR_MOUNT）。
  private static final Translation3d ARM_MOUNT = new Translation3d(0.0889, 0, 0.22225);
  private static final Translation3d INTAKE_MOUNT = new Translation3d(0.3302, 0, 0.17145);
  private static final Rotation3d IDENTITY = new Rotation3d();
  // 滚轮 marker local 偏移（GLB 实测轴中心）。
  // arm roller localX 轴；intake 两筒体 localY 轴。
  private static final Translation3d ARM_ROLLER_OFFSET = new Translation3d(0.14, 0, 0.5334);
  private static final Translation3d INTAKE_ROLLER_OFFSET =
      new Translation3d(-0.163213577526087, 0, 0.25552038606502103);
  private static final Translation3d INTAKE_CENTERING_OFFSET =
      new Translation3d(-0.014559346073914015, 0, 0.23578457422380306);

  private final Elevator elevator;
  private final Arm arm;
  private final Intake intake;

  public RobotVisualizer(Elevator elevator, Arm arm, Intake intake) {
    this.elevator = elevator;
    this.arm = arm;
    this.intake = intake;
  }

  /** 算 8 项纯 robot-relative Pose3d[]（model_0..7）并发布到 Robot/Components。 */
  public void update() {
    Logger.recordOutput(
        "Robot/Components",
        computeComponents(
            elevator.positionMeters(),
            arm.positionRad(),
            arm.rollerAngleRad(),
            intake.positionRad(),
            intake.rollerAngleRad(),
            intake.centeringAngleRad()));
  }

  /**
   * 纯函数：从电梯高度 + arm/intake 角度算 8 项绝对 robot-relative 组件位姿。
   *
   * <p>roller pose = Rparent * RlocalAxis(angle)，位置 = parent 位置 + parent 旋转作用于 localOffset。
   */
  static Pose3d[] computeComponents(
      double h,
      double armRad,
      double armRollerRad,
      double intakeRad,
      double intakeRollerRad,
      double intakeCenteringRad) {
    Pose3d[] c = new Pose3d[8];
    // model_0 BaseStage：固定（电梯 datum X=0/Y=0）。
    c[0] = new Pose3d(new Translation3d(0, 0, 0), IDENTITY);
    // model_1 FirstStage：z = h/2。
    c[1] = new Pose3d(new Translation3d(0, 0, h / 2), IDENTITY);
    // model_2 Carriage：z = h。
    c[2] = new Pose3d(new Translation3d(0, 0, h), IDENTITY);
    // model_3 Arm pivot：arm mount (0.0889, 0, 0.22225+h)，roll = π - armRad。
    Rotation3d armRot = new Rotation3d(Math.PI - armRad, 0, 0);
    Translation3d armPos = new Translation3d(0.0889, 0, 0.22225 + h);
    c[3] = new Pose3d(armPos, armRot);
    // model_4 Intake pivot：intake mount (0.3302, 0, 0.17145)，pitch = intakeRad。
    Rotation3d intakeRot = new Rotation3d(0, intakeRad, 0);
    Translation3d intakePos = INTAKE_MOUNT;
    c[4] = new Pose3d(intakePos, intakeRot);
    // model_5 Arm roller：armPivot 位置 + armPivot 旋转作用于 rollerLocalOffset；旋转 = localX(angle) * armRot
    // （WPILib rotateBy(other)=other*this，故 parent*child = local.rotateBy(parent)）。
    Translation3d armRollerPos = armPos.plus(ARM_ROLLER_OFFSET.rotateBy(armRot));
    Rotation3d armRollerRot = new Rotation3d(armRollerRad, 0, 0).rotateBy(armRot);
    c[5] = new Pose3d(armRollerPos, armRollerRot);
    // model_6 Intake roller：intakePivot 位置 + intakePivot 旋转作用于 rollerLocalOffset；旋转 = localY(angle)
    // * intakeRot。
    Translation3d intakeRollerPos = intakePos.plus(INTAKE_ROLLER_OFFSET.rotateBy(intakeRot));
    Rotation3d intakeRollerRot = new Rotation3d(0, intakeRollerRad, 0).rotateBy(intakeRot);
    c[6] = new Pose3d(intakeRollerPos, intakeRollerRot);
    // model_7 Intake centering：同上，centeringLocalOffset。
    Translation3d intakeCenteringPos = intakePos.plus(INTAKE_CENTERING_OFFSET.rotateBy(intakeRot));
    Rotation3d intakeCenteringRot = new Rotation3d(0, intakeCenteringRad, 0).rotateBy(intakeRot);
    c[7] = new Pose3d(intakeCenteringPos, intakeCenteringRot);
    return c;
  }
}
