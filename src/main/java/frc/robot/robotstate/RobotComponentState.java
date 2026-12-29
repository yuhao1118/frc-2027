// 机器人组件状态：机器人的全局状态之一，按本拍机构读数组装 9 项机器人坐标系下的组件位姿，供 AdvantageScope 显示机器人关节。
// 不是机构，不读硬件；每周期由容器更新一次。装配关系沿用 1778 展示模型。
// 组件位姿不乘机身位姿；机身移动由 AdvantageScope 的 base 位姿带动整套组件。
package frc.robot.robotstate;

import frc.robot.robotstate.GamePieceState.Source;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;
import frc.robot.superstructure.GameContext.HeldPiece;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * 机器人组件状态：9 项组件位姿（model_0..8），保存最新一份并发布到 {@code RobotState/RobotComponents}，供 AdvantageScope
 * 显示机器人关节。
 *
 * <p>9 项依次是：电梯底座、一级、滑块、手臂支架、intake 侧板、手臂近端轮组、intake 滚筒、intake 居中滚筒、手臂远端轮组。 组件位姿是绝对
 * robot-relative（不乘机身 Pose3d），AdvantageScope 以 base 位姿作父变换。默认车型的手臂和 intake 固定在收起位。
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

  private final Supplier<Pose3d[]> measured;
  private Pose3d[] components;

  public RobotComponentState(DoubleSupplier height) {
    measured = () -> computeComponents(height.getAsDouble());
    components = computeComponents(0);
  }

  public RobotComponentState(Elevator lift, Arm arm, Intake intake) {
    components = new Pose3d[0];
    measured =
        () -> {
          if (!lift.isInitialized()
              || !arm.initialized()
              || !arm.connected()
              || !intake.connected()
              || !lift.connected()) {
            return new Pose3d[0];
          }
          double h = lift.positionMeters();
          return computeComponents(
              h / 2,
              h,
              arm.positionRad(),
              arm.rollerAngleRad(),
              intake.positionRad(),
              intake.rollerAngleRad(),
              intake.centeringAngleRad());
        };
  }

  public void update() {
    components = measured.get();
    Logger.recordOutput("RobotState/RobotComponents", components);
    Logger.recordOutput("RobotState/ComponentsAvailable", components.length == 9);
  }

  public Pose3d[] getComponents() {
    return components.clone();
  }

  public List<Source> pieces(Supplier<HeldPiece> held) {
    return List.of(
        piece("Coral", 3, 5, 8, HeldPiece.CORAL_ARM, held),
        piece("Coral", 4, 6, 7, HeldPiece.CORAL_INTAKE, held),
        piece("Algae", 3, 5, 8, HeldPiece.ALGAE_ARM, held));
  }

  private Source piece(
      String key, int parent, int first, int last, HeldPiece expected, Supplier<HeldPiece> held) {
    return new Source(
        key,
        () -> {
          if (components.length == 0) {
            return new Pose3d();
          }
          var mid =
              components[first].getTranslation().plus(components[last].getTranslation()).times(.5);
          return new Pose3d(mid, components[parent].getRotation());
        },
        () -> {
          if (components.length == 0 || held.get() != expected) {
            return new Pose3d[0];
          }
          return new Pose3d[] {new Pose3d()};
        });
  }

  static Pose3d[] computeComponents(double h) {
    return computeComponents(h / 2, h, Math.PI, 0, 0, 0, 0);
  }

  /** 一级与滑架取对底座的累计行程。两组显示共用同一组装配点与展示零位。 */
  public static Pose3d[] computeComponents(
      double stage,
      double h,
      double armRad,
      double armRollerRad,
      double intakeRad,
      double intakeRollerRad,
      double centeringRad) {
    var c = new Pose3d[9];
    c[0] = new Pose3d();
    c[1] = new Pose3d(0, 0, stage, IDENTITY);
    c[2] = new Pose3d(0, 0, h, IDENTITY);
    c[3] =
        new Pose3d(
            ARM_MOUNT.plus(new Translation3d(0, 0, h)), new Rotation3d(Math.PI - armRad, 0, 0));
    c[4] = new Pose3d(INTAKE_MOUNT, new Rotation3d(0, intakeRad, 0));
    c[5] = roller(c[3], ARM_ROLLER_NEAR_OFFSET, armRollerRad);
    c[6] = roller(c[4], INTAKE_ROLLER_OFFSET, intakeRollerRad);
    c[7] = roller(c[4], INTAKE_CENTERING_OFFSET, centeringRad);
    // 远辊与近辊反转是现有资产的展示约定。
    c[8] = roller(c[3], ARM_ROLLER_FAR_OFFSET, -armRollerRad);
    return c;
  }

  private static Pose3d roller(Pose3d mount, Translation3d offset, double radians) {
    var rotation = mount.getRotation();
    return new Pose3d(
        mount.getTranslation().plus(offset.rotateBy(rotation)),
        new Rotation3d(0, radians, 0).rotateBy(rotation));
  }
}
