// 持料道具的可视化来源：物料归属决定有没有道具，已记录的电梯高度、手臂和 intake 角度决定挂点。
// 纯计算，不持 IO；RobotContainer 把它提供的来源交给 GamePieceVisualizer，由后者变换到场地坐标。
package frc.robot.visualization;

import frc.robot.superstructure.HeldPiece;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/** 持料道具来源：intake 上的 Coral、手臂上的 Coral 和手臂上的 Algae。 */
public final class HeldGamePieces {
  /** 日志键：发布为 GamePieces/Coral。 */
  public static final String CORAL_KEY = "Coral";

  /** 日志键：发布为 GamePieces/Algae。 */
  public static final String ALGAE_KEY = "Algae";

  // 管子的长轴是模型的 X 轴，滚筒的轴是挂点坐标系的 Y 轴：绕 Z 转 90° 让管子和滚筒平行，看起来才是被夹住的。
  // Algae 是球，转动不影响外观。
  private static final Pose3d HELD =
      new Pose3d(new Translation3d(), new Rotation3d(0.0, 0.0, Math.PI / 2));

  private final Supplier<HeldPiece> heldPiece;
  private final DoubleSupplier elevatorMeters;
  private final DoubleSupplier armRad;
  private final DoubleSupplier intakeRad;

  public HeldGamePieces(
      Supplier<HeldPiece> heldPiece,
      DoubleSupplier elevatorMeters,
      DoubleSupplier armRad,
      DoubleSupplier intakeRad) {
    this.heldPiece = heldPiece;
    this.elevatorMeters = elevatorMeters;
    this.armRad = armRad;
    this.intakeRad = intakeRad;
  }

  /** 三个来源。手臂上的 Coral 与 Algae 共用挂点，日志键不同。 */
  public List<GamePieceVisualizer.Source> sources() {
    return List.of(
        new GamePieceVisualizer.Source(CORAL_KEY, this::intakeAnchor, this::intakeCoral),
        new GamePieceVisualizer.Source(CORAL_KEY, this::armAnchor, this::armCoral),
        new GamePieceVisualizer.Source(ALGAE_KEY, this::armAnchor, this::armAlgae));
  }

  // 挂点局部道具：有料时一个位于挂点原点的道具，无料时为空。
  private Pose3d[] intakeCoral() {
    return piecesFor(HeldPiece.CORAL_INTAKE);
  }

  private Pose3d[] armCoral() {
    return piecesFor(HeldPiece.CORAL_ARM);
  }

  private Pose3d[] armAlgae() {
    return piecesFor(HeldPiece.ALGAE_ARM);
  }

  private Pose3d[] piecesFor(HeldPiece expected) {
    if (heldPiece.get() != expected) {
      return new Pose3d[0];
    }
    return new Pose3d[] {HELD};
  }

  // intake 滚筒的位姿，随 intake 翻转。
  private Pose3d intakeAnchor() {
    return components()[6];
  }

  // 手臂两组轮子的中点，随手臂角度和电梯高度变化。
  private Pose3d armAnchor() {
    Pose3d[] components = components();
    Translation3d near = components[5].getTranslation();
    Translation3d far = components[8].getTranslation();
    Translation3d middle = near.plus(far).div(2.0);
    return new Pose3d(middle, components[3].getRotation());
  }

  // 与机器人可视化共用同一套装配尺寸；滚筒自身角度不影响挂点位置。
  private Pose3d[] components() {
    return RobotVisualizer.computeComponents(
        elevatorMeters.getAsDouble(), armRad.getAsDouble(), 0.0, intakeRad.getAsDouble(), 0.0, 0.0);
  }
}
