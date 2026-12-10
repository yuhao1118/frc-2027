// 验证持料道具来源：归属决定有无道具与日志键，挂点跟随 intake、手臂和电梯的已记录角度。
package frc.robot.visualization;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.superstructure.HeldPiece;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/** 持料道具来源的单元测试。 */
class HeldGamePiecesTest {
  private HeldPiece heldPiece = HeldPiece.NONE;
  private double elevatorMeters;
  private double armRad = Math.PI;
  private double intakeRad;

  private HeldGamePieces gamePieces() {
    return new HeldGamePieces(() -> heldPiece, () -> elevatorMeters, () -> armRad, () -> intakeRad);
  }

  private static Pose3d[] pieces(List<GamePieceVisualizer.Source> sources, String key) {
    return sources.stream()
        .filter(source -> source.key().equals(key))
        .flatMap(source -> List.of(source.localPieces().get()).stream())
        .toArray(Pose3d[]::new);
  }

  @Test
  void noHeldPiecePublishesNoPieces() {
    var sources = gamePieces().sources();
    assertEquals(0, pieces(sources, "Coral").length);
    assertEquals(0, pieces(sources, "Algae").length);
  }

  @Test
  void coralInIntakeHangsOnIntakeRoller() {
    heldPiece = HeldPiece.CORAL_INTAKE;
    intakeRad = 0.5;
    var sources = gamePieces().sources();
    assertEquals(1, pieces(sources, "Coral").length);
    assertEquals(0, pieces(sources, "Algae").length);
    // 挂点是 intake 滚筒在机器人坐标系下的位姿。
    Pose3d intakeRoller = RobotVisualizer.computeComponents(0, Math.PI, 0, 0.5, 0, 0)[6];
    assertEquals(intakeRoller, sources.get(0).robotRelativeAnchor().get());
  }

  @Test
  void coralOnArmHangsBetweenArmRollerGroups() {
    heldPiece = HeldPiece.CORAL_ARM;
    elevatorMeters = 0.8;
    armRad = 1.2;
    var sources = gamePieces().sources();
    assertEquals(1, pieces(sources, "Coral").length);
    assertEquals(0, pieces(sources, "Algae").length);
    assertEquals(0, sources.get(0).localPieces().get().length, "Coral has left the intake");
    // 挂点是手臂两组轮子的中点，朝向随手臂。
    Pose3d[] components = RobotVisualizer.computeComponents(0.8, 1.2, 0, 0, 0, 0);
    Translation3d near = components[5].getTranslation();
    Translation3d far = components[8].getTranslation();
    Pose3d expected = new Pose3d(near.plus(far).div(2.0), components[3].getRotation());
    assertEquals(expected, sources.get(1).robotRelativeAnchor().get());
    // 管子的长轴是模型的 X 轴，要沿挂点坐标系的 Y 轴，也就是滚筒的轴，管子才和两组轮子平行。
    Rotation3d pieceRotation = sources.get(1).localPieces().get()[0].getRotation();
    assertEquals(new Translation3d(0, 1, 0), new Translation3d(1, 0, 0).rotateBy(pieceRotation));
  }

  @Test
  void algaeOnArmUsesAlgaeKey() {
    heldPiece = HeldPiece.ALGAE_ARM;
    var sources = gamePieces().sources();
    assertEquals(0, pieces(sources, "Coral").length);
    assertEquals(1, pieces(sources, "Algae").length);
    // Algae 与手臂上的 Coral 共用挂点。
    assertEquals(
        sources.get(1).robotRelativeAnchor().get(), sources.get(2).robotRelativeAnchor().get());
  }

  @Test
  void anchorsFollowMechanismAngles() {
    heldPiece = HeldPiece.CORAL_ARM;
    var sources = gamePieces().sources();
    Translation3d armBefore = sources.get(1).robotRelativeAnchor().get().getTranslation();
    armRad = 0.4;
    Translation3d armAfter = sources.get(1).robotRelativeAnchor().get().getTranslation();
    assertNotEquals(armBefore, armAfter, "Arm anchor follows the arm angle");

    elevatorMeters = 1.0;
    Translation3d armRaised = sources.get(1).robotRelativeAnchor().get().getTranslation();
    assertEquals(1.0, armRaised.getZ() - armAfter.getZ(), 1e-9, "Arm anchor follows the elevator");
  }
}
