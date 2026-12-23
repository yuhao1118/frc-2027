// 验证 ReefGeometry 纯函数：reef 近侧计算、距离门、换边和无效输入。
// 不启动 HAL/Logger，只测纯函数。
package frc.robot.field;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.ReefGeometry.ReefSide;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** ReefGeometry 单元：reef 近侧、距离门与无效输入。 */
class ReefGeometryTest {
  private static final Translation2d BLUE_REEF = new Translation2d(4.48945, 4.0259);
  private static final double REEF_X = BLUE_REEF.getX();
  private static final double REEF_Y = BLUE_REEF.getY();
  private static final Translation2d RED_REEF = new Translation2d(17.548249 - REEF_X, REEF_Y);

  @Test
  void robotOffsetRightOfReefReturnsRight() {
    // reef 正右方（reefX, reefY+2），yaw0：reef 方向沿 robot-right，夹角≈0 → RIGHT。
    var ctx =
        ReefGeometry.compute(
            new Pose2d(REEF_X, REEF_Y + 2, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertEquals(ReefSide.RIGHT, ctx.sideCloserToReef());
    assertTrue(ctx.localizationValid());
    assertTrue(ctx.allianceKnown());
  }

  @Test
  void robotOffsetLeftOfReefReturnsLeft() {
    // reef 正左方（reefX, reefY−2），yaw0：reef 方向沿 robot-left，夹角≈π → LEFT。
    var ctx =
        ReefGeometry.compute(
            new Pose2d(REEF_X, REEF_Y - 2, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertEquals(ReefSide.LEFT, ctx.sideCloserToReef());
  }

  @Test
  void robotDiagonalNearReefFallsInDeadzone() {
    // pose(2,4.5,0) 夹角约 79°，落在 70°..110° deadzone → NEITHER。
    var ctx = ReefGeometry.compute(new Pose2d(2.0, 4.5, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
  }

  @Test
  void robotDiagonalNearReefOtherSideFallsInDeadzone() {
    // pose(2,3.5,0) 夹角约 102°，落在 70°..110° deadzone → NEITHER。
    var ctx = ReefGeometry.compute(new Pose2d(2.0, 3.5, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
  }

  @Test
  void robotDirectlyFacingReefReturnsNeither() {
    var ctx = ReefGeometry.compute(new Pose2d(2.0, REEF_Y, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
  }

  @Test
  void farFromReefReturnsSafeDistances() {
    var ctx = ReefGeometry.compute(new Pose2d(0.5, 0.5, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertTrue(ctx.atSafeReefDistance());
    assertTrue(ctx.atSafePlacementDistance());
  }

  @Test
  void closeToReefReturnsUnsafeDistances() {
    var ctx =
        ReefGeometry.compute(
            new Pose2d(REEF_X + 1.0, REEF_Y, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertFalse(ctx.atSafeReefDistance());
    assertFalse(ctx.atSafePlacementDistance());
  }

  @Test
  void notPreciseReturnsInvalid() {
    var ctx = ReefGeometry.compute(new Pose2d(2.0, 4.0, Rotation2d.ZERO), BLUE_REEF, true, false);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
    assertFalse(ctx.atSafeReefDistance());
    assertFalse(ctx.atSafePlacementDistance());
    assertFalse(ctx.localizationValid());
    // 定位不足但联盟已知：两个有效性标志独立保留，日志可区分原因。
    assertTrue(ctx.allianceKnown());
  }

  @Test
  void allianceUnknownReturnsInvalid() {
    var ctx = ReefGeometry.compute(new Pose2d(2.0, 4.0, Rotation2d.ZERO), BLUE_REEF, false, true);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
    assertFalse(ctx.allianceKnown());
    assertFalse(ctx.atSafePlacementDistance());
    // 联盟未知但定位可信：标志独立保留。
    assertTrue(ctx.localizationValid());
  }

  @Test
  void nullPoseReturnsInvalid() {
    var ctx = ReefGeometry.compute(null, BLUE_REEF, true, true);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
    assertFalse(ctx.localizationValid());
  }

  @Test
  void redAllianceUsesMirroredReefCenter() {
    // 红联盟 reef 中心 X 镜像。车在红侧 reef 附近 pose=(13.059, 4.5, heading=π)。
    var ctx = ReefGeometry.compute(new Pose2d(13.059, 4.5, Rotation2d.PI), RED_REEF, true, true);
    assertEquals(ReefSide.LEFT, ctx.sideCloserToReef());
  }
}
