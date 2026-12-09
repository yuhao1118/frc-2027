// 验证 ReefStrategy 纯函数：reef 近侧计算、reef 感知等价角分支选择、近距离钳制、不可信回退。
// 不启动 HAL/Logger，只测纯函数。
package frc.robot.subsystems.superstructure;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldConstants;
import frc.robot.subsystems.superstructure.ReefStrategy.ReefContext;
import frc.robot.subsystems.superstructure.ReefStrategy.ReefSide;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** ReefStrategy 单元：reef 近侧 + 分支选择 + 钳制 + 不可信回退。 */
class ReefStrategyTest {
  private static final double EPS = 1e-6;
  private static final Translation2d BLUE_REEF = FieldConstants.BLUE_REEF_CENTER;
  private static final double REEF_X = BLUE_REEF.getX();
  private static final double REEF_Y = BLUE_REEF.getY();
  private static final Translation2d RED_REEF = new Translation2d(17.548249 - REEF_X, REEF_Y);

  @Test
  void robotOffsetRightOfReefReturnsRight() {
    // reef 正右方（reefX, reefY+2），yaw0：reef 方向沿 robot-right，夹角≈0 → RIGHT。
    var ctx =
        ReefStrategy.compute(
            new Pose2d(REEF_X, REEF_Y + 2, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertEquals(ReefSide.RIGHT, ctx.sideCloserToReef());
    assertTrue(ctx.localizationValid());
    assertTrue(ctx.allianceKnown());
  }

  @Test
  void robotOffsetLeftOfReefReturnsLeft() {
    // reef 正左方（reefX, reefY−2），yaw0：reef 方向沿 robot-left，夹角≈π → LEFT。
    var ctx =
        ReefStrategy.compute(
            new Pose2d(REEF_X, REEF_Y - 2, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertEquals(ReefSide.LEFT, ctx.sideCloserToReef());
  }

  @Test
  void robotDiagonalNearReefFallsInDeadzone() {
    // pose(2,4.5,0) 夹角约 79°，落在 70°..110° deadzone → NEITHER。
    var ctx = ReefStrategy.compute(new Pose2d(2.0, 4.5, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
  }

  @Test
  void robotDiagonalNearReefOtherSideFallsInDeadzone() {
    // pose(2,3.5,0) 夹角约 102°，落在 70°..110° deadzone → NEITHER。
    var ctx = ReefStrategy.compute(new Pose2d(2.0, 3.5, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
  }

  @Test
  void robotDirectlyFacingReefReturnsNeither() {
    var ctx = ReefStrategy.compute(new Pose2d(2.0, REEF_Y, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
  }

  @Test
  void farFromReefReturnsSafeDistances() {
    var ctx = ReefStrategy.compute(new Pose2d(0.5, 0.5, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertTrue(ctx.atSafeReefDistance());
    assertTrue(ctx.atSafePlacementDistance());
  }

  @Test
  void closeToReefReturnsUnsafeDistances() {
    var ctx =
        ReefStrategy.compute(
            new Pose2d(REEF_X + 1.0, REEF_Y, Rotation2d.ZERO), BLUE_REEF, true, true);
    assertFalse(ctx.atSafeReefDistance());
    assertFalse(ctx.atSafePlacementDistance());
  }

  @Test
  void notPreciseReturnsInvalid() {
    var ctx = ReefStrategy.compute(new Pose2d(2.0, 4.0, Rotation2d.ZERO), BLUE_REEF, true, false);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
    assertFalse(ctx.atSafeReefDistance());
    assertFalse(ctx.atSafePlacementDistance());
    assertFalse(ctx.localizationValid());
    // 定位不足但联盟已知：两个有效性标志独立保留，日志可区分原因。
    assertTrue(ctx.allianceKnown());
  }

  @Test
  void allianceUnknownReturnsInvalid() {
    var ctx = ReefStrategy.compute(new Pose2d(2.0, 4.0, Rotation2d.ZERO), BLUE_REEF, false, true);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
    assertFalse(ctx.allianceKnown());
    assertFalse(ctx.atSafePlacementDistance());
    // 联盟未知但定位可信：标志独立保留。
    assertTrue(ctx.localizationValid());
  }

  @Test
  void nullPoseReturnsInvalid() {
    var ctx = ReefStrategy.compute(null, BLUE_REEF, true, true);
    assertEquals(ReefSide.NEITHER, ctx.sideCloserToReef());
    assertFalse(ctx.localizationValid());
  }

  @Test
  void reefRightArmBelow90SelectsNegativeBranch() {
    double resolved =
        ReefStrategy.resolveReefAwareArmTarget(Math.toRadians(130.0), 0.0, ReefSide.RIGHT);
    assertEquals(Math.toRadians(-230.0), resolved, EPS);
  }

  @Test
  void reefRightArmAbove90SelectsPositiveBranch() {
    double resolved =
        ReefStrategy.resolveReefAwareArmTarget(Math.toRadians(130.0), Math.PI, ReefSide.RIGHT);
    assertEquals(Math.toRadians(130.0), resolved, EPS);
  }

  @Test
  void reefLeftArmAboveNeg90SelectsPositiveBranch() {
    double resolved =
        ReefStrategy.resolveReefAwareArmTarget(Math.toRadians(-130.0), 0.0, ReefSide.LEFT);
    assertEquals(Math.toRadians(230.0), resolved, EPS);
  }

  @Test
  void reefLeftArmBelowNeg90SelectsNegativeBranch() {
    double resolved =
        ReefStrategy.resolveReefAwareArmTarget(Math.toRadians(-130.0), -Math.PI, ReefSide.LEFT);
    assertEquals(Math.toRadians(-130.0), resolved, EPS);
  }

  @Test
  void neitherSelectsNearestEquivalent() {
    double resolved =
        ReefStrategy.resolveReefAwareArmTarget(Math.toRadians(130.0), 0.0, ReefSide.NEITHER);
    assertEquals(Math.toRadians(130.0), resolved, EPS);
    double resolved2 =
        ReefStrategy.resolveReefAwareArmTarget(
            Math.toRadians(130.0), Math.toRadians(-200.0), ReefSide.NEITHER);
    assertEquals(Math.toRadians(-230.0), resolved2, EPS);
  }

  // 1778 角度路径：startup π 向右 160° 就近不绕圈；DOWN 0 向右 160° 走 -200°；左 -160° 走 +200°。
  @Test
  void startupPiRight160NoFullCircle() {
    double resolved =
        ReefStrategy.resolveReefAwareArmTarget(Math.toRadians(160.0), Math.PI, ReefSide.RIGHT);
    assertEquals(Math.toRadians(160.0), resolved, EPS);
  }

  @Test
  void down0Right160GoesNegative200() {
    double resolved =
        ReefStrategy.resolveReefAwareArmTarget(Math.toRadians(160.0), 0.0, ReefSide.RIGHT);
    assertEquals(Math.toRadians(-200.0), resolved, EPS);
  }

  @Test
  void down0LeftNeg160GoesPositive200() {
    double resolved =
        ReefStrategy.resolveReefAwareArmTarget(Math.toRadians(-160.0), 0.0, ReefSide.LEFT);
    assertEquals(Math.toRadians(200.0), resolved, EPS);
  }

  @Test
  void clampReefProximityRightArmUpTargetDown() {
    var reef = new ReefContext(ReefSide.RIGHT, false, false, true, true);
    double clamped =
        ReefStrategy.clampReefProximity(Math.toRadians(80.0), Math.toRadians(100.0), reef, true);
    assertEquals(Math.toRadians(140.0), clamped, EPS);
  }

  @Test
  void clampReefProximityLeftArmDownTargetUp() {
    var reef = new ReefContext(ReefSide.LEFT, false, false, true, true);
    double clamped =
        ReefStrategy.clampReefProximity(Math.toRadians(-80.0), Math.toRadians(-100.0), reef, true);
    assertEquals(Math.toRadians(-140.0), clamped, EPS);
  }

  @Test
  void clampReefProximitySafeDistanceNoClamp() {
    var reef = new ReefContext(ReefSide.RIGHT, true, true, true, true);
    double clamped =
        ReefStrategy.clampReefProximity(Math.toRadians(80.0), Math.toRadians(100.0), reef, true);
    assertEquals(Math.toRadians(80.0), clamped, EPS);
  }

  @Test
  void clampReefProximityNeitherSideNoClamp() {
    var reef = new ReefContext(ReefSide.NEITHER, false, false, true, true);
    double clamped =
        ReefStrategy.clampReefProximity(Math.toRadians(80.0), Math.toRadians(100.0), reef, true);
    assertEquals(Math.toRadians(80.0), clamped, EPS);
  }

  @Test
  void clampReefProximityInactiveNoClamp() {
    // reefClampActive=false：不钳制（L1/Algae/普通取料不受影响）。
    var reef = ReefContext.invalid();
    double clamped =
        ReefStrategy.clampReefProximity(Math.toRadians(80.0), Math.toRadians(100.0), reef, false);
    assertEquals(Math.toRadians(80.0), clamped, EPS);
  }

  @Test
  void clampReefProximityInvalidActiveHoldsArm() {
    // reefClampActive=true 且定位不可信：保持当前 arm 角（hold），不放行。
    var reef = ReefContext.invalid();
    double clamped =
        ReefStrategy.clampReefProximity(Math.toRadians(80.0), Math.toRadians(100.0), reef, true);
    assertEquals(Math.toRadians(100.0), clamped, EPS);
  }

  @Test
  void redAllianceUsesMirroredReefCenter() {
    // 红联盟 reef 中心 X 镜像。车在红侧 reef 附近 pose=(13.059, 4.5, heading=π)。
    var ctx = ReefStrategy.compute(new Pose2d(13.059, 4.5, Rotation2d.PI), RED_REEF, true, true);
    assertEquals(ReefSide.LEFT, ctx.sideCloserToReef());
  }
}
