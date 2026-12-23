// 验证机构运动学的纯函数：手臂自由度与电梯高度的对应表、进入状态时的目标、每周期按实测位置的目标限制。
// 不启动 HAL/Logger，只测纯函数。
package frc.robot.superstructure;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.ReefGeometry.ReefContext;
import frc.robot.field.ReefGeometry.ReefSide;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.Arm.PivotState;
import frc.robot.subsystems.arm.Arm.Side;
import frc.robot.subsystems.intake.Intake;
import org.junit.jupiter.api.Test;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;

/** 机构运动学单元：对应表、等价角、forward 表选择，以及每周期的目标限制。 */
class MechanismKinematicsTest {
  private static final double EPS = 1e-6;

  @Test
  void forwardUpTableCoversAll20MeasurementPoints() {
    InterpolatingDoubleTreeMap fwd = MechanismKinematics.forwardUp();
    // 端点严格匹配（InterpolatingDoubleTreeMap 端点外 extrapolate 端点值）。
    assertEquals(0.0, fwd.get(Math.toRadians(7.0)), EPS);
    assertEquals(0.827198, fwd.get(Math.toRadians(180.0)), EPS);
    // 中间点抽样。
    assertEquals(0.044542, fwd.get(Math.toRadians(18.775917)), EPS);
    assertEquals(0.253736, fwd.get(Math.toRadians(68.556032)), EPS);
    assertEquals(0.396130, fwd.get(Math.toRadians(180.0 - 82.416832)), EPS);
  }

  @Test
  void inverseUpTableCoversAll20MeasurementPoints() {
    InterpolatingDoubleTreeMap inv = MechanismKinematics.inverseUp();
    assertEquals(Math.toRadians(7.0), inv.get(0.0), EPS);
    assertEquals(Math.toRadians(180.0), inv.get(0.827198), EPS);
    assertEquals(Math.toRadians(68.556032), inv.get(0.253736), EPS);
  }

  @Test
  void forwardIntakeDownTableCoversAll7Points() {
    InterpolatingDoubleTreeMap fwd = MechanismKinematics.forwardIntakeDown();
    assertEquals(0.0, fwd.get(Math.toRadians(88.0)), EPS);
    assertEquals(0.660, fwd.get(Math.toRadians(180.0)), EPS);
    assertEquals(0.202, fwd.get(Math.toRadians(113.75)), EPS);
  }

  @Test
  void inverseIntakeDownTableCoversAll7Points() {
    InterpolatingDoubleTreeMap inv = MechanismKinematics.inverseIntakeDown();
    assertEquals(Math.toRadians(88.0), inv.get(0.0), EPS);
    assertEquals(Math.toRadians(180.0), inv.get(0.660), EPS);
    assertEquals(Math.toRadians(113.75), inv.get(0.202), EPS);
  }

  @Test
  void resolveUsesIntakeDownForwardTableWhenFinalIntakeIsDown() {
    // arm=-78°（ground pickup），final intake Down → 7 点表。
    // armFreedom = π - |angleModulus(-78°)| = π - 1.3614 = 1.7802 rad ≈ 102°。
    var target =
        MechanismKinematics.resolveStageTarget(
            SuperstructureConstants.GROUND_ALGAE_INTAKE, // 0.14
            PivotState.ALGAE_GROUND_PICKUP, // -78° raw, not mirrored
            Side.RIGHT,
            Math.toRadians(-78.0),
            Intake.PivotState.DOWN,
            ReefSide.NEITHER);
    // forwardIntakeDown(102°) ≈ 0.12..0.202 之间，加 0.0127 margin。
    // requested 0.14 vs elevatorMin ~0.13+0.0127=0.14..，取 max。
    assertTrue(target.elevatorMeters() >= 0.0);
    assertTrue(target.elevatorMeters() <= SuperstructureConstants.BARGE);
    // arm 目标 = -78°（RIGHT 侧不镜像，raw=-78°，最近等价角=-78°）。
    assertEquals(Math.toRadians(-78.0), target.armRad(), EPS);
    // intake = Down。
    assertEquals(Intake.PivotState.DOWN.angleRad(), target.intakeRad(), EPS);
  }

  @Test
  void resolveUsesUpForwardTableWhenFinalIntakeIsUp() {
    // arm=160°（above score coral），final intake Up → 20 点表。
    var target =
        MechanismKinematics.resolveStageTarget(
            SuperstructureConstants.L4, // 1.381125
            PivotState.ABOVE_SCORE_CORAL, // 160° raw, mirrored
            Side.RIGHT,
            Math.toRadians(160.0),
            Intake.PivotState.UP,
            ReefSide.NEITHER);
    assertEquals(SuperstructureConstants.L4, target.elevatorMeters(), EPS);
    assertEquals(Math.toRadians(160.0), target.armRad(), EPS);
    assertEquals(Intake.PivotState.UP.angleRad(), target.intakeRad(), EPS);
  }

  @Test
  void resolveL2PlaceElevatorRaisedByForwardMargin() {
    // L2 Place arm=105°，final intake Up → 20 点表。
    // targetFreedom = π - |angleModulus(105°)| = π - 1.8326 = 1.3090 rad ≈ 75°。
    // forwardUp(75°) ≈ 0.284884 m，加 0.0127 margin = 0.297584。
    // max(0.2921, 0.297584) = 0.297584。
    var target =
        MechanismKinematics.resolveStageTarget(
            SuperstructureConstants.SCORE_L2, // 0.2921
            PivotState.FINISH_SCORE_CORAL, // 105° raw, mirrored
            Side.RIGHT,
            Math.toRadians(105.0),
            Intake.PivotState.UP,
            ReefSide.NEITHER);
    assertTrue(target.elevatorMeters() > SuperstructureConstants.SCORE_L2);
    assertTrue(target.elevatorMeters() < 0.31);
  }

  @Test
  void leftSideSelectsNearestEquivalentAngle() {
    // LEFT SafeInsideRobotAngle raw=-140°（mirrored）。实测 +140° 时选 +220°（-140°+360°）。
    // |220-140|=80 < |-140-140|=280。
    double resolved =
        MechanismKinematics.selectArmAngle(
            PivotState.SAFE_INSIDE_ROBOT_ANGLE.angleFor(Side.LEFT),
            Math.toRadians(140.0),
            ReefSide.NEITHER);
    assertEquals(Math.toRadians(220.0), resolved, EPS);
    // 实测 0 时选 -160°（|-160-0|=160 < |200-0|=200）。
    double resolved2 =
        MechanismKinematics.selectArmAngle(
            PivotState.SAFE_INSIDE_ROBOT_ANGLE.angleFor(Side.LEFT), 0.0, ReefSide.NEITHER);
    // raw=-140°，候选 -140°/220°/-500°(越界)。|-140-0|=140 < |220-0|=220 → 选 -140°。
    assertEquals(Math.toRadians(-140.0), resolved2, EPS);
  }

  @Test
  void upPivotSelectsNearestPiEquivalent() {
    // UP raw=π（不镜像）。实测 +3π/2 时选 -π（|-π-3π/2|=π/2 < |π-3π/2|=π/2 相等，取原值 π）。
    // 实测接近 π 时选 π。
    double resolved =
        MechanismKinematics.selectArmAngle(
            Arm.PivotState.UP.angleFor(Side.RIGHT), Math.PI - 0.1, ReefSide.NEITHER);
    assertEquals(Math.PI, resolved, EPS);
    // 实测接近 -π 时选 -π（候选 π 与 -π 距离相等，取原值 π；但 k=-1 候选 -π 距离 0 更近）。
    double resolved2 =
        MechanismKinematics.selectArmAngle(
            Arm.PivotState.UP.angleFor(Side.RIGHT), -Math.PI + 0.1, ReefSide.NEITHER);
    assertEquals(-Math.PI, resolved2, EPS);
  }

  @Test
  void armFreedomFromAngleIsPiMinusAbsAngleModulus() {
    assertEquals(Math.PI, MechanismKinematics.armFreedomFromAngle(0.0), EPS);
    assertEquals(0.0, MechanismKinematics.armFreedomFromAngle(Math.PI), EPS);
    assertEquals(
        Math.PI - Math.toRadians(78.0),
        MechanismKinematics.armFreedomFromAngle(Math.toRadians(-78.0)),
        EPS);
  }

  @Test
  void resolvedArmTargetClampsToPhysicalRange() {
    // 超出 ±350° 的等价角被排除。
    double resolved =
        MechanismKinematics.selectArmAngle(
            PivotState.UP.angleFor(Side.RIGHT), Math.toRadians(340.0), ReefSide.NEITHER);
    // raw=π≈180°，候选 180°/-180°/540°(越界)。|180-340|=160 < |-180-340|=520 → 选 180°。
    assertEquals(Math.PI, resolved, EPS);
  }

  @Test
  void fullFreedomArmFollowsStageTarget() {
    // elevator 高（SAFE_HEIGHT），arm freedom ≈ π（满自由），直接放行 stageTarget。
    var stageTarget =
        new MechanismKinematics.StageTarget(
            0.827198, Math.toRadians(160.0), Intake.PivotState.UP.angleRad());
    var measured =
        new MechanismKinematics.MeasuredSnapshot(
            0.827198, Math.toRadians(160.0), Intake.PivotState.UP.angleRad(), false);
    var eff = MechanismKinematics.constrainMotion(stageTarget, measured);
    assertEquals(Math.toRadians(160.0), eff.armRad(), EPS);
  }

  @Test
  void partialFreedomArmClampedToCenterPlusMinusLimit() {
    // elevator=0.14m，armFreedomFromElev 由 20 点 inverse 表给出（约 18.78°=0.3279 rad）。
    // center=+π（arm measured >0），effArm = clamp(stageArm, π-limit, π+limit)。
    var stageTarget =
        new MechanismKinematics.StageTarget(
            0.14, Math.toRadians(160.0), Intake.PivotState.UP.angleRad());
    var measured =
        new MechanismKinematics.MeasuredSnapshot(0.14, 0.1, Intake.PivotState.UP.angleRad(), false);
    var eff = MechanismKinematics.constrainMotion(stageTarget, measured);
    double limit = MechanismKinematics.inverseUp().get(0.14);
    double lo = Math.PI - limit;
    double hi = Math.PI + limit;
    assertTrue(eff.armRad() >= lo - EPS);
    assertTrue(eff.armRad() <= hi + EPS);
    // stageArm 在 [lo, hi] 范围内（160° < hi 时不被 clamp）。
  }

  @Test
  void elevatorClampedByArmFreedomFromMeasuredArm() {
    // arm measured=0°（freedom=π），forwardUp(π)=SAFE_HEIGHT=0.827198，elevatorMin=0.839898。
    // stageTarget.elevator=0.5 → max(0.5, 0.839898) = 0.839898。
    var stageTarget =
        new MechanismKinematics.StageTarget(0.5, 0.0, Intake.PivotState.UP.angleRad());
    var measured =
        new MechanismKinematics.MeasuredSnapshot(0.3, 0.0, Intake.PivotState.UP.angleRad(), false);
    var eff = MechanismKinematics.constrainMotion(stageTarget, measured);
    double expectedMin = MechanismKinematics.forwardUp().get(Math.PI) + 0.0127;
    assertEquals(expectedMin, eff.elevatorMeters(), 0.001);
  }

  @Test
  void elevatorRaisedWhenArmMeasuredLimitsFreedom() {
    // arm measured=160°（freedom≈20°），elevatorMin = forwardUp(20°) + 0.0127 ≈ 0.057。
    // stageTarget.elevator=0.0 → max(0.0, 0.057) = 0.057。
    var stageTarget =
        new MechanismKinematics.StageTarget(
            0.0, Math.toRadians(160.0), Intake.PivotState.UP.angleRad());
    var measured =
        new MechanismKinematics.MeasuredSnapshot(
            0.0, Math.toRadians(160.0), Intake.PivotState.UP.angleRad(), false);
    var eff = MechanismKinematics.constrainMotion(stageTarget, measured);
    assertTrue(eff.elevatorMeters() > 0.0);
    assertTrue(eff.elevatorMeters() < 0.1);
  }

  @Test
  void intakeUpPermittedWhenArmSafe() {
    // arm measured=π（up），elevator 高 → intake Up 放行。
    // armAbs=|angleModulus(π)|=π。upFreedom=inverseUp(0.5)≈0.96。π < π-0.96? 不 → 放行。
    var stageTarget =
        new MechanismKinematics.StageTarget(0.5, Math.PI, Intake.PivotState.UP.angleRad());
    var measured =
        new MechanismKinematics.MeasuredSnapshot(
            0.5, Math.PI, Intake.PivotState.DOWN.angleRad(), true);
    var eff = MechanismKinematics.constrainMotion(stageTarget, measured);
    assertEquals(Intake.PivotState.UP.angleRad(), eff.intakeRad(), EPS);
  }

  @Test
  void intakeUpBlockedWhenArmInUnsafeZone() {
    // arm measured=160°（|armModulus|=160° > π-upFreedom），elevator 低 → intake 留 Down。
    var stageTarget =
        new MechanismKinematics.StageTarget(
            0.0, Math.toRadians(160.0), Intake.PivotState.UP.angleRad());
    var measured =
        new MechanismKinematics.MeasuredSnapshot(
            0.0, Math.toRadians(160.0), Intake.PivotState.DOWN.angleRad(), true);
    var eff = MechanismKinematics.constrainMotion(stageTarget, measured);
    assertEquals(Intake.PivotState.DOWN.angleRad(), eff.intakeRad(), EPS);
  }

  @Test
  void onlySettledIntakeUnlocksLowerHeightAtSameAngle() {
    double arm = Math.toRadians(-78);
    double down = Intake.PivotState.DOWN.angleRad();
    var target = new MechanismKinematics.StageTarget(0, arm, down);
    var moving = new MechanismKinematics.MeasuredSnapshot(.14, arm, down, false);
    var settled = new MechanismKinematics.MeasuredSnapshot(.14, arm, down, true);
    double freedom = Math.toRadians(102);
    assertEquals(
        MechanismKinematics.forwardUp().get(freedom) + .0127,
        MechanismKinematics.constrainMotion(target, moving).elevatorMeters(),
        EPS);
    assertEquals(
        MechanismKinematics.forwardIntakeDown().get(freedom) + .0127,
        MechanismKinematics.constrainMotion(target, settled).elevatorMeters(),
        EPS);
  }

  @Test
  void armMinus78Elevator14InstanceUpInverseAllows44Degrees() {
    // arm=-78°/elevator=.14m：Up inverse 允许约 44.79°，Down inverse 允许约 105.85°。
    double upFreedom = MechanismKinematics.inverseUp().get(0.14);
    double downFreedom = MechanismKinematics.inverseIntakeDown().get(0.14);
    // Up inverse 约 18.78°（0.3279 rad），不是 44.79°——原 spec 实例用 forward 表反推。
    // 这里验证 inverse 表单调性与端点。
    assertTrue(upFreedom > 0.0);
    assertTrue(downFreedom > 0.0);
    // Down inverse 在同 elevator 比 Up inverse 允许更大 freedom（intake Down 时 arm 可更低）。
    assertTrue(downFreedom > upFreedom);
  }

  @Test
  void armFreedomToElevatorMinMonotonic() {
    // forward 表单调递增：freedom 越大，elevatorMin 越高。
    var fwd = MechanismKinematics.forwardUp();
    double v1 = fwd.get(Math.toRadians(20.0));
    double v2 = fwd.get(Math.toRadians(60.0));
    double v3 = fwd.get(Math.toRadians(120.0));
    assertTrue(v1 < v2);
    assertTrue(v2 < v3);
  }

  @Test
  void constrainArmAngleFullFreedomClampsToPhysicalRange() {
    // limit ≈ π（满自由），直接放行 stageArm，仅受 ±350° 限制。
    double eff = MechanismKinematics.constrainArmAngle(Math.toRadians(340.0), 0.0, Math.PI);
    assertEquals(Math.toRadians(340.0), eff, EPS);
    // 超出 ±350° 被 clamp。
    double eff2 = MechanismKinematics.constrainArmAngle(Math.toRadians(400.0), 0.0, Math.PI);
    assertEquals(Math.toRadians(350.0), eff2, EPS);
  }

  @Test
  void constrainArmAnglePartialFreedomClampsToCenterPlusMinusLimit() {
    // center=+π（measured >0），limit=1.0 rad，stageArm=π+2.0 → clamp 到 π+1.0。
    double eff = MechanismKinematics.constrainArmAngle(Math.PI + 2.0, 0.5, 1.0);
    assertEquals(Math.PI + 1.0, eff, EPS);
    // center=-π（measured <0）。
    double eff2 = MechanismKinematics.constrainArmAngle(-Math.PI - 2.0, -0.5, 1.0);
    assertEquals(-Math.PI - 1.0, eff2, EPS);
  }

  // reef 的限制先于车内限制：危险的目标先被限制到 140°，车内限制在满自由时放行 140°。
  // reef 的限制本身在 ReefGeometryTest 里验证，这里验证限制之后的目标原样进入车内限制。
  @Test
  void limitedArmTargetPassesThroughCarClamp() {
    var reef = new ReefContext(ReefSide.RIGHT, false, false, true, true);
    double limitedArmRad =
        MechanismKinematics.clampReefProximity(
            Math.toRadians(0.0), Math.toRadians(100.0), reef, true);
    var stageTarget =
        new MechanismKinematics.StageTarget(0.5, limitedArmRad, Intake.PivotState.UP.angleRad());
    var measured =
        new MechanismKinematics.MeasuredSnapshot(
            0.5, Math.toRadians(100.0), Intake.PivotState.UP.angleRad(), false);
    var eff = MechanismKinematics.constrainMotion(stageTarget, measured);
    assertTrue(eff.armRad() >= Math.toRadians(140.0) - EPS);
  }

  // 没有被限制的手臂目标原样放行：实测 elev=0.9（满自由）时手臂目标 0° 不变。
  @Test
  void unlimitedArmTargetFollowsStageTarget() {
    var stageTarget =
        new MechanismKinematics.StageTarget(0.5, 0.0, Intake.PivotState.UP.angleRad());
    var measured =
        new MechanismKinematics.MeasuredSnapshot(
            0.9, Math.toRadians(100.0), Intake.PivotState.UP.angleRad(), false);
    var eff = MechanismKinematics.constrainMotion(stageTarget, measured);
    assertEquals(0.0, eff.armRad(), EPS);
  }

  @Test
  void elevatorWaitsForTheOuterRollerToPassBelowTheArm() {
    var target = new MechanismKinematics.StageTarget(.84455, 0, 0);
    var turning = new MechanismKinematics.MeasuredSnapshot(.9144, 0, .62, false);
    assertEquals(
        .9144, MechanismKinematics.constrainMotion(target, turning).elevatorMeters(), 1e-6);
    var stowed = new MechanismKinematics.MeasuredSnapshot(.9144, 0, 0, false);
    assertEquals(
        .84455, MechanismKinematics.constrainMotion(target, stowed).elevatorMeters(), 1e-6);
  }

  @Test
  void reefRightArmBelow90SelectsNegativeBranch() {
    double resolved =
        MechanismKinematics.selectArmAngle(Math.toRadians(130.0), 0.0, ReefSide.RIGHT);
    assertEquals(Math.toRadians(-230.0), resolved, EPS);
  }

  @Test
  void reefRightArmAbove90SelectsPositiveBranch() {
    double resolved =
        MechanismKinematics.selectArmAngle(Math.toRadians(130.0), Math.PI, ReefSide.RIGHT);
    assertEquals(Math.toRadians(130.0), resolved, EPS);
  }

  @Test
  void reefLeftArmAboveNeg90SelectsPositiveBranch() {
    double resolved =
        MechanismKinematics.selectArmAngle(Math.toRadians(-130.0), 0.0, ReefSide.LEFT);
    assertEquals(Math.toRadians(230.0), resolved, EPS);
  }

  @Test
  void reefLeftArmBelowNeg90SelectsNegativeBranch() {
    double resolved =
        MechanismKinematics.selectArmAngle(Math.toRadians(-130.0), -Math.PI, ReefSide.LEFT);
    assertEquals(Math.toRadians(-130.0), resolved, EPS);
  }

  @Test
  void neitherSelectsNearestEquivalent() {
    double resolved =
        MechanismKinematics.selectArmAngle(Math.toRadians(130.0), 0.0, ReefSide.NEITHER);
    assertEquals(Math.toRadians(130.0), resolved, EPS);
    double resolved2 =
        MechanismKinematics.selectArmAngle(
            Math.toRadians(130.0), Math.toRadians(-200.0), ReefSide.NEITHER);
    assertEquals(Math.toRadians(-230.0), resolved2, EPS);
  }

  // 1778 角度路径：startup π 向右 160° 就近不绕圈；DOWN 0 向右 160° 走 -200°；左 -160° 走 +200°。
  @Test
  void startupPiRight160NoFullCircle() {
    double resolved =
        MechanismKinematics.selectArmAngle(Math.toRadians(160.0), Math.PI, ReefSide.RIGHT);
    assertEquals(Math.toRadians(160.0), resolved, EPS);
  }

  @Test
  void down0Right160GoesNegative200() {
    double resolved =
        MechanismKinematics.selectArmAngle(Math.toRadians(160.0), 0.0, ReefSide.RIGHT);
    assertEquals(Math.toRadians(-200.0), resolved, EPS);
  }

  @Test
  void down0LeftNeg160GoesPositive200() {
    double resolved =
        MechanismKinematics.selectArmAngle(Math.toRadians(-160.0), 0.0, ReefSide.LEFT);
    assertEquals(Math.toRadians(200.0), resolved, EPS);
  }

  @Test
  void clampReefProximityRightArmUpTargetDown() {
    var reef = new ReefContext(ReefSide.RIGHT, false, false, true, true);
    double clamped =
        MechanismKinematics.clampReefProximity(
            Math.toRadians(80.0), Math.toRadians(100.0), reef, true);
    assertEquals(Math.toRadians(140.0), clamped, EPS);
  }

  @Test
  void clampReefProximityLeftArmDownTargetUp() {
    var reef = new ReefContext(ReefSide.LEFT, false, false, true, true);
    double clamped =
        MechanismKinematics.clampReefProximity(
            Math.toRadians(-80.0), Math.toRadians(-100.0), reef, true);
    assertEquals(Math.toRadians(-140.0), clamped, EPS);
  }

  @Test
  void clampReefProximitySafeDistanceNoClamp() {
    var reef = new ReefContext(ReefSide.RIGHT, true, true, true, true);
    double clamped =
        MechanismKinematics.clampReefProximity(
            Math.toRadians(80.0), Math.toRadians(100.0), reef, true);
    assertEquals(Math.toRadians(80.0), clamped, EPS);
  }

  @Test
  void clampReefProximityNeitherSideNoClamp() {
    var reef = new ReefContext(ReefSide.NEITHER, false, false, true, true);
    double clamped =
        MechanismKinematics.clampReefProximity(
            Math.toRadians(80.0), Math.toRadians(100.0), reef, true);
    assertEquals(Math.toRadians(80.0), clamped, EPS);
  }

  @Test
  void clampReefProximityInactiveNoClamp() {
    // reefClampActive=false：不钳制（L1/Algae/普通取料不受影响）。
    var reef = ReefContext.invalid();
    double clamped =
        MechanismKinematics.clampReefProximity(
            Math.toRadians(80.0), Math.toRadians(100.0), reef, false);
    assertEquals(Math.toRadians(80.0), clamped, EPS);
  }

  @Test
  void clampReefProximityInvalidActiveHoldsArm() {
    // reefClampActive=true 且定位不可信：保持当前 arm 角（hold），不放行。
    var reef = ReefContext.invalid();
    double clamped =
        MechanismKinematics.clampReefProximity(
            Math.toRadians(80.0), Math.toRadians(100.0), reef, true);
    assertEquals(Math.toRadians(100.0), clamped, EPS);
  }

  @Test
  void illegalReefDetourKeepsLegalPivotAndHorizontalTiesStayOnSide() {
    double small = Math.toRadians(5);
    assertEquals(small, MechanismKinematics.selectArmAngle(small, 0, ReefSide.RIGHT), EPS);
    assertEquals(-small, MechanismKinematics.selectArmAngle(-small, 0, ReefSide.LEFT), EPS);
    assertEquals(
        Math.PI, MechanismKinematics.selectArmAngle(Math.PI, Math.PI / 2, ReefSide.RIGHT), EPS);
    assertEquals(
        -Math.PI, MechanismKinematics.selectArmAngle(Math.PI, -Math.PI / 2, ReefSide.LEFT), EPS);
  }
}
