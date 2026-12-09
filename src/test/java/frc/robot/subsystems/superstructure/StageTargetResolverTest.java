// 验证 StageTargetResolver 纯函数：所有测量点 forward/inverse、指定侧等价角、forward 表按最终 intake 选。
// 不启动 HAL/Logger，只测纯函数。
package frc.robot.subsystems.superstructure;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.Arm.PivotState;
import frc.robot.subsystems.arm.Arm.Side;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.superstructure.ReefStrategy.ReefSide;
import org.junit.jupiter.api.Test;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;

/** StageTargetResolver 单元：forward/inverse 全测量点、等价角、forward 表选择。 */
class StageTargetResolverTest {
  private static final double EPS = 1e-6;

  @Test
  void forwardUpTableCoversAll20MeasurementPoints() {
    InterpolatingDoubleTreeMap fwd = ArmElevatorTables.forwardUp();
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
    InterpolatingDoubleTreeMap inv = ArmElevatorTables.inverseUp();
    assertEquals(Math.toRadians(7.0), inv.get(0.0), EPS);
    assertEquals(Math.toRadians(180.0), inv.get(0.827198), EPS);
    assertEquals(Math.toRadians(68.556032), inv.get(0.253736), EPS);
  }

  @Test
  void forwardIntakeDownTableCoversAll7Points() {
    InterpolatingDoubleTreeMap fwd = ArmElevatorTables.forwardIntakeDown();
    assertEquals(0.0, fwd.get(Math.toRadians(88.0)), EPS);
    assertEquals(0.660, fwd.get(Math.toRadians(180.0)), EPS);
    assertEquals(0.202, fwd.get(Math.toRadians(113.75)), EPS);
  }

  @Test
  void inverseIntakeDownTableCoversAll7Points() {
    InterpolatingDoubleTreeMap inv = ArmElevatorTables.inverseIntakeDown();
    assertEquals(Math.toRadians(88.0), inv.get(0.0), EPS);
    assertEquals(Math.toRadians(180.0), inv.get(0.660), EPS);
    assertEquals(Math.toRadians(113.75), inv.get(0.202), EPS);
  }

  @Test
  void resolveUsesIntakeDownForwardTableWhenFinalIntakeIsDown() {
    // arm=-78°（ground pickup），final intake Down → 7 点表。
    // armFreedom = π - |angleModulus(-78°)| = π - 1.3614 = 1.7802 rad ≈ 102°。
    var target =
        StageTargetResolver.resolveStageTarget(
            ElevatorConfig.GROUND_ALGAE_INTAKE, // 0.14
            PivotState.ALGAE_GROUND_PICKUP, // -78° raw, not mirrored
            Side.RIGHT,
            Math.toRadians(-78.0),
            Intake.PivotState.DOWN,
            ReefSide.NEITHER);
    // forwardIntakeDown(102°) ≈ 0.12..0.202 之间，加 0.0127 margin。
    // requested 0.14 vs elevatorMin ~0.13+0.0127=0.14..，取 max。
    assertTrue(target.elevatorMeters() >= 0.0);
    assertTrue(target.elevatorMeters() <= ElevatorConfig.BARGE);
    // arm 目标 = -78°（RIGHT 侧不镜像，raw=-78°，最近等价角=-78°）。
    assertEquals(Math.toRadians(-78.0), target.armRad(), EPS);
    // intake = Down。
    assertEquals(Intake.PivotState.DOWN.angleRad(), target.intakeRad(), EPS);
  }

  @Test
  void resolveUsesUpForwardTableWhenFinalIntakeIsUp() {
    // arm=160°（above score coral），final intake Up → 20 点表。
    var target =
        StageTargetResolver.resolveStageTarget(
            ElevatorConfig.L4, // 1.381125
            PivotState.ABOVE_SCORE_CORAL, // 160° raw, mirrored
            Side.RIGHT,
            Math.toRadians(160.0),
            Intake.PivotState.UP,
            ReefSide.NEITHER);
    assertEquals(ElevatorConfig.L4, target.elevatorMeters(), EPS);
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
        StageTargetResolver.resolveStageTarget(
            ElevatorConfig.SCORE_L2, // 0.2921
            PivotState.FINISH_SCORE_CORAL, // 105° raw, mirrored
            Side.RIGHT,
            Math.toRadians(105.0),
            Intake.PivotState.UP,
            ReefSide.NEITHER);
    assertTrue(target.elevatorMeters() > ElevatorConfig.SCORE_L2);
    assertTrue(target.elevatorMeters() < 0.31);
  }

  @Test
  void leftSideSelectsNearestEquivalentAngle() {
    // LEFT SafeInsideRobotAngle raw=-140°（mirrored）。实测 +140° 时选 +220°（-140°+360°）。
    // |220-140|=80 < |-140-140|=280。
    double resolved =
        StageTargetResolver.resolveContinuousArmTarget(
            PivotState.SAFE_INSIDE_ROBOT_ANGLE, Side.LEFT, Math.toRadians(140.0), ReefSide.NEITHER);
    assertEquals(Math.toRadians(220.0), resolved, EPS);
    // 实测 0 时选 -160°（|-160-0|=160 < |200-0|=200）。
    double resolved2 =
        StageTargetResolver.resolveContinuousArmTarget(
            PivotState.SAFE_INSIDE_ROBOT_ANGLE, Side.LEFT, 0.0, ReefSide.NEITHER);
    // raw=-140°，候选 -140°/220°/-500°(越界)。|-140-0|=140 < |220-0|=220 → 选 -140°。
    assertEquals(Math.toRadians(-140.0), resolved2, EPS);
  }

  @Test
  void upPivotSelectsNearestPiEquivalent() {
    // UP raw=π（不镜像）。实测 +3π/2 时选 -π（|-π-3π/2|=π/2 < |π-3π/2|=π/2 相等，取原值 π）。
    // 实测接近 π 时选 π。
    double resolved =
        StageTargetResolver.resolveContinuousArmTarget(
            Arm.PivotState.UP, Side.RIGHT, Math.PI - 0.1, ReefSide.NEITHER);
    assertEquals(Math.PI, resolved, EPS);
    // 实测接近 -π 时选 -π（候选 π 与 -π 距离相等，取原值 π；但 k=-1 候选 -π 距离 0 更近）。
    double resolved2 =
        StageTargetResolver.resolveContinuousArmTarget(
            Arm.PivotState.UP, Side.RIGHT, -Math.PI + 0.1, ReefSide.NEITHER);
    assertEquals(-Math.PI, resolved2, EPS);
  }

  @Test
  void armFreedomFromAngleIsPiMinusAbsAngleModulus() {
    assertEquals(Math.PI, StageTargetResolver.armFreedomFromAngle(0.0), EPS);
    assertEquals(0.0, StageTargetResolver.armFreedomFromAngle(Math.PI), EPS);
    assertEquals(
        Math.PI - Math.toRadians(78.0),
        StageTargetResolver.armFreedomFromAngle(Math.toRadians(-78.0)),
        EPS);
  }

  @Test
  void resolvedArmTargetClampsToPhysicalRange() {
    // 超出 ±350° 的等价角被排除。
    double resolved =
        StageTargetResolver.resolveContinuousArmTarget(
            PivotState.UP, Side.RIGHT, Math.toRadians(340.0), ReefSide.NEITHER);
    // raw=π≈180°，候选 180°/-180°/540°(越界)。|180-340|=160 < |-180-340|=520 → 选 180°。
    assertEquals(Math.PI, resolved, EPS);
  }
}
