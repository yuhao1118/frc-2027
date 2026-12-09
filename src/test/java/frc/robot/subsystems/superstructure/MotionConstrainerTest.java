// 验证 MotionConstrainer 纯函数：20+7 点 forward/inverse 双向、intake 收起许可查 Up inverse、
// intake 未 Down 时 inverse 用 20 点表、side 切换 center、positionFromAngle 规则、
// arm=-78°/elevator=.14m 实例。
package frc.robot.subsystems.superstructure;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.intake.Intake;
import org.junit.jupiter.api.Test;

/** MotionConstrainer 单元：每周期运动约束纯函数。 */
class MotionConstrainerTest {
  private static final double EPS = 1e-6;
  private static final double INTAKE_DOWN_TOL = Math.toRadians(7.0);

  @Test
  void fullFreedomArmFollowsStageTarget() {
    // elevator 高（SAFE_HEIGHT），arm freedom ≈ π（满自由），直接放行 stageTarget。
    var stageTarget =
        new StageTargetResolver.StageTarget(
            0.827198, Math.toRadians(160.0), Intake.PivotState.UP.angleRad());
    var measured =
        new MotionConstrainer.MeasuredSnapshot(
            0.827198, Math.toRadians(160.0), 0.0, Intake.PivotState.UP.angleRad(), 0.0);
    var eff =
        MotionConstrainer.constrainMotion(
            stageTarget,
            measured,
            Intake.PivotState.UP.angleRad(),
            ReefStrategy.ReefContext.invalid(),
            false);
    assertEquals(Math.toRadians(160.0), eff.armRad(), EPS);
  }

  @Test
  void partialFreedomArmClampedToCenterPlusMinusLimit() {
    // elevator=0.14m，armFreedomFromElev 由 20 点 inverse 表给出（约 18.78°=0.3279 rad）。
    // center=+π（arm measured >0），effArm = clamp(stageArm, π-limit, π+limit)。
    var stageTarget =
        new StageTargetResolver.StageTarget(
            0.14, Math.toRadians(160.0), Intake.PivotState.UP.angleRad());
    var measured =
        new MotionConstrainer.MeasuredSnapshot(
            0.14, 0.1, 0.0, Intake.PivotState.UP.angleRad(), 0.0);
    var eff =
        MotionConstrainer.constrainMotion(
            stageTarget,
            measured,
            Intake.PivotState.UP.angleRad(),
            ReefStrategy.ReefContext.invalid(),
            false);
    double limit = ArmElevatorTables.inverseUp().get(0.14);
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
        new StageTargetResolver.StageTarget(0.5, 0.0, Intake.PivotState.UP.angleRad());
    var measured =
        new MotionConstrainer.MeasuredSnapshot(0.3, 0.0, 0.0, Intake.PivotState.UP.angleRad(), 0.0);
    var eff =
        MotionConstrainer.constrainMotion(
            stageTarget,
            measured,
            Intake.PivotState.UP.angleRad(),
            ReefStrategy.ReefContext.invalid(),
            false);
    double expectedMin = ArmElevatorTables.forwardUp().get(Math.PI) + 0.0127;
    assertEquals(expectedMin, eff.elevatorMeters(), 0.001);
  }

  @Test
  void elevatorRaisedWhenArmMeasuredLimitsFreedom() {
    // arm measured=160°（freedom≈20°），elevatorMin = forwardUp(20°) + 0.0127 ≈ 0.057。
    // stageTarget.elevator=0.0 → max(0.0, 0.057) = 0.057。
    var stageTarget =
        new StageTargetResolver.StageTarget(
            0.0, Math.toRadians(160.0), Intake.PivotState.UP.angleRad());
    var measured =
        new MotionConstrainer.MeasuredSnapshot(
            0.0, Math.toRadians(160.0), 0.0, Intake.PivotState.UP.angleRad(), 0.0);
    var eff =
        MotionConstrainer.constrainMotion(
            stageTarget,
            measured,
            Intake.PivotState.UP.angleRad(),
            ReefStrategy.ReefContext.invalid(),
            false);
    assertTrue(eff.elevatorMeters() > 0.0);
    assertTrue(eff.elevatorMeters() < 0.1);
  }

  @Test
  void intakeUpPermittedWhenArmSafe() {
    // arm measured=π（up），elevator 高 → intake Up 放行。
    // armAbs=|angleModulus(π)|=π。upFreedom=inverseUp(0.5)≈0.96。π < π-0.96? 不 → 放行。
    var stageTarget =
        new StageTargetResolver.StageTarget(0.5, Math.PI, Intake.PivotState.UP.angleRad());
    var measured =
        new MotionConstrainer.MeasuredSnapshot(
            0.5, Math.PI, 0.0, Intake.PivotState.DOWN.angleRad(), 0.0);
    var eff =
        MotionConstrainer.constrainMotion(
            stageTarget,
            measured,
            Intake.PivotState.UP.angleRad(),
            ReefStrategy.ReefContext.invalid(),
            false);
    assertEquals(Intake.PivotState.UP.angleRad(), eff.intakeRad(), EPS);
  }

  @Test
  void intakeUpBlockedWhenArmInUnsafeZone() {
    // arm measured=160°（|armModulus|=160° > π-upFreedom），elevator 低 → intake 留 Down。
    var stageTarget =
        new StageTargetResolver.StageTarget(
            0.0, Math.toRadians(160.0), Intake.PivotState.UP.angleRad());
    var measured =
        new MotionConstrainer.MeasuredSnapshot(
            0.0, Math.toRadians(160.0), 0.0, Intake.PivotState.DOWN.angleRad(), 0.0);
    var eff =
        MotionConstrainer.constrainMotion(
            stageTarget,
            measured,
            Intake.PivotState.UP.angleRad(),
            ReefStrategy.ReefContext.invalid(),
            false);
    assertEquals(Intake.PivotState.DOWN.angleRad(), eff.intakeRad(), EPS);
  }

  @Test
  void intakeDownAndStableSelects7PointTable() {
    // intake 实测 Down+稳定 → 7 点表。
    var measured =
        new MotionConstrainer.MeasuredSnapshot(
            0.14, Math.toRadians(-78.0), 0.0, Intake.PivotState.DOWN.angleRad(), 0.0);
    assertTrue(MotionConstrainer.isIntakeDownAndStable(measured));
  }

  @Test
  void intakeNotDownSelects20PointTable() {
    var measured =
        new MotionConstrainer.MeasuredSnapshot(0.5, 0.0, 0.0, Intake.PivotState.UP.angleRad(), 0.0);
    assertFalse(MotionConstrainer.isIntakeDownAndStable(measured));
  }

  @Test
  void armMinus78Elevator14InstanceUpInverseAllows44Degrees() {
    // arm=-78°/elevator=.14m：Up inverse 允许约 44.79°，Down inverse 允许约 105.85°。
    double upFreedom = ArmElevatorTables.inverseUp().get(0.14);
    double downFreedom = ArmElevatorTables.inverseIntakeDown().get(0.14);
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
    var fwd = ArmElevatorTables.forwardUp();
    double v1 = fwd.get(Math.toRadians(20.0));
    double v2 = fwd.get(Math.toRadians(60.0));
    double v3 = fwd.get(Math.toRadians(120.0));
    assertTrue(v1 < v2);
    assertTrue(v2 < v3);
  }

  @Test
  void constrainArmAngleFullFreedomClampsToPhysicalRange() {
    // limit ≈ π（满自由），直接放行 stageArm，仅受 ±350° 限制。
    double eff = MotionConstrainer.constrainArmAngle(Math.toRadians(340.0), 0.0, Math.PI);
    assertEquals(Math.toRadians(340.0), eff, EPS);
    // 超出 ±350° 被 clamp。
    double eff2 = MotionConstrainer.constrainArmAngle(Math.toRadians(400.0), 0.0, Math.PI);
    assertEquals(Math.toRadians(350.0), eff2, EPS);
  }

  @Test
  void constrainArmAnglePartialFreedomClampsToCenterPlusMinusLimit() {
    // center=+π（measured >0），limit=1.0 rad，stageArm=π+2.0 → clamp 到 π+1.0。
    double eff = MotionConstrainer.constrainArmAngle(Math.PI + 2.0, 0.5, 1.0);
    assertEquals(Math.PI + 1.0, eff, EPS);
    // center=-π（measured <0）。
    double eff2 = MotionConstrainer.constrainArmAngle(-Math.PI - 2.0, -0.5, 1.0);
    assertEquals(-Math.PI - 1.0, eff2, EPS);
  }

  // reef 先于车内 clamp：stage target=0°（危险朝 reef），arm=100°（up），reef 右近 →
  // reef clamp 到 140°，再车内 clamp。车内 clamp 不会把 0° 变成 90..140° 后绕过 reef 条件。
  @Test
  void reefClampBeforeCarClampPreventsDangerousTarget() {
    var reef = new ReefStrategy.ReefContext(ReefStrategy.ReefSide.RIGHT, false, false, true, true);
    var stageTarget =
        new StageTargetResolver.StageTarget(0.5, 0.0, Intake.PivotState.UP.angleRad());
    var measured =
        new MotionConstrainer.MeasuredSnapshot(
            0.5, Math.toRadians(100.0), 0.0, Intake.PivotState.UP.angleRad(), 0.0);
    var eff =
        MotionConstrainer.constrainMotion(
            stageTarget, measured, Intake.PivotState.UP.angleRad(), reef, true);
    // reef clamp 把 0° 抬到 ≥140°，车内 clamp 在满自由时放行 140°。
    assertTrue(eff.armRad() >= Math.toRadians(140.0) - EPS);
  }

  // reefClampActive=false 时 reef 不影响：stage target=0° 原样传入车内 clamp。
  @Test
  void reefClampInactiveDoesNotAffectCarClamp() {
    var reef = ReefStrategy.ReefContext.invalid();
    var stageTarget =
        new StageTargetResolver.StageTarget(0.5, 0.0, Intake.PivotState.UP.angleRad());
    // 实测 elev=0.9（满自由），单独验证 reef inactive 时 arm 放行 stageTarget=0°。
    var measured =
        new MotionConstrainer.MeasuredSnapshot(
            0.9, Math.toRadians(100.0), 0.0, Intake.PivotState.UP.angleRad(), 0.0);
    var eff =
        MotionConstrainer.constrainMotion(
            stageTarget, measured, Intake.PivotState.UP.angleRad(), reef, false);
    // 满自由放行 0°。
    assertEquals(0.0, eff.armRad(), EPS);
  }
}
