// 纯函数：阶段进入一次配对 stageTarget（forward 表按最终 intake 姿态选，用目标几何）。
// 输入 immutable requestedGoals + side + armBranch，输出锁定 stageTarget。不读子系统、不读场地。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.Arm.Side;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.superstructure.ReefStrategy.ReefSide;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.math.util.MathUtil;

/**
 * 阶段终点配对：resolveStageTarget 在阶段进入时一次配对，forward 表按最终 intake 姿态选。
 *
 * <p>armTarget 在 ±350° 物理范围内选体现指定 side 的最近连续等价角（raw + 2kπ 中选当前分支最近者）。
 */
public final class StageTargetResolver {
  // armFreedom rad → elevatorHeight m，1778 源码常量。
  private static final InterpolatingDoubleTreeMap ARM_ELEVATOR_FWD = ArmElevatorTables.forwardUp();
  private static final InterpolatingDoubleTreeMap ARM_ELEVATOR_INTAKE_DOWN_FWD =
      ArmElevatorTables.forwardIntakeDown();

  // 0.5 in margin，加一次。
  private static final double ELEVATOR_MARGIN_METERS = 0.0127;
  private static final double MAX_EXTENSION = ElevatorConfig.BARGE; // 1.393825 < maxMeters 1.397
  private static final double PHYSICAL_MIN_RAD = Math.toRadians(-350.0);
  private static final double PHYSICAL_MAX_RAD = Math.toRadians(350.0);

  /** 阶段目标：锁定的 elevator/arm/intake 目标。 */
  public record StageTarget(double elevatorMeters, double armRad, double intakeRad) {}

  /**
   * 阶段进入一次配对 stageTarget。
   *
   * @param requestedElevator 请求的电梯高度
   * @param armPivot 请求的 arm PivotState
   * @param side 当前 arm 侧别
   * @param armMeasuredRad 当前 arm 实测角（用于选连续分支）
   * @param finalIntakePivot 最终 intake 姿态（Down 用 7 点表，Up/Trough 用 20 点表）
   * @param reefSide reef 近侧（reef-aware 状态传 RIGHT/LEFT，非 reef-aware 传 NEITHER）
   * @return 锁定 stageTarget
   */
  public static StageTarget resolveStageTarget(
      double requestedElevator,
      Arm.PivotState armPivot,
      Side side,
      double armMeasuredRad,
      Intake.PivotState finalIntakePivot,
      ReefSide reefSide) {
    double armTargetRad = resolveContinuousArmTarget(armPivot, side, armMeasuredRad, reefSide);
    var fwdTable = selectForwardTable(finalIntakePivot);
    double targetFreedom = armFreedomFromAngle(armTargetRad);
    double elevatorMin = fwdTable.get(targetFreedom) + ELEVATOR_MARGIN_METERS;
    double finalElevator = Math.clamp(Math.max(requestedElevator, elevatorMin), 0.0, MAX_EXTENSION);
    double finalIntakeRad = finalIntakePivot.angleRad();
    return new StageTarget(finalElevator, armTargetRad, finalIntakeRad);
  }

  /**
   * 选体现指定 side 的连续等价角。reef-aware 时用 1778 分支选择，非 reef-aware（NEITHER）用最近等价角。
   *
   * <p>例：LEFT -160°（raw）在 +π 分支可用 +200°（-160°+360°）；实测 +140° 时选 +200°（|200-140|=60 <
   * |-160-140|=300）， 实测 0 时选 -160°（|−160−0|=160 < |200−0|=200）。UP(raw=π) 候选 ±π，选离实测最近者。Ground -78°
   * 也按此候选选取。
   */
  static double resolveContinuousArmTarget(
      Arm.PivotState armPivot, Side side, double armMeasuredRad, ReefSide reefSide) {
    double raw = armPivot.angleFor(side);
    if (reefSide == ReefSide.NEITHER) {
      // 非 reef-aware：原最近等价角。
      return nearestEquivalentOnBranch(raw, armMeasuredRad);
    }
    // reef-aware：1778 分支选择。
    return ReefStrategy.resolveReefAwareArmTarget(raw, armMeasuredRad, reefSide);
  }

  /** 从 raw + 2kπ 的 ±350° 合法等价候选中选离 armMeasuredRad 最近者。k 取 -1..1 覆盖 ±350° 行程内所有等价角。 */
  private static double nearestEquivalentOnBranch(double raw, double armMeasuredRad) {
    double best = raw;
    double bestDist = Math.abs(raw - armMeasuredRad);
    for (int k = -1; k <= 1; k++) {
      double candidate = raw + 2.0 * k * Math.PI;
      if (candidate < PHYSICAL_MIN_RAD - 1e-9 || candidate > PHYSICAL_MAX_RAD + 1e-9) {
        continue;
      }
      double dist = Math.abs(candidate - armMeasuredRad);
      if (dist < bestDist) {
        best = candidate;
        bestDist = dist;
      }
    }
    return Math.clamp(best, PHYSICAL_MIN_RAD, PHYSICAL_MAX_RAD);
  }

  // armFreedom = π - |angleModulus(armAngle)|。
  static double armFreedomFromAngle(double armRad) {
    return Math.PI - Math.abs(MathUtil.angleModulus(armRad));
  }

  // forward 表按最终 intake 姿态选：Down 用 7 点，Up/Trough 用 20 点。
  private static InterpolatingDoubleTreeMap selectForwardTable(Intake.PivotState finalIntakePivot) {
    if (finalIntakePivot == Intake.PivotState.DOWN) {
      return ARM_ELEVATOR_INTAKE_DOWN_FWD;
    }
    return ARM_ELEVATOR_FWD;
  }

  private StageTargetResolver() {}
}
