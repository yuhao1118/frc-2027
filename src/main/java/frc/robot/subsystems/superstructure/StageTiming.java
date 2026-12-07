// 阶段到位计时：阶段进入重置一次、stageReady（measured 比锁定 stageTarget + 速度稳定持续 0.15s）、
// 运动超时按各机构"未就绪"分别 4/3/2s 判定——位置穿目标但速度永不稳定也算未就绪，会超时。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;

/** 阶段计时与到位判定：stageReady + 运动超时（按各机构就绪分别判定）。 */
final class StageTiming {
  // StageReady 容差（spec：电梯 0.03 m、arm 0.1 rad、intake 0.122 rad）。
  static final double ELEVATOR_TOLERANCE_METERS = 0.03;
  static final double ARM_TOLERANCE_RAD = 0.1;
  static final double INTAKE_TOLERANCE_RAD = 0.122;
  private static final double ELEVATOR_STABLE_MPS = 0.05;
  private static final double ARM_STABLE_RAD_S = 0.1;
  private static final double INTAKE_STABLE_RAD_S = 0.1;
  private static final double STAGE_SETTLE_SECONDS = 0.15;

  // 运动超时：按机构分别判定（电梯 4s / arm 3s / intake 2s）。
  private static final double ELEVATOR_TIMEOUT_SECONDS = 4.0;
  private static final double ARM_TIMEOUT_SECONDS = 3.0;
  private static final double INTAKE_TIMEOUT_SECONDS = 2.0;

  private double stateEnteredSec;
  private double stageSettleSinceSec = Double.NaN;

  /** 阶段进入时调用一次，重置入口时间和稳定计时。 */
  void enterPhase(double now) {
    stateEnteredSec = now;
    stageSettleSinceSec = Double.NaN;
  }

  double stateEnteredSec() {
    return stateEnteredSec;
  }

  /**
   * StageReady：measured 比锁定 stageTarget 在容差内且速度稳定持续 0.15s。
   *
   * <p>不同于 LocalAtEffective（被 clamp 到当前位置时本地闭环真但阶段终点未达）。
   */
  boolean stageReady(
      Elevator elevator,
      Arm arm,
      Intake intake,
      StageTargetResolver.StageTarget target,
      double now) {
    boolean elevReady = elevatorReady(elevator, target);
    boolean armReady = armReady(arm, target);
    boolean intakeReady = intakeReady(intake, target);
    boolean allReady = elevReady && armReady && intakeReady;
    if (allReady) {
      if (Double.isNaN(stageSettleSinceSec)) {
        stageSettleSinceSec = now;
      }
      return now - stageSettleSinceSec >= STAGE_SETTLE_SECONDS;
    }
    stageSettleSinceSec = Double.NaN;
    return false;
  }

  /** 电梯就绪：位置在容差内且速度稳定。 */
  boolean elevatorReady(Elevator elevator, StageTargetResolver.StageTarget target) {
    return Math.abs(elevator.positionMeters() - target.elevatorMeters()) < ELEVATOR_TOLERANCE_METERS
        && Math.abs(elevator.velocityMps()) < ELEVATOR_STABLE_MPS;
  }

  /** arm 就绪：位置在容差内且速度稳定。 */
  boolean armReady(Arm arm, StageTargetResolver.StageTarget target) {
    return Math.abs(arm.positionRad() - target.armRad()) < ARM_TOLERANCE_RAD
        && Math.abs(arm.velocityRadS()) < ARM_STABLE_RAD_S;
  }

  /** intake 就绪：位置在容差内且速度稳定。 */
  boolean intakeReady(Intake intake, StageTargetResolver.StageTarget target) {
    return Math.abs(intake.positionRad() - target.intakeRad()) < INTAKE_TOLERANCE_RAD
        && Math.abs(intake.velocityRadS()) < INTAKE_STABLE_RAD_S;
  }

  /**
   * 运动超时：按各机构就绪分别判定 4/3/2s。Idle/REST/FAULT 不计（保持姿态非运动）。
   *
   * <p>从阶段入口重置一次；机构"未就绪"含速度未稳定，因此位置穿目标但永不稳定也会超时，不会一直不过期。
   */
  boolean checkMotionTimeout(
      Elevator elevator,
      Arm arm,
      Intake intake,
      StageTargetResolver.StageTarget target,
      double now,
      SuperstructureState.SystemState state) {
    if (state == SuperstructureState.SystemState.CORAL_IDLE
        || state == SuperstructureState.SystemState.ALGAE_IDLE
        || state == SuperstructureState.SystemState.ALGAE_REST
        || state == SuperstructureState.SystemState.FAULT_LATCHED) {
      return false;
    }
    double elapsed = now - stateEnteredSec;
    if (!elevatorReady(elevator, target) && elapsed > ELEVATOR_TIMEOUT_SECONDS) {
      return true;
    }
    if (!armReady(arm, target) && elapsed > ARM_TIMEOUT_SECONDS) {
      return true;
    }
    if (!intakeReady(intake, target) && elapsed > INTAKE_TIMEOUT_SECONDS) {
      return true;
    }
    return false;
  }
}
