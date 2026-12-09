// 阶段到位计时：阶段进入重置一次、stageReady（measured 比锁定 stageTarget + 速度稳定持续 0.15s）、
// 运动超时按各机构"可运动时间"分别 4/3/2s 判定——held 期间计时暂停，恢复后有剩余运动时间；
// 位置穿目标但速度永不稳定也算未就绪，会超时。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;

/** 阶段计时与到位判定：stageReady + 运动超时（按各机构可运动时间分别判定）。 */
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

  // 各机构"可运动时间"：held 期间不累计，恢复后继续累计剩余预算。
  private double lastTickSec = Double.NaN;
  private double elevatorMovableSec;
  private double armMovableSec;
  private double intakeMovableSec;

  /** 阶段进入时调用一次，重置入口时间、稳定计时与可运动时间累计。 */
  void enterPhase(double now) {
    stateEnteredSec = now;
    stageSettleSinceSec = Double.NaN;
    lastTickSec = now;
    elevatorMovableSec = 0.0;
    armMovableSec = 0.0;
    intakeMovableSec = 0.0;
  }

  double stateEnteredSec() {
    return stateEnteredSec;
  }

  /**
   * 每周期累计各机构可运动时间：held 机构不累计。
   *
   * <p>暂停规则按实际限制区分：定位/联盟/无侧等待时三机构都 hold（固定快照、roller OFF、ready false），三轴运动计时一并暂停；reef 净空钳制确实改变 arm
   * 目标时暂停 arm 计时；arm 受限经车内 约束抬高电梯 effective、使电梯无法达到 stage 目标时电梯也暂停；intake 不受 reef 限制，继续
   * 计时。限制解除后继续累计可运动时间，真正未到位达到超时仍 fault。
   */
  void tick(double now, boolean elevatorHeld, boolean armHeld, boolean intakeHeld) {
    if (!Double.isNaN(lastTickSec)) {
      double dt = now - lastTickSec;
      if (dt > 0) {
        if (!elevatorHeld) {
          elevatorMovableSec += dt;
        }
        if (!armHeld) {
          armMovableSec += dt;
        }
        if (!intakeHeld) {
          intakeMovableSec += dt;
        }
      }
    }
    lastTickSec = now;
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

  /** 运动超时机构：仅返回真正到期的机构，避免把未超时但受限的机构误报为超时。 */
  enum MotionTimeoutMechanism {
    NONE,
    ELEVATOR,
    ARM,
    INTAKE
  }

  /**
   * 运动超时：按各机构可运动时间分别判定 4/3/2s，返回真正到期的机构。Idle/REST/FAULT 不计（保持姿态非运动）。
   *
   * <p>held 期间可运动时间暂停，恢复后继续累计；位置穿目标但永不稳定也会超时。 仅当某机构未就绪且其可运动时间超过对应预算时才返回该机构，避免把未超时但受限的机构误报为超时。
   */
  MotionTimeoutMechanism motionTimeoutMechanism(
      Elevator elevator,
      Arm arm,
      Intake intake,
      StageTargetResolver.StageTarget target,
      SuperstructureState.SystemState state) {
    if (state == SuperstructureState.SystemState.CORAL_IDLE
        || state == SuperstructureState.SystemState.ALGAE_IDLE
        || state == SuperstructureState.SystemState.ALGAE_REST
        || state == SuperstructureState.SystemState.FAULT_LATCHED) {
      return MotionTimeoutMechanism.NONE;
    }
    if (!elevatorReady(elevator, target) && elevatorMovableSec > ELEVATOR_TIMEOUT_SECONDS) {
      return MotionTimeoutMechanism.ELEVATOR;
    }
    if (!armReady(arm, target) && armMovableSec > ARM_TIMEOUT_SECONDS) {
      return MotionTimeoutMechanism.ARM;
    }
    if (!intakeReady(intake, target) && intakeMovableSec > INTAKE_TIMEOUT_SECONDS) {
      return MotionTimeoutMechanism.INTAKE;
    }
    return MotionTimeoutMechanism.NONE;
  }
}
