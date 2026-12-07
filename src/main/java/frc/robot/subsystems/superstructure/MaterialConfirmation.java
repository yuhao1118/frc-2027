// 物料确认：用上一周期真实送料模式 + 当前已记录观测进行确认。送料超时从实际送料首次启用算 2s（Descore 清障
// 不计）；清空确认用上一周期实际 Out/SlowOut + 当前原始电流低于 5A 的有效样本累计 .15s 且 HasObject=false。
// 25A 卡料始终阻止清空，2s→FAULT_LATCHED。归属确认只在 ObservationValid 时进行（防首周期 Off 旧 Debouncer 误确认）。
package frc.robot.subsystems.superstructure;

import frc.robot.subsystems.arm.Arm.RollerState;
import frc.robot.subsystems.intake.Intake;

/** 物料计时与清空确认：送料超时 + 清空判定（有效样本累计）。 */
final class MaterialConfirmation {
  private static final double MATERIAL_TIMEOUT_SECONDS = 2.0;
  private static final double CLEARING_SECONDS = 0.15;
  // 清空判据：当前原始电流严格低于 5A（不仅挡住 ≥25A）。
  private static final double CLEARING_CURRENT_THRESHOLD = 5.0;
  private static final double JAM_CURRENT_THRESHOLD = 25.0;

  private double materialFeedSinceSec = Double.NaN;
  private double clearSinceSec = Double.NaN;

  /** 阶段进入时重置计时。 */
  void enterPhase() {
    clearSinceSec = Double.NaN;
    materialFeedSinceSec = Double.NaN;
  }

  /** 成功确认归属后结束送料计时，防跨阶段误累计。 */
  void resetFeed() {
    materialFeedSinceSec = Double.NaN;
  }

  /**
   * 用上一周期实际 roller + 当前原始电流更新送料计时与清空样本。
   *
   * <p>送料超时：上一周期实际 roller 在送料（In/Out/SlowOut/TroughOut，不含 Descore）则计时。 清空样本：上一周期 arm roller 是
   * Out/SlowOut 且观测有效时，当前原始电流低于 5A 累计 clearSince，否则重置。
   */
  void update(
      double now,
      RollerState prevArmRoller,
      Intake.RollerState prevIntakeRoller,
      boolean armObservationValid,
      double armRawCurrent) {
    if (prevArmRoller.isFeeding() || prevIntakeRoller.isFeeding()) {
      if (Double.isNaN(materialFeedSinceSec)) {
        materialFeedSinceSec = now;
      }
    } else {
      materialFeedSinceSec = Double.NaN;
    }

    if (armObservationValid && prevArmRoller.isScoring()) {
      if (armRawCurrent < CLEARING_CURRENT_THRESHOLD) {
        if (Double.isNaN(clearSinceSec)) {
          clearSinceSec = now;
        }
      } else {
        clearSinceSec = Double.NaN;
      }
    } else {
      clearSinceSec = Double.NaN;
    }
  }

  /** arm 清空确认：连续低电流 .15s + HasObject=false + 非 25A 卡料。 */
  boolean clearingConfirmedArm(
      double now, boolean armObservationValid, double armRawCurrent, boolean armHasObject) {
    if (!armObservationValid) {
      return false;
    }
    if (Double.isNaN(clearSinceSec)) {
      return false;
    }
    if (armRawCurrent >= JAM_CURRENT_THRESHOLD) {
      return false;
    }
    return now - clearSinceSec >= CLEARING_SECONDS && !armHasObject;
  }

  /** intake L1 清空确认：观测有效 + 上一周期 TROUGH_OUT + 有效 linebreak=true（无料）。 */
  boolean clearingConfirmedIntake(
      Intake.RollerState prevIntakeRoller, boolean intakeObservationValid, boolean intakeHasCoral) {
    if (!intakeObservationValid) {
      return false;
    }
    if (!prevIntakeRoller.isScoring()) {
      return false;
    }
    // linebreak=true（通/无料）→ hasCoral=false
    return !intakeHasCoral;
  }

  boolean materialTimedOut(double now) {
    return !Double.isNaN(materialFeedSinceSec)
        && now - materialFeedSinceSec >= MATERIAL_TIMEOUT_SECONDS;
  }

  double materialFeedSinceSec() {
    return materialFeedSinceSec;
  }

  double clearSinceSec() {
    return clearSinceSec;
  }
}
