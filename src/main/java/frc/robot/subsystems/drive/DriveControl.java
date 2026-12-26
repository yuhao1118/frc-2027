// 两轴的闭环输出只能在建车时选择。电压沿用生成值，电流只接受本车本轴核准的安培参数。
// 设备创建前查适用范围，创建后查逐台授权、参数读回和实际运行模式。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.robot.Constants.Mode;
import java.util.ArrayList;
import java.util.List;

public record DriveControl(
    ClosedLoopOutputType drive,
    ClosedLoopOutputType steer,
    CurrentGains driveGains,
    CurrentGains steerGains) {

  public enum Axis {
    DRIVE,
    STEER
  }

  // 行走误差是转子转/秒，转向误差是轮组转数。峰值与 Slot0 的输出量纲均为 A。
  // 当前没有已核准的电流表，不从 Voltage 或另一台车填入任何一项。
  public record CurrentGains(
      String vehicle,
      Mode mode,
      Axis axis,
      String motor,
      String calibration,
      String unit,
      boolean approved,
      double peakAmps,
      double kP,
      double kD,
      double kS,
      double kV) {
    Slot0Configs slot() {
      return new Slot0Configs().withKP(kP).withKD(kD).withKS(kS).withKV(kV);
    }
  }

  static DriveControl voltage() {
    return new DriveControl(ClosedLoopOutputType.Voltage, ClosedLoopOutputType.Voltage, null, null);
  }

  DriveControl forSimulation() {
    var driveOutput = System.getProperty("frc.sim.driveOutput", drive.name());
    var steerOutput = System.getProperty("frc.sim.steerOutput", steer.name());
    return new DriveControl(
        ClosedLoopOutputType.valueOf(driveOutput),
        ClosedLoopOutputType.valueOf(steerOutput),
        driveGains,
        steerGains);
  }

  boolean usesCurrent() {
    return drive == ClosedLoopOutputType.TorqueCurrentFOC
        || steer == ClosedLoopOutputType.TorqueCurrentFOC;
  }

  void check(Mode mode, DriveConfig config) {
    var issues = new ArrayList<String>();
    if (usesCurrent() && !config.drive().proLicensed()) issues.add("未启用 FOC");
    if (drive == ClosedLoopOutputType.TorqueCurrentFOC)
      checkGains(mode, config, Axis.DRIVE, driveGains, issues);
    if (steer == ClosedLoopOutputType.TorqueCurrentFOC)
      checkGains(mode, config, Axis.STEER, steerGains, issues);
    if (!issues.isEmpty()) {
      throw new IllegalArgumentException(
          config.id() + " TorqueCurrentFOC 拒绝启动 " + String.join("，", issues));
    }
  }

  private static void checkGains(
      Mode mode, DriveConfig config, Axis axis, CurrentGains gains, List<String> issues) {
    if (gains == null) {
      issues.add(axis + " 缺本车核准的 A 单位增益、峰值与标定记录");
      return;
    }
    if (!gains.approved
        || mode != gains.mode
        || axis != gains.axis
        || !config.id().equals(gains.vehicle)
        || !config.drive().motor().equals(gains.motor)
        || !config.calibrationVersion().equals(gains.calibration))
      issues.add(axis + " 车型、运行模式、轴或标定审批不符");
    if (!"A".equals(gains.unit)
        || !(gains.kP > 0)
        || !Double.isFinite(gains.kP)
        || !nonnegative(gains.kD)
        || !nonnegative(gains.kS)
        || !nonnegative(gains.kV)
        || !(gains.peakAmps > 0 && Double.isFinite(gains.peakAmps)))
      issues.add(axis + " 单位、增益或峰值不合法");
    // Phoenix 原生行走轴同时使用打滑电流设置定子上限和正负峰值。不能只改其中之一。
    if (axis == Axis.DRIVE && gains.peakAmps != config.drive().slipCurrentAmps())
      issues.add("DRIVE 峰值与打滑电流不符");
  }

  private static boolean nonnegative(double value) {
    return Double.isFinite(value) && value >= 0;
  }

  boolean matchesMode(int index, String actual) {
    boolean driving = index < 4;
    var output = steer;
    String prefix = "Position";
    if (driving) {
      output = drive;
      prefix = "Velocity";
    }
    if (output == ClosedLoopOutputType.TorqueCurrentFOC)
      return (prefix + "TorqueCurrentFOC").equals(actual);
    return (prefix + "Voltage").equals(actual) || (prefix + "VoltageFOC").equals(actual);
  }

  // Phoenix 的静摩擦等增益按固件精度量化。比较读回，不把回读值重写为目标值。
  static boolean matchesGains(Slot0Configs requested, Slot0Configs actual) {
    return matches(actual.kP, requested.kP)
        && matches(actual.kI, requested.kI)
        && matches(actual.kD, requested.kD)
        && matches(actual.kS, requested.kS)
        && matches(actual.kV, requested.kV)
        && matches(actual.kA, requested.kA)
        && matches(actual.kG, requested.kG)
        && actual.StaticFeedforwardSign == requested.StaticFeedforwardSign;
  }

  static void checkCurrentReadback(
      CurrentGains expected,
      boolean licensed,
      ClosedLoopOutputType applied,
      TalonFXConfiguration readback) {
    if (!licensed) throw new IllegalStateException("缺少设备 Pro 许可");
    var peaks = readback.TorqueCurrent;
    if (applied != ClosedLoopOutputType.TorqueCurrentFOC
        || !matchesGains(expected.slot(), readback.Slot0)
        || !matches(peaks.PeakForwardTorqueCurrent, expected.peakAmps)
        || !matches(peaks.PeakReverseTorqueCurrent, -expected.peakAmps))
      throw new IllegalStateException("TorqueCurrentFOC 输出、增益或峰值读回不符");
  }

  private static boolean matches(double actual, double expected) {
    return Math.abs(actual - expected) <= .001;
  }
}
