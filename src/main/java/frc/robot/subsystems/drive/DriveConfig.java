// 持有底盘控制与物理模型的不可变参数。
// 轮组几何与传动从官方生成常量读取，读取模型不会创建运动设备。
// 开题前两队使用同一台实测底盘，分开配置便于新车装配后独立标定。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.robot.Constants.Mode;
import frc.robot.generated.TunerConstants12429;
import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.power.PowerProfile;
import java.util.ArrayList;
import java.util.List;
import java.util.OptionalDouble;
import org.wpilib.math.geometry.Translation2d;

/** 控制数据与硬件配置分离；原生设备由 Assembly 按模式在真实 IO 中创建。 */
public record DriveConfig(
    String id, String calibrationVersion, DriveModel drive, DriveControl control) {

  private static final String COMBAT_A_ID = "6766-A";
  private static final String COMBAT_B_ID = "12429-B";
  private static final String COMBAT_A_DRIVE_MOTOR = "KrakenX60";

  public record DriveControl(
      ClosedLoopOutputType drive,
      ClosedLoopOutputType steer,
      CurrentGains driveGains,
      CurrentGains steerGains) {
    static DriveControl voltage() {
      return new DriveControl(
          ClosedLoopOutputType.Voltage, ClosedLoopOutputType.Voltage, null, null);
    }

    boolean usesCurrent() {
      return drive == ClosedLoopOutputType.TorqueCurrentFOC
          || steer == ClosedLoopOutputType.TorqueCurrentFOC;
    }
  }

  enum Axis {
    DRIVE,
    STEER
  }

  // 行走误差是转子转/秒，转向误差是轮组转数。电流候选必须保留原始适用范围。
  // 目前没有核准的电流参数，不能从电压、另一台车或另一轴填入。
  record CurrentGains(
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
      double kV) {}

  /** SI 单位的控制与物理参数；轮组平移固定按 FL/FR/BL/BR。 */
  public record DriveModel(
      String motor,
      double massKg,
      double inertiaKgMetersSquared,
      double wheelRadiusMeters,
      double driveRatio,
      double steerRatio,
      double couplingRatio,
      List<Translation2d> locations,
      double maxVelocity,
      double maxModuleVelocity,
      double maxOmega,
      double friction,
      double slipCurrentAmps,
      double maxSteerRate,
      boolean canFd,
      // 表示请求 FOC。电压模式下未授权的设备会自动回退。
      boolean proLicensed) {
    public DriveModel {
      locations = List.copyOf(locations);
    }

    public Translation2d[] moduleTranslations() {
      return locations.toArray(Translation2d[]::new);
    }

    public double odometryHz() {
      if (canFd) {
        return 250;
      }

      return 100;
    }
  }

  /** 每台行走电机的候选供电上限，空值表示恢复原组。 */
  OptionalDouble driveLimit(PowerProfile profile) {
    return switch (profile) {
      case NORMAL -> OptionalDouble.empty();
      case ELEVATOR_UP, CONSERVE -> OptionalDouble.of(40);
      case CRITICAL -> OptionalDouble.of(30);
    };
  }

  OptionalDouble steerLimit(PowerProfile profile) {
    return switch (profile) {
      case NORMAL, ELEVATOR_UP -> OptionalDouble.empty();
      case CONSERVE -> OptionalDouble.of(8);
      case CRITICAL -> OptionalDouble.of(6);
    };
  }

  public static DriveConfig combatA() {
    return new DriveConfig(
        COMBAT_A_ID,
        "test-chassis-20261220",
        new DriveModel(
            COMBAT_A_DRIVE_MOTOR,
            46.2,
            10.11099365,
            TunerConstants6766.FrontLeft.WheelRadius,
            TunerConstants6766.FrontLeft.DriveMotorGearRatio,
            TunerConstants6766.FrontLeft.SteerMotorGearRatio,
            TunerConstants6766.FrontLeft.CouplingGearRatio,
            List.of(
                location(TunerConstants6766.FrontLeft),
                location(TunerConstants6766.FrontRight),
                location(TunerConstants6766.BackLeft),
                location(TunerConstants6766.BackRight)),
            5.21,
            5.21,
            12.22,
            1.2,
            TunerConstants6766.FrontLeft.SlipCurrent,
            12,
            false,
            true),
        DriveControl.voltage());
  }

  /** 桌面覆盖只在建车前读取，不改变生成常量、实车选择或回放源。 */
  public static DriveConfig simulation() {
    var base = combatA();
    var driveOutput = System.getProperty("frc.sim.driveOutput", base.control.drive.name());
    var steerOutput = System.getProperty("frc.sim.steerOutput", base.control.steer.name());
    var control =
        new DriveControl(
            ClosedLoopOutputType.valueOf(driveOutput),
            ClosedLoopOutputType.valueOf(steerOutput),
            null,
            null);

    return new DriveConfig(base.id, base.calibrationVersion, base.drive, control);
  }

  public static DriveConfig combatB() {
    return new DriveConfig(
        COMBAT_B_ID,
        "test-chassis-20261220",
        new DriveModel(
            "KrakenX60",
            46.2,
            10.11099365,
            TunerConstants12429.FrontLeft.WheelRadius,
            TunerConstants12429.FrontLeft.DriveMotorGearRatio,
            TunerConstants12429.FrontLeft.SteerMotorGearRatio,
            TunerConstants12429.FrontLeft.CouplingGearRatio,
            List.of(
                location(TunerConstants12429.FrontLeft),
                location(TunerConstants12429.FrontRight),
                location(TunerConstants12429.BackLeft),
                location(TunerConstants12429.BackRight)),
            5.21,
            5.21,
            12.22,
            1.2,
            TunerConstants12429.FrontLeft.SlipCurrent,
            12,
            false,
            true),
        DriveControl.voltage());
  }

  /** 装配前统一核对车型与分轴输出。桌面场景也用此入口向调用方报告参数错误。 */
  public void checkOutputs(Mode mode) {
    String vehicle =
        switch (mode) {
          case SIM, COMBAT_A -> COMBAT_A_ID;
          case COMBAT_B -> COMBAT_B_ID;
          case REPLAY -> throw new IllegalArgumentException("回放不装配设备");
        };

    if (!vehicle.equals(id)) {
      throw new IllegalArgumentException(mode + " 标定不匹配");
    }

    if (!control.usesCurrent()) {
      return;
    }

    var issues = new ArrayList<String>();

    if (!drive.proLicensed()) {
      issues.add("未启用 FOC");
    }

    if (control.drive == ClosedLoopOutputType.TorqueCurrentFOC) {
      checkGains(mode, Axis.DRIVE, control.driveGains, issues);
    }

    if (control.steer == ClosedLoopOutputType.TorqueCurrentFOC) {
      checkGains(mode, Axis.STEER, control.steerGains, issues);
    }

    if (!issues.isEmpty()) {
      throw new IllegalArgumentException(id + " TorqueCurrentFOC 拒绝启动 " + String.join("，", issues));
    }
  }

  private void checkGains(Mode mode, Axis axis, CurrentGains gains, List<String> issues) {
    String motor = confirmedMotor(mode, axis);

    if (motor == null) {
      issues.add(axis + " 缺本车本轴已核实的电机型号");
    }

    if (gains == null) {
      issues.add(axis + " 缺本车核准的 A 单位增益、峰值与标定记录");
      return;
    }

    if (motor != null
        && (!motor.equals(gains.motor) || axis == Axis.DRIVE && !motor.equals(drive.motor))) {
      issues.add(axis + " 电机型号不符");
    }

    if (!gains.approved
        || mode != gains.mode
        || axis != gains.axis
        || !id.equals(gains.vehicle)
        || !calibrationVersion.equals(gains.calibration)) {
      issues.add(axis + " 车型、运行模式、轴或标定审批不符");
    }

    if (!"A".equals(gains.unit)
        || !(gains.kP > 0)
        || !Double.isFinite(gains.kP)
        || !nonnegative(gains.kD)
        || !nonnegative(gains.kS)
        || !nonnegative(gains.kV)
        || !(gains.peakAmps > 0 && Double.isFinite(gains.peakAmps))) {
      issues.add(axis + " 单位、增益或峰值不合法");
    }

    // Phoenix 原生行走轴同时使用打滑电流设置定子上限和正负峰值。不能只改其中之一。
    if (axis == Axis.DRIVE && gains.peakAmps != drive.slipCurrentAmps()) {
      issues.add("DRIVE 峰值与打滑电流不符");
    }
  }

  private static boolean nonnegative(double value) {
    return Double.isFinite(value) && value >= 0;
  }

  // MotorWiring 分别设置两轴模拟电机。实车只核实过 A 行走，TalonFX 和 B 同型基线都不能证明型号。
  private static String confirmedMotor(Mode mode, Axis axis) {
    if (mode == Mode.SIM) {
      return "KrakenX60";
    }
    if (mode == Mode.COMBAT_A && axis == Axis.DRIVE) {
      return COMBAT_A_DRIVE_MOTOR;
    }

    return null;
  }

  private static Translation2d location(SwerveModuleConstants<?, ?, ?> module) {
    return new Translation2d(module.LocationX, module.LocationY);
  }
}
