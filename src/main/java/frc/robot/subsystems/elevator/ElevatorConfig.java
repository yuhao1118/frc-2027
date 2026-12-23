// 持有电梯的不可变参数：设备、闭环增益、运动规划、电流限制和物理量。
// 设备 ID 与增益沿用 1778 的演示取值，未在实车验证；combatA 与 combatB 同一组参数。
package frc.robot.subsystems.elevator;

import frc.robot.lib.hardware.reset.LimitReset;
import frc.robot.subsystems.power.PowerProfile;
import java.util.OptionalDouble;

/** 不可变电梯参数：设备、TalonFX 闭环、到位判据与物理量。 */
public record ElevatorConfig(
    int leaderMotorId,
    int followerMotorId,
    // Slot0 增益：kG 是重力前馈（V），kP 的单位是 V/m，IO 边界换算到 V/机构转数。
    double kGVolts,
    double kPVoltsPerMeter,
    // Motion Magic 的巡航速度和加速度，单位 m/s 与 m/s²。
    double mmCruiseMps,
    double mmAccelMps2,
    double statorCurrentLimitAmps,
    double supplyCurrentLimitAmps,
    double toleranceMeters,
    double settleVelocityMps,
    double settleSeconds,
    double timeoutSeconds,
    String motorModel,
    int motorCount,
    double carriageMassKg,
    double spoolRadiusMeters,
    // 转子转数与机构（卷筒）转数之比。
    double gearing,
    double minMeters,
    double maxMeters,
    // 复位参数：朝底部限位开环输出的电压、判定顶住的电流和速度阈值、去抖时间、超时、限位处位置。
    LimitReset.Config limitReset,
    boolean gravity) {

  public static final double MAX_HEIGHT_METERS = 1.397;

  // 联动允许的定位误差与持续时间。复位写零和原练习仍按 20 mm / 0.20 s。
  public static final double GAME_TOLERANCE_METERS = .030;
  public static final double GAME_SETTLE_SECONDS = .15;

  /** 机构（卷筒）转一圈对应的米行程；米与转数的换算在 IO 边界完成。 */
  public double metersPerMechRotation() {
    return 2.0 * Math.PI * spoolRadiusMeters;
  }

  /** 钳制目标到合法行程范围。 */
  public double clampGoal(double goal) {
    return Math.clamp(goal, minMeters, maxMeters);
  }

  /** 主从各自的上限。上行优先时保留已标定的正常配置。 */
  OptionalDouble supplyLimit(PowerProfile profile) {
    return switch (profile) {
      case NORMAL, ELEVATOR_UP -> OptionalDouble.empty();
      case CONSERVE -> OptionalDouble.of(24);
      case CRITICAL -> OptionalDouble.of(14);
    };
  }

  public static ElevatorConfig combatA() {
    return create();
  }

  public static ElevatorConfig combatB() {
    return create();
  }

  private static ElevatorConfig create() {
    // 到位容差，也是复位时确认零点生效的容差。
    double toleranceMeters = 0.02;
    return new ElevatorConfig(
        13,
        14,
        0.37,
        70.0,
        3.0,
        14.0,
        60.0,
        40.0,
        toleranceMeters,
        0.05,
        0.2,
        4.0,
        "KrakenX60Foc",
        2,
        10.0,
        0.01905,
        4.0,
        0.0,
        MAX_HEIGHT_METERS,
        new LimitReset.Config(-1.5, 15.0, 0.05, 0.1, 5.0, 0.0, toleranceMeters),
        true);
  }
}
