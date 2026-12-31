// 持有电梯的不可变参数：设备、闭环增益、运动规划、电流限制和物理量。
// 设备 ID 与增益沿用 1778 的演示取值，未在实车验证；combatA 与 combatB 同一组参数。
package frc.robot.subsystems.elevator;

import frc.robot.lib.hardware.reset.LimitReset;
import frc.robot.subsystems.power.PowerProfile;
import java.util.OptionalDouble;

/** 不可变电梯参数：设备、TalonFX 闭环、到位判据与物理量。 */
public record ElevatorConfig(
    Motors motors,
    MotionMagic motion,
    Arrival arrival,
    Mechanics mechanics,
    LimitReset.Config limitReset) {

  public record Motors(
      int leaderId, int followerId, double statorCurrentLimitAmps, double supplyCurrentLimitAmps) {}

  /** Slot0 增益和运动约束使用米制，IO 边界才换算成卷筒转数。 */
  public record MotionMagic(
      double kGVolts, double kPVoltsPerMeter, double cruiseMps, double accelMps2) {}

  public record Arrival(
      double toleranceMeters,
      double settleVelocityMps,
      double settleSeconds,
      double timeoutSeconds) {}

  /** gearing 是转子转数与卷筒转数之比。 */
  public record Mechanics(
      String motorModel,
      int motorCount,
      double carriageMassKg,
      double spoolRadiusMeters,
      double gearing,
      double minMeters,
      double maxMeters,
      boolean gravity) {
    public double metersPerMechRotation() {
      return 2.0 * Math.PI * spoolRadiusMeters;
    }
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
    var motors =
        new Motors(
            /* leaderId= */ 13,
            /* followerId= */ 14,
            /* statorCurrentLimitAmps= */ 60.0,
            /* supplyCurrentLimitAmps= */ 40.0);
    var motion =
        new MotionMagic(
            /* kGVolts= */ 0.37,
            /* kPVoltsPerMeter= */ 70.0,
            /* cruiseMps= */ 3.0,
            /* accelMps2= */ 14.0);
    var arrival =
        new Arrival(
            /* toleranceMeters= */ 0.02,
            /* settleVelocityMps= */ 0.05,
            /* settleSeconds= */ 0.2,
            /* timeoutSeconds= */ 4.0);
    var mechanics =
        new Mechanics(
            "KrakenX60Foc",
            /* motorCount= */ 2,
            /* carriageMassKg= */ 10.0,
            /* spoolRadiusMeters= */ 0.01905,
            /* gearing= */ 4.0,
            /* minMeters= */ 0.0,
            /* maxMeters= */ 1.397,
            /* gravity= */ true);
    // 确认复位零点生效时沿用到位容差。
    var reset =
        new LimitReset.Config(
            /* volts= */ -1.5,
            /* currentThresholdAmps= */ 15.0,
            /* velocityThreshold= */ 0.05,
            /* debounceSeconds= */ 0.1,
            /* timeoutSeconds= */ 5.0,
            /* positionAtLimit= */ 0.0,
            arrival.toleranceMeters());
    return new ElevatorConfig(motors, motion, arrival, mechanics, reset);
  }
}
