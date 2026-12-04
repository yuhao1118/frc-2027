// 持有电梯演示用的不可变物理与控制参数。
// 数值为参照 1778 的 mock 演示值，明确非实测、非真车。
package frc.robot.subsystems.elevator;

/** 不可变电梯参数：setpoint、容差、电机模型、物理量与行程。 */
public record ElevatorConfig(
    double lowerSetpointMeters,
    double upperSetpointMeters,
    double toleranceMeters,
    double settleVelocityMps,
    double settleSeconds,
    double timeoutSeconds,
    String motorModel,
    int motorCount,
    double carriageMassKg,
    double spoolRadiusMeters,
    double gearing,
    double minMeters,
    double maxMeters,
    boolean gravity,
    double kG,
    double kP,
    boolean commissioned) {

  /** 钳制 goal 到合法行程范围。 */
  public double clampGoal(double goal) {
    return Math.clamp(goal, minMeters, maxMeters);
  }

  // SIM/REPLAY 与未标定实车一律用 CombatA 演示参数；本实验不建 real 电梯 IO。
  public static ElevatorConfig combatA() {
    return create(false);
  }

  public static ElevatorConfig combatB() {
    return create(false);
  }

  private static ElevatorConfig create(boolean commissioned) {
    return new ElevatorConfig(
        0.20,
        1.10,
        0.02,
        0.05,
        0.2,
        4.0,
        "KrakenX60Foc",
        2,
        10.0,
        0.01905,
        4.0,
        0.0,
        1.397,
        true,
        0.37,
        70.0,
        commissioned);
  }
}
