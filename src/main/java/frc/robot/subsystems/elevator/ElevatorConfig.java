// 持有电梯的不可变参数：设备、闭环增益、运动规划、电流限制和物理量。
// 设备 ID 与增益沿用 1778 的演示取值，未在实车验证；combatA 与 combatB 同一组参数。
package frc.robot.subsystems.elevator;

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
    // 复位：朝底部限位开环输出的电压、判定顶住的电流和速度阈值、去抖时间、超时。
    double calibrationVolts,
    double calibrationCurrentThresholdAmps,
    double calibrationVelocityThresholdMps,
    double calibrationDebounceSeconds,
    double calibrationTimeoutSeconds,
    boolean gravity) {

  /** 机构（卷筒）转一圈对应的米行程；米与转数的换算在 IO 边界完成。 */
  public double metersPerMechRotation() {
    return 2.0 * Math.PI * spoolRadiusMeters;
  }

  /** 钳制目标到合法行程范围。 */
  public double clampGoal(double goal) {
    return Math.clamp(goal, minMeters, maxMeters);
  }

  public static ElevatorConfig combatA() {
    return create();
  }

  public static ElevatorConfig combatB() {
    return create();
  }

  private static ElevatorConfig create() {
    return new ElevatorConfig(
        13,
        14,
        0.37,
        70.0,
        3.0,
        14.0,
        60.0,
        40.0,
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
        -1.5,
        15.0,
        0.05,
        0.1,
        5.0,
        true);
  }
}
