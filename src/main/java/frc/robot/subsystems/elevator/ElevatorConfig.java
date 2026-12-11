// 持有电梯的不可变参数：设备、闭环增益、运动规划、电流限制、演示设定点和物理量。
// 设备 ID 与增益沿用 1778 的演示取值，未在实车验证；combatA 与 combatB 同一组参数。
package frc.robot.subsystems.elevator;

/** 不可变电梯参数：设备、TalonFX 闭环、到位判据、演示设定点与物理量。 */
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
    double lowerSetpointMeters,
    double upperSetpointMeters,
    double toleranceMeters,
    double settleVelocityMps,
    double settleSeconds,
    double timeoutSeconds,
    // 上层流程查询 atTarget 用的容差和稳定时间；上面的 toleranceMeters 和 settleSeconds 用于 Elevator/AtGoal。
    double atTargetToleranceMeters,
    double atTargetSettleSeconds,
    String motorModel,
    int motorCount,
    double carriageMassKg,
    double spoolRadiusMeters,
    // 转子转数与机构（卷筒）转数之比。
    double gearing,
    double minMeters,
    double maxMeters,
    boolean gravity) {

  /** 机构（卷筒）转一圈对应的米行程；米与转数的换算在 IO 边界完成。 */
  public double metersPerMechRotation() {
    return 2.0 * Math.PI * spoolRadiusMeters;
  }

  /** 钳制目标到合法行程范围。 */
  public double clampGoal(double goal) {
    return Math.clamp(goal, minMeters, maxMeters);
  }

  // 上层流程使用的高度（米），由 1778 的流程沿用。
  public static final double DOWN = 0.0;
  public static final double PRE_HANDOFF = 0.9144;
  public static final double HANDOFF = 0.84455;
  public static final double SOURCE_INTAKE = 1.3462;
  public static final double PRE_SCORE = 0.508;
  public static final double TROUGH = 0.9652;
  public static final double L2 = 0.381;
  public static final double L3 = 0.78410054;
  public static final double L4 = 1.381125;
  public static final double BARGE = 1.393825;
  public static final double SCORE_L4 = 1.355725;
  public static final double SCORE_L3 = 0.69520054;
  public static final double SCORE_L2 = 0.2921;
  public static final double POST_L3 = 0.2286;
  public static final double POST_L2 = 0.2921;
  public static final double LOW_ALGAE = 0.56515;
  public static final double HIGH_ALGAE = 0.96825054;
  public static final double PROCESSOR = 0.508;
  public static final double ALGAE_REST = 0.381;
  public static final double GROUND_ALGAE_INTAKE = 0.14;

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
        0.20,
        1.10,
        0.02,
        0.05,
        0.2,
        4.0,
        0.03,
        0.15,
        "KrakenX60Foc",
        2,
        10.0,
        0.01905,
        4.0,
        0.0,
        1.397,
        true);
  }
}
