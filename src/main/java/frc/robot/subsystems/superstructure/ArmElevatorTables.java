// 1778 armFreedom↔elevatorHeight 插值表（源码常量），forward + inverse 双向 InterpolatingDoubleTreeMap。
// forward：armFreedom rad → elevatorHeight m；inverse：elevatorHeight m → armFreedom rad。
// 20 点表（Up/Trough）+ 7 点表（intake 实际 Down）。静态实例，每周期不重新创建。
package frc.robot.subsystems.superstructure;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;

/** 1778 互锁插值表，双向 forward/inverse。静态实例，每周期不重新创建。 */
public final class ArmElevatorTables {
  // 1778 Elevator.SAFE_HEIGHT = 0.837198 - 0.01 = 0.827198 m（arm down elevator up）。
  private static final double SAFE_HEIGHT = 0.827198;

  // armFreedom rad → elevatorHeight m，源 1778 Constants.kt L154-176 原精度测量点（保留原表达式，非预计算）。
  private static final double[][] ARM_ELEVATOR_PAIRS = {
    {Math.toRadians(7.0), 0.0}, // arm up elevator down
    {Math.toRadians(18.775917), 0.044542},
    {Math.toRadians(26.241907), 0.068086},
    {Math.toRadians(34.899764), 0.100567},
    {Math.toRadians(44.171701), 0.137335},
    {Math.toRadians(55.042173), 0.184139},
    {Math.toRadians(68.556032), 0.253736},
    {Math.toRadians(180.0 - 96.880), 0.324134},
    {Math.toRadians(180.0 - 87.206214), 0.371332},
    {Math.toRadians(180.0 - 82.416832), 0.396130},
    {Math.toRadians(180.0 - 71.851303), 0.441318},
    {Math.toRadians(180.0 - 68.941494), 0.483176},
    {Math.toRadians(180.0 - 65.996990), 0.521174},
    {Math.toRadians(180.0 - 64.161654), 0.558276},
    {Math.toRadians(180.0 - 62.064537), 0.619367},
    {Math.toRadians(180.0 - 58.290246), 0.654566},
    {Math.toRadians(180.0 - 55.419787), 0.701323 - .0254},
    {Math.toRadians(180.0 - 47.462013), 0.750120 - .0254},
    {Math.toRadians(180.0 - 40.585547), 0.802161 - .0254},
    {Math.toRadians(180.0), SAFE_HEIGHT} // arm down elevator up
  };

  // intake 实际到 Down 时用，源 1778 Constants.kt L178-189 原精度。
  private static final double[][] ARM_ELEVATOR_INTAKE_DOWN_PAIRS = {
    {Math.toRadians(88.0), 0.0}, // elevator up so intake can move
    {Math.toRadians(103.296), 0.12},
    {Math.toRadians(113.75), 0.202},
    {Math.toRadians(117.77), 0.333},
    {Math.toRadians(131.77), 0.456},
    {Math.toRadians(137.593), 0.533},
    {Math.toRadians(180.0), 0.660} // elevator safe height
  };

  // 静态实例：类初始化时构建一次，forward/inverse 各一份。
  private static final InterpolatingDoubleTreeMap FORWARD_UP = buildForward(ARM_ELEVATOR_PAIRS);
  private static final InterpolatingDoubleTreeMap INVERSE_UP = buildInverse(ARM_ELEVATOR_PAIRS);
  private static final InterpolatingDoubleTreeMap FORWARD_INTAKE_DOWN =
      buildForward(ARM_ELEVATOR_INTAKE_DOWN_PAIRS);
  private static final InterpolatingDoubleTreeMap INVERSE_INTAKE_DOWN =
      buildInverse(ARM_ELEVATOR_INTAKE_DOWN_PAIRS);

  /** 20 点表（Up/Trough 用）。forward: armFreedom → elevatorMin。 */
  public static InterpolatingDoubleTreeMap forwardUp() {
    return FORWARD_UP;
  }

  /** 20 点表 inverse: elevator → armFreedom。 */
  public static InterpolatingDoubleTreeMap inverseUp() {
    return INVERSE_UP;
  }

  /** 7 点表（intake 实际 Down 时用）。forward: armFreedom → elevatorMin。 */
  public static InterpolatingDoubleTreeMap forwardIntakeDown() {
    return FORWARD_INTAKE_DOWN;
  }

  /** 7 点表 inverse: elevator → armFreedom。 */
  public static InterpolatingDoubleTreeMap inverseIntakeDown() {
    return INVERSE_INTAKE_DOWN;
  }

  private static InterpolatingDoubleTreeMap buildForward(double[][] pairs) {
    var map = new InterpolatingDoubleTreeMap();
    for (double[] p : pairs) {
      map.put(p[0], p[1]);
    }
    return map;
  }

  // inverse：key/value 互换。forward 的 key 单调递增（armFreedom 7°..180°），value 也单调递增。
  private static InterpolatingDoubleTreeMap buildInverse(double[][] pairs) {
    var map = new InterpolatingDoubleTreeMap();
    for (double[] p : pairs) {
      map.put(p[1], p[0]);
    }
    return map;
  }

  private ArmElevatorTables() {}
}
