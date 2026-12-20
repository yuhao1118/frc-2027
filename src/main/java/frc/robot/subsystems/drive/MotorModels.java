// 按电机型号创建 PathPlanner 控制用的电机模型。
// 固定选 FOC 数学参数：drive 用 Voltage+FOC，FOC 模型匹配实际控制。
// 支持 Falcon500、KrakenX60 与 KrakenX44 的官方 FOC 模型。
package frc.robot.subsystems.drive;

import org.wpilib.math.system.DCMotor;

/** 纯电机模型工厂，供 PathPlanner RobotConfig 与控制共用。 */
public final class MotorModels {
  private MotorModels() {}

  // 固定选 FOC 数学参数，匹配 Voltage+FOC 控制下的电机行为。
  public static DCMotor create(String name) {
    return switch (name) {
      case "Falcon500" -> DCMotor.getFalcon500Foc(1);
      case "KrakenX60" -> DCMotor.getKrakenX60Foc(1);
      case "KrakenX44" -> DCMotor.getKrakenX44Foc(1);
      default -> throw new IllegalArgumentException("Unsupported motor " + name);
    };
  }
}
