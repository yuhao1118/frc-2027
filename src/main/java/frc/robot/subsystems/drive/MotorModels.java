// 按电机型号创建控制、独立物理仿真和模型导出共用的电机模型。
// 工厂只返回数学参数，不连接 CAN 或创建真实设备。
package frc.robot.subsystems.drive;

import org.wpilib.math.system.DCMotor;

/** 纯电机模型工厂，供控制、独立物理与模型导出共用。 */
public final class MotorModels {
  private MotorModels() {}

  public static DCMotor create(String name) {
    return switch (name) {
      case "Falcon500" -> DCMotor.getFalcon500(1);
      case "KrakenX60" -> DCMotor.getKrakenX60(1);
      default -> throw new IllegalArgumentException("Unsupported motor " + name);
    };
  }
}
