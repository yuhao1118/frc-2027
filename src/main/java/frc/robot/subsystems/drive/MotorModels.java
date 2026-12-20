// 按电机型号创建 PathPlanner 控制用的电机模型。
// 行走电机模型与 Phoenix 请求使用相同的 FOC 设置。
package frc.robot.subsystems.drive;

import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import org.wpilib.math.system.DCMotor;

/** 纯电机模型工厂，供 PathPlanner RobotConfig 与控制共用。 */
public final class MotorModels {
  private MotorModels() {}

  static DCMotor create(DriveModel model) {
    if (model.proLicensed()) return create(model.motor());
    if (model.motor().equals("KrakenX60")) return DCMotor.getKrakenX60(1);
    throw new IllegalArgumentException("Unsupported non-FOC motor " + model.motor());
  }

  /** 使用 FOC 时的单电机模型。 */
  public static DCMotor create(String name) {
    return switch (name) {
      case "Falcon500" -> DCMotor.getFalcon500Foc(1);
      case "KrakenX60" -> DCMotor.getKrakenX60Foc(1);
      case "KrakenX44" -> DCMotor.getKrakenX44Foc(1);
      default -> throw new IllegalArgumentException("Unsupported motor " + name);
    };
  }
}
