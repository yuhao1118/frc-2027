// 集中定义两台机器人的示例底盘、相机及灯效配置。
// 未测量参数保持未 commissioning，第二台实际队号由部署配置提供。
package frc.robot.config.robots;

import frc.robot.config.RobotProfile;
import frc.robot.config.RobotProfile.*;
import frc.robot.generated.SwerveSimulationConstants;
import java.util.List;

/**
 * Both profiles are examples pending measurement. Secondary team must be entered in deployment
 * config.
 */
public final class Profiles {
  private Profiles() {}

  public static RobotProfile primary() {
    return create(new Dimensions("6766-A", 54, 6.0, 4.0, .5, 24));
  }

  public static RobotProfile secondary() {
    return create(new Dimensions("secondary-B", 56, 6.4, 3.5, .35, 20));
  }

  /** 只有已测量的差异放在这里；共享硬件布局在下面定义。 */
  private record Dimensions(
      String id,
      double massKg,
      double inertia,
      double maxVelocity,
      double brightness,
      int stripLength) {}

  private static RobotProfile create(Dimensions dimensions) {
    return new RobotProfile(
        dimensions.id(),
        "example-unmeasured-v1",
        false,
        driveModel(dimensions),
        modules(),
        cameras(),
        lights(dimensions),
        "fields/practice.json");
  }

  private static DriveModel driveModel(Dimensions dimensions) {
    return new DriveModel(
        "Falcon500",

        // 质量、惯量及传动几何来自 profile 与同一份生成输入。
        dimensions.massKg(),
        dimensions.inertia(),
        SwerveSimulationConstants.WHEEL_RADIUS,
        SwerveSimulationConstants.DRIVE_RATIO,
        SwerveSimulationConstants.TURN_RATIO,
        0,
        SwerveSimulationConstants.WHEELBASE,
        SwerveSimulationConstants.TRACKWIDTH,

        // 驾驶速度限制独立于模块负载速度，后者需要地毯测量。
        dimensions.maxVelocity(),
        4.7,
        6,
        1.2,
        80,
        12,

        // 授权、总线与 IMU 安装朝向；当前参数未完成实车标定。
        true,
        "can_s1",
        13,
        0,
        0,
        0,

        // 驱动与转向增益为示例，不能据此启用 REAL 运动硬件。
        0.2,
        0,
        0.124,
        100,
        0.5,
        false);
  }

  private static List<ModuleCalibration> modules() {
    return List.of(
        new ModuleCalibration(1, 2, 3, 0, false, false, false),
        new ModuleCalibration(4, 5, 6, 0, false, false, false),
        new ModuleCalibration(7, 8, 9, 0, false, false, false),
        new ModuleCalibration(10, 11, 12, 0, false, false, false));
  }

  private static List<Camera> cameras() {
    return List.of(
        new Camera("front-left", "PhotonVision", false, .25, .2, .5, 0, 0, .35),
        new Camera("front-right", "PhotonVision", false, .25, -.2, .5, 0, 0, -.35),
        new Camera("rear", "PhotonVision", false, -.25, 0, .5, 0, 0, Math.PI));
  }

  private static LightsConfig lights(Dimensions dimensions) {
    return new LightsConfig(
        20,
        "can_s1",
        false,
        dimensions.brightness(),
        "GRB",
        List.of(
            new Region("onboard", 0, 8, false, 0),
            new Region("left", 8, dimensions.stripLength(), false, 1),
            new Region("right", 8 + dimensions.stripLength(), dimensions.stripLength(), true, 2)));
  }
}
