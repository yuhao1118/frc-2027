// 从生产 profile 导出机器人和电机模型及其校验和。
// 轨迹生成复用此输出，避免在脚本中复制硬件参数。
package frc.robot.telemetry;

import com.google.gson.GsonBuilder;
import frc.robot.config.MotorModels;
import frc.robot.config.RobotProfile;
import frc.robot.config.robots.Profiles;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

/** 导出生产定义；轨迹生成器不得复制 Java 常量。 */
public final class ModelExport {
  private ModelExport() {}

  private record ExportedModel(
      RobotProfile profile,
      String modelSHA256,
      double motorTorqueAtSlipCurrent,
      double motorFreeSpeed) {}

  public static void main(String[] args) throws Exception {
    Path root = Path.of("generation/models");
    Files.createDirectories(root);
    var gson = new GsonBuilder().setPrettyPrinting().create();
    // 固定字段顺序，避免不可变 Map 的随机迭代顺序污染生成资产差异。
    for (var profile : List.of(Profiles.primary(), Profiles.secondary())) {
      var motor = MotorModels.create(profile.drive().motor());
      Files.writeString(
          root.resolve(profile.id() + ".json"),
          gson.toJson(
              new ExportedModel(
                  profile,
                  profile.modelChecksum(),
                  motor.Kt * profile.drive().slipCurrentAmps(),
                  motor.freeSpeed)));
    }
  }
}
