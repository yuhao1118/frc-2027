// 按运行模式选择视觉 IO，把合格观测交给定位器。
// 回放不创建相机；所有模式共用容器传入的场地，仿真从模型位姿供应者曝光。
package frc.robot.subsystems.vision;

import frc.robot.Constants.Mode;
import frc.robot.localization.Localization;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveIOSim;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation2d;

/** 视觉装配：模式决定 IO，合格观测交给容器创建的定位器。 */
public final class VisionAssembly {
  private VisionAssembly() {}

  public static Vision create(
      Mode mode,
      VisionConfig config,
      Field field,
      DriveIO driveIO,
      Localization localization,
      DoubleSupplier clock) {
    return new Vision(
        ioFor(mode, config, field, driveIO, localization), field, localization, clock);
  }

  private static VisionIO ioFor(
      Mode mode, VisionConfig config, Field field, DriveIO driveIO, Localization localization) {
    // 用曝光时刻的历史航向辅助解算，不能用相机交付时的当前朝向。
    DoubleFunction<Optional<Rotation2d>> heading = localization::sampleHeading;
    if (mode == Mode.SIM && driveIO instanceof DriveIOSim sim) {
      // 模型位姿供应者：官方 VisionSystemSim.update 从此取当前模型位姿；摆放次数用来丢弃搬运前渲染的帧。
      return new VisionIOPhotonVisionSim(
          config,
          field,
          sim::modelPose,
          sim::placements,
          heading,
          Long.getLong("frc.sim.seed", 6766));
    }
    // 真实相机按代号组合；所有配置相机默认接入真实 PhotonCamera，断连由 Connected 展示。
    return switch (mode) {
      case COMBAT_A -> new VisionIOCombatA(field, heading);
      case COMBAT_B -> new VisionIOCombatB(field, heading);
      // 回放输入由 Logger 恢复，不创建相机或模拟曝光。
      default -> new VisionIO() {};
    };
  }
}
