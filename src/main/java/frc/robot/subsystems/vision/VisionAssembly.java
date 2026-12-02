// 按运行模式选择视觉 IO，连接相机观测到定位。
// 回放与无场地不创建相机；仿真从独立物理世界曝光。
package frc.robot.subsystems.vision;

import frc.robot.Constants.Mode;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveIOSim;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** 视觉装配：模式决定 IO，曝光时刻的历史航向由定位提供。 */
public final class VisionAssembly {
  public record Built(Vision vision, Optional<VisionField> field) {}

  private VisionAssembly() {}

  public static Built create(
      Mode mode,
      VisionConfig config,
      Optional<Field> field,
      DriveIO driveIO,
      Drive drive,
      DoubleSupplier clock) {
    var visionField = field.map(VisionField::fromField);
    if (mode == Mode.REPLAY) {
      // 回放：帧由 Logger 从日志恢复，IO 为空；场地用于筛选，使视觉在回放中也能融合。
      var vision = new Vision(new VisionIO() {}, visionField, drive::queueVisionObservation, clock);
      return new Built(vision, visionField);
    }
    if (visionField.isEmpty()) {
      // 场地布局加载失败：不创建相机，视觉全程判 NotConfigured。
      var vision =
          new Vision(new VisionIO() {}, Optional.empty(), drive::queueVisionObservation, clock);
      return new Built(vision, Optional.empty());
    }
    var vision =
        new Vision(
            ioFor(mode, config, field.get(), driveIO, drive, clock),
            visionField,
            drive::queueVisionObservation,
            clock);
    return new Built(vision, visionField);
  }

  private static VisionIO ioFor(
      Mode mode,
      VisionConfig config,
      Field field,
      DriveIO driveIO,
      Drive drive,
      DoubleSupplier clock) {
    // 用曝光时刻的历史航向辅助解算，不能用相机交付时的当前朝向。
    DoubleFunction<Optional<Rotation2d>> heading = drive.localization()::sampleHeading;
    if (mode == Mode.SIM && driveIO instanceof DriveIOSim sim) {
      // 估计仅用于标准场地图的 estimatedRobot 叠加，不送回生产端。
      Supplier<Pose2d> estimatedPose = () -> drive.localization().current().pose();
      return new VisionIOPhotonVisionSim(
          config,
          field,
          sim.world(),
          clock,
          heading,
          estimatedPose,
          Long.getLong("frc.sim.seed", 6766));
    }
    // 真实相机按代号组合；未 commissioning 的相机在 CombatA/B 内部跳过。
    return switch (mode) {
      case COMBAT_A -> new VisionIOCombatA(field, heading);
      case COMBAT_B -> new VisionIOCombatB(field, heading);
      default -> new VisionIO() {};
    };
  }
}
