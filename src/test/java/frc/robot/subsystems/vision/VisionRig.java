// 独立试验用实际装配的相机端口和官方光学模拟。一次更新先出图，再让生产端取帧。
// 不给估计器设置真值，也没有丢弃旧图的旁路。
package frc.robot.subsystems.vision;

import combata.installation.ChassisAssembly;
import combata.installation.InstalledCameras;
import combata.installation.InstalledCameras.Observer;
import frc.robot.Constants.Mode;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.vision.VisionAssembly.Port;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import java.util.ArrayList;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;
import org.photonvision.simulation.SimCameraProperties;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.smartdashboard.Field2d;
import photonvision.ExposureCamera.Exposure;

public final class VisionRig implements VisionIO {
  private final VisionIO readers;
  private final InstalledCameras cameras;

  // 没有 AdvantageKit 日志参与时，混装相机也必须向机器人读端独立交付观测。
  private static final Observer UNRECORDED =
      new Observer() {
        @Override
        public void installed(Camera config, Transform3d actual, double jitterMs) {}

        @Override
        public void started(double time) {}

        @Override
        public void exposed(String name, Exposure frame) {}
      };

  private final Supplier<Pose3d> pose;
  private Pose3d other;

  void placeOtherCar(Pose3d other) {
    this.other = other;
  }

  public VisionRig(
      VisionConfig config,
      Field field,
      Supplier<Pose3d> pose,
      DoubleFunction<Optional<Rotation2d>> heading,
      long seed) {
    this.pose = pose;
    var ports = new ArrayList<Port>();
    readers = VisionAssembly.readers(Mode.SIM, config, field, heading, ports);

    try {
      cameras =
          new InstalledCameras(
              ports,
              field,
              seed,
              "nominal",
              false,
              UNRECORDED,
              ChassisAssembly.nominal(DriveConfig.combatA()).bumper());
    } catch (RuntimeException | Error e) {
      readers.close();
      throw e;
    }
  }

  static SimCameraProperties properties() {
    return new SimCameraProperties()
        .setCalibration(960, 720, Rotation2d.fromDegrees(100))
        .setCalibError(.08, .04)
        .setFPS(30)
        .setAvgLatencyMs(60);
  }

  public Field2d debugField() {
    return cameras.debugField();
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    cameras.update(pose.get(), 0, other);
    readers.updateInputs(inputs);
  }

  @Override
  public void close() {
    try (readers;
        cameras) {
      // 先关模拟端，再由视觉 IO 释放设备。
    }
  }
}
