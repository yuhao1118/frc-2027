// 独立试验用实际装配的相机端口和官方光学模拟。一次更新先出图，再让生产端取帧。
// 不给估计器设置真值，也没有丢弃旧图的旁路。
package frc.robot.subsystems.vision;

import frc.robot.Constants.Mode;
import frc.robot.subsystems.vision.VisionAssembly.LimelightPort;
import frc.robot.subsystems.vision.VisionAssembly.PhotonPort;
import frc.robot.subsystems.vision.VisionAssembly.Port;
import java.util.ArrayList;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;
import org.frcsim.wpilib.vision.CameraRig;
import org.photonvision.simulation.SimCameraProperties;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.smartdashboard.Field2d;

public final class VisionRig implements VisionIO {
  private final VisionIO readers;
  private final CameraRig rig;
  private final Supplier<Pose3d> pose;

  public VisionRig(
      VisionConfig config,
      Field field,
      Supplier<Pose3d> pose,
      DoubleFunction<Optional<Rotation2d>> heading,
      long seed) {
    this.pose = pose;
    var ports = new ArrayList<Port>();
    readers = VisionAssembly.readers(Mode.SIM, config, field, heading, ports);
    rig = new CameraRig(field);
    try {
      for (var port : ports) {
        var mount = port.config().robotToCamera();
        long cameraSeed = seed + port.config().name().hashCode();
        switch (port) {
          case PhotonPort camera ->
              rig.addPhoton(
                  camera.camera(),
                  mount,
                  properties(),
                  cameraSeed,
                  false,
                  6,
                  time -> false,
                  frame -> {});
          case LimelightPort camera -> rig.addLimelight(camera.camera(), mount, cameraSeed);
        }
      }
    } catch (RuntimeException | Error e) {
      close();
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
    return rig.debugField();
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    rig.update(pose.get());
    readers.updateInputs(inputs);
  }

  @Override
  public void close() {
    rig.close();
    readers.close();
  }
}
