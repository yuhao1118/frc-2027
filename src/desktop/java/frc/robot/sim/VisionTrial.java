// 在视觉试验中改变实际安装、曝光或读取端噪声副本。
// 生产端的投影与读到的估计分别记录，不能用真实安装修正待测的解算。
package frc.robot.sim;

import frc.robot.lib.vision.AprilTagNoise;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVisionSim.CameraSim;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVisionSim.Factory;
import org.frcsim.wpilib.ExposureCamera;
import org.frcsim.wpilib.ExposureCamera.Exposure;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.SimCameraProperties;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.system.Timer;

final class VisionTrial implements Factory {
  private final WorldOptions options;
  private final String opticalCondition;
  private double start = Double.NaN;

  VisionTrial(WorldOptions options) {
    this.options = options;
    // 直坡的 reverse 只指倒车。相机扰动仅属于光学和定位对照。
    opticalCondition =
        switch (options.exercise()) {
          case OPTICS, VISION -> options.condition();
          default -> "nominal";
        };
  }

  @Override
  public CameraSim create(
      Camera config, PhotonCamera device, SimCameraProperties properties, Field field) {
    boolean left = config.name().equals("front-left");
    var mount = config.robotToCamera();
    double shift = 0;
    if (left && opticalCondition.equals("offset")) shift = .020;
    if (left && opticalCondition.equals("reverse")) shift = -.020;
    var actual =
        new Transform3d(mount.getX(), mount.getY() + shift, mount.getZ(), mount.getRotation());
    double jitterMs = 0;
    if (opticalCondition.equals("jitter")) jitterMs = 8;
    properties.setLatencyStdDevMs(jitterMs);
    var reader = config;
    if (left && options.exercise() == WorldOptions.Exercise.VISION) reader = candidate(config);
    String key = "Simulation/Optics/" + config.name() + "/";
    Logger.recordOutput(key + "Actual", actual);
    Logger.recordOutput(key + "Nominal", mount);
    Logger.recordOutput(key + "LatencyStdDevMs", jitterMs);
    Logger.recordOutput(key + "XYBaseMeters", reader.noise().xyBaseMeters());
    Logger.recordOutput(key + "XYFloorMeters", reader.noise().xyFloorMeters());
    var camera =
        new ExposureCamera(
            device, properties, field, time -> hidden(left, time), frame -> record(key, frame));
    return new CameraSim(reader, actual, camera);
  }

  private boolean hidden(boolean left, double exposure) {
    if (!RobotState.isEnabled()) {
      start = Double.NaN;
      return false;
    }
    if (Double.isNaN(start)) {
      start = Timer.getMonotonicTimestamp();
      Logger.recordOutput("Simulation/Optics/Start", start);
    }
    return left
        && opticalCondition.equals("blind")
        && exposure >= start + .50
        && exposure < start + 1.20;
  }

  private Camera candidate(Camera camera) {
    var original = camera.noise();
    double base =
        switch (options.trial()) {
          case "low" -> .025;
          case "high" -> .10;
          default -> original.xyBaseMeters();
        };
    var noise =
        new AprilTagNoise(
            base, original.xyFloorMeters(), original.yawBaseRadians(), original.yawFloorRadians());
    return new Camera(
        camera.name(), camera.backend(), camera.deviceName(), camera.robotToCamera(), noise);
  }

  private static void record(String key, Exposure frame) {
    Logger.recordOutput(key + "Sequence", frame.sequence());
    Logger.recordOutput(key + "CameraPose3d", frame.cameraPose());
    Logger.recordOutput(key + "ProjectedAt", frame.projectedAt());
    Logger.recordOutput(key + "ReportedAt", frame.reportedAt());
    Logger.recordOutput(key + "LatencyMs", frame.latencyMs());
    Logger.recordOutput(key + "Hidden", frame.hidden());
    Logger.recordOutput(key + "TargetCount", frame.targets());
  }
}
