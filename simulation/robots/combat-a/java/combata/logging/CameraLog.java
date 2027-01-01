// 记录实装与标称外参，以及逐次曝光的时间和目标数。
// 只消费相机通知，遮挡计时和成像由安装层与 SDK 决定。
package combata.logging;

import combata.installation.InstalledCameras.Observer;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import photonvision.ExposureCamera.Exposure;

public final class CameraLog implements Observer {
  @Override
  public void installed(Camera config, Transform3d actual, double jitterMs) {
    String key = "Simulation/Optics/" + config.name() + "/";
    Logger.recordOutput(key + "Actual", actual);
    Logger.recordOutput(key + "Nominal", config.robotToCamera());
    Logger.recordOutput(key + "LatencyStdDevMs", jitterMs);
    Logger.recordOutput(key + "XYBaseMeters", config.noise().xyBaseMeters());
    Logger.recordOutput(key + "XYFloorMeters", config.noise().xyFloorMeters());
  }

  @Override
  public void fuelAtExposure(Pose3d... centers) {
    Logger.recordOutput("Simulation/Optics/FuelAtExposure", centers);
  }

  @Override
  public void started(double time) {
    Logger.recordOutput("Simulation/Optics/Start", time);
  }

  @Override
  public void exposed(String name, Exposure frame) {
    String key = "Simulation/Optics/" + name + "/";
    Logger.recordOutput(key + "Sequence", frame.sequence());
    Logger.recordOutput(key + "CameraPose3d", frame.cameraPose());
    Logger.recordOutput(key + "ProjectedAt", frame.projectedAt());
    Logger.recordOutput(key + "ReportedAt", frame.reportedAt());
    Logger.recordOutput(key + "LatencyMs", frame.latencyMs());
    Logger.recordOutput(key + "Hidden", frame.hidden());
    Logger.recordOutput(key + "TargetCount", frame.targets());
  }
}
