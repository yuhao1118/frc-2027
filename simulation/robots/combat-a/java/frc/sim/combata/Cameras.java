// 实际支架偏移、视线遮挡和延迟只作用在虚拟镜头。标称外参和融合噪声始终由车上的读端决定。
// 每个主周期提交同一时刻的机身快照。相机也只由主线程创建和关闭。
package frc.sim.combata;

import frc.robot.subsystems.vision.VisionAssembly.LimelightPort;
import frc.robot.subsystems.vision.VisionAssembly.PhotonPort;
import frc.robot.subsystems.vision.VisionAssembly.Port;
import java.util.List;
import org.frcsim.wpilib.vision.CameraRig;
import org.frcsim.wpilib.vision.ExposureCamera.Exposure;
import org.littletonrobotics.junction.Logger;
import org.photonvision.simulation.SimCameraProperties;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.system.Timer;

public final class Cameras implements AutoCloseable {
  private final CameraRig rig;
  private final String opticalCondition;
  private double start = Double.NaN;

  public Cameras(List<Port> cameras, Field field, long seed, String condition, boolean streams) {
    opticalCondition = condition;
    rig = new CameraRig(field);
    try {
      int i = 0;
      for (var port : cameras) {
        var config = port.config();
        String key = "Simulation/Optics/" + config.name() + "/";
        Logger.recordOutput(key + "Backend", config.backend().name());
        Logger.recordOutput(key + "Nominal", config.robotToCamera());
        if (port instanceof LimelightPort)
          Logger.recordOutput(key + "Actual", config.robotToCamera());
        switch (port) {
          case PhotonPort photon -> install(photon, seed + i++, streams);
          case LimelightPort light ->
              rig.addLimelight(
                  light.camera(),
                  light.config().robotToCamera(),
                  seed + light.config().name().hashCode());
        }
      }
    } catch (RuntimeException | Error failure) {
      rig.close();
      throw failure;
    }
  }

  private void install(PhotonPort port, long seed, boolean streams) {
    var config = port.config();
    var properties =
        new SimCameraProperties()
            .setCalibration(960, 720, Rotation2d.fromDegrees(100))
            .setCalibError(.08, .04)
            .setFPS(30)
            .setAvgLatencyMs(60);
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
    String key = "Simulation/Optics/" + config.name() + "/";
    Logger.recordOutput(key + "Actual", actual);
    Logger.recordOutput(key + "LatencyStdDevMs", jitterMs);
    Logger.recordOutput(key + "XYBaseMeters", config.noise().xyBaseMeters());
    Logger.recordOutput(key + "XYFloorMeters", config.noise().xyFloorMeters());
    rig.addPhoton(
        port.camera(),
        actual,
        properties,
        seed,
        streams,
        6,
        time -> hidden(left, time),
        frame -> record(key, frame));
  }

  public void update(Pose3d body) {
    rig.update(body);
  }

  @Override
  public void close() {
    rig.close();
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
