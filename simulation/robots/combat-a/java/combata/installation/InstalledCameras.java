// 实际支架偏移、视线遮挡和延迟只作用在虚拟镜头。标称外参和融合噪声始终由车上的读端决定。
// 每个主周期提交同一时刻的机身快照。相机也只由主线程创建和关闭。
package combata.installation;

import frc.robot.subsystems.vision.VisionAssembly.LimelightPort;
import frc.robot.subsystems.vision.VisionAssembly.PhotonPort;
import frc.robot.subsystems.vision.VisionAssembly.Port;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import java.util.List;
import limelight.LimelightCameraRig;
import org.frcsim.swerve.ChassisSpec.Part;
import org.opencv.core.Point;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionTargetSim;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Timer;
import photonvision.ExposureCamera;
import photonvision.ExposureCamera.Exposure;
import photonvision.PhotonCameraRig;

public final class InstalledCameras implements AutoCloseable {
  public interface Observer {
    void installed(Camera config, Transform3d actual, double jitterMs);

    void started(double time);

    void exposed(String name, Exposure frame);

    default void fuelAtExposure(Pose3d... centers) {}
  }

  /** 只在物体镜头上模拟实机检测管线的离轴俯仰定义。 */
  private static final class ObjectProperties extends SimCameraProperties {
    @Override
    public Rotation3d getPixelRot(Point pixel) {
      return getCorrectedPixelRot(pixel);
    }
  }

  private static final class MovingBumper implements ExposureCamera.Targets {
    private final TimeInterpolatableBuffer<Pose3d> history =
        TimeInterpolatableBuffer.createBuffer(.5);
    private final TargetModel model;
    private final Transform3d offset;

    MovingBumper(Part bumper) {
      model = new TargetModel(bumper.length(), bumper.width(), bumper.thickness());
      offset = new Transform3d(0, 0, bumper.bottom() + bumper.thickness() / 2, Rotation3d.ZERO);
    }

    @Override
    public List<VisionTargetSim> at(double exposure, List<VisionTargetSim> tags) {
      var samples = history.getInternalBuffer();
      if (samples.isEmpty() || exposure < samples.firstKey() || exposure > samples.lastKey()) {
        return List.of();
      }
      var center = history.getSample(exposure).orElseThrow().transformBy(offset);
      return List.of(new VisionTargetSim(center, model, 0, .9f));
    }
  }

  // 球只随仿真时钟和车身真值移动。曝光回调给 SDK 实物目标，控制代码只见相机返回的框。
  private final class RollingFuel implements ExposureCamera.Targets {
    private final TargetModel ball = new TargetModel(.15);
    private final Pose3d neighbor = new Pose3d(-7.95, -.25, .075, Rotation3d.ZERO);
    private double rollAt = Double.POSITIVE_INFINITY;
    private double stationX = Double.NEGATIVE_INFINITY;

    void update(Pose3d body, double speed) {
      if (!RobotState.isEnabled()) {
        rollAt = Double.POSITIVE_INFINITY;
        stationX = Double.NEGATIVE_INFINITY;
      } else if (!Double.isFinite(rollAt)) {
        // 导航从侧后方倒进工位。只从搜索窗内实际停稳的位置算朝球的行程。
        double x = body.getX();
        if (x <= stationX - .05) {
          rollAt = Timer.getMonotonicTimestamp();
        } else if (speed < .03 && x >= -7.10 && x <= -6.90 && Math.abs(body.getY()) <= .30) {
          stationX = x;
        }
      }
    }

    @Override
    public List<VisionTargetSim> at(double exposure, List<VisionTargetSim> tags) {
      var second = new VisionTargetSim(neighbor, ball, 0, .9f);
      if (exposure >= rollAt && opticalCondition.equals("pickup-lost")) {
        observer.fuelAtExposure(neighbor);
        return List.of(second);
      }
      double travel = .18 * Math.clamp((exposure - rollAt) / .60, 0, 1);
      var first = new Pose3d(-8, -.04 + travel, .075, Rotation3d.ZERO);
      observer.fuelAtExposure(first, neighbor);
      return List.of(new VisionTargetSim(first, ball, 0, .9f), second);
    }
  }

  private RollingFuel fuel;
  private MovingBumper target;
  private final PhotonCameraRig photons;
  private final LimelightCameraRig lights;
  private final Observer observer;
  private final String opticalCondition;
  private double start = Double.NaN;

  public InstalledCameras(
      List<Port> cameras,
      Field field,
      long seed,
      String condition,
      boolean streams,
      Observer observer,
      Part bumper) {
    this.observer = observer;
    opticalCondition = condition;
    photons = new PhotonCameraRig(field);
    lights = new LimelightCameraRig(field);

    try {
      int i = 0;

      for (var port : cameras) {
        switch (port) {
          case PhotonPort photon -> install(photon, seed + i++, streams, bumper);
          case LimelightPort light ->
              lights.add(
                  light.camera().getName(),
                  light.config().robotToCamera(),
                  seed + light.config().name().hashCode());
        }
      }
    } catch (RuntimeException | Error failure) {
      close();
      throw failure;
    }
  }

  private void install(PhotonPort port, long seed, boolean streams, Part bumper) {
    var config = port.config();
    SimCameraProperties properties = new SimCameraProperties();
    ExposureCamera.Targets targets = (time, tags) -> tags;
    if (config.detection().isPresent()) {
      properties = new ObjectProperties();
      switch (config.detection().get().target()) {
        case ROBOT -> {
          targets = (time, tags) -> List.of();
          if (bumper != null) {
            target = new MovingBumper(bumper);
            targets = target;
          }
        }
        case GAME_PIECE -> {
          fuel = new RollingFuel();
          targets = fuel;
        }
      }
    }

    properties
        .setCalibration(960, 720, Rotation2d.fromDegrees(100))
        .setCalibError(.08, .04)
        .setFPS(30)
        .setAvgLatencyMs(60);
    boolean left = config.name().equals("front-left");
    var mount = config.robotToCamera();
    double shift = 0;

    if (left && opticalCondition.equals("offset")) {
      shift = .020;
    }

    if (left && opticalCondition.equals("reverse")) {
      shift = -.020;
    }

    var actual =
        new Transform3d(mount.getX(), mount.getY() + shift, mount.getZ(), mount.getRotation());
    double jitterMs = 0;

    if (opticalCondition.equals("jitter")) {
      jitterMs = 8;
    }

    properties.setLatencyStdDevMs(jitterMs);
    observer.installed(config, actual, jitterMs);
    photons.add(
        port.camera(),
        actual,
        properties,
        seed,
        streams,
        6,
        targets,
        time -> hidden(left, time),
        frame -> observer.exposed(config.name(), frame));
  }

  public Field2d debugField() {
    return photons.debugField();
  }

  public void update(Pose3d body, double speed, Pose3d other) {
    if (target != null && other != null) {
      // 与 VisionSystemSim.update 记录本车位姿使用同一时基。
      target.history.addSample(Timer.getMonotonicTimestamp(), other);
    }
    if (fuel != null) {
      fuel.update(body, speed);
    }
    photons.update(body);
    lights.update(body);
  }

  @Override
  public void close() {
    try (photons;
        lights) {
      // 逆序释放两个 SDK 的模拟端。
    }
  }

  private boolean hidden(boolean left, double exposure) {
    if (!RobotState.isEnabled()) {
      start = Double.NaN;
      return false;
    }

    if (Double.isNaN(start)) {
      start = Timer.getMonotonicTimestamp();
      observer.started(start);
    }

    return left
        && opticalCondition.equals("blind")
        && exposure >= start + .50
        && exposure < start + 1.20;
  }
}
