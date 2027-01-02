// SIM 唯一接线。先按车上使用的公开布局摆好场地和所有车辆，接好模拟设备后再启动共用时钟。
// 主线程只发布本批观测，退出先停回调，再释放相机、物理世界和配电表。设备仍由原 IO 关闭。
package combata;

import combata.installation.InstalledCameras;
import combata.installation.MotorWiring;
import combata.installation.OnboardPower;
import combata.logging.CameraLog;
import combata.logging.PowerLog;
import combata.logging.WorldLog;
import combata.world.PhysicsLoop;
import combata.world.PhysicsLoop.Sample;
import combata.world.WorldAssembly;
import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.RobotContainer.SimHardware;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.vision.VisionAssembly;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionConfig.Backend;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionConfig.Detection;
import frc.robot.subsystems.vision.VisionConfig.OnMiss;
import frc.robot.subsystems.vision.VisionConfig.Target;
import java.util.List;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.swerve.ChassisSpec.Part;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public final class CombatASimulation implements SimHardware {
  // 训练车保险杠距地 50.8–177.8 mm，检测整圈框的中高。
  public static final Camera ROBOT_CAMERA =
      new Camera(
              "robot-front",
              Backend.PHOTONVISION,
              "robot-front",
              new Transform3d(.25, 0, .50, Rotation3d.ZERO))
          .withDetection(new Detection(Target.ROBOT, OnMiss.HOLD, 0, .5, .1143, 1, 5));
  public static final Camera FUEL_CAMERA =
      new Camera(
              "fuel-front",
              Backend.PHOTONVISION,
              "fuel-front",
              new Transform3d(.25, 0, .32, Rotation3d.ZERO))
          .withDetection(new Detection(Target.GAME_PIECE, OnMiss.CLEAR, 0, .5, .075, .45, 2.5));

  private final WorldOptions options =
      WorldOptions.read(Exercise.valueOf(System.getProperty("frc.sim.exercise", "MANUAL")));
  private final Thread shutdown = new Thread(this::close, "Stop robot physics");
  private MujocoWorld world;
  private OnboardPower power;
  private InstalledCameras cameras;
  private PhysicsLoop loop;
  private WorldLog log;
  private PowerLog powerLog;
  private boolean closed;

  @Override
  public VisionConfig configureCameras(VisionConfig config) {
    return switch (options.condition()) {
      case "avoid" -> config.withCamera(ROBOT_CAMERA);
      case "pickup", "pickup-lost" -> config.withCamera(FUEL_CAMERA);
      default -> config;
    };
  }

  @Override
  public synchronized void connect(
      DriveIOSim.Ports drive,
      ElevatorIOSim.Ports lift,
      List<VisionAssembly.Port> cameras,
      int pdpAddress,
      Field field) {
    if (closed || world != null) {
      throw new IllegalStateException("模拟设备只允许连接一次");
    }

    try {
      world = new MujocoWorld(PhysicsLoop.STEP);
      var scene = WorldAssembly.build(world, options, field);

      Part bumper = null;
      if (scene.impactCar() != null) {
        bumper = scene.impactSpec().bumper();
      }

      // 坡道倒车也叫 reverse，不能把它当成相机支架偏移。
      String condition =
          switch (options.exercise()) {
            case VISION, OPTICS, PATHFIND, MANUAL -> options.condition();
            default -> "nominal";
          };

      boolean streams = Boolean.parseBoolean(System.getProperty("frc.sim.vision.streams", "true"));
      this.cameras =
          new InstalledCameras(
              cameras, scene.field(), options.seed(), condition, streams, new CameraLog(), bumper);
      power = new OnboardPower(pdpAddress, options, drive, lift, PhysicsLoop.PERIOD);
      powerLog = new PowerLog(power.spec(), power.initialCharge());
      loop =
          new PhysicsLoop(
              world,
              scene,
              MotorWiring.drive(drive),
              MotorWiring.elevator(lift, ElevatorConfig.combatA().mechanics()),
              power);
      log = new WorldLog(options, scene);
      Runtime.getRuntime().addShutdownHook(shutdown);
      loop.start();
    } catch (RuntimeException | Error failure) {
      close();
      throw failure;
    }
  }

  @Override
  public synchronized void beforeInputs() {
    if (closed) {
      return;
    }

    var snapshot = loop.capture(RobotState.isEnabled());
    var current = snapshot.current();
    var last = current.last();
    var robotPose = Sample.bodyPose(last.car());

    power.publish(current.power());
    powerLog.record(current.power(), snapshot.power());
    Pose3d impactPose = null;
    if (last.impact() != null) {
      impactPose = Sample.bodyPose(last.impact().car());
    }
    var velocity = last.car().fieldVelocity();
    cameras.update(robotPose, Math.hypot(velocity.vx(), velocity.vy()), impactPose);
    log.record(snapshot, robotPose, impactPose);
  }

  @Override
  public synchronized void close() {
    if (closed) {
      return;
    }

    closed = true;

    if (Thread.currentThread() != shutdown) {
      try {
        Runtime.getRuntime().removeShutdownHook(shutdown);
      } catch (IllegalStateException stopping) {
        // 系统退出已经开始，同一个清理入口可重复调用。
      }
    }

    try (var panel = power;
        var arena = world;
        var devices = cameras;
        var physics = loop) {
      // 逆序关闭，Notifier.close 会等待物理线程退出。
    }
  }
}
