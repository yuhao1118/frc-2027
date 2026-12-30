// SIM 唯一接线。先按车上使用的公开布局摆好场地和所有车辆，接好模拟设备后再启动共用时钟。
// 主线程只发布本批观测，退出先停回调，再释放相机、物理世界和配电表。设备仍由原 IO 关闭。
package combata;

import combata.installation.InstalledCameras;
import combata.installation.MotorWiring;
import combata.installation.OnboardPower;
import combata.logging.CameraLog;
import combata.logging.FieldLog;
import combata.logging.ImpactLog;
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
import java.util.List;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.swerve.ChassisSpec.Part;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;

public final class CombatASimulation implements SimHardware {
  private final Thread shutdown = new Thread(this::close, "Stop robot physics");
  private MujocoWorld world;
  private OnboardPower power;
  private InstalledCameras cameras;
  private PhysicsLoop loop;
  private ImpactLog impactLog;
  private WorldLog log;
  private PowerLog powerLog;
  private boolean closed;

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
      var exercise = Exercise.valueOf(System.getProperty("frc.sim.exercise", "MANUAL"));
      var options = WorldOptions.read(exercise);
      world = new MujocoWorld(PhysicsLoop.STEP);
      var scene = WorldAssembly.build(world, options, field);

      Part bumper = null;
      if (scene.impactCar() != null) {
        bumper = scene.impactSpec().bumper();
        impactLog = new ImpactLog(scene.impactSpec());
      }

      String condition =
          switch (exercise) {
            case VISION, OPTICS -> options.condition();
            default -> "nominal";
          };

      boolean streams = Boolean.parseBoolean(System.getProperty("frc.sim.vision.streams", "true"));
      this.cameras =
          new InstalledCameras(
              cameras, scene.field(), options.seed(), condition, streams, new CameraLog(), bumper);
      power =
          new OnboardPower(
              pdpAddress, options.battery(), options.condition(), drive, lift, PhysicsLoop.PERIOD);
      powerLog = new PowerLog(power.spec(), power.initialCharge());
      loop =
          new PhysicsLoop(
              world,
              scene.car(),
              scene.impactCar(),
              MotorWiring.drive(drive),
              MotorWiring.elevator(lift, ElevatorConfig.combatA()),
              power);
      log = new WorldLog(scene.spec(), exercise == Exercise.RAMP);
      FieldLog.record(scene.layout(), scene.field());
      WorldLog.start(options, scene.spec());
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
    cameras.update(robotPose, impactPose);
    log.record(snapshot, robotPose);

    if (last.impact() != null) {
      impactLog.record(last.impact());
    }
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
