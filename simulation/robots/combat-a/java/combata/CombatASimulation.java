// SIM 唯一接线。先按车上使用的公开布局摆好场地和所有车辆，接好模拟设备后再启动共用时钟。
// 主线程只发布本批观测，退出先停回调，再释放相机、物理世界和配电表。设备仍由原 IO 关闭。
package combata;

import combata.installation.InstalledCameras;
import combata.installation.MaterialSimulation;
import combata.installation.MotorWiring;
import combata.installation.OnboardPower;
import combata.logging.CameraLog;
import combata.logging.FieldLog;
import combata.logging.ImpactLog;
import combata.logging.MechanismLog;
import combata.logging.PowerLog;
import combata.logging.WorldLog;
import combata.world.PhysicsLoop;
import combata.world.WorldAssembly;
import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.RobotContainer.SimHardware;
import frc.robot.superstructure.GameContext.Feeding;
import org.frcsim.physics.MujocoWorld;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;

public final class CombatASimulation implements SimHardware {
  private final Thread shutdown = new Thread(this::close, "Stop robot physics");
  private MujocoWorld world;
  private OnboardPower power;
  private InstalledCameras cameras;
  private PhysicsLoop loop;
  private ImpactLog impactLog;
  private WorldLog log;
  private PowerLog powerLog;
  private MaterialSimulation material;
  private MechanismLog mechanisms;
  private boolean closed;

  @Override
  public synchronized void connect(Ports ports) {
    if (closed || world != null) {
      throw new IllegalStateException("模拟设备只允许连接一次");
    }

    try {
      var exercise = Exercise.valueOf(System.getProperty("frc.sim.exercise", "MANUAL"));
      var options = WorldOptions.read(exercise, ports.variant());
      world = new MujocoWorld(PhysicsLoop.STEP);
      var scene = WorldAssembly.build(world, options, ports.field());

      if (scene.impactCar() != null) {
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
              ports.cameras(), scene.field(), options.seed(), condition, streams, new CameraLog());
      power = new OnboardPower(ports, options.battery(), options.condition(), PhysicsLoop.PERIOD);
      powerLog = new PowerLog(power.spec(), power.initialCharge());
      if (ports.tools() != null) {
        material = new MaterialSimulation(Timer::getTimestamp, ports.tools().intake().linebreak());
        mechanisms = new MechanismLog(scene.car());
      }
      loop =
          new PhysicsLoop(
              world,
              scene.car(),
              scene.impactCar(),
              MotorWiring.drive(ports.drive()),
              MotorWiring.connect(ports, scene.car(), material),
              power);
      log =
          new WorldLog(
              scene.spec(), exercise == Exercise.RAMP || exercise == Exercise.SUBZERO_LOAD);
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
  public synchronized void beforeInputs(Feeding feeding) {
    if (closed) {
      return;
    }

    if (material != null) {
      material.update(feeding);
    }

    var snapshot = loop.capture(RobotState.isEnabled());
    var current = snapshot.current();
    var last = current.last();
    var pose = last.pose();

    power.publish(current.power());
    powerLog.record(current.power(), snapshot.power());
    cameras.update(pose);
    log.record(snapshot, pose);

    if (mechanisms != null) {
      mechanisms.record(snapshot);
    }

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
        var events = material;
        var physics = loop) {
      // 逆序关闭，Notifier.close 会等待物理线程退出。
    }
  }
}
