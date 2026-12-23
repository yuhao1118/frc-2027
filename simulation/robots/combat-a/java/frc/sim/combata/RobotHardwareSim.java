// SIM 唯一接线。先按车上使用的公开布局摆好场地和所有车辆，接好模拟设备后再启动共用时钟。
// 主线程只发布本批观测，退出先停回调，再释放相机、物理世界和配电表。设备仍由原 IO 关闭。
package frc.sim.combata;

import frc.robot.RobotContainer.SimHardware;
import frc.robot.field.FieldAssembly;
import frc.robot.field.Season;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.superstructure.GameContext.Feeding;
import frc.sim.combata.WorldOptions.Exercise;
import frc.sim.combata.impact.ImpactCar;
import frc.sim.subzero.SubzeroModel;
import org.frcsim.course.ArenaLayout;
import org.frcsim.course.Course;
import org.frcsim.course.SeasonGeometry;
import org.frcsim.physics.ChassisSpec;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Pose;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;

public final class RobotHardwareSim implements SimHardware {
  private final Thread shutdown = new Thread(this::close, "Stop robot physics");
  private MujocoWorld world;
  private VehiclePower power;
  private Cameras cameras;
  private PhysicsLoop loop;
  private MaterialSimulation material;
  private MechanismLog mechanisms;
  private ImpactLog impactLog;
  private WorldLog log;
  private boolean closed;

  @Override
  public synchronized void connect(Ports ports) {
    if (closed || world != null) throw new IllegalStateException("模拟设备只允许连接一次");
    var exercise = Exercise.valueOf(System.getProperty("frc.sim.exercise", "MANUAL"));
    var options = WorldOptions.parse(exercise, System.getProperties(), ports.variant());
    var actual = loadField(options, ports.field());
    try {
      world = new MujocoWorld(PhysicsLoop.STEP);
      var layout = buildLayout(world, options, actual);
      var config = DriveConfig.combatA();
      var spec = Chassis.of(config, options);
      if (ports.tools() != null) spec = SubzeroModel.assemble(spec);
      var car = world.car("Robot", spec, place(layout, "Robot", options.initialPose(), spec));
      ImpactCar impactCar = null;
      var trial = options.impactTrial();
      if (trial.isPresent()) {
        var nominal = Chassis.nominal(config);
        var start = place(layout, "ImpactCar", trial.get().start(), nominal);
        var body = world.car("ImpactCar", nominal, start);
        impactCar = new ImpactCar(body, nominal, trial.get());
        impactLog = new ImpactLog(nominal);
      }
      world.start();
      String condition =
          switch (exercise) {
            case VISION, OPTICS -> options.condition();
            default -> "nominal";
          };
      boolean streams = Boolean.parseBoolean(System.getProperty("frc.sim.vision.streams", "true"));
      this.cameras = new Cameras(ports.cameras(), actual, options.seed(), condition, streams);
      power = new VehiclePower(ports.pdpAddress(), options.battery(), options.condition(), ports);
      if (ports.tools() != null) {
        material = new MaterialSimulation(Timer::getTimestamp, ports.tools().intake().linebreak());
        mechanisms = new MechanismLog(car);
      }
      loop =
          new PhysicsLoop(
              world,
              car,
              impactCar,
              Actuators.drive(ports.drive()),
              Actuators.connect(ports, car, material),
              power);
      log = new WorldLog(spec, exercise == Exercise.RAMP || exercise == Exercise.SUBZERO_LOAD);
      FieldLog.record(layout, actual);
      WorldLog.start(options, spec);
      Runtime.getRuntime().addShutdownHook(shutdown);
      loop.start();
    } catch (RuntimeException | Error failure) {
      close();
      throw failure;
    }
  }

  // 实体标签与车上的名义布局各自持有一份。相机只接收实体那份。
  private static Field loadField(WorldOptions options, Field nominal) {
    Field actual;
    if (options.world().equals("practice")) actual = FieldAssembly.practiceField();
    else actual = Field.loadField(Season.forWorld(options.world()).layout());
    if (!actual.getName().equals(nominal.getName())
        || actual.getFieldLength() != nominal.getFieldLength()
        || actual.getFieldWidth() != nominal.getFieldWidth()
        || !actual.getTags().equals(nominal.getTags())) {
      throw new IllegalArgumentException("名义布局与实体场地不符 " + nominal.getName());
    }
    return actual;
  }

  static ArenaLayout buildLayout(MujocoWorld world, WorldOptions options, Field field) {
    var layout = new ArenaLayout(field.getFieldLength(), field.getFieldWidth(), world);
    if (options.world().equals("practice")) {
      if (field.getFieldLength() != Course.LENGTH || field.getFieldWidth() != Course.WIDTH)
        throw new IllegalArgumentException("练习场版本与尺寸不符");
      layout.practice(
          options.exercise() == Exercise.BLOCKED, options.exercise() == Exercise.COURSE_BLOCKED);
    } else {
      SeasonGeometry.build(layout, options.world(), field.getFieldLength(), field.getFieldWidth());
    }
    return layout;
  }

  static Pose place(ArenaLayout layout, String name, Pose2d start, ChassisSpec chassis) {
    layout.checkStart(name, start, chassis.bumper().length(), chassis.bumper().width());
    return new Pose(start.getX(), start.getY(), start.getRotation().getRadians());
  }

  @Override
  public synchronized void beforeInputs(Feeding feeding) {
    if (closed) return;
    if (material != null) material.update(feeding);
    var snapshot = loop.capture(RobotState.isEnabled());
    var current = snapshot.current();
    var last = current.last();
    var pose = ChassisLog.pose(last.car());
    power.publish(current.power(), snapshot.power());
    cameras.update(pose);
    log.record(snapshot, pose);
    if (mechanisms != null) mechanisms.record(snapshot);
    if (last.impact() != null) impactLog.record(last.impact());
  }

  @Override
  public synchronized void close() {
    if (closed) return;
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
