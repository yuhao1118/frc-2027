// 桌面世界按启动参数一次建场，预先校验完整保险杠，避免 HAL 吞掉开局错误。
// 设备只能在 Robot 核实模式后装配。仿真世界不接收生产估计与驾驶意图。
package frc.robot.sim;

import frc.robot.Robot;
import frc.robot.Simulation;
import frc.robot.field.Season;
import frc.robot.opmode.auto.CourseProgram;
import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.subsystems.drive.DriveAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVisionSim.Factory;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;
import org.frcsim.Arena;
import org.frcsim.course.Course;
import org.wpilib.fields.Field;

public final class TrainingWorld implements Simulation {
  private final WorldOptions options;
  private final Arena arena;
  private final ArenaLayout layout;
  private final TrainingPower power;

  public TrainingWorld(WorldOptions options) {
    this.options = options;
    if (options.world().equals("phoenix")) {
      arena = null;
      layout = null;
      power = null;
      return;
    }
    power = new TrainingPower(options.battery(), options.condition(), 5);
    arena = new Arena(ArenaModel.STEP);
    if (options.world().equals("practice")) {
      layout = new ArenaLayout(Course.LENGTH, Course.WIDTH, arena);
      layout.practice(options.exercise() == Exercise.BLOCKED);
      layout.course(options.course(), options.exercise() == Exercise.COURSE_BLOCKED);
    } else {
      var dimensions = Season.forWorld(options.world()).layout();
      layout = new ArenaLayout(dimensions.length, dimensions.width, arena);
      SeasonGeometry.build(layout, options.world(), dimensions.length, dimensions.width);
    }
    layout.checkStart("Robot", options.initialPose());
    if (options.opponent() != WorldOptions.Opponent.OFF) {
      var start = options.initialPose();
      layout.checkStart(
          "Defender",
          Defender.start(options),
          new Arena.Pose(start.getX(), start.getY(), start.getRotation().getRadians()));
    }
  }

  @Override
  public Supply supply() {
    if (power == null) return new Supply(null, null);
    power.connect();
    return new Supply(power, power::elevator);
  }

  @Override
  public Factory photonCameras() {
    if (options.exercise() == Exercise.OPTICS
        || options.exercise() == Exercise.VISION
        || options.exercise() == Exercise.RAMP) return new VisionTrial(options);
    return Simulation.super.photonCameras();
  }

  Robot.Practice practice() {
    if (!options.world().equals("practice")) return null;
    if (options.course() == null) return CourseProgram.free();
    return CourseProgram.single(options.course(), options.pace());
  }

  @Override
  public String layoutId() {
    return options.layoutId();
  }

  @Override
  public Map<String, String> metadata() {
    return options.metadata();
  }

  @Override
  public DriveAssembly.Setup drive(DriveConfig config, Field field) {
    if (arena == null) return new DriveAssembly.Setup(options.initialPose(), null);
    var chassis = Chassis.of(config, options);
    layout.publish(field);
    Consumer<List<ArenaModel.Sample>> drills = samples -> {};
    if (options.world().equals("practice")) {
      var lap = new CourseRecorder(options.course(), chassis);
      var gate = new GateDrill(chassis, lap::inProgress);
      drills = lap.andThen(gate);
    }
    Defender other = null;
    if (options.opponent() != WorldOptions.Opponent.OFF)
      other = new Defender(arena, Chassis.nominal(config), options);
    var factory =
        ArenaModel.factory(
            arena,
            chassis,
            options.initialPose(),
            drills,
            power,
            other,
            options.exercise() == Exercise.RAMP);
    return new DriveAssembly.Setup(options.initialPose(), factory);
  }
}
