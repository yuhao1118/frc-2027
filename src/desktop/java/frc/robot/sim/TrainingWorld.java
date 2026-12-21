// 桌面世界按启动参数一次建场，预先校验完整保险杠，避免 HAL 吞掉开局错误。
// 设备只能在 Robot 核实模式后装配。仿真世界不接收生产估计与驾驶意图。
package frc.robot.sim;

import frc.robot.Robot;
import frc.robot.Simulation;
import frc.robot.opmode.auto.CourseProgram;
import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.subsystems.drive.DriveAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.Map;
import org.frcsim.Arena;
import org.frcsim.course.Course;
import org.wpilib.fields.Field;

public final class TrainingWorld implements Simulation {
  private final WorldOptions options;
  private final Arena arena;
  private final ArenaLayout layout;

  public TrainingWorld(WorldOptions options) {
    this.options = options;
    if (options.world().equals("phoenix")) {
      arena = null;
      layout = null;
      return;
    }
    if (options.course() != null) {
      arena = new Arena(ArenaModel.STEP, (x, y) -> 1);
      layout = new ArenaLayout(Course.LENGTH, Course.WIDTH, arena);
      layout.course(options.course(), options.exercise() == Exercise.COURSE_BLOCKED);
    } else {
      arena = new Arena(ArenaModel.STEP, ArenaLayout::surface);
      layout = new ArenaLayout(16, 8, arena);
      layout.practice(options.exercise() == Exercise.BLOCKED);
    }
    layout.checkStart("Robot", options.initialPose());
  }

  Robot.Practice practice() {
    if (options.course() == null) return null;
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
    var chassis = Chassis.of(config, options.condition());
    layout.publish(field);
    if (options.course() != null) {
      return new DriveAssembly.Setup(
          options.initialPose(), ArenaModel.factory(arena, chassis, options.initialPose()));
    }
    var factory = ArenaModel.factory(arena, chassis, options.initialPose(), new GateDrill(chassis));
    return new DriveAssembly.Setup(options.initialPose(), factory);
  }
}
