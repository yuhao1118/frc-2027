// 启动时一次解析训练世界、初始摆位和独立扰动。同一份选项用于日志、装配和场景判读。
// 只有明确选择的场景得到相应试验选项。拼写错误或互斥选择在 HAL 启动前失败。
package frc.robot.sim;

import frc.robot.field.FieldConstants;
import frc.robot.subsystems.drive.DriveAssembly;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Properties;
import java.util.Set;
import org.frcsim.course.Course;
import org.wpilib.math.geometry.Pose2d;

public record WorldOptions(
    Exercise exercise,
    String input,
    String world,
    Pose2d initialPose,
    long seed,
    String condition,
    Course course,
    String pace) {
  public enum Exercise {
    MANUAL,
    LEGACY,
    DRIVE,
    GRIP,
    FIELD,
    CONTACT,
    TOUR,
    OBSTACLE,
    STRAIGHT,
    BLOCKED,
    RESTART,
    COURSE_AUTO,
    COURSE_CANCEL,
    COURSE_BLOCKED,
    COURSE_SELECT,
    COURSE_DRIVE;

    public boolean course() {
      return this == COURSE_AUTO
          || this == COURSE_CANCEL
          || this == COURSE_BLOCKED
          || this == COURSE_SELECT
          || this == COURSE_DRIVE;
    }
  }

  public static WorldOptions read(Exercise exercise) {
    return parse(exercise, System.getProperties());
  }

  static WorldOptions parse(Exercise exercise, Properties properties) {
    String input = properties.getProperty("frc.sim.input", "scenario");
    String expected = "practice";
    if (exercise == Exercise.LEGACY) expected = "phoenix";
    String world = properties.getProperty("frc.sim.world", expected);
    if (!Set.of("phoenix", "practice").contains(world)
        || exercise != Exercise.MANUAL && !world.equals(expected))
      throw new IllegalArgumentException("场景与 simWorld 不匹配 " + exercise + " / " + world);
    String condition = properties.getProperty("frc.sim.condition", "nominal");
    if (exercise == Exercise.GRIP || exercise == Exercise.COURSE_AUTO) {
      if (!Set.of("nominal", "heavy", "slick", "worn").contains(condition))
        throw new IllegalArgumentException("未知抓地试验 " + condition);
    } else reject(properties, "condition");
    for (String key : List.of("trial", "battery", "loadTiming")) reject(properties, key);
    if (!properties.getProperty("frc.sim.defender", "off").equals("off"))
      throw new IllegalArgumentException("此场景不支持防守车");
    long seed = Long.parseLong(properties.getProperty("frc.sim.seed", "6766"));
    String start =
        switch (exercise) {
          case GRIP -> "1.4,2.5,0";
          case CONTACT -> "5.1,2.5,0";
          case FIELD, OBSTACLE, TOUR -> "2,4,0";
          default -> "2,2,0";
        };
    if (exercise == Exercise.MANUAL && world.equals("phoenix")) start = "0,0,0";
    Course course = null;
    String pace = "";
    boolean chosen = properties.containsKey("frc.sim.course");
    if (exercise.course() || exercise == Exercise.MANUAL && chosen && world.equals("practice")) {
      course = Course.named(properties.getProperty("frc.sim.course"));
      pace = properties.getProperty("frc.sim.pace", "standard");
      if (!Set.of("standard", "open").contains(pace))
        throw new IllegalArgumentException("无效档位 " + pace);
      if (exercise == Exercise.COURSE_CANCEL && course != Course.DOUBLE_EIGHT)
        throw new IllegalArgumentException("取消试验指定连环双 8");
      if (exercise == Exercise.COURSE_BLOCKED && course != Course.SPRINT)
        throw new IllegalArgumentException("阻挡试验指定折返");
      start = course.start().x + "," + course.start().y + ",0";
    } else {
      reject(properties, "course");
      reject(properties, "pace");
    }
    var pose = DriveAssembly.placement(properties.getProperty("frc.sim.pose", start));
    return new WorldOptions(exercise, input, world, pose, seed, condition, course, pace);
  }

  private static void reject(Properties properties, String key) {
    if (properties.containsKey("frc.sim." + key))
      throw new IllegalArgumentException("本场景不支持 -P" + key);
  }

  public String layoutId() {
    if (world.equals("phoenix")) return FieldConstants.LAYOUT.name();
    return Course.VERSION;
  }

  public Map<String, String> metadata() {
    String model = "frcsim-1/dyn4j-5.0.2";
    String reset = "estimate-only";
    if (world.equals("phoenix")) {
      model = "Phoenix/SimSwerveDrivetrain";
      reset = "reposition";
    }
    var values =
        new HashMap<>(
            Map.of(
                "SimModel",
                model,
                "SimLayout",
                layoutId(),
                "SimWorld",
                world,
                "SimInput",
                input,
                "SimStart",
                initialPose.getX()
                    + ","
                    + initialPose.getY()
                    + ","
                    + initialPose.getRotation().getDegrees(),
                "SimExercise",
                exercise.name(),
                "SimSeed",
                Long.toString(seed),
                "SimReset",
                reset,
                "SimCondition",
                condition,
                "SimParameters",
                "DriveConfig CombatA + training assumptions v1"));
    if (course != null) {
      values.put("SimCourse", course.id());
      values.put("SimPace", pace);
    }
    return Map.copyOf(values);
  }
}
