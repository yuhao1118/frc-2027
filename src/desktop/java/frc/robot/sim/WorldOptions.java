// 启动时一次解析训练世界、初始摆位和独立扰动。同一份选项用于日志、装配和场景判读。
// 只有明确选择的场景得到相应试验选项。拼写错误或互斥选择在 HAL 启动前失败。
package frc.robot.sim;

import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldConstants;
import frc.robot.subsystems.drive.DriveAssembly;
import java.util.List;
import java.util.Map;
import java.util.Properties;
import java.util.Set;
import org.wpilib.math.geometry.Pose2d;

public record WorldOptions(
    Exercise exercise,
    String input,
    String world,
    Pose2d initialPose,
    long seed,
    String condition) {
  public enum Exercise {
    MANUAL,
    LEGACY,
    DRIVE,
    GRIP,
    FIELD,
    CONTACT,
    STRAIGHT,
    BLOCKED,
    RESTART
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
    if (exercise == Exercise.GRIP) {
      if (!Set.of("nominal", "heavy", "slick", "worn").contains(condition))
        throw new IllegalArgumentException("未知抓地试验 " + condition);
    } else reject(properties, "condition");
    for (String key : List.of("trial", "battery", "pace", "course", "loadTiming"))
      reject(properties, key);
    if (!properties.getProperty("frc.sim.defender", "off").equals("off"))
      throw new IllegalArgumentException("此场景不支持防守车");
    long seed = Long.parseLong(properties.getProperty("frc.sim.seed", "6766"));
    String start =
        switch (exercise) {
          case GRIP -> "1.4,2.5,0";
          case CONTACT -> "5.1,2.5,0";
          case FIELD -> "2,4,0";
          default -> "2,2,0";
        };
    if (exercise == Exercise.MANUAL && world.equals("phoenix")) start = "0,0,0";
    var pose = DriveAssembly.placement(properties.getProperty("frc.sim.pose", start));
    return new WorldOptions(exercise, input, world, pose, seed, condition);
  }

  private static void reject(Properties properties, String key) {
    if (properties.containsKey("frc.sim." + key))
      throw new IllegalArgumentException("本场景不支持 -P" + key);
  }

  public String layoutId() {
    if (world.equals("phoenix")) return FieldConstants.LAYOUT.name();
    return FieldAssembly.PRACTICE;
  }

  public Map<String, String> metadata() {
    String model = "frcsim-1/dyn4j-5.0.2";
    String reset = "estimate-only";
    if (world.equals("phoenix")) {
      model = "Phoenix/SimSwerveDrivetrain";
      reset = "reposition";
    }
    return Map.of(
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
        "DriveConfig CombatA + training assumptions v1");
  }
}
