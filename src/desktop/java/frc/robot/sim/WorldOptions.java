// 启动时一次解析训练世界、初始摆位和独立扰动。同一份选项用于日志、装配和场景判读。
// 只有明确选择的场景得到相应试验选项。拼写错误或互斥选择在 HAL 启动前失败。
package frc.robot.sim;

import frc.robot.field.FieldConstants;
import frc.robot.field.Season;
import frc.robot.subsystems.drive.DriveAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.HashMap;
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
    String battery,
    String loadTiming,
    String trial,
    Opponent opponent,
    Course course,
    String pace,
    Tires tires,
    double frameClearanceMm) {
  /** 新轮半径减去磨损量得到实际半径。倍率只作用于轮地摩擦。 */
  public record Tires(double grip, double wearMm) {
    public static final Tires NEW = new Tires(1, 0);

    static Tires parse(Properties properties, String world, String condition) {
      if (world.equals("phoenix")) {
        reject(properties, "wheelGrip");
        reject(properties, "wheelWearMm");
        return NEW;
      }
      if (condition.equals("slick") || condition.equals("worn")) {
        for (String key : Set.of("wheelGrip", "wheelWearMm"))
          if (properties.containsKey("frc.sim." + key))
            throw new IllegalArgumentException("-Pcondition=" + condition + " 不能同时指定 -P" + key);
        if (condition.equals("slick")) return new Tires(.5, 0);
        return new Tires(1, DriveConfig.combatA().drive().wheelRadiusMeters() * 1000 * .02);
      }
      double grip = number(properties, "wheelGrip", "1", "(0, 1]");
      double wear = number(properties, "wheelWearMm", "0", "[0, 5] mm");
      if (grip <= 0 || grip > 1) throw new IllegalArgumentException("wheelGrip 应在 (0, 1]");
      if (wear < 0 || wear > 5) throw new IllegalArgumentException("wheelWearMm 应在 [0, 5] mm");
      return new Tires(grip, wear);
    }
  }

  private static double number(Properties properties, String name, String fallback, String range) {
    String value = properties.getProperty("frc.sim." + name, fallback);
    try {
      double parsed = Double.parseDouble(value);
      if (Double.isFinite(parsed)) return parsed;
    } catch (NumberFormatException ignored) {
      // 非数值和非有限值都在这个入口给出可用范围。
    }
    throw new IllegalArgumentException("-P" + name + " 需要有限数 " + range + "，收到 " + value);
  }

  public enum Opponent {
    OFF,
    GUARD,
    PRESS,
    FIXED
  }

  public enum Exercise {
    MANUAL,
    LEGACY,
    DRIVE,
    GRIP,
    FIELD,
    PASSAGE,
    CONTACT,
    DEFENSE,
    TOUR,
    NORTH,
    RAMP,
    POWER,
    OPTICS,
    VISION,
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
    boolean historical = !world.equals("phoenix") && !world.equals("practice");
    if (historical) Season.forWorld(world);
    boolean allowed =
        switch (exercise) {
          case MANUAL -> true;
          case FIELD, DEFENSE -> !world.equals("phoenix");
          case PASSAGE -> historical;
          default -> world.equals(expected);
        };
    if (!allowed)
      throw new IllegalArgumentException("场景与 simWorld 不匹配 " + exercise + " / " + world);
    String defaultCondition = "nominal";
    if (exercise == Exercise.RAMP) defaultCondition = "slow";
    String condition = properties.getProperty("frc.sim.condition", defaultCondition);
    if (exercise == Exercise.GRIP || exercise == Exercise.COURSE_AUTO) {
      boolean weakBattery = exercise == Exercise.COURSE_AUTO && condition.equals("weak");
      if (!weakBattery && !Set.of("nominal", "heavy", "slick", "worn").contains(condition))
        throw new IllegalArgumentException("未知抓地试验 " + condition);
    } else if (exercise == Exercise.RAMP) {
      if (!Set.of(
              "slow", "fast", "reverse", "edge", "brake", "disable", "over", "around", "clearance")
          .contains(condition)) throw new IllegalArgumentException("未知直坡动作 " + condition);
    } else if (exercise == Exercise.CONTACT) {
      if (!Set.of("nominal", "side", "still").contains(condition))
        throw new IllegalArgumentException("未知接触对照 " + condition);
    } else if (exercise == Exercise.DEFENSE) {
      if (!Set.of("nominal", "north", "south").contains(condition))
        throw new IllegalArgumentException("未知防守对照 " + condition);
    } else if (exercise == Exercise.POWER) {
      if (!Set.of("nominal", "weak", "partial").contains(condition))
        throw new IllegalArgumentException("未知电池工况 " + condition);
    } else if (exercise == Exercise.OPTICS) {
      if (!Set.of("nominal", "offset", "blind", "jitter").contains(condition))
        throw new IllegalArgumentException("未知镜头工况 " + condition);
    } else if (exercise == Exercise.VISION) {
      if (!Set.of("nominal", "offset", "reverse").contains(condition))
        throw new IllegalArgumentException("未知安装工况 " + condition);
    } else reject(properties, "condition");
    String battery = properties.getProperty("frc.sim.battery", "agm");
    if (world.equals("phoenix")) {
      reject(properties, "battery");
      battery = "telemetry";
    } else if (!Set.of("agm", "wpilib").contains(battery))
      throw new IllegalArgumentException("未知供电模型 " + battery);
    if (battery.equals("wpilib") && (condition.equals("weak") || condition.equals("partial")))
      throw new IllegalArgumentException("WPILib 默认电池没有内阻和电量档位");
    String timing = properties.getProperty("frc.sim.loadTiming", "together");
    if (exercise != Exercise.POWER) reject(properties, "loadTiming");
    if (!Set.of("together", "stagger").contains(timing))
      throw new IllegalArgumentException("无效负载时序 " + timing);
    String trial = properties.getProperty("frc.sim.trial", "base");
    if (exercise != Exercise.VISION) reject(properties, "trial");
    if (!Set.of("base", "low", "high").contains(trial))
      throw new IllegalArgumentException("未知视觉候选 " + trial);
    Opponent opponent =
        switch (properties.getProperty("frc.sim.defender", "off")) {
          case "off" -> Opponent.OFF;
          case "guard" -> Opponent.GUARD;
          case "press" -> Opponent.PRESS;
          default -> throw new IllegalArgumentException("defender 只支持 off、guard、press");
        };
    if (opponent != Opponent.OFF
        && (world.equals("phoenix")
            || properties.containsKey("frc.sim.course")
            || (exercise != Exercise.MANUAL && exercise != Exercise.DEFENSE)))
      throw new IllegalArgumentException("此场景不支持防守车");
    if (exercise == Exercise.CONTACT && condition.equals("side")) opponent = Opponent.FIXED;
    if (exercise == Exercise.DEFENSE
        && (historical || !condition.equals("nominal"))
        && opponent != Opponent.GUARD)
      throw new IllegalArgumentException("历史场地与假动作对照需指定 -Pdefender=guard");
    long seed = Long.parseLong(properties.getProperty("frc.sim.seed", "6766"));
    String start =
        switch (exercise) {
          case POWER -> "1.25,1,0";
          case OPTICS -> "4.2,3.9,0";
          case GRIP -> "1.4,2.5,0";
          case CONTACT -> "6.2,4,0";
          case DEFENSE -> "5,4,0";
          case FIELD -> "9.95,4,0";
          case OBSTACLE -> "5,4,0";
          case TOUR -> "3,4,0";
          case NORTH -> "5.25,5.90,0";
          case RAMP ->
              switch (condition) {
                case "reverse" -> "15.50,7.15,0";
                case "edge" -> "8.50,6.50,0";
                case "over", "around" -> "5,4,0";
                default -> "8.50,7.15,0";
              };
          default -> "2,2,0";
        };
    if (exercise == Exercise.MANUAL && world.equals("phoenix")) start = "0,0,0";
    if (historical) start = SeasonGeometry.start(Season.forWorld(world), exercise);
    if (exercise == Exercise.DEFENSE && (historical || !condition.equals("nominal"))) {
      var home = DefenseZone.forWorld(world).home();
      start = (home.getX() - 1.65) + "," + home.getY() + ",0";
      if (!historical) start = "6.8,4,0";
    }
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
    var tires = Tires.parse(properties, world, condition);
    if (!world.equals("practice")) reject(properties, "frameClearanceMm");
    double clearance = number(properties, "frameClearanceMm", "100", "大于轮胎磨损量，单位 mm");
    if (clearance <= tires.wearMm())
      throw new IllegalArgumentException("frameClearanceMm 必须大于 wheelWearMm，磨损后车梁不能触地");
    var pose = DriveAssembly.placement(properties.getProperty("frc.sim.pose", start));
    return new WorldOptions(
        exercise, input, world, pose, seed, condition, battery, timing, trial, opponent, course,
        pace, tires, clearance);
  }

  private static void reject(Properties properties, String key) {
    if (properties.containsKey("frc.sim." + key))
      throw new IllegalArgumentException("本场景不支持 -P" + key);
  }

  public String layoutId() {
    if (world.equals("phoenix")) return FieldConstants.LAYOUT.name();
    if (world.equals("practice")) return Course.VERSION;
    return Season.forWorld(world).id();
  }

  public Map<String, String> metadata() {
    String model = "frcsim-2/dyn4j-5.0.2";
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
    if (!world.equals("phoenix")) {
      values.put("SimWheelGrip", Double.toString(tires.grip()));
      values.put("SimWheelWearMm", Double.toString(tires.wearMm()));
      values.put("SimTerrain", "flat");
      values.put("SimParameters", "DriveConfig CombatA + training assumptions v3");
      values.put("SimUnderbody", "MK5n-L-v1 h=0.20m friction=0.20");
      if (world.equals("practice")) {
        values.put("SimTerrain", "practice-straight-bump-1");
        values.put("SimFrameClearanceMm", Double.toString(frameClearanceMm));
      }
    }
    values.put("SimBattery", battery);
    values.put("SimDefender", opponent.name());
    if (exercise == Exercise.POWER) values.put("SimLoadTiming", loadTiming);
    if (exercise == Exercise.VISION) values.put("SimTrial", trial);
    if (exercise == Exercise.VISION || exercise == Exercise.OPTICS)
      values.put("SimOptics", "PhotonVision / VisionConfig CombatA + VisionTrial");
    if (course != null) {
      values.put("SimCourse", course.id());
      values.put("SimPace", pace);
    }
    return Map.copyOf(values);
  }
}
