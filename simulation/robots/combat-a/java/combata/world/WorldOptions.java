// 启动时一次解析训练世界、初始摆位和独立扰动。同一份选项用于日志、装配和场景判读。
// 只有明确选择的场景得到相应试验选项。拼写错误或互斥选择在物理世界启动前失败。
package combata.world;

import combata.impact.ImpactCar.Trial;
import frc.robot.RobotVariant;
import frc.robot.field.FieldDefinition;
import java.util.Optional;
import java.util.Properties;
import java.util.Set;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public record WorldOptions(
    Exercise exercise,
    RobotVariant variant,
    String input,
    FieldDefinition definition,
    Pose2d initialPose,
    long seed,
    String condition,
    String battery,
    Tires tires,
    double frameClearanceMm) {
  /** 新轮半径减去磨损量得到实际半径。倍率只作用于轮地摩擦。 */
  public record Tires(double grip, double wearMm) {
    static Tires parse(Properties properties) {
      double grip = number(properties, "wheelGrip", "1", "(0, 1]");
      double wear = number(properties, "wheelWearMm", "0", "[0, 5] mm");

      if (grip <= 0 || grip > 1) {
        throw new IllegalArgumentException("wheelGrip 应在 (0, 1]");
      }
      if (wear < 0 || wear > 5) {
        throw new IllegalArgumentException("wheelWearMm 应在 [0, 5] mm");
      }

      return new Tires(grip, wear);
    }
  }

  private static double number(Properties properties, String name, String fallback, String range) {
    String value = properties.getProperty("frc.sim." + name, fallback);

    try {
      double parsed = Double.parseDouble(value);

      if (Double.isFinite(parsed)) {
        return parsed;
      }
    } catch (NumberFormatException ignored) {
      // 非数值和非有限值都在这个入口给出可用范围。
    }

    throw new IllegalArgumentException("-P" + name + " 需要有限数 " + range + "，收到 " + value);
  }

  public enum Exercise {
    MANUAL,
    SUBZERO_LOAD,
    SUBZERO_HANDOFF,
    SUBZERO_VISION,
    SUBZERO_ENDURANCE,
    SUBZERO_IMPACT,
    STANDARD,
    ENDURANCE,
    RESPONSE,
    GRIP,
    FIELD,
    PASSAGE,
    PATHFIND,
    CONTACT,
    TOUR,
    NORTH,
    RAMP,
    POWER,
    OPTICS,
    VISION,
    POWER_CYCLE,
    THREE_POST
  }

  public static WorldOptions read(Exercise exercise) {
    return parse(exercise, System.getProperties(), FieldDefinition.selected());
  }

  public static WorldOptions read(Exercise exercise, RobotVariant variant) {
    return parse(exercise, System.getProperties(), FieldDefinition.selected(), variant);
  }

  static WorldOptions parse(Exercise exercise, Properties properties, FieldDefinition definition) {
    var variant =
        RobotVariant.parse(properties.getProperty("frc.sim.robot", RobotVariant.STANDARD.id()));
    return parse(exercise, properties, definition, variant);
  }

  private static WorldOptions parse(
      Exercise exercise, Properties properties, FieldDefinition definition, RobotVariant variant) {
    boolean subzero = variant == RobotVariant.SUBZERO;

    if (subzero && !definition.world().equals("2025")) {
      throw new IllegalArgumentException("subzero-2025 需要 -Pworld=2025");
    }

    String input = properties.getProperty("frc.sim.input", "scenario");
    boolean allowed =
        switch (exercise) {
          case MANUAL -> true;
          case FIELD, PATHFIND, THREE_POST -> !subzero;
          case PASSAGE -> !subzero && !definition.practice();
          case SUBZERO_LOAD, SUBZERO_HANDOFF, SUBZERO_VISION, SUBZERO_ENDURANCE, SUBZERO_IMPACT ->
              subzero;
          default -> definition.practice();
        };

    if (!allowed) {
      throw new IllegalArgumentException(
          "场景与车型或场地不匹配 " + exercise + " / " + variant.id() + " / " + definition.world());
    }

    String defaultCondition = "nominal";

    if (exercise == Exercise.RAMP) {
      defaultCondition = "slow";
    }

    String condition = properties.getProperty("frc.sim.condition", defaultCondition);

    var conditions =
        switch (exercise) {
          case GRIP -> Set.of("nominal", "heavy");
          case RAMP ->
              Set.of(
                  "slow",
                  "fast",
                  "reverse",
                  "edge",
                  "brake",
                  "disable",
                  "push",
                  "over",
                  "around",
                  "clearance");
          case CONTACT -> Set.of("nominal", "side", "still");
          case POWER -> Set.of("nominal", "weak", "partial");
          case OPTICS -> Set.of("nominal", "offset", "blind", "jitter");
          case VISION -> Set.of("nominal", "offset", "reverse");
          default -> {
            reject(properties, "condition");
            yield Set.of("nominal");
          }
        };

    if (!conditions.contains(condition)) {
      throw new IllegalArgumentException("未知工况 " + exercise + " / " + condition);
    }

    String battery = properties.getProperty("frc.sim.battery", "agm");

    if (!Set.of("agm", "wpilib").contains(battery)) {
      throw new IllegalArgumentException("未知供电模型 " + battery);
    }
    if (battery.equals("wpilib") && (condition.equals("weak") || condition.equals("partial"))) {
      throw new IllegalArgumentException("WPILib 默认电池没有内阻和电量档位");
    }

    long seed = Long.parseLong(properties.getProperty("frc.sim.seed", "6766"));
    var tires = Tires.parse(properties);

    if (!definition.practice()) {
      reject(properties, "frameClearanceMm");
    }

    double clearance = number(properties, "frameClearanceMm", "100", "大于轮胎磨损量，单位 mm");

    if (clearance <= tires.wearMm()) {
      throw new IllegalArgumentException("frameClearanceMm 必须大于 wheelWearMm，磨损后车梁不能触地");
    }

    String start = WorldAssembly.defaultStart(exercise, condition, definition);
    var pose = placement(properties.getProperty("frc.sim.pose", start));
    return new WorldOptions(
        exercise, variant, input, definition, pose, seed, condition, battery, tires, clearance);
  }

  private static void reject(Properties properties, String key) {
    if (properties.containsKey("frc.sim." + key)) {
      throw new IllegalArgumentException("本场景不支持 -P" + key);
    }
  }

  private static Pose2d placement(String text) {
    String[] values = text.split(",", -1);

    if (values.length != 3) {
      throw new IllegalArgumentException("frc.sim.pose 需要 x,y,yawDegrees");
    }

    double x = Double.parseDouble(values[0]);
    double y = Double.parseDouble(values[1]);
    double yaw = Double.parseDouble(values[2]);

    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(yaw)) {
      throw new IllegalArgumentException("初始摆位应为有限数值");
    }

    return new Pose2d(x, y, Rotation2d.fromDegrees(yaw));
  }

  Optional<Trial> impactTrial() {
    if (exercise == Exercise.SUBZERO_IMPACT
        || (exercise == Exercise.CONTACT && condition.equals("side"))) {
      return Optional.of(Trial.SIDE);
    }
    if (exercise == Exercise.RAMP && condition.equals("push")) {
      return Optional.of(Trial.PUSH);
    }

    return Optional.empty();
  }
}
