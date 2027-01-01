// 启动时一次解析训练世界、初始摆位和独立扰动。同一份选项用于日志、装配和场景判读。
// 只有明确选择的场景得到相应试验选项。拼写错误或互斥选择在物理世界启动前失败。
package combata.world;

import combata.impact.ImpactCar.Trial;
import frc.robot.field.FieldDefinition;
import java.util.Optional;
import java.util.Properties;
import java.util.Set;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import seasons.SeasonGeometry;

public record WorldOptions(
    Exercise exercise,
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

  static WorldOptions parse(Exercise exercise, Properties properties, FieldDefinition definition) {
    String input = properties.getProperty("frc.sim.input", "scenario");
    boolean supportsField =
        switch (exercise) {
          case MANUAL, FIELD, PATHFIND, THREE_POST -> true;
          case PASSAGE -> definition != FieldDefinition.PRACTICE;
          default -> definition == FieldDefinition.PRACTICE;
        };

    if (!supportsField) {
      throw new IllegalArgumentException("场景与 world 不匹配 " + exercise + " / " + definition.world());
    }

    String condition = readCondition(exercise, properties, definition);
    String battery = properties.getProperty("frc.sim.battery", "agm");

    if (!Set.of("agm", "wpilib").contains(battery)) {
      throw new IllegalArgumentException("未知供电模型 " + battery);
    }
    if (battery.equals("wpilib") && (condition.equals("weak") || condition.equals("partial"))) {
      throw new IllegalArgumentException("WPILib 默认电池没有内阻和电量档位");
    }

    long seed = Long.parseLong(properties.getProperty("frc.sim.seed", "6766"));
    var tires = Tires.parse(properties);

    if (definition != FieldDefinition.PRACTICE) {
      reject(properties, "frameClearanceMm");
    }

    double clearance = number(properties, "frameClearanceMm", "100", "大于轮胎磨损量，单位 mm");

    if (clearance <= tires.wearMm()) {
      throw new IllegalArgumentException("frameClearanceMm 必须大于 wheelWearMm，磨损后车梁不能触地");
    }

    String start = defaultStart(exercise, condition, definition);
    var pose = parsePose(properties.getProperty("frc.sim.pose", start));
    return new WorldOptions(
        exercise, input, definition, pose, seed, condition, battery, tires, clearance);
  }

  private static String readCondition(
      Exercise exercise, Properties properties, FieldDefinition definition) {
    String defaultCondition = "nominal";

    if (exercise == Exercise.RAMP) {
      defaultCondition = "slow";
    }

    String condition = properties.getProperty("frc.sim.condition", defaultCondition);

    var supportedConditions =
        switch (exercise) {
          case PATHFIND -> {
            if (definition != FieldDefinition.PRACTICE) {
              yield Set.of("nominal");
            }
            yield Set.of(
                "nominal",
                "avoid",
                "crossing",
                "push",
                "cancel",
                "settling",
                "pickup",
                "pickup-lost");
          }
          case MANUAL ->
              definition == FieldDefinition.PRACTICE
                  ? Set.of("nominal", "pickup", "pickup-lost")
                  : Set.of("nominal");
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

    if (!supportedConditions.contains(condition)) {
      throw new IllegalArgumentException("未知工况 " + exercise + " / " + condition);
    }
    return condition;
  }

  private static void reject(Properties properties, String key) {
    if (properties.containsKey("frc.sim." + key)) {
      throw new IllegalArgumentException("本场景不支持 -P" + key);
    }
  }

  private static String defaultStart(
      Exercise exercise, String condition, FieldDefinition definition) {
    return switch (exercise) {
      case PASSAGE -> SeasonGeometry.passage(definition.world());
      case FIELD ->
          switch (definition) {
            case PRACTICE -> "-1.691,0.0215,180";
            case CRESCENDO, REBUILT -> "6.2705,0,180";
            case REEFSCAPE -> "6.774,0,180";
          };
      case PATHFIND, THREE_POST ->
          switch (definition) {
            case PRACTICE -> {
              if (exercise == Exercise.THREE_POST || condition.equals("avoid")) {
                yield "7.059,0.0215,180";
              }
              yield "3.259,0.0215,180";
            }
            case CRESCENDO -> "6.0205,.0555,180";
            case REEFSCAPE -> "6.524,-.024,180";
            case REBUILT -> "6.0205,-.0155,180";
          };
      case POWER, ENDURANCE -> "7.009,3.0215,180";
      case OPTICS -> "4.059,0.1215,180";
      case RESPONSE -> "4.259,2.0215,180";
      case GRIP -> "6.859,1.5215,180";
      case CONTACT -> "2.059,0.0215,180";
      case VISION, POWER_CYCLE -> "6.259,3.0215,180";
      case TOUR -> "5.259,0.0215,180";
      case NORTH -> "3.009,-1.7785,180";
      case RAMP ->
          switch (condition) {
            case "push" -> "-1.741,-3.1285,180";
            case "reverse" -> "-7.241,-3.1285,180";
            case "edge" -> "-0.241,-2.4785,180";
            case "over", "around" -> "3.259,0.0215,180";
            default -> "-0.241,-3.1285,180";
          };
      default ->
          switch (definition) {
            case PRACTICE -> "6.259,2.0215,180";
            case CRESCENDO -> "6.2705,2.1055,180";
            case REEFSCAPE -> "6.774,2.026,180";
            case REBUILT -> "6.2705,2.0345,180";
          };
    };
  }

  private static Pose2d parsePose(String text) {
    String[] values = text.split(",", -1);

    if (values.length != 3) {
      throw new IllegalArgumentException("frc.sim.pose 需要 x,y,yawDegrees");
    }

    double x = Double.parseDouble(values[0]);
    double y = Double.parseDouble(values[1]);
    double yawDegrees = Double.parseDouble(values[2]);

    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(yawDegrees)) {
      throw new IllegalArgumentException("初始摆位应为有限数值");
    }

    return new Pose2d(x, y, Rotation2d.fromDegrees(yawDegrees));
  }

  Optional<Trial> impactTrial() {
    if (exercise == Exercise.PATHFIND) {
      return switch (condition) {
        case "avoid" -> Optional.of(Trial.AVOID);
        case "crossing" -> Optional.of(Trial.CROSSING);
        case "push" -> Optional.of(Trial.DIAGONAL);
        default -> Optional.empty();
      };
    }
    if (exercise == Exercise.CONTACT && condition.equals("side")) {
      return Optional.of(Trial.SIDE);
    }
    if (exercise == Exercise.RAMP && condition.equals("push")) {
      return Optional.of(Trial.PUSH);
    }

    return Optional.empty();
  }
}
