// 桌面车型只在装配前选择。场地不能隐式换车，实车继续按队号装配。
// 记录装配身份供回放恢复同一套机构、相机和操作布局。
package frc.robot;

import frc.robot.Constants.Mode;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.fields.Field;

public enum RobotVariant {
  STANDARD("combat-a"),
  SUBZERO("subzero-2025");

  private final String id;

  RobotVariant(String id) {
    this.id = id;
  }

  public String id() {
    return id;
  }

  public static RobotVariant parse(String id) {
    for (var variant : values()) {
      if (variant.id.equals(id)) {
        return variant;
      }
    }

    throw new IllegalArgumentException("未知桌面车型 " + id);
  }

  static RobotVariant start(Mode mode, Field field) {
    String option = System.getProperty("frc.sim.robot");

    if (option != null && mode != Mode.SIM) {
      throw new IllegalArgumentException("仅桌面 SIM 可指定 simRobot");
    }

    if (mode != Mode.SIM && mode != Mode.REPLAY) {
      return STANDARD;
    }

    var inputs = new Startup();

    if (option != null) {
      inputs.variant = parse(option);
    }

    Logger.processInputs("Robot/Variant", inputs);

    // 场地已由 FieldAssembly 校验，回放使用本次日志中的场地。
    if (inputs.variant == SUBZERO && !"2025".equals(field.season)) {
      throw new IllegalArgumentException("subzero-2025 需要 -Pworld=2025");
    }

    return inputs.variant;
  }

  // 无车型键的历史主线按默认装配，旧三机构日志不能套用主线的场地和按键。
  static final class Startup implements LoggableInputs {
    RobotVariant variant = STANDARD;

    @Override
    public void toLog(LogTable table) {
      table.put("Schema", 1);
      table.put("Id", variant.id);
    }

    @Override
    public void fromLog(LogTable table) {
      if (table.get("Schema") == null && table.get("Id") == null) {
        var keys = table.getAll(false).keySet();
        if (keys.stream()
            .anyMatch(k -> k.startsWith("/Arm/Inputs/") || k.startsWith("/Intake/Inputs/"))) {
          throw new IllegalArgumentException("旧三机构日志缺少车型，请用记录当时的版本回放");
        }

        variant = STANDARD;
        return;
      }

      if (table.get("Schema", 0) != 1) {
        throw new IllegalArgumentException("车型记录版本不匹配");
      }

      variant = parse(table.get("Id", ""));
    }
  }
}
