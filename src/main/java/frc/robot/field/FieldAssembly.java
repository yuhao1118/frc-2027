// 开局只记录一次布局身份，回放在视觉和自动预热前恢复。旧日志固定还原当年的 Welded 布局。
// 整车共享同一蓝方 Field，训练时 Choreo 按本场尺寸换边，关闭时恢复原变换。
package frc.robot.field;

import choreo.util.ChoreoAllianceFlipUtil;
import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;

public final class FieldAssembly implements AutoCloseable {
  private static final String LEGACY = "FRC_2026_REBUILT_WELDED";
  private final Field field;
  private final Flipper previous;

  private FieldAssembly(String layout, Field extra) {
    if (extra != null && layout.equals(extra.getName())) {
      field = extra;
      previous = ChoreoAllianceFlipUtil.getFlipper();
      ChoreoAllianceFlipUtil.setFlipper(
          Flipper.rotatedAround(field.getFieldLength(), field.getFieldWidth()));
    } else if (layout.startsWith("sim-")) {
      var season = Season.forLayout(layout);
      field = Field.loadField(season.layout());
      previous = ChoreoAllianceFlipUtil.getFlipper();
      ChoreoAllianceFlipUtil.setFlipper(season.flipper());
    } else {
      if (extra != null && layout.startsWith("practice-"))
        throw new IllegalArgumentException(
            "练习场版本不符，日志为 " + layout + "，当前为 " + extra.getName() + "，请用记录当时的版本回放");
      if (!layout.equals(FieldConstants.LAYOUT.name()) && !layout.equals(LEGACY))
        throw new IllegalArgumentException("未知场地 " + layout);
      field = Field.loadField(Fields.valueOf(layout));
      previous = null;
    }
  }

  public static Field create() {
    return Field.loadField(FieldConstants.LAYOUT);
  }

  public static FieldAssembly start(String layout) {
    return start(layout, null);
  }

  public static FieldAssembly start(String layout, Field extra) {
    var inputs = new Startup(layout);
    Logger.processInputs("Field", inputs);
    return new FieldAssembly(inputs.layout, extra);
  }

  static final class Startup implements LoggableInputs {
    String layout;

    Startup(String layout) {
      this.layout = layout;
    }

    @Override
    public void toLog(LogTable table) {
      table.put("Schema", 1);
      table.put("LayoutId", layout);
    }

    @Override
    public void fromLog(LogTable table) {
      if (table.get("Schema") == null && table.get("LayoutId") == null) {
        layout = LEGACY;
        return;
      }
      layout = table.get("LayoutId", "");
      if (table.get("Schema", 0) != 1 || layout.isBlank())
        throw new IllegalArgumentException("缺失或未知的场地记录版本");
    }
  }

  public Field field() {
    return field;
  }

  @Override
  public void close() {
    if (previous != null) ChoreoAllianceFlipUtil.setFlipper(previous);
  }
}
