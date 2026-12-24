// 开局只记录一次布局身份，回放在视觉和自动预热前恢复。无布局键的历史日志沿用 Welded。
// SIM 只接受公开布局标识，实车只认包内资源。Choreo 按本场尺寸换边，关闭时恢复原变换。
package frc.robot.field;

import choreo.util.ChoreoAllianceFlipUtil;
import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import frc.robot.Constants.Mode;
import java.io.IOException;
import java.io.UncheckedIOException;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;

public final class FieldAssembly implements AutoCloseable {
  public static final String PRACTICE = "practice-v3";
  private static final String RESOURCE = "/fields/" + PRACTICE + ".json";
  private static final String LEGACY = "FRC_2026_REBUILT_WELDED";
  private final Field field;
  private final Flipper previous;
  private final int schema;
  private final String layout;

  private FieldAssembly(Startup startup) {
    schema = startup.schema;
    layout = startup.layout;
    if (layout.equals(PRACTICE)) {
      field = practiceField();
      previous = ChoreoAllianceFlipUtil.getFlipper();
      ChoreoAllianceFlipUtil.setFlipper(
          Flipper.rotatedAround(field.getFieldLength(), field.getFieldWidth()));
    } else if (layout.startsWith("sim-")) {
      var season = Season.forLayout(layout);
      field = Field.loadField(season.layout());
      previous = ChoreoAllianceFlipUtil.getFlipper();
      ChoreoAllianceFlipUtil.setFlipper(season.flipper());
    } else {
      if (layout.startsWith("practice-"))
        throw new IllegalArgumentException(
            "练习场版本不符，日志为 " + layout + "，当前为 " + PRACTICE + "，请用记录当时的版本回放");
      if (!layout.equals(FieldConstants.LAYOUT.name()) && !layout.equals(LEGACY))
        throw new IllegalArgumentException("未知场地 " + layout);
      field = Field.loadField(Fields.valueOf(layout));
      previous = null;
    }
  }

  public static Field create() {
    return Field.loadField(FieldConstants.LAYOUT);
  }

  public static Field practiceField() {
    try {
      var field = Field.loadFromResource(RESOURCE);
      if (!PRACTICE.equals(field.getName())) throw new IllegalArgumentException("练习场标识与资源不符");
      return field;
    } catch (IOException error) {
      throw new UncheckedIOException("无法读取 " + RESOURCE, error);
    }
  }

  public static FieldAssembly start(Mode mode) {
    String layout = FieldConstants.LAYOUT.name();
    if (mode == Mode.SIM) {
      String name = System.getProperty("frc.field", "practice");
      layout = PRACTICE;
      if (!name.equals("practice")) layout = Season.forWorld(name).id();
    } else if (mode != Mode.REPLAY && FieldAssembly.class.getResource(RESOURCE) != null) {
      layout = PRACTICE;
    }
    return start(layout);
  }

  static FieldAssembly start(String layout) {
    var inputs = new Startup(layout);
    Logger.processInputs("Field", inputs);
    return new FieldAssembly(inputs);
  }

  static final class Startup implements LoggableInputs {
    int schema = 2;
    String layout;

    Startup(String layout) {
      this.layout = layout;
    }

    @Override
    public void toLog(LogTable table) {
      table.put("Schema", schema);
      table.put("LayoutId", layout);
    }

    @Override
    public void fromLog(LogTable table) {
      if (table.get("Schema") == null && table.get("LayoutId") == null) {
        schema = 0;
        layout = LEGACY;
        return;
      }
      schema = table.get("Schema", 0);
      layout = table.get("LayoutId", "");
      if ((schema != 1 && schema != 2) || layout.isBlank())
        throw new IllegalArgumentException("缺失或未知的场地记录版本");
    }
  }

  public String layoutId() {
    return layout;
  }

  boolean supportsNavigation() {
    return schema == 2 && (layout.equals(PRACTICE) || layout.startsWith("sim-"));
  }

  public boolean legacyPractice() {
    return schema == 1 && PRACTICE.equals(field.getName());
  }

  public Field field() {
    return field;
  }

  @Override
  public void close() {
    if (previous != null) ChoreoAllianceFlipUtil.setFlipper(previous);
  }
}
