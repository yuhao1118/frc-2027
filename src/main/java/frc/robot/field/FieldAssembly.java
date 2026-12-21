// 开局只记录一次布局身份，回放在视觉和自动预热前恢复。旧日志固定还原当年的 Welded 布局。
// 整车共享同一蓝方 Field，训练时 Choreo 按本场尺寸换边，关闭时恢复原变换。
package frc.robot.field;

import choreo.util.ChoreoAllianceFlipUtil;
import choreo.util.ChoreoAllianceFlipUtil.Flipper;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

public final class FieldAssembly implements AutoCloseable {
  public static final String PRACTICE = "practice-v1";
  private static final String LEGACY = "FRC_2026_REBUILT_WELDED";
  private final Field field;
  private final Flipper previous;

  private FieldAssembly(String layout, Field extra) {
    if (layout.equals(PRACTICE) || (extra != null && layout.equals(extra.getName()))) {
      if (layout.equals(PRACTICE)) field = practice();
      else field = extra;
      previous = ChoreoAllianceFlipUtil.getFlipper();
      ChoreoAllianceFlipUtil.setFlipper(
          Flipper.rotatedAround(field.getFieldLength(), field.getFieldWidth()));
    } else {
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

  static Field practice() {
    List<FieldTag> tags = new ArrayList<>();
    for (double y : new double[] {1.5, 4, 6.5}) tag(tags, 0, y, 0);
    for (double y : new double[] {1.5, 4, 6.5}) tag(tags, 16, y, Math.PI);
    tag(tags, 7.1, 2.1, Math.PI);
    tag(tags, 7.1, 3.1, Math.PI);
    tag(tags, 8.9, 5.9, 0);
    tag(tags, 8.9, 4.9, 0);
    return new Field(PRACTICE, "training", "practice", null, 16, 8, "FRC", tags);
  }

  private static void tag(List<FieldTag> tags, double x, double y, double yaw) {
    tags.add(new FieldTag(tags.size() + 1, new Pose3d(x, y, 1.3, new Rotation3d(0, 0, yaw))));
  }

  @Override
  public void close() {
    if (previous != null) ChoreoAllianceFlipUtil.setFlipper(previous);
  }
}
