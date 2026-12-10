// 创建整车共用的 WPILib 场地布局，布局选择只在 field 包维护。
// 场地是必需配置；加载失败直接报告启动错误，不创建缺场地的视觉模块。
// Choreo 的联盟换边尺寸随这里加载的布局设置。
package frc.robot.field;

import choreo.util.ChoreoAllianceFlipUtil;
import org.wpilib.fields.Field;

/** 场地装配：所有运行模式共用同一份蓝方坐标布局。 */
public final class FieldAssembly {
  private FieldAssembly() {}

  public static Field create() {
    var field = Field.loadField(FieldConstants.LAYOUT);
    // Choreo 内置的是 2026 场地尺寸，与这里加载的 2025 布局不同；换边尺寸取自实际加载的布局。
    ChoreoAllianceFlipUtil.setFlipper(
        ChoreoAllianceFlipUtil.Flipper.rotatedAround(
            field.getFieldLength(), field.getFieldWidth()));
    return field;
  }
}
