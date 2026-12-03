// 创建整车共用的 WPILib 场地布局，布局选择只在 field 包维护。
// 场地是必需配置；加载失败直接报告启动错误，不创建缺场地的视觉模块。
package frc.robot.field;

import org.wpilib.fields.Field;

/** 场地装配：所有运行模式共用同一份蓝方坐标布局。 */
public final class FieldAssembly {
  private FieldAssembly() {}

  public static Field create() {
    return Field.loadField(FieldConstants.LAYOUT);
  }
}
