// 创建整车共用的 WPILib 场地布局，布局选择只在 field 包维护。
// 场地是必需配置；加载失败直接报告启动错误，不创建缺场地的视觉模块。
package frc.robot.field;

import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;

/** 场地装配：所有运行模式共用同一份蓝方坐标布局。 */
public final class FieldAssembly {
  private FieldAssembly() {}

  public static Field create() {
    var field = Field.loadField(FieldConstants.LAYOUT);
    requireBlueCorner(field);
    return field;
  }

  // 针对当前 2026 焊接场地。场心版沿用同样的场地名、尺寸和标签 ID。
  static void requireBlueCorner(Field field) {
    if (!field.hasTags() || !field.getOrigin().equals(Pose3d.ZERO)) {
      throw new IllegalStateException("当前练习要求带标签、未移动原点的官方布局");
    }
    for (var tag : field.getTags()) {
      var pose = tag.getPose();
      if (!FieldGeometry.contains(field, pose.getX(), pose.getY(), 0)) {
        throw new IllegalStateException("标签 " + tag.getID() + " 超出蓝角坐标范围，请同步迁移布局、视觉和路线");
      }
    }

    // 当前换边为绕场心转半圈，工具间的场地尺寸允许毫米级舍入。
    var opposite = FieldTransforms.forAlliance(Pose2d.ZERO, true);
    if (Math.abs(opposite.getX() - field.getFieldLength()) > .001
        || Math.abs(opposite.getY() - field.getFieldWidth()) > .001
        || !opposite.getRotation().equals(Rotation2d.PI)) {
      throw new IllegalStateException("Choreo 换边与当前 WPILib 蓝角场地不一致");
    }
  }
}
