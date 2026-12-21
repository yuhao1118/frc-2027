// 把跨年摆场坐标转换成这一版 WPILib 原生布局。机器人和 PhotonVision 使用同一原点。
// 不从官方赛季场地复制标签，以免同号标签被解释成另一组坐标。
package frc.robot.field;

import org.frcsim.course.Course;
import org.frcsim.course.Course.Tag;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

public final class CourseField {
  private CourseField() {}

  public static Field create() {
    var tags =
        Course.TAGS.stream()
            .map(
                tag ->
                    new FieldTag(
                        tag.id(),
                        new Pose3d(tag.x(), tag.y(), Tag.HEIGHT, new Rotation3d(0, 0, tag.yaw()))))
            .toList();
    return new Field(
        Course.VERSION, "training", "course", null, Course.LENGTH, Course.WIDTH, "FRC", tags);
  }
}
