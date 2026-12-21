// 从场地标签、镜头到标签的相对变换和安装位置反推整车位姿。
// 只消费调用方传入的几何和标签集合，不加载赛季场地。
package frc.robot.lib.vision;

import java.util.HashSet;
import java.util.Set;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

public final class AprilTagGeometry {
  private AprilTagGeometry() {}

  public static Pose3d robotPose(
      Pose3d fieldToTag, Transform3d cameraToTag, Transform3d robotToCamera) {
    return fieldToTag.transformBy(cameraToTag.inverse()).transformBy(robotToCamera.inverse());
  }

  /** 同一解中的 ID 必须全都已知且互不重复。 */
  public static boolean validTags(Set<Integer> fieldIds, int[] usedIds) {
    var seen = new HashSet<Integer>();
    for (int id : usedIds) {
      if (!fieldIds.contains(id) || !seen.add(id)) {
        return false;
      }
    }
    return usedIds.length > 0;
  }

  public static boolean isFinite(Pose3d pose) {
    var rotation = pose.getRotation();
    return Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getZ())
        && Double.isFinite(rotation.getX())
        && Double.isFinite(rotation.getY())
        && Double.isFinite(rotation.getZ());
  }
}
