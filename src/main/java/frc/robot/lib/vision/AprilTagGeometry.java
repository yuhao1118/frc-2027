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

  /** 四个像素角点按顺序围成凸四边形，顺时针和逆时针都可以。 */
  public static boolean formsQuadrilateral(double[][] corners) {
    if (corners == null || corners.length != 4) {
      return false;
    }

    for (var point : corners) {
      if (point == null || point.length != 2) {
        return false;
      }
    }

    // 每次拐弯应朝同一方向。排除非有限坐标、重合、共线和自交。
    double direction = 0;

    for (int i = 0; i < 4; i++) {
      var a = corners[i];
      var b = corners[(i + 1) % 4];
      var c = corners[(i + 2) % 4];
      double cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);

      if (!Double.isFinite(cross) || cross == 0 || (i > 0 && Math.signum(cross) != direction)) {
        return false;
      }

      direction = Math.signum(cross);
    }

    return true;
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
