// 宽度有限的双向直坡。沿局部 X 上坡再下坡，Y 方向挤出轮廓。
// 两端竖边、两片直面和中间顶面构成一个凸几何体，接触交给 MuJoCo。
package org.frcsim.physics;

import org.frcsim.physics.MujocoWorld.Pose;

public record Ramp(
    Pose pose, double length, double width, double lip, double height, double angle) {
  public static final int FLOOR = 1;
  public static final int LIP = 2;
  public static final int SLOPE = 4;
  public static final int CREST = 8;
  public static final int SIDE = 16;

  public Ramp {
    if (!(length > 0
            && width > 0
            && angle > 0
            && angle < Math.PI / 2
            && lip >= 0
            && lip < height
            && height <= lip + length / 2 * Math.tan(angle))
        || !Double.isFinite(length + width + height)) {
      throw new IllegalArgumentException("坡面尺寸无效，检查坡长、坡宽、坡口、顶高和坡角");
    }
  }

  public double halfCrest() {
    return Math.max(0, length / 2 - (height - lip) / Math.tan(angle));
  }

  int faces(Vector3 p) {
    double c = Math.cos(pose.yaw());
    double s = Math.sin(pose.yaw());
    double x = p.x() - pose.x();
    double y = p.y() - pose.y();
    double axial = Math.abs(c * x + s * y);
    int result = 0;

    // 接触点在棱边附近时可能同时属于两个面。保留所有命中的位，不能按互斥分支选一个。
    if (Math.abs(c * y - s * x) >= width / 2 - .002) {
      result |= SIDE;
    }

    if (axial >= length / 2 - .002) {
      result |= LIP;
    }

    if (axial <= halfCrest() + .002) {
      result |= CREST;
    }

    if (axial >= halfCrest() - .002 && p.z() >= lip - .002) {
      result |= SLOPE;
    }

    return result;
  }
}
