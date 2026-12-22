// 场地坐标的三维点或向量。旋转按航向、俯仰、横滚依次作用在本体坐标轴上。
// 只在物理库里做点乘、叉乘和坐标变换，快照保留不可变的分量。
package org.frcsim;

public record Vector3(double x, double y, double z) {
  static final Vector3 ZERO = new Vector3(0, 0, 0);
  static final Vector3 UP = new Vector3(0, 0, 1);

  Vector3 plus(Vector3 v) {
    return new Vector3(x + v.x, y + v.y, z + v.z);
  }

  Vector3 minus(Vector3 v) {
    return new Vector3(x - v.x, y - v.y, z - v.z);
  }

  Vector3 times(double scale) {
    return new Vector3(x * scale, y * scale, z * scale);
  }

  double dot(Vector3 v) {
    return x * v.x + y * v.y + z * v.z;
  }

  Vector3 cross(Vector3 v) {
    return new Vector3(y * v.z - z * v.y, z * v.x - x * v.z, x * v.y - y * v.x);
  }

  double length() {
    return Math.sqrt(dot(this));
  }

  record Axes(Vector3 front, Vector3 left, Vector3 up) {
    static Axes of(double yaw, double pitch, double roll) {
      double c = Math.cos(yaw);
      double s = Math.sin(yaw);
      double cp = Math.cos(pitch);
      double sp = Math.sin(pitch);
      double cr = Math.cos(roll);
      double sr = Math.sin(roll);
      var front = new Vector3(c * cp, s * cp, -sp);
      var left = new Vector3(c * sp * sr - s * cr, s * sp * sr + c * cr, cp * sr);
      return new Axes(front, left, front.cross(left));
    }

    Vector3 rotate(double x, double y, double z) {
      return front.times(x).plus(left.times(y)).plus(up.times(z));
    }

    Vector3 local(Vector3 point) {
      return new Vector3(front.dot(point), left.dot(point), up.dot(point));
    }
  }
}
