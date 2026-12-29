// 用于物理快照的三维量。点和速度默认使用场地坐标系。
// 不依赖 WPILib，换用其他机器人程序时仍可读取同一份数据。
package org.frcsim.physics;

import java.nio.DoubleBuffer;

public record Vector3(double x, double y, double z) {
  public static final Vector3 ZERO = new Vector3(0, 0, 0);

  public Vector3 {
    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) {
      throw new IllegalArgumentException("非有限的空间量");
    }
  }

  public Vector3 plus(Vector3 other) {
    return new Vector3(x + other.x, y + other.y, z + other.z);
  }

  public Vector3 times(double k) {
    return new Vector3(x * k, y * k, z * k);
  }

  double dot(Vector3 other) {
    return x * other.x + y * other.y + z * other.z;
  }

  String values() {
    return x + " " + y + " " + z;
  }

  static Vector3 at(DoubleBuffer buffer, int i) {
    return new Vector3(buffer.get(i), buffer.get(i + 1), buffer.get(i + 2));
  }

  Vector3 opposite() {
    return new Vector3(-x, -y, -z);
  }
}
