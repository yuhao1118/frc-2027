// 用于物理快照的三维量。点和速度默认使用场地坐标系。
// 不依赖 WPILib，换用其他机器人程序时仍可读取同一份数据。
package org.frcsim.physics;

import java.nio.DoubleBuffer;

public record Vector3(double x, double y, double z) {
  static Vector3 at(DoubleBuffer buffer, int i) {
    return new Vector3(buffer.get(i), buffer.get(i + 1), buffer.get(i + 2));
  }

  Vector3 opposite() {
    return new Vector3(-x, -y, -z);
  }
}
