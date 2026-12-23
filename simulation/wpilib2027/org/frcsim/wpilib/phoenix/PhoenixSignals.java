// 读写模拟设备后立即检查状态。下一次调用会覆盖错误码。
// 物理输入失效就终止本次模拟，不能把上次转矩当成新读数继续推进。
package org.frcsim.wpilib.phoenix;

import com.ctre.phoenix6.StatusCode;

final class PhoenixSignals {
  private PhoenixSignals() {}

  static void check(StatusCode status) {
    if (!status.isOK()) throw new IllegalStateException("Phoenix 模拟端读写失败 " + status);
  }
}
