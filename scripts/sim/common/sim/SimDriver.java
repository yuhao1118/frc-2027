// 桌面模拟驾驶站的跨年操作。命名沿用手柄上的位置，摇杆保留原始方向。
// 每次发送完整状态，年度实现负责 WPILib 的端口、按钮和模式差异。
package sim;

public interface SimDriver {
  enum Station {
    BLUE,
    RED,
    UNKNOWN
  }

  enum Mode {
    AUTO,
    TELEOP,
    UTILITY
  }

  void select(Station station, Mode mode, String option);

  void pad(int port, GamepadState state);

  void send(boolean enabled);

  void detach();

  static void checkPort(int port) {
    if (port < 0 || port >= 6) {
      throw new IllegalArgumentException("手柄端口越界 " + port);
    }
  }
}
