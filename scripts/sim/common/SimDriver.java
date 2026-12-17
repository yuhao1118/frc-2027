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
    TELEOP
  }

  record Pad(
      boolean connected,
      double leftX,
      double leftY,
      double rightX,
      boolean faceRight,
      boolean dpadUp,
      boolean dpadDown) {
    public static final Pad CENTER = new Pad(true, 0, 0, 0, false, false, false);
    public static final Pad UNPLUGGED = new Pad(false, 0, 0, 0, false, false, false);

    public Pad {
      if (!(Math.abs(leftX) <= 1 && Math.abs(leftY) <= 1 && Math.abs(rightX) <= 1)
          || (dpadUp && dpadDown)) throw new IllegalArgumentException("摇杆或方向键无效");
    }
  }

  void select(Station station, Mode mode, String option);

  void pad(int port, Pad pad);

  void send(boolean enabled);

  void detach();

  static void checkPort(int port) {
    if (port < 0 || port >= 6) throw new IllegalArgumentException("手柄端口越界 " + port);
  }
}
