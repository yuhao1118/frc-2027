// 定义不可变的语义灯色，供状态、动作与故障效果共用。
// 物理通道顺序和亮度限制由灯效 IO 处理。
package frc.robot.subsystems.lights;

/** 不可变语义调色板；通道顺序与物理亮度归 IO 处理。 */
public record LightColor(int red, int green, int blue, int white) {
  public static final LightColor BLACK = new LightColor(0, 0, 0, 0);

  public static final LightColor WHITE = new LightColor(255, 255, 255, 0);

  public static final LightColor RED = new LightColor(255, 0, 0, 0);

  public static final LightColor BLUE = new LightColor(0, 0, 255, 0);

  public static final LightColor READY = new LightColor(0, 255, 0, 0);

  public static final LightColor AIM = new LightColor(255, 0, 255, 0);

  public static final LightColor PROGRESS = new LightColor(0, 255, 255, 0);

  public static final LightColor WARNING = new LightColor(255, 255, 0, 0);

  public static final LightColor FAULT = RED;

  public LightColor {
    for (int value : new int[] {red, green, blue, white}) {
      if (value < 0 || value > 255) {
        throw new IllegalArgumentException("Color channel");
      }
    }
  }

  public long packed() {
    return (long) red << 24 | (long) green << 16 | (long) blue << 8 | white;
  }
}
