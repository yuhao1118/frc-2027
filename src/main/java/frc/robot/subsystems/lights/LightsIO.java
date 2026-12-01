// 定义灯效设备输入及分区渲染的记录回放边界。
// 动画槽、像素输出和连接状态由实际 IO 提供。
package frc.robot.subsystems.lights;

import frc.robot.subsystems.lights.LightsConfig.Region;
import org.littletonrobotics.junction.AutoLog;

public interface LightsIO extends AutoCloseable {
  @AutoLog
  class LightsIOInputs {
    public boolean connected;
    public boolean configured;
    public boolean reset;
    public String error = "";
    public long[] pixels = new long[0];
    public int clearedSlots;
    public int writes;
  }

  default void updateInputs(LightsIOInputs inputs) {}

  default void render(Region region, LightEffect effect, long[] pixels, double effectTime) {}

  @Override
  default void close() {}
}
