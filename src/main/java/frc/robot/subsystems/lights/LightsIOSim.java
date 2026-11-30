// 模拟灯效像素、动画切换及断连恢复，供验收与回放比较。
// 复用逻辑渲染规则，不连接 CANdle 原生设备。
package frc.robot.subsystems.lights;

import frc.robot.config.RobotProfile.LightsConfig;
import frc.robot.config.RobotProfile.Region;
import java.util.HashMap;
import java.util.Map;

/** 同一套逻辑渲染器；记录动画槽切换与重连失效，不接原生 CAN。 */
public final class LightsIOSim implements LightsIO {
  private final long[] pixels;
  private final Map<Integer, LightEffect> animations = new HashMap<>();
  private int cleared;

  private int writes;

  private boolean connected = true;

  private boolean previous = true;

  private boolean reset;

  public LightsIOSim(LightsConfig config) {
    pixels =
        new long[config.regions().stream().mapToInt(r -> r.start() + r.count()).max().orElse(0)];
  }

  public void setConnected(boolean value) {
    connected = value;
  }

  @Override
  public void updateInputs(LightsIOInputs inputs) {
    reset = connected && !previous;
    if (reset) {
      cleared += animations.size();
      animations.clear();
    }
    inputs.connected = connected;
    inputs.configured = connected;
    inputs.reset = reset;
    inputs.pixels = pixels.clone();
    inputs.clearedSlots = cleared;
    inputs.writes = writes;
    previous = connected;
  }

  @Override
  public void render(Region region, LightEffect effect, long[] value, double effectTime) {
    if (!connected) {
      return;
    }
    if (animations.containsKey(region.animationSlot()) && !effect.hardwareAnimation()) {
      animations.remove(region.animationSlot());
      cleared++;
    }
    if (effect.hardwareAnimation()) {
      animations.put(region.animationSlot(), effect);
    }
    System.arraycopy(value, 0, pixels, region.start(), value.length);
    writes++;
  }
}
