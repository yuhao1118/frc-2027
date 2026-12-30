// 一块 CTRE PDP 与模拟主控共用一条母线。按快照顺序发布每个通道的电流，末路留给常驻负载。
// 只对本机 HAL 写入，保存并恢复原读数。对手只需独立电池，不连接此面板。
package wpilib;

import org.frcsim.power.PowerBus.Snapshot;
import org.wpilib.simulation.PDPSim;
import org.wpilib.simulation.SystemcoreSim;

public final class PowerPanel implements AutoCloseable {
  public static final int CHANNELS = 16;

  private final PDPSim pdp;
  private final double[] previousAmps = new double[CHANNELS];
  private final double previousPdp;
  private final double previousVoltage;
  private boolean closed;

  public PowerPanel(int address, double initialVolts) {
    pdp = new PDPSim(address);

    if (!pdp.getInitialized()) {
      throw new IllegalStateException("未连接 PDP " + address);
    }

    previousVoltage = SystemcoreSim.getVInVoltage();
    previousPdp = pdp.getVoltage();

    for (int i = 0; i < previousAmps.length; i++) {
      previousAmps[i] = pdp.getCurrent(i);
    }

    for (int i = 0; i < previousAmps.length; i++) {
      pdp.setCurrent(i, 0);
    }

    supply(initialVolts);
  }

  /** 在主线程开始读输入前一次写出完整帧。避免读电压与读分路之间跨过一个设备周期。 */
  public void publish(Snapshot frame, double volts) {
    for (int i = 0; i < frame.devices().size(); i++) {
      pdp.setCurrent(i, frame.devices().get(i).drawnAmps());
    }

    supply(volts);
  }

  private void supply(double volts) {
    pdp.setVoltage(volts);
    SystemcoreSim.setVInVoltage(volts);
  }

  @Override
  public void close() {
    if (closed) {
      return;
    }

    closed = true;

    for (int i = 0; i < previousAmps.length; i++) {
      pdp.setCurrent(i, previousAmps[i]);
    }

    pdp.setVoltage(previousPdp);
    SystemcoreSim.setVInVoltage(previousVoltage);
  }
}
