// WPILib 2026 使用 Xbox 布局和 POV。这里仅设置驾驶站模式与外部输入。
// 具体自动选择器由使用脚本的 2026 项目操作。
package sim;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;

public final class SimDriver2026 implements SimDriver {
  private final XboxControllerSim[] pads = new XboxControllerSim[6];

  public SimDriver2026() {
    if (!RobotBase.isSimulation()) throw new IllegalStateException("仅允许桌面仿真");
  }

  @Override
  public void select(Station station, Mode mode, String option) {
    if (DriverStationSim.getEnabled()) throw new IllegalStateException("先禁用再选项");
    if (!option.isEmpty()) throw new IllegalArgumentException("2026 没有命名 OpMode，请传空字符串");
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setTest(false);
    DriverStationSim.setAutonomous(mode == Mode.AUTO);
    DriverStationSim.setAllianceStationId(
        switch (station) {
          case BLUE -> AllianceStationID.Blue1;
          case RED -> AllianceStationID.Red1;
          case UNKNOWN -> AllianceStationID.Unknown;
        });
  }

  @Override
  public void pad(int port, Pad input) {
    SimDriver.checkPort(port);
    if (pads[port] == null) pads[port] = new XboxControllerSim(port);
    if (!input.connected()) {
      DriverStationSim.setJoystickAxisCount(port, 0);
      DriverStationSim.setJoystickButtonCount(port, 0);
      DriverStationSim.setJoystickPOVCount(port, 0);
      return;
    }
    DriverStationSim.setJoystickAxisCount(port, 6);
    DriverStationSim.setJoystickButtonCount(port, 10);
    DriverStationSim.setJoystickPOVCount(port, 1);
    DriverStationSim.setJoystickIsXbox(port, true);
    var device = pads[port];
    device.setLeftX(input.leftX());
    device.setLeftY(input.leftY());
    device.setRightX(input.rightX());
    device.setBButton(input.faceRight());
    int angle = -1;
    if (input.dpadUp()) angle = 0;
    if (input.dpadDown()) angle = 180;
    device.setPOV(angle);
  }

  @Override
  public void send(boolean enabled) {
    if (enabled && !DriverStationSim.getDsAttached()) throw new IllegalStateException("未连接 DS");
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  @Override
  public void detach() {
    send(false);
    DriverStationSim.setDsAttached(false);
  }
}
