// 仅在桌面 HAL 上模拟 WPILib 2027 驾驶站，使用当前程序注册的选项。
// 多个手柄先更新输入，再用一次 send 提交到下一轮控制。
package sim;

import java.util.Arrays;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.GamepadSim;

public final class SimDriver2027 implements SimDriver {
  private OpModeOption selected;
  private final GamepadSim[] pads = new GamepadSim[6];

  public SimDriver2027() {
    if (!RobotBase.isSimulation()) throw new IllegalStateException("仅允许桌面仿真");
  }

  @Override
  public void select(Station station, Mode mode, String name) {
    if (DriverStationSim.getEnabled()) throw new IllegalStateException("先禁用再选项");
    selected = null;
    RobotMode target =
        switch (mode) {
          case AUTO -> RobotMode.AUTONOMOUS;
          case TELEOP -> RobotMode.TELEOPERATED;
        };
    var options = DriverStationSim.getOpModeOptions();
    var matches =
        Arrays.stream(options).filter(o -> o.getMode() == target && o.name.equals(name)).toList();
    if (matches.size() != 1)
      throw new IllegalArgumentException(
          "无法唯一选择 "
              + target
              + " "
              + name
              + "，可用 "
              + Arrays.stream(options).map(o -> o.getMode() + "/" + o.name).toList());
    selected = matches.getFirst();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(
        switch (station) {
          case BLUE -> AllianceStationID.BLUE_1;
          case RED -> AllianceStationID.RED_1;
          case UNKNOWN -> AllianceStationID.UNKNOWN;
        });
    DriverStationSim.setRobotMode(target);
    DriverStationSim.setOpMode(selected.id);
  }

  @Override
  public void pad(int port, Pad input) {
    SimDriver.checkPort(port);
    if (pads[port] == null) pads[port] = new GamepadSim(port);
    var device = pads[port];
    if (!input.connected()) {
      DriverStationSim.setJoystickAxesAvailable(port, 0);
      DriverStationSim.setJoystickButtonsAvailable(port, 0);
      DriverStationSim.setJoystickPOVsAvailable(port, 0);
      return;
    }
    DriverStationSim.setJoystickIsGamepad(port, true);
    DriverStationSim.setJoystickAxesAvailable(port, 0b111111);
    DriverStationSim.setJoystickButtonsAvailable(port, 0x7fff);
    device.setLeftX(input.leftX());
    device.setLeftY(input.leftY());
    device.setRightX(input.rightX());
    device.setButton(Gamepad.Button.FACE_RIGHT, input.faceRight());
    device.setButton(Gamepad.Button.DPAD_UP, input.dpadUp());
    device.setButton(Gamepad.Button.DPAD_DOWN, input.dpadDown());
  }

  @Override
  public void send(boolean enabled) {
    if (enabled
        && (selected == null
            || !DriverStationSim.getDsAttached()
            || DriverStationSim.getOpMode() != selected.id
            || DriverStationSim.getRobotMode() != selected.getMode()))
      throw new IllegalStateException("DS 选项未就绪");
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  @Override
  public void detach() {
    send(false);
    DriverStationSim.setDsAttached(false);
    DriverStationSim.setOpMode(0);
    // HAL 在每次 notifyNewData 时都会重新置位 dsAttached。断开后不能再发包。
    selected = null;
  }
}
