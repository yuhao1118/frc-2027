// 仅在桌面 HAL 上模拟 WPILib 2027 驾驶站，使用当前程序注册的选项。
// 多个手柄先更新输入，再用一次 send 提交到下一轮控制。
package sim;

import static sim.GamepadState.Button.*;
import static sim.GamepadState.Dpad.*;

import java.util.Arrays;
import org.wpilib.driverstation.Gamepad.Axis;
import org.wpilib.driverstation.Gamepad.Button;
import org.wpilib.driverstation.GenericHID.HIDType;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.hardware.hal.simulation.DriverStationDataJNI;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.DualSenseControllerSim;
import org.wpilib.simulation.GenericHIDSim;
import org.wpilib.simulation.XboxControllerSim;
import sim.GamepadState.Model;

public final class SimDriver2027 implements SimDriver {
  private OpModeOption selected;
  private final GenericHIDSim[] pads = new GenericHIDSim[6];

  public SimDriver2027() {
    if (!RobotBase.isSimulation()) {
      throw new IllegalStateException("仅允许桌面仿真");
    }
  }

  @Override
  public void select(Station station, Mode mode, String name) {
    if (DriverStationSim.getEnabled()) {
      throw new IllegalStateException("先禁用再选项");
    }

    // 先撤销旧选择。新名称匹配失败后，即使调用方继续发包，也不能启动上一次选中的任务。
    selected = null;

    RobotMode target =
        switch (mode) {
          case AUTO -> RobotMode.AUTONOMOUS;
          case TELEOP -> RobotMode.TELEOPERATED;
          case UTILITY -> RobotMode.UTILITY;
        };

    var options = DriverStationSim.getOpModeOptions();
    var matches =
        Arrays.stream(options).filter(o -> o.getMode() == target && o.name.equals(name)).toList();

    if (matches.size() != 1) {
      throw new IllegalArgumentException(
          "无法唯一选择 "
              + target
              + " "
              + name
              + "，可用 "
              + Arrays.stream(options).map(o -> o.getMode() + "/" + o.name).toList());
    }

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
  public void pad(int port, GamepadState state) {
    SimDriver.checkPort(port);

    if (state.model == Model.UNPLUGGED) {
      unplug(port);
      return;
    }

    if (state.model == Model.XBOX && !(pads[port] instanceof XboxControllerSim)) {
      unplug(port);
      pads[port] = new XboxControllerSim(port);
    } else if (state.model == Model.PS5 && !(pads[port] instanceof DualSenseControllerSim)) {
      unplug(port);
      pads[port] = new DualSenseControllerSim(port);
    }

    DriverStationSim.setJoystickIsGamepad(port, true);
    write(pads[port], state);
  }

  // 两个官方设备负责声明可用键位和型号。2027 标准 Gamepad 按物理位置共用一套轴和按钮编号。
  private static void write(GenericHIDSim device, GamepadState state) {
    device.setRawAxis(Axis.LEFT_X.value, state.left.x());
    device.setRawAxis(Axis.LEFT_Y.value, state.left.y());
    device.setRawAxis(Axis.RIGHT_X.value, state.right.x());
    device.setRawAxis(Axis.RIGHT_Y.value, state.right.y());
    device.setRawAxis(Axis.LEFT_TRIGGER.value, state.leftTrigger);
    device.setRawAxis(Axis.RIGHT_TRIGGER.value, state.rightTrigger);

    device.setRawButton(Button.FACE_DOWN.value, state.pressed(FACE_DOWN));
    device.setRawButton(Button.FACE_RIGHT.value, state.pressed(FACE_RIGHT));
    device.setRawButton(Button.FACE_LEFT.value, state.pressed(FACE_LEFT));
    device.setRawButton(Button.FACE_UP.value, state.pressed(FACE_UP));

    device.setRawButton(Button.LEFT_BUMPER.value, state.pressed(LEFT_BUMPER));
    device.setRawButton(Button.RIGHT_BUMPER.value, state.pressed(RIGHT_BUMPER));
    device.setRawButton(Button.LEFT_STICK.value, state.pressed(LEFT_STICK));
    device.setRawButton(Button.RIGHT_STICK.value, state.pressed(RIGHT_STICK));

    device.setRawButton(Button.BACK.value, state.pressed(BACK));
    device.setRawButton(Button.START.value, state.pressed(START));
    device.setRawButton(Button.GUIDE.value, state.pressed(GUIDE));

    if (device instanceof DualSenseControllerSim ps5) {
      ps5.setTouchpadButton(state.pressed(TOUCHPAD));
      ps5.setMicrophoneButton(state.pressed(MICROPHONE));
    }

    writeDpad(device, state.dpad);
  }

  private static void writeDpad(GenericHIDSim device, GamepadState.Dpad direction) {
    device.setRawButton(
        Button.DPAD_UP.value, direction == UP || direction == UP_LEFT || direction == UP_RIGHT);
    device.setRawButton(
        Button.DPAD_DOWN.value,
        direction == DOWN || direction == DOWN_LEFT || direction == DOWN_RIGHT);
    device.setRawButton(
        Button.DPAD_LEFT.value,
        direction == LEFT || direction == UP_LEFT || direction == DOWN_LEFT);
    device.setRawButton(
        Button.DPAD_RIGHT.value,
        direction == RIGHT || direction == UP_RIGHT || direction == DOWN_RIGHT);
  }

  private void unplug(int port) {
    var device = pads[port];

    if (device == null) {
      return;
    }

    write(device, GamepadState.UNPLUGGED);
    device.setAxesAvailable(0);
    device.setButtonsAvailable(0);
    device.setPOVsAvailable(0);
    device.setGamepadType(HIDType.UNKNOWN);
    DriverStationSim.setJoystickIsGamepad(port, false);
    DriverStationSim.setJoystickSupportedOutputs(port, 0);
    pads[port] = null;
  }

  @Override
  public void send(boolean enabled) {
    if (enabled
        && (selected == null
            || !DriverStationSim.getDsAttached()
            || DriverStationSim.getOpMode() != selected.id
            || DriverStationSim.getRobotMode() != selected.getMode())) {
      throw new IllegalStateException("DS 选项未就绪");
    }

    DriverStationSim.setEnabled(enabled);

    // 周期末只通知 HAL 新包已到。缓存由机器人下轮刷新，否则日志会提前记录下轮输入。
    DriverStationDataJNI.notifyNewData();
  }

  @Override
  public void detach() {
    for (int port = 0; port < pads.length; port++) {
      unplug(port);
    }

    send(false);
    DriverStationSim.setDsAttached(false);
    DriverStationSim.setOpMode(0);

    // HAL 在每次 notifyNewData 时都会重新置位 dsAttached。断开后不能再发包。
    selected = null;
  }
}
