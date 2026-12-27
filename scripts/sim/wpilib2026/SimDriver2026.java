// WPILib 2026 的 Xbox 和 PS5 使用不同的轴与按钮编号，十字键都使用 POV。
// 具体自动选择器由使用脚本的 2026 项目操作。
package sim;

import static sim.GamepadState.Button.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.GenericHIDSim;
import edu.wpi.first.wpilibj.simulation.PS5ControllerSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;

public final class SimDriver2026 implements SimDriver {
  private final GenericHIDSim[] pads = new GenericHIDSim[6];

  public SimDriver2026() {
    if (!RobotBase.isSimulation()) {
      throw new IllegalStateException("仅允许桌面仿真");
    }
  }

  @Override
  public void select(Station station, Mode mode, String option) {
    if (DriverStationSim.getEnabled()) {
      throw new IllegalStateException("先禁用再选项");
    }
    if (mode == Mode.UTILITY) {
      throw new IllegalArgumentException("WPILib 2026 不支持 Utility");
    }
    if (!option.isEmpty()) {
      throw new IllegalArgumentException("2026 没有命名 OpMode，请传空字符串");
    }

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
  public void pad(int port, GamepadState state) {
    SimDriver.checkPort(port);

    switch (state.model) {
      case UNPLUGGED -> unplug(port);
      case XBOX -> {
        if (state.pressed(GUIDE)) {
          throw new IllegalArgumentException("2026 Xbox 未提供 Xbox 主键");
        }

        if (!(pads[port] instanceof XboxControllerSim)) {
          unplug(port);
          pads[port] = new XboxControllerSim(port);
          DriverStationSim.setJoystickIsXbox(port, true);
        }

        writeXbox((XboxControllerSim) pads[port], state);
      }
      case PS5 -> {
        if (state.pressed(MICROPHONE)) {
          throw new IllegalArgumentException("2026 PS5 未提供麦克风键");
        }

        if (!(pads[port] instanceof PS5ControllerSim)) {
          unplug(port);
          pads[port] = new PS5ControllerSim(port);
          DriverStationSim.setJoystickIsXbox(port, false);
        }

        writePs5((PS5ControllerSim) pads[port], state);
      }
    }
  }

  private static void writeXbox(XboxControllerSim pad, GamepadState state) {
    pad.setLeftX(state.left.x());
    pad.setLeftY(state.left.y());
    pad.setRightX(state.right.x());
    pad.setRightY(state.right.y());
    pad.setLeftTriggerAxis(state.leftTrigger);
    pad.setRightTriggerAxis(state.rightTrigger);

    pad.setAButton(state.pressed(FACE_DOWN));
    pad.setBButton(state.pressed(FACE_RIGHT));
    pad.setXButton(state.pressed(FACE_LEFT));
    pad.setYButton(state.pressed(FACE_UP));

    pad.setLeftBumperButton(state.pressed(LEFT_BUMPER));
    pad.setRightBumperButton(state.pressed(RIGHT_BUMPER));
    pad.setLeftStickButton(state.pressed(LEFT_STICK));
    pad.setRightStickButton(state.pressed(RIGHT_STICK));

    pad.setBackButton(state.pressed(BACK));
    pad.setStartButton(state.pressed(START));
    pad.setPOV(state.dpad.degrees);
  }

  private static void writePs5(PS5ControllerSim pad, GamepadState state) {
    pad.setLeftX(state.left.x());
    pad.setLeftY(state.left.y());
    pad.setRightX(state.right.x());
    pad.setRightY(state.right.y());
    pad.setL2Axis(state.leftTrigger);
    pad.setR2Axis(state.rightTrigger);

    // 2026 同时提供模拟量和按键信号，任意正行程表示按下。
    pad.setL2Button(state.leftTrigger > 0);
    pad.setR2Button(state.rightTrigger > 0);

    pad.setCrossButton(state.pressed(FACE_DOWN));
    pad.setCircleButton(state.pressed(FACE_RIGHT));
    pad.setSquareButton(state.pressed(FACE_LEFT));
    pad.setTriangleButton(state.pressed(FACE_UP));

    pad.setL1Button(state.pressed(LEFT_BUMPER));
    pad.setR1Button(state.pressed(RIGHT_BUMPER));
    pad.setL3Button(state.pressed(LEFT_STICK));
    pad.setR3Button(state.pressed(RIGHT_STICK));

    pad.setCreateButton(state.pressed(BACK));
    pad.setOptionsButton(state.pressed(START));
    pad.setPSButton(state.pressed(GUIDE));
    pad.setTouchpadButton(state.pressed(TOUCHPAD));
    pad.setPOV(state.dpad.degrees);
  }

  private void unplug(int port) {
    var device = pads[port];

    if (device == null) {
      return;
    }

    if (device instanceof XboxControllerSim xbox) {
      writeXbox(xbox, GamepadState.UNPLUGGED);
    }

    if (device instanceof PS5ControllerSim ps5) {
      writePs5(ps5, GamepadState.UNPLUGGED);
    }

    device.setAxisCount(0);
    device.setButtonCount(0);
    device.setPOVCount(0);
    DriverStationSim.setJoystickIsXbox(port, false);
    pads[port] = null;
  }

  @Override
  public void send(boolean enabled) {
    if (enabled && !DriverStationSim.getDsAttached()) {
      throw new IllegalStateException("未连接 DS");
    }

    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  @Override
  public void detach() {
    for (int port = 0; port < pads.length; port++) {
      unplug(port);
    }

    send(false);
    DriverStationSim.setDsAttached(false);
  }
}
