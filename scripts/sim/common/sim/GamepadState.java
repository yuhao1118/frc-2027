// 一个端口在本次发包时的完整手柄状态。按物理位置描述输入，年度实现负责硬件编号。
// 从中立状态组合输入，每次操作返回新快照，已排队的步骤不受影响。
package sim;

import java.util.Collections;
import java.util.EnumSet;
import java.util.Objects;
import java.util.Set;

public final class GamepadState {
  public enum Button {
    FACE_DOWN,
    FACE_RIGHT,
    FACE_LEFT,
    FACE_UP,
    LEFT_BUMPER,
    RIGHT_BUMPER,
    LEFT_STICK,
    RIGHT_STICK,
    BACK,
    START,
    GUIDE,
    TOUCHPAD,
    MICROPHONE
  }

  public enum Dpad {
    CENTER(-1),
    UP(0),
    UP_RIGHT(45),
    RIGHT(90),
    DOWN_RIGHT(135),
    DOWN(180),
    DOWN_LEFT(225),
    LEFT(270),
    UP_LEFT(315);

    final int degrees;

    Dpad(int degrees) {
      this.degrees = degrees;
    }
  }

  enum Model {
    XBOX,
    PS5,
    UNPLUGGED
  }

  record Stick(double x, double y) {
    Stick {
      if (!(Math.abs(x) <= 1 && Math.abs(y) <= 1)) {
        throw new IllegalArgumentException("摇杆各轴应在 [-1, 1] 内");
      }
    }
  }

  private static final Stick CENTER = new Stick(0, 0);
  private static final GamepadState XBOX = new GamepadState(Model.XBOX);
  private static final GamepadState PS5 = new GamepadState(Model.PS5);
  public static final GamepadState UNPLUGGED = new GamepadState(Model.UNPLUGGED);

  final Model model;
  final Stick left;
  final Stick right;
  final double leftTrigger;
  final double rightTrigger;
  final Dpad dpad;
  private final Set<Button> buttons;

  private GamepadState(Model model) {
    this(model, CENTER, CENTER, 0, 0, Dpad.CENTER, Set.of());
  }

  private GamepadState(
      Model model,
      Stick left,
      Stick right,
      double leftTrigger,
      double rightTrigger,
      Dpad dpad,
      Set<Button> buttons) {
    this.model = model;
    this.left = left;
    this.right = right;
    this.leftTrigger = leftTrigger;
    this.rightTrigger = rightTrigger;
    this.dpad = dpad;
    this.buttons = buttons;
  }

  public static GamepadState xbox() {
    return XBOX;
  }

  public static GamepadState ps5() {
    return PS5;
  }

  public GamepadState neutral() {
    return switch (model) {
      case XBOX -> XBOX;
      case PS5 -> PS5;
      case UNPLUGGED -> UNPLUGGED;
    };
  }

  public GamepadState leftStick(double x, double y) {
    requireConnected();
    return new GamepadState(
        model, new Stick(x, y), right, leftTrigger, rightTrigger, dpad, buttons);
  }

  public GamepadState rightStick(double x, double y) {
    requireConnected();
    return new GamepadState(model, left, new Stick(x, y), leftTrigger, rightTrigger, dpad, buttons);
  }

  public GamepadState triggers(double leftPressure, double rightPressure) {
    requireConnected();

    if (!(leftPressure >= 0 && leftPressure <= 1 && rightPressure >= 0 && rightPressure <= 1)) {
      throw new IllegalArgumentException("扳机应在 [0, 1] 内");
    }

    return new GamepadState(model, left, right, leftPressure, rightPressure, dpad, buttons);
  }

  public GamepadState dpad(Dpad direction) {
    requireConnected();
    return new GamepadState(
        model, left, right, leftTrigger, rightTrigger, Objects.requireNonNull(direction), buttons);
  }

  public GamepadState press(Button... additional) {
    requireConnected();
    var pressed = EnumSet.noneOf(Button.class);
    pressed.addAll(buttons);
    Collections.addAll(pressed, additional);

    if (model == Model.XBOX
        && (pressed.contains(Button.TOUCHPAD) || pressed.contains(Button.MICROPHONE))) {
      throw new IllegalArgumentException("Xbox 没有触控板或麦克风键");
    }

    return new GamepadState(
        model, left, right, leftTrigger, rightTrigger, dpad, Set.copyOf(pressed));
  }

  boolean pressed(Button button) {
    return buttons.contains(button);
  }

  private void requireConnected() {
    if (model == Model.UNPLUGGED) {
      throw new IllegalStateException("不能操作已拔出的手柄");
    }
  }
}
