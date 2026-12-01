// 按运行模式装配手柄与控制状态；回放用空输入，仿真与实车用 Gamepad。
// 控制状态由 DriverControls 记录与整形，装配层不做驾驶逻辑。
package frc.robot.controls;

import frc.robot.Constants.Mode;

/** 手柄装配：模式决定 IO，控制状态由 DriverControls 记录与整形。 */
public final class ControlsAssembly {
  private ControlsAssembly() {}

  public static DriverControls create(Mode mode) {
    return new DriverControls(ioFor(mode));
  }

  private static DriverIO ioFor(Mode mode) {
    if (mode == Mode.REPLAY) {
      return new DriverIO() {};
    }
    return new DriverIOGamepad(0);
  }
}
