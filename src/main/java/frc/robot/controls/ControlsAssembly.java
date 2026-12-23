// 按运行模式装配手柄与控制状态；回放用空输入，仿真与实车用 Gamepad。
// 控制状态由 DriverControls 记录与整形，联盟由容器统一入口注入。
package frc.robot.controls;

import frc.robot.Constants.Mode;
import frc.robot.RobotVariant;
import java.util.Optional;
import java.util.function.Supplier;
import org.wpilib.driverstation.Alliance;

/** 手柄装配：模式决定 IO，控制状态由 DriverControls 记录与整形，联盟经供应者注入。 */
public final class ControlsAssembly {
  private ControlsAssembly() {}

  public static DriverControls create(
      Mode mode, RobotVariant variant, Supplier<Optional<Alliance>> alliance) {
    return new DriverControls(ioFor(mode, variant), alliance);
  }

  private static DriverIO ioFor(Mode mode, RobotVariant variant) {
    if (mode == Mode.REPLAY) {
      return new DriverIO() {};
    }
    return new DriverIOGamepad(0, variant == RobotVariant.SUBZERO);
  }
}
