// 按运行模式选择底盘 IO；底盘自己持有位姿估计器，并把估计状态发布给 PoseState。
// 实车代号直接创建真实硬件。SIM 只创建共享设备。
package frc.robot.subsystems.drive;

import frc.robot.Constants.Mode;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import java.util.function.DoubleSupplier;
import org.wpilib.driverstation.RobotState;

/** 底盘装配：模式决定 IO，位姿估计器随 Drive 创建，估计状态发布到传入的 PoseState。 */
public final class DriveAssembly {
  public record Built(Drive drive, DriveIO io) {}

  private DriveAssembly() {}

  public static Built create(
      Mode mode,
      DriveConfig config,
      DoubleSupplier clock,
      PoseState poseState,
      PowerState powerState,
      TalonFXLimitWriter limitWriter) {
    DriveIO io =
        switch (mode) {
          case SIM -> new DriveIOSim(config, limitWriter);
          case REPLAY -> new DriveIO() {};
          case COMBAT_A -> new DriveIOCombatA(limitWriter);
          case COMBAT_B -> new DriveIOCombatB(limitWriter);
        };
    var drive = new Drive(io, config, RobotState::isDisabled, clock, poseState, powerState);
    return new Built(drive, io);
  }
}
