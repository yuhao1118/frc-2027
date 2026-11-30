// 在限定期限内执行底盘电压辨识并记录实际传感器数据。
// 命令拥有 Drive 资源，取消、禁用或结束时停止输出。
package frc.robot.commands.drive;

import frc.robot.subsystems.drive.Drive;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;

/** 有期限的 SysId 电压测试；实际电压、电流与位置全部来自记录的 IO 输入。 */
public final class CharacterizeDrive extends Command {
  private final Drive drive;
  private final DoubleSupplier clock;
  private final CharacterizationOptions options;

  private double started;
  private String result;

  public CharacterizeDrive(Drive drive, DoubleSupplier clock, CharacterizationOptions options) {
    this.drive = drive;
    this.clock = clock;
    this.options = options;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    started = clock.getAsDouble();
    result = "RUNNING";
  }

  @Override
  public void execute() {
    if (!drive.localization().healthy()) {
      result = "FAULT";
      drive.stop();
      return;
    }
    double elapsed = clock.getAsDouble() - started;
    double volts = options.voltage(elapsed);
    drive.characterize(volts, options.axis() == CharacterizationOptions.Axis.STEER);
    Logger.recordOutput("SysId/State", options.logState());
    Logger.recordOutput("SysId/Elapsed", elapsed);
    if (elapsed >= options.duration()) {
      result = "COMPLETE";
    }
  }

  @Override
  public boolean isFinished() {
    return !"RUNNING".equals(result);
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
    Logger.recordOutput("SysId/State", "none");
    String finalResult = result;
    if (interrupted) {
      finalResult = "CANCELLED";
    }
    Logger.recordOutput("SysId/Result", finalResult);
  }
}
