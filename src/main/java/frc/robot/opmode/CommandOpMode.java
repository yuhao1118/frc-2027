// 通用 OpMode：start 调度一个命令，end 取消全部。
// 命令的周期执行由 CommandScheduler 在 robotPeriodic 统一驱动。
package frc.robot.opmode;

import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.OpMode;

/** 把一个命令包成 OpMode：start 调度，end 取消；periodic 留给调度器。 */
public final class CommandOpMode implements OpMode {
  private final CommandScheduler scheduler = CommandScheduler.getInstance();
  private final Supplier<Command> command;

  public CommandOpMode(Supplier<Command> command) {
    this.command = command;
  }

  @Override
  public void start() {
    scheduler.cancelAll();
    var cmd = command.get();
    if (cmd != null) {
      scheduler.schedule(cmd);
    }
  }

  @Override
  public void end() {
    scheduler.cancelAll();
  }
}
