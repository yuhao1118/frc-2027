// 把灯效任务的有效期绑定到被包装命令的生命周期。
// 保留原命令资源要求，灯效选优不占用其他机构资源。
package frc.robot.commands.lights;

import frc.robot.subsystems.lights.Lights;
import org.wpilib.command2.Command;
import org.wpilib.command2.WrapperCommand;

/** 保留被包装命令的资源要求；Lights 不会成为无关机构的资源要求。 */
public final class WithLights extends WrapperCommand {
  private final Lights lights;
  private final Lights.Task task;
  private Lights.Handle handle;

  public WithLights(Command command, Lights lights, Lights.Task task) {
    super(command);
    this.lights = lights;
    this.task = task;
  }

  @Override
  public void initialize() {
    handle = lights.submit(task);
    try {
      super.initialize();
    } catch (RuntimeException e) {
      handle.close();
      throw e;
    }
  }

  @Override
  public void execute() {
    handle.renew();
    super.execute();
  }

  @Override
  public void end(boolean interrupted) {
    try {
      super.end(interrupted);
    } finally {
      if (handle != null) {
        handle.close();
      }
    }
  }
}
