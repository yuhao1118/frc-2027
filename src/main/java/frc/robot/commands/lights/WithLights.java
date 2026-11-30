// 将灯效任务的租期绑定到被包装命令的生命周期。
// 保留原命令资源要求，灯效仲裁不占用其他机构资源。
package frc.robot.commands.lights;

import frc.robot.subsystems.lights.Lights;
import org.wpilib.command2.Command;
import org.wpilib.command2.WrapperCommand;

/** Keeps the wrapped requirements; Lights is never a requirement of an unrelated mechanism. */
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
