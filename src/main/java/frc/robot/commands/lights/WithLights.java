// 把灯效任务的有效期绑定到被包装命令的生命周期。
// 保留被包装命令的资源要求，灯效租约不占用任何机构。
package frc.robot.commands.lights;

import frc.robot.subsystems.lights.Lights;
import org.wpilib.command3.Command;

/** 保留被包装命令的资源要求；Lights 不会成为无关机构的资源要求。 */
public final class WithLights {
  private WithLights() {}

  /** 被包装命令运行期间持续续租任务，结束时释放；两者并行，任一结束都会取消另一个。 */
  public static Command decorate(Command command, Lights lights, Lights.Task task) {
    var handle = new Lights.Handle[1];
    Command lease =
        Command.noRequirements(
                coroutine -> {
                  handle[0] = lights.submit(task);
                  while (true) {
                    handle[0].renew();
                    coroutine.yield();
                  }
                })
            .whenExited(() -> handle[0].close())
            .named("LightsLease/" + task.source());
    return Command.parallel(command, lease).named(command.name());
  }
}
