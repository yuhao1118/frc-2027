// 上层流程：持有电梯依赖、缓冲请求，并在 buildRootGraph 里定义唯一的上层根图。
// 请求只入队，由根图消费；图自身不占用机构，机构由各状态绑定的命令占用。
package frc.robot.superstructure;

import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import java.util.ArrayDeque;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

/** 上层流程：请求队列加唯一根图；遥控和自动共用同一个 buildRootGraph()。 */
public final class Superstructure {
  private enum Request {
    UPPER,
    LOWER
  }

  private final Elevator elevator;
  private final ElevatorConfig config;
  private final ArrayDeque<Request> queue = new ArrayDeque<>();
  private long requestCount;

  public Superstructure(Elevator elevator, ElevatorConfig config) {
    this.elevator = elevator;
    this.config = config;
  }

  /** 遥控绑定调用：请求只入队，由根图读取。 */
  public void requestUpper() {
    queue.addLast(Request.UPPER);
    requestCount++;
  }

  public void requestLower() {
    queue.addLast(Request.LOWER);
    requestCount++;
  }

  /** OpMode.start 调一次：清掉上一轮的请求，再构造新的根图交给调度器。 */
  public Command buildRootGraph() {
    queue.clear();
    StateMachine machine = new StateMachine("Superstructure");

    // 等待请求的状态不占用任何机构。
    State dispatch =
        machine.addState(
            Command.noRequirements(coroutine -> coroutine.waitUntil(() -> !queue.isEmpty()))
                .named("dispatch"));
    State moveToUpper = machine.addState(moveTo(config.upperSetpointMeters(), "MoveToUpper"));
    State moveToLower = machine.addState(moveTo(config.lowerSetpointMeters(), "MoveToLower"));
    State stopped = machine.addState(stop());
    machine.setInitialState(dispatch);

    // dispatch 结束的那一刻才读取队首，决定进入哪个动作状态。
    Supplier<State> pickAction =
        () -> {
          Request request = queue.removeFirst();
          return switch (request) {
            case UPPER -> moveToUpper;
            case LOWER -> moveToLower;
          };
        };
    dispatch.switchTo(pickAction).whenComplete();

    // 动作完成时先判断：超时且没有待处理的请求，去停止状态；其余情况回到 dispatch。
    moveToUpper
        .switchTo(stopped)
        .whenCompleteAnd(() -> !elevator.atTarget(config.upperSetpointMeters()) && queue.isEmpty());
    moveToUpper.switchTo(dispatch).whenComplete();
    moveToLower
        .switchTo(stopped)
        .whenCompleteAnd(() -> !elevator.atTarget(config.lowerSetpointMeters()) && queue.isEmpty());
    moveToLower.switchTo(dispatch).whenComplete();

    // 停止状态只会在队列为空时进入，所以这条边进入时为假，有新请求才触发。
    stopped.switchTo(dispatch).when(() -> !queue.isEmpty());

    // onEnter 只用来观测：记录根图当前状态名，并记下进入时的请求总数。
    long[] upperEntryCount = new long[1];
    long[] lowerEntryCount = new long[1];
    dispatch.onEnter(() -> Logger.recordOutput("Superstructure/State", "Dispatch"));
    moveToUpper.onEnter(
        () -> {
          Logger.recordOutput("Superstructure/State", "MoveToUpper");
          upperEntryCount[0] = requestCount;
        });
    moveToLower.onEnter(
        () -> {
          Logger.recordOutput("Superstructure/State", "MoveToLower");
          lowerEntryCount[0] = requestCount;
        });
    stopped.onEnter(() -> Logger.recordOutput("Superstructure/State", "Stopped"));

    // 移动中来了新请求就立即改目标：请求总数与进入时不同，说明有新请求。
    moveToUpper.switchTo(dispatch).when(() -> requestCount != upperEntryCount[0]);
    moveToLower.switchTo(dispatch).when(() -> requestCount != lowerEntryCount[0]);

    return machine;
  }

  /** 到达目标并保持：每周期写入位置目标，等电梯停在目标上或运动超时；被取消时停止输出。 */
  private Command moveTo(double meters, String name) {
    return Command.requiring(elevator)
        .executing(
            coroutine -> {
              elevator.startMotion();
              // 每个周期先推进可运动时间，再判断到位与超时，最后写入目标。
              while (!elevator.atTarget(meters) && !elevator.motionTimedOut(meters)) {
                elevator.tickMotion(false);
                elevator.applyGoal(meters);
                coroutine.yield();
              }
            })
        .whenCanceled(elevator::handleDisabled)
        .named("Superstructure/" + name);
  }

  /** 停止：零输出并保持，直到被取消。 */
  private Command stop() {
    return Command.requiring(elevator)
        .executing(
            coroutine -> {
              elevator.handleDisabled();
              coroutine.park();
            })
        .named("Superstructure/Stopped");
  }
}
