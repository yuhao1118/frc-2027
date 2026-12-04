// 瞬时请求电梯目标：initialize 在 teleopPermitted 为 true 时写请求并立即结束。
// 持有 Elevator requirement，中断默认命令写请求后即结束，默认命令重调度读请求驱动。
package frc.robot.subsystems.elevator;

import java.util.function.BooleanSupplier;
import org.wpilib.command2.Command;

/** 设置电梯运动目标的瞬时命令，松手不取消（onTrue 非 whileTrue）。 */
public final class RequestElevatorGoal extends Command {
  private final Elevator elevator;
  private final double setpoint;
  private final BooleanSupplier teleopPermitted;

  public RequestElevatorGoal(Elevator elevator, double setpoint, BooleanSupplier teleopPermitted) {
    this.elevator = elevator;
    this.setpoint = setpoint;
    this.teleopPermitted = teleopPermitted;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {
    // 双层防御：disabled 期间按下不采纳；Trigger 已跟踪 raw 按键上升沿。
    if (teleopPermitted.getAsBoolean()) {
      elevator.requestGoal(setpoint);
    }
  }

  @Override
  public boolean isFinished() {
    return true;
  }
}
