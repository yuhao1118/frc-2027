// 电梯默认命令：每周期调 elevator.updateControl 由子系统算电压并输出。
// initialize 为 no-op，不重置 goal 或消费 reset；end 走零电压出口。
package frc.robot.subsystems.elevator;

import org.wpilib.command2.Command;

/** 电梯默认命令，持有 Elevator requirement，isFinished 恒 false。 */
public final class ElevatorDefault extends Command {
  private final Elevator elevator;

  public ElevatorDefault(Elevator elevator) {
    this.elevator = elevator;
    addRequirements(elevator);
  }

  @Override
  public void initialize() {
    // no-op：不重置 goal、不消费 resetPending，避免覆盖新请求。
  }

  @Override
  public void execute() {
    elevator.updateControl();
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    elevator.defaultEnded();
  }
}
