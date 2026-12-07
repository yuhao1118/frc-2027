// 持 elevator+arm+intake requirement，每周期调 superstructure.update，end 调 stopAll。
// 容器注入 teleopPermitted（RobotState.isTeleopEnabled && controls.connected）。
package frc.robot.commands.superstructure;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.superstructure.SuperstructureInputs;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.Command;

/** Superstructure teleop 命令：持三资源 requirement，execute 调 superstructure.update。 */
public final class TeleopSuperstructureCommand extends Command {
  private final Superstructure superstructure;
  private final Supplier<SuperstructureInputs> inputsSupplier;
  private final BooleanSupplier teleopPermitted;

  public TeleopSuperstructureCommand(
      Elevator elevator,
      Arm arm,
      Intake intake,
      Superstructure superstructure,
      Supplier<SuperstructureInputs> inputsSupplier,
      BooleanSupplier teleopPermitted) {
    this.superstructure = superstructure;
    this.inputsSupplier = inputsSupplier;
    this.teleopPermitted = teleopPermitted;
    addRequirements(elevator, arm, intake);
  }

  @Override
  public void execute() {
    if (!teleopPermitted.getAsBoolean()) {
      return;
    }
    superstructure.update(inputsSupplier.get());
  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public void end(boolean interrupted) {
    superstructure.stopAll();
  }
}
