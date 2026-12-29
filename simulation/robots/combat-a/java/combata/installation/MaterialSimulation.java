// 主线程只向低有效光束和臂辊阻挡开关写入事件。动作必须连续送料才开始计时。
// 已有物料跨禁用保留，物理回调只读取最后一次发布的阻挡值，不接触驾驶站或流程。
package combata.installation;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.intake.Intake;
import frc.robot.superstructure.GameContext.Feeding;
import frc.robot.superstructure.GameContext.Transfer;
import java.util.Objects;
import java.util.function.DoubleSupplier;
import org.wpilib.hardware.hal.SimBoolean;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimDevice.Direction;
import org.wpilib.simulation.DIOSim;

public final class MaterialSimulation implements AutoCloseable {
  private final DoubleSupplier clock;
  private final DIOSim beam;
  private final SimDevice mode;
  private final SimDevice arm;
  private final SimDevice intake;
  private final SimBoolean automatic;
  private final SimBoolean armBlocked;
  private final SimBoolean intakeClear;
  private Transfer pending = Transfer.NONE;
  private double since;
  private boolean delivered;
  private volatile boolean blocked;

  public MaterialSimulation(DoubleSupplier clock, DIOSim beam) {
    this.clock = clock;
    this.beam = beam;
    mode = SimDevice.create("sim:material");
    arm = SimDevice.create("sim:arm:rollerBlocked");
    intake = SimDevice.create("sim:intake:linebreak");
    try {
      automatic = Objects.requireNonNull(mode.createBoolean("automatic", Direction.INPUT, true));
      armBlocked = Objects.requireNonNull(arm.createBoolean("blocked", Direction.INPUT, false));
      intakeClear = Objects.requireNonNull(intake.createBoolean("clear", Direction.INPUT, true));
      update(Feeding.OFF);
    } catch (RuntimeException | Error e) {
      close();
      throw e;
    }
  }

  boolean blocked() {
    return blocked;
  }

  public void update(Feeding feeding) {
    var next = Transfer.NONE;
    if (automatic.get() && running(feeding)) {
      next = feeding.action();
    }
    double now = clock.getAsDouble();
    if (next != pending) {
      pending = next;
      since = now;
      delivered = false;
    }
    double delay = .50;
    if (pending == Transfer.CORAL_OUT) {
      delay = .15;
    }
    if (pending != Transfer.NONE && !delivered && now - since >= delay) {
      switch (pending) {
        case INTAKE -> intakeClear.set(false);
        case ARM_SOURCE, ALGAE_IN -> armBlocked.set(true);
        case HANDOFF -> {
          armBlocked.set(true);
          intakeClear.set(true);
        }
        case REVERSE -> {
          armBlocked.set(false);
          intakeClear.set(false);
        }
        case CORAL_OUT, ALGAE_OUT -> armBlocked.set(false);
        case TROUGH -> intakeClear.set(true);
        case NONE -> {}
      }
      delivered = true;
    }
    beam.setValue(intakeClear.get());
    blocked = armBlocked.get();
  }

  private static boolean running(Feeding request) {
    var arm = request.arm();
    var intake = request.intake();
    return switch (request.action()) {
      case INTAKE -> intake == Intake.RollerState.IN;
      case ARM_SOURCE, ALGAE_IN -> arm == Arm.RollerState.IN;
      case HANDOFF -> arm == Arm.RollerState.IN && intake == Intake.RollerState.OUT;
      case REVERSE -> arm == Arm.RollerState.OUT && intake == Intake.RollerState.IN;
      case CORAL_OUT, ALGAE_OUT -> arm.isScoring();
      case TROUGH -> intake == Intake.RollerState.TROUGH_OUT;
      case NONE -> false;
    };
  }

  @Override
  public void close() {
    try (intake;
        arm;
        mode) {}
  }
}
