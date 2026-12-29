// 人工推进送料时间，只观察挡光和阻挡开关。
// 取消和切换手动模式必须打断等待，已到达的物料可以跨禁用保留。
package combata.installation;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.intake.Intake;
import frc.robot.superstructure.GameContext.Feeding;
import frc.robot.superstructure.GameContext.Transfer;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DIOSim;
import org.wpilib.simulation.SimDeviceSim;

class MaterialSimulationTest {
  private double now;
  private final Feeding intake =
      new Feeding(Transfer.INTAKE, Arm.RollerState.IDLE, Intake.RollerState.IN);
  private final Feeding handoff =
      new Feeding(Transfer.HANDOFF, Arm.RollerState.IN, Intake.RollerState.OUT);

  @Test
  void twoSensorsFollowActualContinuousFeeding() {
    assertTrue(HAL.initialize());
    var beam = new DIOSim(9);
    try (var material = new MaterialSimulation(() -> now, beam)) {
      material.update(intake);
      now = .45;
      material.update(Feeding.OFF);
      now = .6;
      material.update(intake);
      assertTrue(beam.getValue());
      now = 1.11;
      material.update(intake);
      assertFalse(beam.getValue());
      material.update(Feeding.OFF);
      assertFalse(beam.getValue());
      material.update(handoff);
      now += .51;
      material.update(handoff);
      assertTrue(beam.getValue());
      assertTrue(material.blocked());
      var slow = new Feeding(Transfer.CORAL_OUT, Arm.RollerState.SLOW_OUT, Intake.RollerState.OFF);
      var fast = new Feeding(Transfer.CORAL_OUT, Arm.RollerState.OUT, Intake.RollerState.OFF);
      material.update(slow);
      now += .12;
      material.update(fast);
      assertTrue(material.blocked());
      now += .04;
      material.update(fast);
      assertFalse(material.blocked());
    }
  }

  @Test
  void manualModeAndStoppedRollerCannotGenerateAnEvent() {
    assertTrue(HAL.initialize());
    var beam = new DIOSim(9);
    try (var material = new MaterialSimulation(() -> now, beam)) {
      var automatic = new SimDeviceSim("sim:material").getBoolean("automatic");
      var blocked = new SimDeviceSim("sim:arm:rollerBlocked").getBoolean("blocked");
      var clear = new SimDeviceSim("sim:intake:linebreak").getBoolean("clear");
      material.update(intake);
      now = .49;
      automatic.set(false);
      material.update(intake);
      now += 2;
      material.update(intake);
      assertTrue(beam.getValue());
      clear.set(false);
      blocked.set(true);
      material.update(Feeding.OFF);
      assertFalse(beam.getValue());
      assertTrue(material.blocked());
      automatic.set(true);
      var idle = new Feeding(Transfer.HANDOFF, Arm.RollerState.IN, Intake.RollerState.OFF);
      material.update(idle);
      now += 1;
      material.update(idle);
      assertFalse(beam.getValue());
      material.update(handoff);
      now += .49;
      material.update(handoff);
      assertFalse(beam.getValue());
      now += .02;
      material.update(handoff);
      assertTrue(beam.getValue());
    }
  }
}
