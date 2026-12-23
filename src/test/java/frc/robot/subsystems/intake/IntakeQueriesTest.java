// 挡光为低电平，送料状态和到位条件分别来自上拍请求和本拍实测。
// 分开核对翻转、送料与居中，断连时三个输出均停止。
package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.intake.Intake.RollerState;
import frc.robot.support.FakeIntakeIO;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.SimHooks;

class IntakeQueriesTest {
  @Test
  void blockedIsNotEnoughWithoutAnActiveRoller() {
    assertTrue(HAL.initialize());
    SimHooks.pauseTiming();
    var io = new FakeIntakeIO();
    double down = Math.toRadians(126);
    try (var intake = new Intake(io, IntakeConfig.subzero(), () -> true, new PowerState())) {
      io.linebreak = false;
      intake.readInputs();
      assertTrue(intake.hasCoral());
      assertFalse(intake.hasPiece());
      intake.follow(down, 0, RollerState.IN, false);
      assertEquals(-6, io.rollerVolts);
      assertEquals(-8, io.centeringVolts);
      assertTrue(intake.hasPiece());
      SimHooks.stepTiming(3);
      intake.follow(down, down, RollerState.IN, false);
      assertFalse(intake.motionTimedOut());
      io.positionRad = down;
      io.velocityRadS = 1;
      intake.readInputs();
      assertFalse(intake.isDownAndStable());
      io.velocityRadS = 0;
      intake.readInputs();
      assertTrue(intake.isDownAndStable());
      intake.follow(down, down, RollerState.OUT, false);
      assertFalse(intake.pieceCleared());
      io.linebreak = true;
      intake.readInputs();
      assertTrue(intake.pieceCleared());
      io.connected = false;
      intake.readInputs();
      intake.follow(0, 0, RollerState.OUT, false);
      assertFalse(intake.pieceCleared());
      assertTrue(io.stopped);
      assertEquals(0, io.rollerVolts);
      assertEquals(0, io.centeringVolts);
    } finally {
      SimHooks.resumeTiming();
    }
  }
}
