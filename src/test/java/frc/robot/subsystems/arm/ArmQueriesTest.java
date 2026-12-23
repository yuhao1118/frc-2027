// 交给原生仿真设备完成绝对角校准，单独控制时间检查稳定判定和去抖。
// 输入和动作在同一周期的顺序与整车一致。
package frc.robot.subsystems.arm;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.arm.Arm.RollerState;
import frc.robot.support.FakeArmIO;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class ArmQueriesTest {
  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @ParameterizedTest
  @ValueSource(ints = {-1, 1})
  void absoluteEncoderChoosesTheCorrectHalfTurn(int sign) {
    var config = ArmConfig.subzero();
    try (var writer = new TalonFXLimitWriter();
        var sim = new ArmIOSim(config, writer)) {
      var ports = sim.ports();
      var frame = new ArmIO.ArmIOInputs();
      sim.setPivotPositionRad(0);
      sim.updateInputs(frame);
      assertFalse(frame.initialized);
      for (int i = 0; i < 100 && !frame.initialized; i++) {
        ports.pivot().setSupplyVoltage(12);
        ports.roller().setSupplyVoltage(12);
        ports.encoder().setSupplyVoltage(12);
        ports.encoder().setRawPosition(.7209 + sign * .5 / 2.2222);
        Timer.delay(.01);
        sim.updateInputs(frame);
      }
      assertTrue(frame.connected && frame.initialized);
      assertEquals(sign * Math.PI, frame.positionRad, .01);
      assertEquals(0, frame.appliedVolts, .01);
    }
  }

  @Test
  void aSettledMechanismCanRecoverAfterADisturbanceButAStallTimesOut() {
    SimHooks.pauseTiming();
    var io = new FakeArmIO();
    try (var arm = new Arm(io, ArmConfig.subzero(), () -> true, new PowerState())) {
      io.initialized = false;
      arm.readInputs();
      arm.runRoller(RollerState.IN);
      assertTrue(io.stopped);
      io.initialized = true;
      arm.readInputs();
      arm.followPivot(Math.PI, Math.PI, false);
      SimHooks.stepTiming(4);
      arm.followPivot(Math.PI, Math.PI, false);
      assertTrue(arm.ready());
      io.velocityRadS = .6;
      arm.readInputs();
      arm.followPivot(Math.PI, Math.PI, false);
      assertFalse(arm.ready());
      assertFalse(arm.motionTimedOut());
      SimHooks.stepTiming(3.1);
      arm.followPivot(Math.PI, Math.PI, false);
      assertTrue(arm.motionTimedOut());
      assertTrue(io.stopped);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void statorCurrentMustStayAboveAndBelowThreshold() {
    SimHooks.pauseTiming();
    var io = new FakeArmIO();
    try (var arm = new Arm(io, ArmConfig.subzero(), () -> true, new PowerState())) {
      arm.readInputs();
      arm.runRoller(RollerState.IN);
      io.rollerStatorCurrentAmps = 35;
      SimHooks.stepTiming(.14);
      arm.readInputs();
      assertFalse(arm.hasObject());
      SimHooks.stepTiming(.02);
      arm.readInputs();
      assertTrue(arm.hasPiece());
      arm.runRoller(RollerState.ALGAE_IDLE);
      arm.readInputs();
      assertFalse(arm.hasObject());
      SimHooks.stepTiming(.10);
      arm.readInputs();
      assertTrue(arm.hasObject());
      assertFalse(arm.observationValid());
      io.rollerStatorCurrentAmps = 0;
      SimHooks.stepTiming(.17);
      arm.readInputs();
      assertTrue(arm.hasObject());
      SimHooks.stepTiming(.10);
      arm.readInputs();
      assertFalse(arm.hasObject());
      arm.runRoller(RollerState.SLOW_OUT);
      arm.readInputs();
      assertFalse(arm.pieceCleared());
      SimHooks.stepTiming(.16);
      arm.readInputs();
      assertTrue(arm.pieceCleared());
      io.connected = false;
      arm.readInputs();
      arm.runRoller(RollerState.IN);
      assertFalse(arm.hasPiece());
      assertFalse(arm.pieceCleared());
      assertTrue(io.stopped);
      assertEquals(0, io.rollerAppliedVolts);
    } finally {
      SimHooks.resumeTiming();
    }
  }
}
