// 用两路已知负载区分模拟配电表和主控电压。
// 通过生产 PowerIO 读回 S1 的模块，防止只写对仿真对象、设备却读错地址。
package frc.robot.subsystems.power;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import ctre.PhoenixLoads;
import java.util.ArrayList;
import org.frcsim.power.PowerBus;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.simulation.PDPSim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import wpilib.PowerPanel;

class PowerDistributionSimTest {
  @Test
  void readsSupplyAndChannelSumOnS1() {
    var expected = new PowerConfig(CANPort.CAN_S1, 13, ModuleType.CTRE);

    assertEquals(expected, PowerConfig.combatA());
    assertEquals(expected, PowerConfig.combatB());
    assertTrue(HAL.initialize());

    double previous = RobotController.getBatteryVoltage();
    var config = PowerConfig.combatA();
    var pdp = new PDPSim(config.id());

    try (var io = new PowerIOReal(config)) {
      assertTrue(pdp.getInitialized());

      pdp.setVoltage(10.6);
      RoboRioSim.setVInVoltage(10.45);
      pdp.setCurrent(0, 7.5);
      pdp.setCurrent(15, 14);
      var inputs = new PowerIO.PowerIOInputs();
      io.updateInputs(inputs, 0);

      assertTrue(inputs.connected);
      assertEquals(10.6, inputs.voltageVolts, 1e-5);
      assertEquals(10.45, inputs.controllerVolts, 1e-5);
      assertEquals(21.5, inputs.totalCurrentAmps, 1e-5);
    } finally {
      pdp.resetData();
      RoboRioSim.setVInVoltage(previous);
    }
  }

  @Test
  void eachMotorContributesOnceAndCloseRestoresHal() {
    assertTrue(HAL.initialize());

    var config = PowerConfig.combatA();
    var pdp = new PDPSim(config.id());
    var bus =
        new PowerBus(Timer::getMonotonicTimestamp, PowerBus.instantaneous(a -> 12 - .02 * a), 5);
    double original = RoboRioSim.getVInVoltage();

    try (var io = new PowerIOReal(config);
        var motor = new TalonFX(52, new CANBus())) {
      pdp.setCurrent(15, 2);
      pdp.setVoltage(10);

      try (var panel = new PowerPanel(config.id(), bus.volts())) {
        var loads = new PhoenixLoads(bus, PowerPanel.CHANNELS - 1);
        var sim = motor.getSimState();

        loads.connect("drive", sim, .005);
        assertThrows(IllegalArgumentException.class, () -> loads.connect("duplicate", sim, .005));

        var inputs = new PowerIO.PowerIOInputs();
        double deadline = Timer.getMonotonicTimestamp() + 2;

        do {
          Unmanaged.feedEnable(.5);
          double initial = bus.volts();

          assertTrue(sim.setSupplyVoltage(initial).isOK());
          assertTrue(sim.setRotorVelocity(0).isOK());
          assertTrue(motor.setControl(new VoltageOut(1.5)).isOK());

          Timer.delay(.005);
          loads.read(initial);
          var frame = bus.sample();
          panel.publish(frame, frame.voltage().after());
          var load = frame.devices().getFirst();

          assertEquals(2, frame.devices().size());
          assertEquals(initial, load.deliveredVolts(), 1e-5);

          if (!frame.complete() || load.drawnAmps() < 1) {
            continue;
          }

          io.updateInputs(inputs, 0);

          assertTrue(inputs.connected);
          assertEquals(5 + load.drawnAmps(), inputs.totalCurrentAmps, 1e-5);
          assertEquals(12 - .02 * inputs.totalCurrentAmps, inputs.voltageVolts, 1e-5);
          assertEquals(inputs.voltageVolts, inputs.controllerVolts, 1e-5);

          break;
        } while (Timer.getMonotonicTimestamp() < deadline);

        assertTrue(inputs.totalCurrentAmps > 5);
      }

      assertEquals(2, pdp.getCurrent(15));
      assertEquals(10, pdp.getVoltage());
      assertEquals(original, RoboRioSim.getVInVoltage(), 1e-5);
    } finally {
      Unmanaged.feedEnable(0);
      pdp.resetData();
    }
  }

  @Test
  void knownLoadIsCountedOnceAndExceptionsRestoreSupply() {
    assertTrue(HAL.initialize());

    var config = PowerConfig.combatA();
    double original = RoboRioSim.getVInVoltage();

    for (double load : new double[] {150, 0}) {
      var bus =
          new PowerBus(
              Timer::getMonotonicTimestamp, PowerBus.instantaneous(a -> 12 - .02 * a), load);

      try (var io = new PowerIOReal(config)) {
        assertThrows(
            IllegalStateException.class,
            () -> {
              try (var panel = new PowerPanel(config.id(), bus.volts())) {
                var frame = bus.sample();
                panel.publish(frame, frame.voltage().after());
                var inputs = new PowerIO.PowerIOInputs();
                io.updateInputs(inputs, 100);

                assertEquals(load, inputs.totalCurrentAmps, .001);
                assertEquals(12 - .02 * load, inputs.voltageVolts, .001);
                assertEquals(inputs.voltageVolts, inputs.controllerVolts, .001);
                assertEquals(inputs.voltageVolts, RobotController.getBatteryVoltage(), .001);

                throw new IllegalStateException("模拟后续装配失败");
              }
            });
      }

      assertEquals(original, RoboRioSim.getVInVoltage(), .0001);
    }
  }

  @Tag("mechanism")
  @Test
  void armRollerUsesChannelElevenAndLeavesFifteenForAuxiliary() {
    assertTrue(HAL.initialize());
    var config = PowerConfig.combatA();
    var pdp = new PDPSim(config.id());
    var bus =
        new PowerBus(Timer::getMonotonicTimestamp, PowerBus.instantaneous(a -> 12 - .01 * a), 5);
    var motors = new ArrayList<TalonFX>();
    try (var io = new PowerIOReal(config);
        var panel = new PowerPanel(config.id(), bus.volts())) {
      var loads = new PhoenixLoads(bus, PowerPanel.CHANNELS - 1);
      for (int i = 0; i < 16; i++) {
        motors.add(new TalonFX(30 + i, new CANBus()));
      }
      for (int i = 0; i < 15; i++) {
        loads.connect("motor" + i, motors.get(i).getSimState(), .005);
      }
      assertThrows(
          IllegalArgumentException.class,
          () -> loads.connect("extra", motors.get(15).getSimState(), .005));
      double deadline = Timer.getMonotonicTimestamp() + 2;
      do {
        Unmanaged.feedEnable(.5);
        for (int i = 0; i < 15; i++) {
          assertTrue(motors.get(i).getSimState().setSupplyVoltage(bus.volts()).isOK());
        }
        assertTrue(motors.get(11).setControl(new VoltageOut(1.5)).isOK());
        Timer.delay(.01);
        loads.read(bus.volts());
        var frame = bus.sample();
        panel.publish(frame, frame.voltage().after());
        assertEquals(16, frame.devices().size());
        if (!frame.complete() || pdp.getCurrent(11) < 1) {
          continue;
        }
        assertEquals(5, pdp.getCurrent(15), 1e-6);
        for (int i = 0; i < 15; i++) {
          if (i != 11) {
            assertEquals(0, pdp.getCurrent(i), 1e-6);
          }
        }
        var inputs = new PowerIO.PowerIOInputs();
        io.updateInputs(inputs, 0);
        assertEquals(pdp.getCurrent(11) + 5, inputs.totalCurrentAmps, 1e-5);
        return;
      } while (Timer.getMonotonicTimestamp() < deadline);
      fail("未读到独立的臂辊取电");
    } finally {
      Unmanaged.feedEnable(0);
      for (var motor : motors) {
        motor.close();
      }
      pdp.resetData();
    }
  }
}
