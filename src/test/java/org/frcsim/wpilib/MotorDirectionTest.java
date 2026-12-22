// 用有符号的实际扭矩电流核对 Phoenix 两种安装朝向。
// 单台桌面 Kraken 静置，正反电压由官方控制器产生，不修改车上的配置。
package org.frcsim.wpilib;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.system.Timer;

class MotorDirectionTest {
  @Test
  void torqueSignIncludesBothSoftwareAndInstallation() {
    assertTrue(HAL.initialize());
    try (var motor = new TalonFX(54, new CANBus())) {
      var state = motor.getSimState();
      assertTrue(state.setMotorType(TalonFXSimState.MotorType.KrakenX60).isOK());
      for (boolean inverted : new boolean[] {false, true}) {
        var config = new MotorOutputConfigs();
        config.Inverted = InvertedValue.CounterClockwise_Positive;
        if (inverted) config.Inverted = InvertedValue.Clockwise_Positive;
        assertTrue(motor.getConfigurator().apply(config).isOK());
        for (boolean clockwise : new boolean[] {false, true}) {
          state.Orientation = ChassisReference.CounterClockwise_Positive;
          if (clockwise) state.Orientation = ChassisReference.Clockwise_Positive;
          for (int sign : new int[] {1, -1}) {
            for (int step = 0; step < 40; step++) {
              Unmanaged.feedEnable(.1);
              assertTrue(state.setSupplyVoltage(12).isOK());
              assertTrue(state.setRawRotorPosition(0).isOK());
              assertTrue(state.setRotorVelocity(0).isOK());
              assertTrue(motor.setControl(new VoltageOut(sign * 1.5).withEnableFOC(true)).isOK());
              Timer.delay(.005);
            }
            double amps = state.getTorqueCurrent();
            assertTrue(state.getLastStatusCode().isOK());
            double volts = state.getMotorVoltage();
            System.out.printf(
                "inverted=%b clockwise=%b demand=%d measured=%.3f V, %.3f A%n",
                inverted, clockwise, sign, volts, amps);
            if (inverted) amps = -amps;
            assertTrue(Math.abs(amps) > 1);
            assertEquals(Math.signum(volts), Math.signum(amps));
          }
        }
      }
    }
  }
}
