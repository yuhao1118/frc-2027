// 从整车源日志按相邻配电快照复算电量和支路电流。任一物理源失效都使本次数据作废。
// 设备按自己的周期取最近已写入的电压。禁用和模式切换不能偷偷更换电池。
package frc.robot.power;

import static org.junit.jupiter.api.Assertions.*;

import combata.world.WorldOptions;
import frc.robot.RobotVariant;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.Arrays;
import java.util.List;

public final class BatteryChecks {
  static final String KEY = "RealOutputs/Simulation/Battery/";
  private static final String[] DEVICES = {
    "Drive0",
    "Drive1",
    "Drive2",
    "Drive3",
    "Steer0",
    "Steer1",
    "Steer2",
    "Steer3",
    "Elevator0",
    "Elevator1",
    "Auxiliary"
  };

  private static final String[] SUBZERO = {
    "Drive0",
    "Drive1",
    "Drive2",
    "Drive3",
    "Steer0",
    "Steer1",
    "Steer2",
    "Steer3",
    "Elevator0",
    "Elevator1",
    "ArmPivot",
    "ArmRoller",
    "IntakePivot",
    "IntakeRoller",
    "IntakeCentering",
    "Auxiliary"
  };

  private BatteryChecks() {}

  public static void verify(List<SimLog> runs, WorldOptions options) {
    String[] devices = DEVICES;

    if (options.variant() == RobotVariant.SUBZERO) {
      devices = SUBZERO;
    }

    Frame previous = null;

    for (var run : runs) {
      var start = run.active().getFirst();
      assertArrayEquals(devices, start.strings(KEY + "Devices"));
      System.out.printf(
          "开局电池 %s %s  V=%.5f I=%.4f Ah=%.8f",
          options.battery(),
          options.condition(),
          start.number(KEY + "BusVolts"),
          start.number(KEY + "TotalAmps"),
          start.number(KEY + "AmpHours"));

      if (options.battery().equals("agm")) {
        System.out.printf(
            " z=%.8f p=%.6f", start.number(KEY + "Charge"), start.number(KEY + "SlowDropVolts"));
      }

      System.out.println();

      for (var frame : run.active()) {
        assertTrue(
            frame.flag(KEY + "Valid"),
            () ->
                "物理供电无效 @"
                    + frame.time()
                    + " s，读数年龄 "
                    + Arrays.toString(frame.numbers(KEY + "AgeSeconds")));
        assertTrue(frame.flag(KEY + "RunValid"), "本轮存在物理电流缺测");
        verifyLoads(frame, devices);

        if (previous != null) {
          verifyEnergy(previous, frame, devices);
        }

        previous = frame;
      }

      for (var frame : run.after()) {
        verifyEnergy(previous, frame, devices);

        previous = frame;
      }

      assertTrue(
          run.after().getLast().number(KEY + "AmpHours")
              > run.active().getLast().number(KEY + "AmpHours"),
          "禁用仍有常驻耗电");
    }
  }

  private static void verifyLoads(Frame f, String[] devices) {
    var signed = f.numbers(KEY + "SignedAmps");
    var drawn = f.numbers(KEY + "DrawnAmps");
    assertEquals(devices.length, drawn.length);
    assertEquals(drawn.length, signed.length);

    for (int i = 0; i < drawn.length; i++) {
      assertEquals(Math.max(0, signed[i]), drawn[i], 1e-9);
    }

    double total = Arrays.stream(drawn).sum();
    assertEquals(5, drawn[devices.length - 1], 1e-9);
    assertEquals(5, f.number(KEY + "AuxiliaryAmps"), 1e-9);
    double extra = 0;

    if (devices == SUBZERO) {
      assertEquals(drawn[10] + drawn[11], f.number(KEY + "ArmAmps"), 1e-7);
      assertEquals(drawn[12] + drawn[13] + drawn[14], f.number(KEY + "IntakeAmps"), 1e-7);
      extra = f.number(KEY + "ArmAmps") + f.number(KEY + "IntakeAmps");
    }

    assertEquals(total, f.number(KEY + "TotalAmps"), 1e-7);
    assertEquals(total, f.number("Power/Inputs/TotalCurrentAmps"), 1e-7);
    assertEquals(
        total,
        f.number(KEY + "DriveAmps")
            + f.number(KEY + "SteerAmps")
            + f.number(KEY + "ElevatorAmps")
            + f.number(KEY + "AuxiliaryAmps")
            + extra,
        1e-7);
    assertEquals(f.number(KEY + "RawVolts"), f.number(KEY + "BusVolts"), 1e-7);
    assertEquals(f.number(KEY + "BusVolts"), f.number(KEY + "ControllerVolts"), 1e-6);
    assertEquals(
        f.number(KEY + "BusVolts"), f.number("RealOutputs/RobotState/Power/VoltageVolts"), 1e-6);
  }

  // 结算按设备时钟进行。每一小段先用旧电流积分，再换成新电流和端电压。
  private static void verifyEnergy(Frame a, Frame b, String[] devices) {
    var times = b.numbers(KEY + "SampleTimes");
    var volts = b.numbers(KEY + "SampleVolts");
    var before = b.numbers(KEY + "SampleBeforeVolts");
    var amps = b.numbers(KEY + "SampleAmps");

    assertEquals(times.length, volts.length);
    assertEquals(times.length, before.length);
    assertEquals(times.length, amps.length);
    double time = a.number(KEY + "Time");
    double current = a.number(KEY + "TotalAmps");
    double voltage = a.number(KEY + "RawVolts");
    double capacity = a.number(KEY + "AmpHours");
    double energy = a.number(KEY + "WattHours");

    for (int i = 0; i < times.length; i++) {
      double dt = times[i] - time;
      assertTrue(dt >= 0 && Double.isFinite(dt));
      double ah = current * dt / 3600;
      capacity += ah;
      energy += ah * (voltage + before[i]) / 2;

      if (i == times.length - 1) {
        assertEquals(dt, b.number(KEY + "Duration"), 1e-7);
        var delivered = b.numbers(KEY + "DeliveredVolts");
        assertEquals(devices.length, delivered.length);

        for (int j = 0; j < devices.length - 1; j++) {
          assertEquals(voltage, delivered[j], .00001, devices[j]);
        }
      }

      time = times[i];
      current = amps[i];
      voltage = volts[i];
    }

    assertEquals(time, b.number(KEY + "Time"), 1e-7);
    assertEquals(current, b.number(KEY + "TotalAmps"), 1e-7);
    assertEquals(voltage, b.number(KEY + "RawVolts"), 1e-7);
    assertEquals(capacity, b.number(KEY + "AmpHours"), 1e-9);
    assertEquals(energy, b.number(KEY + "WattHours"), 1e-9);
    assertEquals(
        b.number(KEY + "AmpHours"), Arrays.stream(b.numbers(KEY + "DeviceAh")).sum(), 1e-9);
    assertEquals(
        b.number(KEY + "WattHours"), Arrays.stream(b.numbers(KEY + "DeviceWh")).sum(), 1e-9);
  }
}
