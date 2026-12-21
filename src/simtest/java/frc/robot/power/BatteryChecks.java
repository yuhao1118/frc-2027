// 从整车源日志按相邻配电快照复算电量和支路电流。任一物理源失效都使本次数据作废。
// 设备按自己的周期取最近已写入的电压。禁用和模式切换不能偷偷更换电池。
package frc.robot.power;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.sim.WorldOptions;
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

  private BatteryChecks() {}

  public static void verify(List<SimLog> runs, WorldOptions options) {
    Frame previous = null;
    Frame earlier = null;
    for (var run : runs) {
      var start = run.active().getFirst();
      assertArrayEquals(DEVICES, start.strings(KEY + "Devices"));
      System.out.printf(
          "开局电池 %s %s  V=%.5f I=%.4f Ah=%.8f",
          options.battery(),
          options.condition(),
          start.number(KEY + "BusVolts"),
          start.number(KEY + "TotalAmps"),
          start.number(KEY + "AmpHours"));
      if (options.battery().equals("agm"))
        System.out.printf(
            " z=%.8f p=%.6f", start.number(KEY + "Charge"), start.number(KEY + "SlowDropVolts"));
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
        verifyLoads(frame);
        if (previous != null) {
          verifyEnergy(previous, frame);
          if (earlier != null) verifyDelivery(earlier, previous, frame);
        }
        earlier = previous;
        previous = frame;
      }
      for (var frame : run.after()) {
        verifyEnergy(previous, frame);
        earlier = previous;
        previous = frame;
      }
      assertTrue(
          run.after().getLast().number(KEY + "AmpHours")
              > run.active().getLast().number(KEY + "AmpHours"),
          "禁用仍有常驻耗电");
    }
  }

  private static void verifyLoads(Frame f) {
    var signed = f.numbers(KEY + "SignedAmps");
    var drawn = f.numbers(KEY + "DrawnAmps");
    assertEquals(DEVICES.length, drawn.length);
    assertEquals(drawn.length, signed.length);
    for (int i = 0; i < drawn.length; i++) assertEquals(Math.max(0, signed[i]), drawn[i], 1e-9);
    double total = Arrays.stream(drawn).sum();
    assertEquals(5, drawn[10], 1e-9);
    assertEquals(total, f.number(KEY + "TotalAmps"), 1e-7);
    assertEquals(total, f.number("Power/Inputs/TotalCurrentAmps"), 1e-7);
    assertEquals(
        total,
        f.number(KEY + "DriveAmps")
            + f.number(KEY + "SteerAmps")
            + f.number(KEY + "ElevatorAmps")
            + f.number(KEY + "AuxiliaryAmps"),
        1e-7);
    assertEquals(f.number(KEY + "RawVolts"), f.number(KEY + "BusVolts"), 1e-7);
    assertEquals(f.number(KEY + "BusVolts"), f.number(KEY + "ControllerVolts"), 1e-6);
    assertEquals(
        f.number(KEY + "BusVolts"), f.number("RealOutputs/RobotState/Power/VoltageVolts"), 1e-6);
  }

  // 前一帧的负载覆盖整个区间。切换后的电流和瞬时压降不能提前用于这个区间。
  private static void verifyEnergy(Frame a, Frame b) {
    double dt = b.number(KEY + "Time") - a.number(KEY + "Time");
    assertTrue(dt >= 0 && Double.isFinite(dt));
    assertEquals(dt, b.number(KEY + "Duration"), 1e-7);
    double average = (a.number(KEY + "RawVolts") + b.number(KEY + "BeforeVolts")) / 2;
    double ah = a.number(KEY + "TotalAmps") * dt / 3600;
    assertEquals(a.number(KEY + "AmpHours") + ah, b.number(KEY + "AmpHours"), 1e-9);
    assertEquals(a.number(KEY + "WattHours") + ah * average, b.number(KEY + "WattHours"), 1e-9);
    assertEquals(
        b.number(KEY + "AmpHours"), Arrays.stream(b.numbers(KEY + "DeviceAh")).sum(), 1e-9);
    assertEquals(
        b.number(KEY + "WattHours"), Arrays.stream(b.numbers(KEY + "DeviceWh")).sum(), 1e-9);
  }

  private static void verifyDelivery(Frame earlier, Frame previous, Frame frame) {
    var delivered = frame.numbers(KEY + "DeliveredVolts");
    var time = frame.numbers(KEY + "DeliveredAt");
    assertEquals(DEVICES.length, delivered.length);
    for (int i = 0; i < 10; i++) {
      // Notifier 可能在主线程写母线的同时给一组设备供电，跨过写入点的回调不能拆成两批。
      double volts = previous.number(KEY + "BusVolts");
      if (i < 8
          && time[i] <= previous.number(KEY + "WrittenAt") + .005
          && Math.abs(delivered[i] - volts) > .00001) volts = earlier.number(KEY + "BusVolts");
      assertEquals(volts, delivered[i], .00001, DEVICES[i]);
    }
  }
}
