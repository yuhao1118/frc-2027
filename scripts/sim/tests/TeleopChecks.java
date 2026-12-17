// 按真实输入、请求、运动和结束顺序验证电梯与驾驶辅助。
// 以本次上升沿和状态变化为准，排除按键送达前的旧结果。
package acceptance;

import static acceptance.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import acceptance.SimLog.Frame;
import frc.robot.subsystems.elevator.ElevatorConfig;
import java.util.List;

final class TeleopChecks {
  static void elevator(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var a = run.active();
    String init = "RealOutputs/Elevator/Initialized";
    assertFalse(a.getFirst().flag(init), "未经历冷启动");
    int ready = find(a, 0, "电梯复位", f -> f.flag(init));
    assertEquals(
        0,
        a.get(ready).number("RealOutputs/Elevator/Position"),
        ElevatorConfig.combatA().toleranceMeters());
    assertTrue(ready > 0);
    int upper = move(a, ready, "Up", "MOVE_UPPER", 1.1);
    move(a, upper, "Down", "MOVE_LOWER", 0.2);
    assertEquals("IDLE", run.after().getLast().output("Superstructure/RequestStatus"));
  }

  private static int move(List<Frame> a, int from, String direction, String state, double target) {
    String key = "Driver/Dpad" + direction;
    int press = find(a, from, key, f -> f.flag(key));
    assertTrue(press > 0, "缺按键前的中立值");
    assertTrue(a.get(press).flag("Driver/Connected"));
    assertFalse(a.get(press - 1).flag(key), "缺按键上升沿");
    int start =
        find(
            a,
            press,
            state,
            f ->
                state.equals(f.output("Superstructure/State"))
                    && "RUNNING".equals(f.output("Superstructure/RequestStatus")));
    int moving =
        find(
            a,
            start,
            "运动",
            f ->
                !f.flag("RealOutputs/Elevator/AtGoal")
                    && Math.abs(f.number("RealOutputs/Elevator/Velocity")) > 0.05);
    int finish =
        find(a, moving, "请求终态", f -> !"RUNNING".equals(f.output("Superstructure/RequestStatus")));
    Frame last = a.get(finish);
    assertFalse(last.flag(key), "未松开");
    assertEquals("SUCCESS", last.output("Superstructure/RequestStatus"), last.summary());
    assertTrue(last.flag("RealOutputs/Elevator/AtGoal"));
    var config = ElevatorConfig.combatA();
    assertEquals(target, last.number("RealOutputs/Elevator/Goal"), 1e-6);
    double position = last.number("RealOutputs/Elevator/Position");
    assertEquals(target, position, config.toleranceMeters());
    assertTrue(Math.abs(last.number("RealOutputs/Elevator/Velocity")) < config.settleVelocityMps());
    assertEquals("IDLE", last.output("Superstructure/State"));
    // 与生产 Debouncer 一样，从最后一次超差开始计时。
    int previous = finish - 1;
    while (previous > moving && withinTarget(a.get(previous), target, config)) previous--;
    double stable = last.time() - a.get(previous).time();
    assertTrue(
        previous < finish - 1 && stable >= config.settleSeconds(), "停稳证据不足 " + stable + " s");
    System.out.printf(
        "%s %.3f → %.3f s, %.4f m%n", state, a.get(press).time(), last.time(), position);
    return finish;
  }

  private static boolean withinTarget(Frame frame, double target, ElevatorConfig config) {
    return Math.abs(frame.number("RealOutputs/Elevator/Position") - target)
            < config.toleranceMeters()
        && Math.abs(frame.number("RealOutputs/Elevator/Velocity")) < config.settleVelocityMps();
  }

  static void drive(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var a = run.active();
    int drive =
        find(
            a,
            0,
            "手柄前推与行驶",
            f ->
                f.flag("Driver/Connected")
                    && f.number("Driver/Forward") > 0.3
                    && "Velocity".equals(f.output("Drive/Request"))
                    && f.speed() > 0.1);
    int center =
        find(a, drive, "手柄回中", f -> f.flag("Driver/Connected") && f.number("Driver/Forward") == 0);
    int start = find(a, center, "侧向对齐", TeleopChecks::started);
    int manual =
        find(
            a,
            start,
            "主动接管",
            f ->
                f.flag("Driver/LateralAlign")
                    && Math.abs(f.number("Driver/Turn")) > 0.15
                    && f.output("Assist/Result").equals("MANUAL_OVERRIDE"));
    int release = find(a, manual, "释放按键", f -> !f.flag("Driver/LateralAlign"));
    assertTrue(a.get(release).time() - a.get(manual).time() > 0.2, "没有持续按住");
    for (Frame f : a.subList(manual, release)) {
      assertEquals("MANUAL_OVERRIDE", f.output("Assist/Result"));
      assertFalse(f.event("Align/LATERAL", "INITIALIZE"), "未释放即重启");
    }
    int restart = find(a, release, "重新对齐", TeleopChecks::started);
    int unplug = find(a, restart, "断连", f -> !f.flag("Driver/Connected"));
    find(
        a,
        unplug,
        "断连停车",
        f ->
            "Idle".equals(f.output("Drive/Request"))
                && "CANCELLED".equals(f.output("Assist/Result")));
    System.out.printf(
        "接管 %.3f，重按 %.3f，断连 %.3f s%n",
        a.get(manual).time(), a.get(restart).time(), a.get(unplug).time());
  }

  private static boolean started(Frame f) {
    return f.flag("Driver/LateralAlign")
        && f.event("Align/LATERAL", "INITIALIZE")
        && f.output("Assist/Result").equals("RUNNING");
  }
}
