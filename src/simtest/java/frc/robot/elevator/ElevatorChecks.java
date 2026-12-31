// 按冷启动复位、按键上升沿、请求、运动和结束顺序验证电梯。
// 上下位分别检查独立的预期高度和稳定时间，不能沿用上次到位结果。
package frc.robot.elevator;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.elevator.ElevatorConfig.Arrival;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.List;

public final class ElevatorChecks {
  public static void moveUpAndDown(SimLog run) {
    int upper = moveUp(run);
    move(run.active(), upper, "Down", "MOVE_LOWER", 0.2);
    assertEquals("IDLE", run.after().getLast().output("Superstructure/RequestStatus"));
  }

  public static int moveUp(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var active = run.active();
    String init = "RealOutputs/Elevator/Initialized";

    assertFalse(active.getFirst().flag(init), "未经历冷启动");
    int ready = find(active, 0, "电梯复位", f -> f.flag(init));
    assertEquals(
        0,
        active.get(ready).number("RealOutputs/Elevator/Position"),
        ElevatorConfig.combatA().arrival().toleranceMeters());
    assertTrue(ready > 0);

    return move(active, ready, "Up", "MOVE_UPPER", 1.1);
  }

  private static int move(
      List<Frame> active, int from, String direction, String state, double target) {
    String key = "Driver/Dpad" + direction;
    int press = find(active, from, key, f -> f.flag(key));

    assertTrue(press > 0, "缺按键前的中立值");
    assertTrue(active.get(press).flag("Driver/Connected"));
    assertFalse(active.get(press - 1).flag(key), "缺按键上升沿");
    int start =
        find(
            active,
            press,
            state,
            f ->
                state.equals(f.output("Superstructure/State"))
                    && "RUNNING".equals(f.output("Superstructure/RequestStatus")));
    int moving =
        find(
            active,
            start,
            "运动",
            f ->
                !f.flag("RealOutputs/Elevator/AtGoal")
                    && Math.abs(f.number("RealOutputs/Elevator/Velocity")) > 0.05);
    int finish =
        find(
            active,
            moving,
            "请求终态",
            f -> !"RUNNING".equals(f.output("Superstructure/RequestStatus")));
    Frame last = active.get(finish);

    assertFalse(last.flag(key), "未松开");
    assertEquals(
        "SUCCESS",
        last.output("Superstructure/RequestStatus"),
        last.summary("Superstructure/RequestStatus", "Elevator/FaultReason"));
    assertTrue(last.flag("RealOutputs/Elevator/AtGoal"));
    var arrival = ElevatorConfig.combatA().arrival();
    assertEquals(target, last.number("RealOutputs/Elevator/Goal"), 1e-6);
    double position = last.number("RealOutputs/Elevator/Position");
    assertEquals(target, position, arrival.toleranceMeters());
    assertTrue(
        Math.abs(last.number("RealOutputs/Elevator/Velocity")) < arrival.settleVelocityMps());
    assertEquals("IDLE", last.output("Superstructure/State"));

    // 与生产 Debouncer 一样，从最后一次超差开始计时。
    int previous = finish - 1;

    while (previous > moving && withinTarget(active.get(previous), target, arrival)) {
      previous--;
    }

    double stable = last.time() - active.get(previous).time();
    assertTrue(
        previous < finish - 1 && stable >= arrival.settleSeconds(), "停稳证据不足 " + stable + " s");
    System.out.printf(
        "%s %.3f → %.3f s, %.4f m%n", state, active.get(press).time(), last.time(), position);

    return finish;
  }

  private static boolean withinTarget(Frame frame, double target, Arrival arrival) {
    return Math.abs(frame.number("RealOutputs/Elevator/Position") - target)
            < arrival.toleranceMeters()
        && Math.abs(frame.number("RealOutputs/Elevator/Velocity")) < arrival.settleVelocityMps();
  }
}
