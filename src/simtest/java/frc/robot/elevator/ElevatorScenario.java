// 复位后通过十字键上行再下行，按生产请求状态推进。
// 使能期间遇到电梯故障立即停止，交给会话统一回中、禁用和断开。
package frc.robot.elevator;

import frc.robot.support.SimSession;
import sim.SimDriver.Mode;
import sim.SimDriver.Pad;

public final class ElevatorScenario {
  public static void moveUpAndDown(SimSession session) {
    session.reportOnTimeout(
        "Superstructure/State", "Superstructure/RequestStatus", "Elevator/FaultReason");
    session.checkWhileEnabled(
        () -> {
          if (session.output("Superstructure/State").equals("FAULT_LATCHED"))
            throw new IllegalStateException("电梯故障 " + session.output("Elevator/FaultReason"));
        });
    session.select(Mode.TELEOP, "Teleop");
    session.enable();
    session.waitFor(
        "冷启动复位",
        () ->
            session.flag("Elevator/Initialized")
                && session.output("Superstructure/State").equals("IDLE"));
    move(session, "MOVE_UPPER", new Pad(true, 0, 0, 0, false, true, false));
    move(session, "MOVE_LOWER", new Pad(true, 0, 0, 0, false, false, true));
  }

  private static void move(SimSession session, String state, Pad press) {
    session.hold(state, press, 0.12);
    session.waitFor("等待 " + state, () -> session.output("Superstructure/State").equals(state));
    session.hold("松开十字键", Pad.CENTER, 0.10);
    session.waitFor(
        "等待请求完成", () -> session.output("Superstructure/RequestStatus").equals("SUCCESS"));
  }
}
