// 练习场固定驾驶输入。只通过驾驶站发手柄和启停，判定使用本次源日志。
// 直线冲刺留出刹车区，顶墙后下达明确的后退请求，穿门时保持车头不转。
package frc.robot.drive;

import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import sim.GamepadState;
import sim.SimDriver.Mode;

public final class ArenaScenario {
  private ArenaScenario() {}

  public static void start(SimSession session, PoseState pose) {
    session.select(Mode.TELEOP, "Teleop");
    session.waitFor("等待驾驶就绪", pose::healthy);
    session.enable();
  }

  public static void grip(SimSession session, PoseState pose) {
    start(session, pose);
    var pad = GamepadState.xbox();
    session.hold("直线全速", pad.leftStick(0, -1), .77);
    session.hold("刹停", pad, 1.25);
  }

  public static void contact(SimSession session, PoseState pose) {
    start(session, pose);
    var pad = GamepadState.xbox();
    session.hold("顶住门墙", pad.leftStick(0, -.74), 1.25);
    session.hold("反向脱离", pad.leftStick(0, .58), .85);
    session.hold("停车", pad, .8);
  }

  public static void field(SimSession session, PoseState pose) {
    start(session, pose);
    var pad = GamepadState.xbox();
    session.hold("穿中门到中柱", pad.leftStick(0, -.72), 5.0);
    session.hold("倒车脱离", pad.leftStick(0, .48), .95);
    session.hold("停车", pad, .65);
  }
}
