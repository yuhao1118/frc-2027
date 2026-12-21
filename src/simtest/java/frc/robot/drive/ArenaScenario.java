// 练习场固定驾驶输入。只通过驾驶站发手柄和启停，判定使用本次源日志。
// 直线冲刺留出刹车区，顶墙后下达明确的后退请求，穿门时保持车头不转。
package frc.robot.drive;

import frc.robot.auto.AutoScenarios;
import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import org.frcsim.course.Course;
import sim.GamepadState;
import sim.SimDriver.Mode;

public final class ArenaScenario {
  private ArenaScenario() {}

  public static void start(SimSession session, PoseState pose) {
    session.select(Mode.TELEOP, "Teleop");
    session.waitFor("等待驾驶就绪", pose::healthy);
    session.enable();
  }

  public static void tour(SimSession s, PoseState pose) {
    start(s, pose);
    var pad = GamepadState.xbox();
    s.hold("沿西侧向北开", pad.leftStick(-.61, 0), .1);
    s.waitFor("驶过直道进入桩区", () -> pose.getPose().getY() >= 11.95);
    s.hold("北区停车", pad, .62);
    s.hold("回到障碍区", pad.leftStick(.61, 0), .1);
    s.waitFor("回到南区起跑线一侧", () -> pose.getPose().getY() <= 4.45);
    s.hold("回中停稳", pad, .73);
  }

  public static void obstacle(SimSession s, PoseState pose) {
    for (var c : Course.values()) {
      String route = "course-" + c.id();
      s.select(Mode.AUTO, route);
      s.waitFor(
          "自由场预览 " + route,
          () -> s.output("Auto/Name").equals(route) && s.integer("Auto/Gates") > 0);
    }
    AutoScenarios.complete(s, pose, "practice-obstacle");
    s.hold("独立停车计时", GamepadState.xbox(), .45);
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
