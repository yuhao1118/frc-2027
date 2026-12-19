// 从驾驶站选正式路线。取消与重跑都通过禁用边沿发生。
// 不从脚本重置位姿，保留生产首段和实际命令生命周期。
package frc.robot.auto;

import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import sim.GamepadState;
import sim.SimDriver.Mode;
import sim.SimDriver.Station;

public final class AutoScenarios {
  public static void complete(SimSession session, PoseState pose, String route) {
    selectAndStart(session, pose, route);
    waitForStop(session);
  }

  public static void completeRed(SimSession session, PoseState pose, String route) {
    session.reportOnTimeout("Auto/Result", "Auto/Reason");
    session.select(Station.RED, Mode.AUTO, route);
    session.waitFor("红方路线预览与定位", () -> pose.healthy() && session.output("Auto/Name").equals(route));
    start(session);
    waitForStop(session);
  }

  public static void disable(SimSession session, PoseState pose) {
    selectAndStart(session, pose, "straight");
    session.hold("运行中取消前行驶", GamepadState.xbox(), 0.55);
    // 场景结束时统一回中并禁用。
  }

  public static void restart(SimSession session, PoseState pose) {
    selectAndStart(session, pose, "arc");
    session.hold("运行中取消前行驶", GamepadState.xbox(), 0.55);
    session.disable();
    session.waitFor(
        "等待取消", () -> session.output("Auto/Result").equals("CANCELLED") && pose.healthy());
    start(session);
    waitForStop(session);
  }

  private static void selectAndStart(SimSession session, PoseState pose, String route) {
    session.reportOnTimeout("Auto/Result", "Auto/Reason");
    session.select(Mode.AUTO, route);
    session.waitFor("路线预览与定位", () -> pose.healthy() && session.output("Auto/Name").equals(route));
    start(session);
  }

  private static void start(SimSession session) {
    session.enable();
    session.waitFor(
        "确认启动",
        () -> {
          String result = session.output("Auto/Result");
          if (result.equals("FAULT") || result.equals("TIMEOUT"))
            throw new IllegalStateException("启动失败 " + session.output("Auto/Reason"));
          return result.equals("RUNNING");
        });
  }

  private static void waitForStop(SimSession session) {
    session.waitFor("路线终态", () -> !session.output("Auto/Result").equals("RUNNING"));
    session.hold("观察停车", GamepadState.xbox(), 0.35);
  }
}
