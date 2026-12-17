// 从驾驶站选正式路线。取消与重跑都通过禁用边沿发生。
// 不从脚本重置位姿，保留生产首段和实际命令生命周期。
package acceptance;

import frc.robot.robotstate.PoseState;
import sim.SimDriver.Mode;
import sim.SimDriver.Pad;

final class AutoScenarios {
  static void route(Scenario s, String scenario, PoseState pose) {
    String route =
        switch (scenario) {
          case "straight", "disable" -> "straight";
          case "arc", "restart" -> "arc";
          default -> throw new IllegalArgumentException(scenario);
        };
    s.select(Mode.AUTO, route);
    s.waitFor("路线预览与定位", () -> pose.healthy() && s.output("Auto/Name").equals(route));
    start(s);
    if (scenario.equals("disable") || scenario.equals("restart")) {
      s.hold("运行中取消前行驶", Pad.CENTER, 0.55);
      if (scenario.equals("disable")) return;
      s.disable();
      s.waitFor("等待取消", () -> s.output("Auto/Result").equals("CANCELLED") && pose.healthy());
      start(s);
    }
    s.waitFor("路线终态", () -> !s.output("Auto/Result").equals("RUNNING"));
    s.hold("观察停车", Pad.CENTER, 0.35);
  }

  private static void start(Scenario s) {
    s.enable();
    s.waitFor(
        "确认启动",
        () -> {
          String result = s.output("Auto/Result");
          if (result.equals("FAULT") || result.equals("TIMEOUT"))
            throw new IllegalStateException("启动失败 " + s.output("Auto/Reason"));
          return result.equals("RUNNING");
        });
  }
}
