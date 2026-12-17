// 通过手柄端口 0 操作生产绑定，动作与退出条件按驾驶顺序排列。
// 只读状态用于决定何时发下一个输入，最终判据在离线 JUnit 中。
package acceptance;

import frc.robot.robotstate.PoseState;
import sim.SimDriver.Pad;

final class TeleopScenarios {
  static void elevator(Scenario s) {
    s.enable();
    s.waitFor(
        "冷启动复位",
        () -> s.flag("Elevator/Initialized") && s.output("Superstructure/State").equals("IDLE"));
    move(s, "MOVE_UPPER", new Pad(true, 0, 0, 0, false, true, false));
    move(s, "MOVE_LOWER", new Pad(true, 0, 0, 0, false, false, true));
  }

  private static void move(Scenario s, String state, Pad press) {
    s.hold(state, press, 0.12);
    s.waitFor("等待 " + state, () -> s.output("Superstructure/State").equals(state));
    s.hold("松开十字键", Pad.CENTER, 0.10);
    s.waitFor("等待请求完成", () -> s.output("Superstructure/RequestStatus").equals("SUCCESS"));
  }

  static void drive(Scenario s, PoseState pose) {
    s.waitFor("等待精确定位", pose::precise);
    s.enable();
    s.hold("前进", new Pad(true, 0, -0.4, 0, false, false, false), 0.4);
    s.hold("回中", Pad.CENTER, 0.35);
    s.waitFor("对位前定位", pose::precise);
    var right = new Pad(true, 0, 0, 0, true, false, false);
    s.hold("侧向对齐", right, 0.12);
    s.waitFor("辅助启动", () -> s.output("Assist/Result").equals("RUNNING"));
    s.hold("转向接管", new Pad(true, 0, 0, 0.4, true, false, false), 0.15);
    s.waitFor("确认接管", () -> s.output("Assist/Result").equals("MANUAL_OVERRIDE"));
    s.hold("持续按住", right, 0.3);
    s.hold("全部释放", Pad.CENTER, 0.15);
    s.hold("重新按下", right, 0.12);
    s.waitFor("辅助重新启动", () -> s.output("Assist/Result").equals("RUNNING"));
    s.hold("拔出手柄", Pad.UNPLUGGED, 0.4);
  }
}
