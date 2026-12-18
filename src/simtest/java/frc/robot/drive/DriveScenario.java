// 按驾驶员的顺序前推、接管、重按并拔出手柄。
// 只读反馈用于决定何时发下一个输入，实际行为由 DriveChecks 验证。
package frc.robot.drive;

import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import sim.SimDriver.Mode;
import sim.SimDriver.Pad;

public final class DriveScenario {
  public static void overrideAndDisconnect(SimSession session, PoseState pose) {
    session.reportOnTimeout("Assist/Result");
    session.select(Mode.TELEOP, "Teleop");
    session.waitFor("等待精确定位", pose::precise);
    session.enable();
    session.hold("前进", new Pad(true, 0, -0.4, 0, false, false, false), 0.4);
    session.hold("回中", Pad.CENTER, 0.35);
    session.waitFor("对位前定位", pose::precise);
    var right = new Pad(true, 0, 0, 0, true, false, false);
    session.hold("侧向对齐", right, 0.12);
    session.waitFor("辅助启动", () -> session.output("Assist/Result").equals("RUNNING"));
    session.hold("转向接管", new Pad(true, 0, 0, 0.4, true, false, false), 0.15);
    session.waitFor("确认接管", () -> session.output("Assist/Result").equals("MANUAL_OVERRIDE"));
    session.hold("持续按住", right, 0.3);
    session.hold("全部释放", Pad.CENTER, 0.15);
    session.hold("重新按下", right, 0.12);
    session.waitFor("辅助重新启动", () -> session.output("Assist/Result").equals("RUNNING"));
    session.hold("拔出手柄", Pad.UNPLUGGED, 0.4);
  }
}
