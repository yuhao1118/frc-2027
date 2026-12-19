// 选择实际 recovery 练习，达到行驶速度再暂时切断轮组目标。
// 扰动按时间解除，与跟随器是否报告受阻无关。
package frc.robot.auto;

import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import org.wpilib.simulation.SimDeviceSim;

public final class RecoveryScenarios {
  public static void brief(SimSession session, PoseState pose) {
    interruptDrive(session, pose, .20);
    AutoScenarios.waitForStop(session);
  }

  public static void release(SimSession session, PoseState pose) {
    interruptDrive(session, pose, .60);
    AutoScenarios.waitForStop(session);
  }

  public static void blocked(SimSession session, PoseState pose) {
    interruptDrive(session, pose, 1.8);
    AutoScenarios.waitForStop(session);
  }

  public static void cancel(SimSession session, PoseState pose) {
    interruptDrive(session, pose, .48);
    session.waitFor("开始重试", () -> session.output("Auto/Recovery").equals("RETRYING"));
    // 下一步由整车入口统一禁用。
  }

  private static void interruptDrive(SimSession session, PoseState pose, double seconds) {
    AutoScenarios.selectAndStart(session, pose, "recovery", "straight");
    session.waitFor("实际向前运动", () -> pose.getVelocity().vx > .7);
    var input = new SimDeviceSim("6766:Drive").getBoolean("InhibitModules");
    session.inject("暂时撤销轮组目标", input, seconds);
  }
}
