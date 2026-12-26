// 驾驶站一次只选一个 Utility。响应按自身终态结束，电压辨识在低速段中断。
// 场景只操作驾驶站，不取模型位置或改动电机信号。
package frc.robot.drive;

import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import sim.GamepadState;
import sim.SimDriver.Mode;

public final class CalibrationScenarios {
  private CalibrationScenarios() {}

  public static void run(SimSession s, PoseState pose, String option, boolean cancel) {
    s.select(Mode.UTILITY, option);
    s.reportOnTimeout(
        "RobotState/Pose/Quality", "Response/Result", "Drive/Request", "SysId/Result");
    s.hold("等待电机信号与相机", GamepadState.xbox(), .8);
    s.waitFor("取得场地基准", pose::precise, () -> 5);
    s.enable();
    if (cancel) {
      s.hold("低速段中止", GamepadState.xbox(), .45);
    } else {
      s.waitFor(
          "动作终态",
          () ->
              !s.output("Response/Result").isEmpty()
                  && !"RUNNING".equals(s.output("Response/Result")),
          () -> 13);
      s.hold("确认停稳，无下一项", GamepadState.xbox(), .5);
    }
  }
}
