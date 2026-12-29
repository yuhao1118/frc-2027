// 通过驾驶站操作底盘，覆盖手动接管、断连、耐久驾驶和单次 Utility 试验。
// 只读反馈用于决定何时发下一个输入，实际行为另由日志判读。
package frc.robot.drive;

import static sim.GamepadState.Button.FACE_RIGHT;
import static sim.GamepadState.Button.LEFT_BUMPER;
import static sim.GamepadState.Button.START;

import frc.robot.RobotVariant;
import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import sim.GamepadState;
import sim.GamepadState.Button;
import sim.SimDriver.Mode;

public final class DriveScenario {
  public static void response(SimSession session, PoseState pose, String option) {
    startUtility(session, pose, option);
    session.waitFor(
        "动作终态",
        () -> {
          var result = session.output("Response/Result");
          return !result.isEmpty() && !"RUNNING".equals(result);
        },
        () -> 13);
    session.hold("确认停稳，无下一项", GamepadState.xbox(), .5);
  }

  public static void cancelSysId(SimSession session, PoseState pose, String option) {
    startUtility(session, pose, option);

    // 返回后由场景框架禁用机器人，中止本次辨识。
    session.hold("低速段中止", GamepadState.xbox(), .45);
  }

  private static void startUtility(SimSession session, PoseState pose, String option) {
    session.select(Mode.UTILITY, option);
    session.reportOnTimeout(
        "RobotState/Pose/Quality", "Response/Result", "Drive/Request", "SysId/Result");
    session.hold("等待电机信号与相机", GamepadState.xbox(), .8);
    session.waitFor("取得场地基准", pose::precise, () -> 5);
    session.enable();
  }

  // 单车连续行驶。预热只等待，开始后不根据真值修正方向。
  public static void endurance(SimSession session, PoseState pose, RobotVariant variant) {
    var pad = GamepadState.xbox();
    session.select(Mode.TELEOP, "Teleop");
    session.hold("等待设备与相机预热", pad, 5);
    session.waitFor("等待驾驶就绪", pose::healthy);
    session.enable();

    for (int i = 0; i < 6; i++) {
      // 长按切换只响应上升沿。两种车型的前进和停车时长保持一致。
      var forward = pad.leftStick(0, -.65);

      if (variant == RobotVariant.SUBZERO) {
        if (i == 1) {
          forward = forward.press(Button.BACK);
        } else if (i > 1) {
          forward = forward.press(Button.FACE_LEFT);
        }
      }

      session.hold("沿直道前进", forward, 4.5);
      session.hold("停车", pad, .55);
      session.hold("沿直道倒回", pad.leftStick(0, .65), 4.5);
      session.hold("回中", pad, .55);
    }
  }

  public static void overrideAndDisconnect(SimSession session, PoseState pose) {
    session.reportOnTimeout("Assist/Result");
    session.select(Mode.TELEOP, "Teleop");
    session.waitFor("等待精确定位", pose::precise);
    session.enable();

    var center = GamepadState.xbox();
    session.hold("前进", center.leftStick(0, -0.4), 0.4);
    session.hold("回中", center, 0.35);
    session.waitFor("对位前定位", pose::precise);

    var align = center.press(FACE_RIGHT);
    session.hold("侧向对齐", align, 0.12);
    session.waitFor("辅助启动", () -> session.output("Assist/Result").equals("RUNNING"));

    session.hold("转向接管", align.rightStick(0.4, 0), 0.15);
    session.waitFor("确认接管", () -> session.output("Assist/Result").equals("MANUAL_OVERRIDE"));
    session.hold("持续按住", align, 0.3);
    session.hold("全部释放", center, 0.15);
    session.hold("重新按下", align, 0.12);
    session.waitFor("辅助重新启动", () -> session.output("Assist/Result").equals("RUNNING"));

    session.hold("拔出手柄", GamepadState.UNPLUGGED, 0.4);
    session.hold("重连并转动车头", center.rightStick(-.55, 0), .48);
    session.hold("等车头停稳", center, .4);

    var forward = center.leftStick(0, -.42);
    session.hold("按场地前进", forward, .35);
    session.hold("保持前推并按 Start", forward.press(START), .2);
    session.hold("保持前推并按 LB", forward.press(LEFT_BUMPER), .2);
    session.hold("两键同时按住", forward.press(LEFT_BUMPER, START), .2);
    session.hold("松开两键继续前进", forward, .2);
    session.hold("回中停车", center, .35);
  }

  public static void impact(SimSession session, PoseState pose) {
    var pad = GamepadState.xbox();
    ArenaScenario.start(session, pose);
    session.hold("原地等待对手完成侧撞", pad, 4.7);
    for (int i = 0; i < 14; i++) {
      var toggle = Button.FACE_LEFT;

      if (i == 0) {
        toggle = Button.BACK;
      }

      session.hold("向北横移，首次换侧，之后切换模式", pad.leftStick(-.51, 0).press(toggle), 1.6);
      session.hold("停车", pad, .4);
      session.hold("返回撞击一侧", pad.leftStick(.51, 0), 1.6);
      session.hold("回中", pad, .4);
    }
  }
}
