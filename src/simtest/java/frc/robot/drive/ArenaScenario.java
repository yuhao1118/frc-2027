// 练习场固定驾驶输入。只通过驾驶站发手柄和启停，判定使用本次源日志。
// 直线冲刺留出刹车区，顶墙后下达明确的后退请求，穿门时保持车头不转。
package frc.robot.drive;

import frc.robot.auto.AutoScenarios;
import frc.robot.robotstate.PoseState;
import frc.robot.sim.WorldOptions;
import frc.robot.sim.WorldOptions.Exercise;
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

  public static void optics(SimSession session, PoseState pose) {
    start(session, pose);
    session.hold("原地核对三路曝光", GamepadState.xbox(), 2.4);
  }

  public static void tour(SimSession s, PoseState pose) {
    start(s, pose);
    var pad = GamepadState.xbox();
    s.hold("离开绕桩区", pad.leftStick(.53, 0), .1);
    s.waitFor("驶入长直道", () -> pose.getPose().getY() < 1.45);
    s.hold("在蓝方回中", pad, .55);
    s.hold("朝红方直行", pad.leftStick(0, -.68), .1);
    s.waitFor("经过中央障碍下方", () -> pose.getPose().getX() > 12.5);
    s.hold("红方停车", pad, .72);
    s.hold("返回蓝方", pad.leftStick(0, .68), .1);
    s.waitFor("回到绕桩区南侧", () -> pose.getPose().getX() < 3.5);
    s.hold("回中停稳", pad, .73);
    s.hold("回到绕桩区", pad.leftStick(-.53, 0), .1);
    s.waitFor("驶入蓝方胶带框", () -> pose.getPose().getY() > 3.85);
    s.hold("蓝方停稳", pad, .55);
  }

  public static void north(SimSession s, PoseState pose) {
    start(s, pose);
    var pad = GamepadState.xbox();
    s.hold("绕中央障碍上方", pad.leftStick(0, -.68), .12);
    s.waitFor("沿北线通过红方半场", () -> pose.getPose().getX() > 14.4);
    s.hold("停车", pad, .82);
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
    var pad = GamepadState.xbox();
    if (!WorldOptions.read(Exercise.CONTACT).condition().equals("nominal")) {
      session.select(Mode.TELEOP, "Teleop");
      session.hold("静止建立视觉历史", pad, 2.50);
      session.waitFor("侧撞前精定位就绪", pose::precise);
      session.enable();
      session.hold("方向回中，等待侧撞或空白对照", pad, 4.5);
      return;
    }
    start(session, pose);
    session.hold("顶住中央障碍", pad.leftStick(0, -.74), 1.25);
    session.hold("反向脱离", pad.leftStick(0, .58), .85);
    session.hold("停车", pad, .8);
  }

  public static void defense(SimSession s, PoseState pose) {
    var options = WorldOptions.read(Exercise.DEFENSE);
    var pad = GamepadState.xbox();
    s.select(Mode.TELEOP, "Teleop");
    s.hold("等待冷启动电流信号", pad, 2.50);
    s.waitFor(
        "供电和定位就绪", () -> pose.healthy() && s.output("RobotState/Power/Profile").equals("NORMAL"));
    s.enable();
    if (!options.world().equals("practice") || !options.condition().equals("nominal")) {
      double stick = -.46;
      if (options.condition().equals("south")) stick = .46;
      s.hold("起步前观察", pad, .45);
      s.hold("横移试探", pad.leftStick(stick, 0), .85);
      s.hold("回中观察对手", pad, 1.25);
      return;
    }
    // 同一组输入。中央障碍前只有本车，过中线后不再根据位置或防守车改动作。
    s.hold("斜向起步", pad.leftStick(.46, -.45), .10);
    s.waitFor("南侧绕开", () -> pose.getPose().getY() < 2.28);
    s.hold("回中", pad, .4);
    s.hold("经过下侧通道", pad.leftStick(0, -.64), .10);
    s.waitFor("过中线", () -> pose.getPose().getX() > 8.32);
    s.hold("对准门前", pad.leftStick(0, -.64), .65);
    s.hold("收油", pad, .35);
    s.hold("向北切入", pad.leftStick(-.64, 0), 1.15);
    s.hold("门前回中", pad, .28);
    s.hold("尝试穿门", pad.leftStick(0, -.46), 2.85);
    s.hold("观察受阻与再拦截", pad, 2.65);
  }

  public static void passage(SimSession s, PoseState pose) {
    start(s, pose);
    var pad = GamepadState.xbox();
    var options = WorldOptions.read(Exercise.PASSAGE);
    s.hold("历史场地开口", pad.leftStick(0, -.55), .10);
    s.waitFor("穿过支撑净空", () -> pose.getPose().getX() > options.initialPose().getX() + 3.65);
    s.hold("松杆停稳", pad, 1.20);
  }

  public static void field(SimSession session, PoseState pose) {
    start(session, pose);
    var pad = GamepadState.xbox();
    if (!WorldOptions.read(Exercise.FIELD).world().equals("practice")) {
      session.hold("驶向落地结构", pad.leftStick(0, -.65), 1.45);
      session.hold("倒车脱离", pad.leftStick(0, .42), .82);
      session.hold("停车", pad, .9);
      return;
    }
    session.hold("穿窄门到末柱", pad.leftStick(0, -.72), 2.15);
    session.hold("倒车脱离", pad.leftStick(0, .48), .76);
    session.hold("停车", pad, .65);
  }
}
