// 练习场固定驾驶输入。只通过驾驶站发手柄和启停，判定使用本次源日志。
// 运动视觉和起步测量各用固定的拨杆时长，穿越与顶墙场景保留独立驾驶输入。
package frc.robot.drive;

import static sim.GamepadState.Button.RIGHT_BUMPER;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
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

  public static void ramp(SimSession s, PoseState pose) {
    var condition = WorldOptions.read(Exercise.RAMP).condition();
    var pad = GamepadState.xbox();

    s.select(Mode.TELEOP, "Teleop");

    // 追撞点远离原点，冷启动时可能只有单标签。固定等待，不能把场地的摆位写给估计器。
    double startup = 2.5;

    if (condition.equals("push")) {
      startup = 20;
    }

    s.hold("原地建立供电和曝光记录", pad, startup);
    s.waitFor(
        "等定位和供电就绪", () -> pose.healthy() && s.output("RobotState/Power/Profile").equals("NORMAL"));
    s.enable();

    switch (condition) {
      case "over", "around" -> route(s, pose, condition.equals("over"));
      case "fast", "brake", "disable" -> charge(s, pose, condition);
      case "push" -> {
        s.hold("低速接近坡脚", pad.leftStick(0, -.42), 1.56);
        s.hold("按固定时刻加速", pad.leftStick(0, -.92), .85);
      }
      case "clearance" -> {
        s.hold("固定推杆，梁高对照", pad.leftStick(0, -.415), 9.2);
        s.hold("回中观察支撑", pad, .75);
        s.hold("倒退尝试退出", pad.leftStick(0, .415), 1.05);
      }
      case "reverse" -> s.hold("车头向东，倒过坡", pad.leftStick(0, .415), 9.2);
      default -> s.hold("慢速直行", pad.leftStick(0, -.455), 7.3);
    }

    if (condition.equals("push")) {
      s.hold("留足落地恢复观察", pad, 3.45);
    } else {
      s.hold("回中观察停车和定位", pad, 1.45);
    }
  }

  private static void charge(SimSession s, PoseState pose, String condition) {
    var pad = GamepadState.xbox();
    var full = pad.leftStick(0, -1);

    s.hold("慢速键全推助跑", full.press(RIGHT_BUMPER), .13);
    s.waitFor("到坡前松开慢速键", () -> pose.getPose().getX() > 10.60);
    s.hold("全推出坡", full, .245);

    if (condition.equals("fast")) {
      s.waitFor("过坡后回中", () -> pose.getPose().getX() > 13.20);
    }

    if (condition.equals("disable")) {
      s.disable();
      s.hold("保持停用，等待落地", pad, 1.0);
      s.enable();
      s.hold("重启后不重摆", pad, .5);
    }
  }

  private static void route(SimSession s, PoseState pose, boolean over) {
    var pad = GamepadState.xbox();

    // 北柱最北端为 5.24，坡侧从 6.35 开始，正中间才能给保险杠两侧都留出余量。
    double y = 5.80;

    if (over) {
      y = 7.15;
    }

    double turnAt = y - .21;
    s.hold("向东穿起跑线", pad.leftStick(0, -.59), .1);
    s.waitFor("留出北转空间", () -> pose.getPose().getX() > 5.95);
    s.hold("过线回中", pad, .45);
    s.hold("沿障碍西侧向北", pad.leftStick(-.61, 0), .1);
    s.waitFor("对准北绕线", () -> pose.getPose().getY() > turnAt);
    s.hold("北转回中", pad, .45);
    s.hold("通过北柱和末柱北面", pad.leftStick(0, -.68), .1);
    s.waitFor("抵达东侧停车区", () -> pose.getPose().getX() > 14.84);
    s.hold("停车框上方回中", pad, .6);
    s.hold("从北往南入框", pad.leftStick(.61, 0), .1);
    s.waitFor("停入绿框", () -> pose.getPose().getY() < 4.21);
  }

  public static void north(SimSession s, PoseState pose) {
    start(s, pose);
    var pad = GamepadState.xbox();
    s.hold("绕中央障碍上方", pad.leftStick(0, -.68), .12);
    s.waitFor("沿北线通过红方半场", () -> pose.getPose().getX() > 14.4);
    s.hold("停车", pad, .82);
  }

  public static void vision(SimSession session, PoseState pose) {
    var pad = GamepadState.xbox();
    session.select(Mode.TELEOP, "Teleop");

    // 首次电流若迟到，需连续健康两秒才能恢复；保持各跑次起步条件相同。
    session.hold("等待首轮曝光和供电恢复", pad, 2.5);
    session.waitFor(
        "正常供电和定位就绪",
        () -> pose.healthy() && session.output("RobotState/Power/Profile").equals("NORMAL"));
    session.enable();
    session.hold("前进", pad.leftStick(0, -.60), 1.15);
    session.hold("前进回中", pad, .72);
    session.hold("后退", pad.leftStick(0, .60), 1.15);
    session.hold("后退回中", pad, 1.0);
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

    if (!WorldOptions.read(Exercise.FIELD).definition().practice()) {
      session.hold("驶向落地结构", pad.leftStick(0, -.65), 1.45);
      session.hold("倒车脱离", pad.leftStick(0, .42), .82);
      session.hold("停车", pad, .9);

      return;
    }

    session.hold("穿窄门到末柱", pad.leftStick(0, -.72), 2.15);
    session.hold("倒车脱离", pad.leftStick(0, .48), .76);
    session.hold("停车", pad, .65);
  }

  public static void reefscape(SimSession session, PoseState pose) {
    start(session, pose);
    var pad = GamepadState.xbox();
    session.waitFor("等待四机建立场地定位", pose::precise);
    session.hold("沿 Reef 南侧平移", pad.leftStick(0, -.54), 1.55);
    session.hold("绕自身旋转，交接视野", pad.rightStick(.44, 0), 2.2);
    session.hold("回程同时反向旋转", pad.leftStick(0, .54).rightStick(-.44, 0), 1.55);
    session.hold("等待尾帧到达", pad, .85);
  }
}
