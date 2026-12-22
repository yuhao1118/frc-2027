// 练习场固定驾驶输入。只通过驾驶站发手柄和启停，判定使用本次源日志。
// 直线冲刺留出刹车区，顶墙后下达明确的后退请求，穿门时保持车头不转。
package frc.robot.drive;

import static sim.GamepadState.Button.RIGHT_BUMPER;

import frc.robot.auto.AutoScenarios;
import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import frc.sim.combata.WorldOptions;
import frc.sim.combata.WorldOptions.Exercise;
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

  public static void ramp(SimSession s, PoseState pose) {
    var condition = WorldOptions.read(Exercise.RAMP).condition();
    var pad = GamepadState.xbox();
    s.select(Mode.TELEOP, "Teleop");
    // 追撞点远离原点，冷启动时可能只有单标签。固定等待，不能把场地的摆位写给估计器。
    double startup = 2.5;
    if (condition.equals("push")) startup = 20;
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
    if (condition.equals("push")) s.hold("留足落地恢复观察", pad, 3.45);
    else s.hold("回中观察停车和定位", pad, 1.45);
  }

  private static void charge(SimSession s, PoseState pose, String condition) {
    var pad = GamepadState.xbox();
    var full = pad.leftStick(0, -1);
    s.hold("慢速键全推助跑", full.press(RIGHT_BUMPER), .13);
    s.waitFor("到坡前松开慢速键", () -> pose.getPose().getX() > 10.60);
    s.hold("全推出坡", full, .245);
    if (condition.equals("fast")) s.waitFor("过坡后回中", () -> pose.getPose().getX() > 13.20);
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
    if (over) y = 7.15;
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

  public static void obstacle(SimSession s, PoseState pose) {
    for (var c : Course.values()) {
      String route = "course-" + c.id();
      s.select(Mode.AUTO, route);
      s.waitFor(
          "自由场预览 " + route,
          () -> s.output("Auto/Name").equals(route) && s.integer("Auto/Gates") > 0);
    }
    AutoScenarios.complete(s, pose, "practice-obstacle");
    s.hold("停车后继续观察", GamepadState.xbox(), .45);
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
    // 三组都慢推通过同一段直道，让紧逼车有时间持续贴压、后退、再拦截。
    s.hold("慢推穿门", pad.leftStick(0, -.36), 5.65);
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
