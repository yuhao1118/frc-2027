// 动态路线用真实驾驶站入口触发，不给定位器设置起点。整车行为由源日志独立判读。
// 模式切换和手柄操作只依赖当前命令的反馈，限时退出，脚本不规划也不跟随。
package frc.robot.course;

import static sim.GamepadState.Button.BACK;
import static sim.GamepadState.Button.FACE_DOWN;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.auto.AutoScenarios;
import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import sim.GamepadState;
import sim.SimDriver.Mode;
import sim.SimDriver.Station;

public final class PathfindScenarios {
  static final String OPTION = "practice-pathfind";
  private static final GamepadState CENTER = GamepadState.xbox();
  private static final GamepadState HELD = CENTER.press(BACK);

  private PathfindScenarios() {}

  public static void threePost(SimSession s, PoseState pose) {
    s.select(Mode.AUTO, "practice-three-post");
    s.reportOnTimeout(
        "Pathfinding/MapError",
        "Pathfinding/InvalidTask/practice-three-post",
        "Pathfinding/ReadyReason",
        "Pathfinding/RejectReason");
    s.hold("相机和设备预热", CENTER, .75);
    s.waitFor("实际定位和三桩任务可用", () -> pose.precise() && s.flag("Pathfinding/Ready"), () -> 5);
    s.enable();
    s.waitFor("三桩终态", () -> s.output("Pathfinding/Stage").equals("EXIT"), () -> 15);
    s.hold("停车观察", CENTER, .72);
  }

  private static void ready(SimSession s, PoseState pose, boolean auto) {
    s.reportOnTimeout(
        "Pathfinding/MapError",
        "Pathfinding/ReadyReason",
        "Pathfinding/Stage",
        "Pathfinding/RejectReason",
        "Pathfinding/Reason",
        "RobotState/Pose/Quality");
    if (auto) s.select(Mode.AUTO, OPTION);
    else s.select(Mode.TELEOP, "Teleop");
    s.hold("等待设备与相机预热", CENTER, .75);
    s.waitFor(
        "场地基准与起步条件就绪", () -> pose.precise() && (!auto || s.flag("Pathfinding/Ready")), () -> 4.25);
    s.enable();
    if (!auto) s.hold("按住 Back", HELD, .08);
  }

  // 柱前和紧贴中央障碍的位置冷启动没有多标签解。先用手柄驶入可见区，
  // 禁用确认场地基准，再依靠车上融合位置开回同一摆位。全程不接触模拟器真值。
  private static void acquire(SimSession s, PoseState pose, boolean posts) {
    var start = WorldOptions.read(Exercise.STANDARD).initialPose();
    s.reportOnTimeout(
        "RobotState/Pose/Quality", "Vision/rear/Decision", "Vision/front-left/Decision");
    s.select(Mode.TELEOP, "Teleop");
    s.hold("等待车轮和相机就绪", CENTER, .8);
    s.waitFor("确认里程计健康", pose::healthy, () -> 4);
    s.enable();
    double stick = .50;
    if (posts) stick = -.50;
    s.hold("驾驶员平移到可见区域", CENTER.leftStick(0, stick), .93);
    s.hold("停车等曝光", CENTER, .35);
    s.disable();
    s.waitFor("禁用期间获得真实视觉基准", pose::precise, () -> 5);
    s.select(Mode.TELEOP, "Teleop");
    s.enable();
    AutoScenarios.returnTo(s, pose, start);
    s.disable();
  }

  public static void fromPosts(SimSession s, PoseState pose) {
    acquire(s, pose, true);
    complete(s, pose, false);
  }

  public static void complete(SimSession s, PoseState pose, boolean auto) {
    if (auto) {
      s.select(Mode.AUTO, "straight");
      s.waitFor("先显示固定路线", () -> s.number("Auto/Duration") > 0);
      s.select(Mode.AUTO, OPTION);
      s.waitFor("只显示动态目标", () -> s.output("Pathfinding/Stage").equals("PREVIEW"));
      s.select(Mode.AUTO, "straight");
      s.waitFor("恢复固定路线预览", () -> s.number("Auto/Duration") > 0);
    }
    ready(s, pose, auto);
    s.waitFor("等待寻路终态", () -> s.output("Pathfinding/Stage").equals("EXIT"), () -> 15);
    if (auto) {
      s.hold("观察终点停车", CENTER, .72);
    } else {
      s.hold("保持 Back 验证单次执行", HELD, .72);
      s.hold("松开 Back", CENTER, .12);
      s.hold("恢复驾驶", CENTER.leftStick(0, .35), .20);
    }
  }

  public static void reject(SimSession s, PoseState pose) {
    denied(s, pose, Station.RED, "RED_ALLIANCE");
    s.disable();
    denied(s, pose, Station.UNKNOWN, "UNKNOWN_ALLIANCE");
  }

  public static void blocked(SimSession s, PoseState pose) {
    acquire(s, pose, false);
    denied(s, pose, Station.BLUE, "BLOCKED_START");
  }

  private static void denied(SimSession s, PoseState pose, Station station, String expected) {
    s.reportOnTimeout("Pathfinding/MapError", "Pathfinding/ReadyReason", "Pathfinding/Reason");
    s.select(station, Mode.AUTO, OPTION);
    s.hold("等待设备与相机预热", CENTER, .75);
    s.waitFor(
        "检查禁用预览 " + expected,
        () -> pose.precise() && s.output("Pathfinding/ReadyReason").equals(expected),
        () -> 4.25);
    s.enable();
    s.waitFor("拒绝本次请求", () -> s.output("Pathfinding/Reason").equals(expected));
    s.hold("观察静止", CENTER, .3);
  }

  private static void following(SimSession s) {
    s.waitFor("等车开始跟随", () -> s.output("Pathfinding/Stage").equals("FOLLOWING"), () -> 1.5);
    s.hold("继续跟随", HELD, .14);
  }

  public static void cancel(SimSession s, PoseState pose) {
    ready(s, pose, false);
    following(s);
    s.hold("松开 Back", CENTER, .25);
    s.disable();

    ready(s, pose, false);
    following(s);
    s.hold("平移接管", HELD.leftStick(0, .50), .35);
    s.hold("回中，保持 Back", HELD, .40);
    s.hold("全部释放", CENTER, .25);
    s.hold("从新位置再按", HELD, .08);
    following(s);
    s.hold("结束重试", CENTER, .25);
    s.disable();

    ready(s, pose, false);
    following(s);
    s.hold("锁轮接管", HELD.press(FACE_DOWN), .25);
    s.disable();

    ready(s, pose, false);
    following(s);
    s.hold("断开手柄", GamepadState.UNPLUGGED, .28);
    s.hold("重新插入", CENTER, .15);
    s.hold("驾驶员接回后退到另一格", CENTER.leftStick(0, .5), .35);
    s.hold("重新停稳", CENTER, .45);
    s.disable();

    ready(s, pose, false);
    following(s);
    s.disable();

    ready(s, pose, true);
    s.waitFor("自动开始跟随", () -> s.output("Pathfinding/Stage").equals("FOLLOWING"), () -> 1.5);
    s.hold("行进中禁用", CENTER, .2);
    s.disable();
    s.select(Mode.TELEOP, "Teleop");
    s.enable();
    s.hold("切至手动后回中", CENTER, .3);
    s.hold("驾驶员向后开", CENTER.leftStick(0, .38), .2);
  }
}
