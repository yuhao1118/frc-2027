// 用驾驶站选定练习项目。从预览读取官方时长，只有长路线的执行等待另设预算。
// 正向、受阻与取消均通过原生 OpMode，脚本不控制里程计、底盘或场地。
package frc.robot.course;

import frc.robot.drive.ArenaScenario;
import frc.robot.robotstate.PoseState;
import frc.robot.sim.WorldOptions;
import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.support.SimSession;
import org.frcsim.course.Course;
import sim.GamepadState;
import sim.SimDriver.Mode;
import sim.SimDriver.Station;

public final class CourseScenarios {
  private CourseScenarios() {}

  static String option(Course course) {
    return "course-" + course.id();
  }

  static String other(Course course) {
    if (course == Course.SPRINT) return option(Course.SLALOM);
    return option(Course.SPRINT);
  }

  // 模拟车手只看估计位置和手柄。路线决定本局故意犯哪些错，判定另读整车真值。
  public static void mistakes(SimSession s, PoseState pose) {
    var course = WorldOptions.read(Exercise.COURSE_DRIVE).course();
    ArenaScenario.start(s, pose);
    var pad = GamepadState.xbox();
    switch (course) {
      case DOUBLE_EIGHT -> {
        s.hold("跳过左圈直接西行", pad.leftStick(0, .5), .1);
        s.waitFor("先穿过 A 南", () -> pose.getPose().getX() < Course.Point.A.x - .34);
      }
      case SPRINT -> {
        s.hold("慢慢驶近直道第一线", pad.leftStick(0, -.4), .1);
        s.waitFor("离第一门约 20 cm", () -> pose.getPose().getX() > Course.Point.FIRST.x - .20);
        s.hold("低速靠近", pad.leftStick(0, -.19), .05);
        s.waitFor("压线", () -> pose.getPose().getX() >= Course.Point.FIRST.x + .006);
        for (int i = 0; i < 3; i++) {
          s.hold("小幅后退", pad.leftStick(0, .19), .05);
          s.waitFor("车心略退", () -> pose.getPose().getX() < Course.Point.FIRST.x - .008);
          s.hold("小幅前进", pad.leftStick(0, -.19), .05);
          s.waitFor("车心略进", () -> pose.getPose().getX() > Course.Point.FIRST.x + .008);
        }
        s.hold("通过第一门", pad.leftStick(0, -.42), .8);
        s.hold("反向穿过同一门", pad.leftStick(0, .42), 1.6);
      }
      case SLALOM -> {
        s.hold("直穿 A 桩", pad.leftStick(0, -.44), .1);
        s.waitFor("车身整个越过桩", () -> pose.getPose().getX() > Course.Point.A.x + .88);
        s.hold("倒车再次触桩", pad.leftStick(0, .48), .1);
        s.waitFor("退到车尾越界", () -> pose.getPose().getX() < Course.CONE_ZONE.west() + .32);
      }
    }
    s.hold("回中停稳", pad, .72);
  }

  public static void selection(SimSession s, PoseState pose) {
    var course = WorldOptions.read(Exercise.COURSE_SELECT).course();
    s.reportOnTimeout("Auto/PreviewRejected", "Auto/Name", "Auto/Result", "Auto/Reason");
    s.select(Mode.AUTO, other(course));
    s.waitFor("选错赛道时拒绝预览", () -> s.output("Auto/PreviewRejected").equals(other(course)));
    s.enable();
    s.waitFor("选择不符停车", () -> s.output("Auto/Reason").equals("UNKNOWN_ROUTE"));
    s.disable();
    s.select(Station.RED, Mode.AUTO, option(course));
    s.waitFor("红方不旋转预览", () -> s.output("Auto/PreviewRejected").equals(option(course)));
    s.enable();
    s.waitFor(
        "红方停车",
        () -> s.flag("Course/RedRejected") && s.output("Auto/Result").equals("UNKNOWN_ALLIANCE"));
    s.disable();
    s.select(Station.UNKNOWN, Mode.AUTO, option(course));
    s.waitFor("指定路线已预览", () -> s.output("Auto/Name").equals(option(course)));
    s.enable();
    s.waitFor(
        "未知联盟停车",
        () -> !s.flag("Course/RedRejected") && s.output("Auto/Result").equals("UNKNOWN_ALLIANCE"));
    s.disable();
    start(s, pose, course);
    s.hold("蓝方恢复后运行", GamepadState.xbox(), .3);
  }

  private static void start(SimSession s, PoseState pose, Course course) {
    s.reportOnTimeout("Auto/Name", "Auto/PreviewRejected", "Auto/Result", "Auto/Reason");
    s.select(Mode.AUTO, option(course));
    s.waitFor(
        "预览、定位与场地就绪",
        () ->
            pose.healthy()
                && s.output("Auto/Name").equals(option(course))
                && s.number("Auto/Duration") > 0
                && s.integer("Auto/Gates") > 0);
    s.hold("固定起步等待", GamepadState.xbox(), .75);
    s.enable();
  }

  public static void drive(SimSession s, PoseState pose, Exercise exercise) {
    var options = WorldOptions.read(exercise);
    start(s, pose, options.course());
    s.waitFor("启动自动", () -> !s.output("Auto/Result").isEmpty());
    s.waitFor(
        "路线结束或指定取消点",
        () ->
            (!s.output("Auto/Result").equals("RUNNING")
                || exercise == Exercise.COURSE_CANCEL && s.integer("Auto/GateIndex") >= 2),
        () -> s.number("Auto/Duration") + 2 * s.integer("Auto/Gates") + 3);
    // pass 在进入 10 cm 圆时就可能放行。继续通过 S 再禁用，保留过线两侧的速度证据。
    if (exercise == Exercise.COURSE_CANCEL) s.hold("穿过首次回家线", GamepadState.xbox(), .20);
    else s.hold("观察交还后的停车", GamepadState.xbox(), .65);
  }
}
