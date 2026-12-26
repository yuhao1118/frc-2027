// 用驾驶站选定练习项目。从预览读取官方时长，只有长路线的执行等待另设预算。
// 正向、受阻与取消均通过原生 OpMode，脚本不控制里程计、底盘或场地。
package frc.robot.course;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import practice.PracticeStart;
import sim.GamepadState;
import sim.SimDriver.Mode;
import sim.SimDriver.Station;

public final class CourseScenarios {
  private CourseScenarios() {}

  public static void unreviewed(SimSession session) {
    session.select(Mode.UTILITY, "course-slalom");
    session.waitFor(
        "拒绝跨场预览", () -> "UNREVIEWED_LAYOUT".equals(session.output("Auto/PreviewReason")));
    session.enable();
    session.hold("选错场地保持停车", GamepadState.xbox(), .35);
  }

  // 显式指定历史档位时要走原来的 Auto ID。日常训练只通过 Utility。
  static Mode mode() {
    if (System.getProperty("frc.sim.pace") != null) return Mode.AUTO;
    return Mode.UTILITY;
  }

  static String option(PracticeStart course) {
    if (System.getProperty("frc.sim.pace", "standard").equals("open")) return "open-" + course.id();
    return "course-" + course.id();
  }

  static String other(PracticeStart course) {
    if (course == PracticeStart.SPRINT) return option(PracticeStart.SLALOM);
    return option(PracticeStart.SPRINT);
  }

  public static void selection(SimSession s, PoseState pose) {
    var course = WorldOptions.read(Exercise.COURSE_SELECT).course();
    s.reportOnTimeout("Auto/PreviewRejected", "Auto/Name", "Auto/Result", "Auto/Reason");
    s.select(mode(), other(course));
    s.waitFor(
        "切到另一条路线可正常预览",
        () -> s.output("Auto/Name").equals(other(course)) && s.number("Auto/Duration") > 0);
    s.hold("只改预览，等待底盘保持静止", GamepadState.xbox(), .4);
    s.select(Station.RED, mode(), option(course));
    s.waitFor("红方不旋转预览", () -> s.output("Auto/PreviewRejected").equals(option(course)));
    s.enable();
    s.waitFor(
        "红方停车",
        () -> s.flag("Auto/RedRejected") && s.output("Auto/Result").equals("UNKNOWN_ALLIANCE"));
    s.disable();
    s.select(Station.UNKNOWN, mode(), option(course));
    s.waitFor("未知联盟拒绝预览", () -> s.output("Auto/PreviewRejected").equals(option(course)));
    s.enable();
    s.waitFor(
        "未知联盟停车",
        () -> !s.flag("Auto/RedRejected") && s.output("Auto/Result").equals("UNKNOWN_ALLIANCE"));
    s.disable();
    start(s, pose, course);
    s.hold("蓝方恢复后运行", GamepadState.xbox(), .3);
  }

  private static void start(SimSession s, PoseState pose, PracticeStart course) {
    s.reportOnTimeout("Auto/Name", "Auto/PreviewRejected", "Auto/Result", "Auto/Reason");
    s.select(mode(), option(course));
    // 在最后一次起步等待后检查就绪。冷启动时曾短暂有轮程，随后连续几个周期没有样本。
    s.hold("固定起步等待", GamepadState.xbox(), .75);
    s.waitFor(
        "预览、定位与场地就绪",
        () ->
            pose.healthy()
                && s.output("Auto/Name").equals(option(course))
                && s.number("Auto/Duration") > 0
                && s.integer("Auto/Gates") > 0);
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
    if (exercise == Exercise.COURSE_CANCEL) s.hold("继续观察 200 ms 后取消", GamepadState.xbox(), .20);
    else s.hold("观察交还后的停车", GamepadState.xbox(), .65);
  }
}
