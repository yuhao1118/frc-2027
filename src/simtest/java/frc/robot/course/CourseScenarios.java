// 用驾驶站选定练习项目。从预览读取官方时长，只有长路线的执行等待另设预算。
// 正向、受阻与取消均通过原生 OpMode，脚本不控制里程计、底盘或场地。
package frc.robot.course;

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

  public static void selection(SimSession s, PoseState pose) {
    var course = WorldOptions.read(Exercise.COURSE_SELECT).course();
    s.reportOnTimeout("Auto/PreviewRejected", "Auto/Name", "Auto/Result", "Auto/Reason");
    s.select(Mode.AUTO, other(course));
    s.waitFor("选错赛道时拒绝预览", () -> s.output("Auto/PreviewRejected").equals(other(course)));
    s.enable();
    s.waitFor("选择不符停车", () -> s.output("Auto/Reason").equals("UNKNOWN_ROUTE"));
    s.disable();
    s.select(Station.UNKNOWN, Mode.AUTO, option(course));
    s.waitFor("指定路线已预览", () -> s.output("Auto/Name").equals(option(course)));
    s.enable();
    s.waitFor("未知联盟停车", () -> s.output("Auto/Result").equals("UNKNOWN_ALLIANCE"));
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
    if (exercise != Exercise.COURSE_CANCEL) s.hold("观察交还后的停车", GamepadState.xbox(), .65);
  }
}
