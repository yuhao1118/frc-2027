// 这里登记命令行能选的场景。每行说明要做的动作，以及每次启动后要通过的检查。
// Gradle 列表、整车进程和读日志的 JUnit 进程共用这张表。
package frc.robot;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.auto.AutoChecks;
import frc.robot.auto.AutoScenarios;
import frc.robot.course.CourseChecks;
import frc.robot.course.CourseScenarios;
import frc.robot.course.PathfindChecks;
import frc.robot.course.PathfindScenarios;
import frc.robot.course.TuningChecks;
import frc.robot.course.TuningScenarios;
import frc.robot.drive.ArenaChecks;
import frc.robot.drive.ArenaScenario;
import frc.robot.drive.CalibrationChecks;
import frc.robot.drive.DriveChecks;
import frc.robot.drive.DriveScenario;
import frc.robot.drive.RampChecks;
import frc.robot.elevator.ElevatorChecks;
import frc.robot.elevator.ElevatorScenario;
import frc.robot.power.PowerChecks;
import frc.robot.power.PowerScenario;
import frc.robot.robotstate.PoseState;
import frc.robot.support.SimLog;
import frc.robot.support.SimSession;
import frc.robot.vision.OpticsChecks;
import frc.robot.vision.VisionChecks;
import java.util.List;
import java.util.function.BiConsumer;
import java.util.function.Consumer;
import java.util.stream.IntStream;

record SimScenario(
    String name,
    String description,
    BiConsumer<SimSession, PoseState> actions,
    List<Consumer<SimLog>> checks,
    Exercise exercise) {
  private SimScenario(
      String name,
      String description,
      BiConsumer<SimSession, PoseState> actions,
      List<Consumer<SimLog>> checks) {
    this(name, description, actions, checks, Exercise.STANDARD);
  }

  private static SimScenario response(
      String name, String description, String option, double travelMeters) {
    return new SimScenario(
        name,
        description,
        (s, pose) -> DriveScenario.response(s, pose, option),
        List.of(run -> CalibrationChecks.response(run, option, travelMeters)),
        Exercise.RESPONSE);
  }

  private static SimScenario cancelSysId(
      String name, String description, String option, boolean steer) {
    return new SimScenario(
        name,
        description,
        (s, pose) -> DriveScenario.cancelSysId(s, pose, option),
        List.of(run -> CalibrationChecks.cancelled(run, option, steer)),
        Exercise.RESPONSE);
  }

  private static SimScenario tuning(String name, String description, int rounds) {
    var checks =
        IntStream.rangeClosed(1, rounds)
            .<Consumer<SimLog>>mapToObj(round -> run -> TuningChecks.finish(run, round, rounds))
            .toList();
    return new SimScenario(
        name,
        description,
        (s, pose) -> TuningScenarios.trials(s, pose, rounds),
        checks,
        Exercise.COURSE_AUTO);
  }

  private static final List<SimScenario> SCENARIOS =
      List.of(
          response("steer-response", "静止定角响应与回中", "SteerResponse", 0),
          response("drive-response-forward", "行走正向两米并制动", "DriveResponseForward", 2),
          response("drive-response-reverse", "行走反向两米并制动", "DriveResponseReverse", -2),
          cancelSysId("sysid-drive-cancel", "取消行走电压辨识", "SysIdDriveQuasistaticForward", false),
          cancelSysId("sysid-steer-cancel", "取消转向电压辨识", "SysIdSteerQuasistaticForward", true),
          new SimScenario(
              "example",
              "去程停车、电梯就绪、原路返回",
              (session, pose) -> AutoScenarios.example(session, pose, false),
              List.of(AutoChecks::example)),
          new SimScenario(
              "example-cancel",
              "等电梯时取消往返",
              (session, pose) -> AutoScenarios.example(session, pose, true),
              List.of(AutoChecks::cancelExample)),
          fullRoute("straight", "直线停车"),
          new SimScenario(
              "arena-straight",
              "训练场直线停车",
              (session, pose) -> AutoScenarios.complete(session, pose, "straight"),
              List.of(run -> AutoChecks.finish(run, "straight")),
              Exercise.STRAIGHT),
          new SimScenario(
              "arena-optics",
              "三镜头曝光、实装偏差、失视与恢复",
              ArenaScenario::optics,
              List.of(OpticsChecks::stationary),
              Exercise.OPTICS),
          new SimScenario(
              "arena-vision",
              "保持直线控制不变，比较左前相机权重",
              AutoScenarios::vision,
              List.of(VisionChecks::straight),
              Exercise.VISION),
          new SimScenario(
              "arena-drive",
              "训练场驾驶、接管和断连",
              DriveScenario::overrideAndDisconnect,
              List.of(DriveChecks::overrideAndDisconnect),
              Exercise.DRIVE),
          new SimScenario(
              "arena-blocked",
              "自动直行被挡墙阻断",
              (session, pose) -> AutoScenarios.complete(session, pose, "straight"),
              List.of(ArenaChecks::blocked),
              Exercise.BLOCKED),
          new SimScenario(
              "arena-grip",
              "全速起步与急停",
              ArenaScenario::grip,
              List.of(ArenaChecks::grip),
              Exercise.GRIP),
          new SimScenario(
              "arena-power-cycle",
              "自动中止再手动启动，确认同一电池持续放电",
              PowerScenario::cycle,
              List.of(run -> AutoChecks.cancel(run, "straight"), PowerChecks::resumed),
              Exercise.STRAIGHT),
          new SimScenario(
              "arena-power",
              "底盘加速与升梯同时或错峰，观察电压及逐级恢复",
              PowerScenario::lift,
              List.of(PowerChecks::compare),
              Exercise.POWER),
          new SimScenario(
              "arena-endurance",
              "沿长边反复加减速，单车连续观测 60 秒",
              DriveScenario::endurance,
              List.of(DriveChecks::endurance),
              Exercise.ENDURANCE),
          new SimScenario(
              "arena-contact",
              "顶住中央障碍后退，另可对照静止与固定侧撞",
              ArenaScenario::contact,
              List.of(ArenaChecks::contact),
              Exercise.CONTACT),
          new SimScenario(
              "arena-field",
              "练习场穿门撞柱或历年场馆接触与脱离",
              ArenaScenario::field,
              List.of(ArenaChecks::field),
              Exercise.FIELD),
          new SimScenario(
              "arena-passage",
              "模型车穿过历年场地的实际开口",
              ArenaScenario::passage,
              List.of(ArenaChecks::passage),
              Exercise.PASSAGE),
          new SimScenario(
              "arena-ramp",
              "双面直坡、偏轮、腾空、换梁与两线对照",
              ArenaScenario::ramp,
              List.of(RampChecks::verify),
              Exercise.RAMP),
          new SimScenario(
              "arena-north",
              "从北柱外侧直行，核对全程四轮抓地一致",
              ArenaScenario::north,
              List.of(ArenaChecks::north),
              Exercise.NORTH),
          new SimScenario(
              "arena-tour",
              "从蓝方桩区开往红方并返回",
              ArenaScenario::tour,
              List.of(ArenaChecks::tour),
              Exercise.TOUR),
          new SimScenario(
              "arena-obstacle",
              "预览各科目后自动过门绕柱停车",
              ArenaScenario::obstacle,
              List.of(ArenaChecks::obstacle),
              Exercise.OBSTACLE),
          new SimScenario(
              "pathfind-three-post",
              "按实际位置接入三桩，核对连续过点与末端停车",
              PathfindScenarios::threePost,
              List.of(PathfindChecks::threePost)),
          new SimScenario(
              "pathfind-menu",
              "核对普通桌面自动菜单、预览切换与驾驶站重连",
              PathfindScenarios::menu,
              List.of(PathfindChecks::menu),
              Exercise.MANUAL),
          new SimScenario(
              "pathfind-auto",
              "从当前摆位绕障到绿框",
              (s, p) -> PathfindScenarios.complete(s, p, true),
              List.of(PathfindChecks::auto)),
          new SimScenario(
              "pathfind-teleop",
              "按住 Back 绕过硬柱，停车后交还驾驶权",
              PathfindScenarios::fromPosts,
              List.of(PathfindChecks::acquire, PathfindChecks::returned, PathfindChecks::teleop)),
          new SimScenario(
              "pathfind-season-auto",
              "历年场地自动绕障",
              (s, p) -> PathfindScenarios.complete(s, p, true),
              List.of(PathfindChecks::auto),
              Exercise.PATHFIND),
          new SimScenario(
              "pathfind-season-teleop",
              "历年场地按住 Back 绕障",
              (s, p) -> PathfindScenarios.complete(s, p, false),
              List.of(PathfindChecks::teleop),
              Exercise.PATHFIND),
          new SimScenario(
              "pathfind-reject",
              "红方与未知联盟拒绝寻路",
              PathfindScenarios::reject,
              List.of(
                  r -> PathfindChecks.denied(r, 1, "RED_ALLIANCE"),
                  r -> PathfindChecks.denied(r, 0, "UNKNOWN_ALLIANCE"))),
          new SimScenario(
              "pathfind-blind",
              "短程无局部视觉基准时拒绝运动",
              PathfindScenarios::blind,
              List.of(r -> PathfindChecks.denied(r, 4, "POSE_NOT_PRECISE"))),
          new SimScenario(
              "pathfind-blocked-start",
              "已定位但起点落入禁行格",
              PathfindScenarios::blocked,
              List.of(
                  PathfindChecks::acquire,
                  PathfindChecks::returned,
                  r -> PathfindChecks.denied(r, 4, "BLOCKED_START"))),
          new SimScenario(
              "pathfind-cancel",
              "松开、接管、重试、锁轮、断连、禁用和切模式",
              PathfindScenarios::cancel,
              List.of(
                  r -> PathfindChecks.cancel(r, "RELEASED"),
                  PathfindChecks::retry,
                  r -> PathfindChecks.cancel(r, "LOCKED"),
                  r -> PathfindChecks.cancel(r, "DISCONNECTED"),
                  r -> PathfindChecks.cancel(r, "DISABLED"),
                  PathfindChecks::disableAuto,
                  PathfindChecks::resumed)),
          new SimScenario(
              "course-unreviewed",
              "历年场地拒绝未核准的固定穿桩",
              (s, pose) -> CourseScenarios.unreviewed(s),
              List.of(CourseChecks::unreviewed),
              Exercise.PATHFIND),
          new SimScenario(
              "course-select",
              "切换路线预览、拒绝红方与未知联盟，再恢复蓝方",
              CourseScenarios::selection,
              List.of(CourseChecks::redSide, CourseChecks::unknownSide, CourseChecks::recovered),
              Exercise.COURSE_SELECT),
          new SimScenario(
              "course-auto",
              "绕桩或折返跟随与停车",
              (s, p) -> CourseScenarios.drive(s, p, Exercise.COURSE_AUTO),
              List.of(CourseChecks::finish),
              Exercise.COURSE_AUTO),
          tuning("course-tuning", "等外部客户端逐轮申请，原值、试值、原值连续跟随", 3),
          tuning("course-search", "五轮试调，客户端根据前三轮选择第四轮试值，末轮恢复原值", 5),
          new SimScenario(
              "course-tuning-reject",
              "无调参申请时拒绝运动，再切回普通练习",
              TuningScenarios::reject,
              List.of(TuningChecks::reject),
              Exercise.COURSE_AUTO),
          new SimScenario(
              "course-tuning-expire",
              "改选、断开驾驶站、停止续发后拒绝旧申请",
              TuningScenarios::expire,
              List.of(TuningChecks::expire),
              Exercise.COURSE_AUTO),
          new SimScenario(
              "course-tuning-cancel",
              "试调运动中禁用，切换到遥控",
              TuningScenarios::cancel,
              List.of(TuningChecks::cancel, TuningChecks::teleop),
              Exercise.COURSE_AUTO),
          new SimScenario(
              "course-cancel",
              "首次回家时取消双 8",
              (s, p) -> CourseScenarios.drive(s, p, Exercise.COURSE_CANCEL),
              List.of(CourseChecks::cancel),
              Exercise.COURSE_CANCEL),
          new SimScenario(
              "course-blocked",
              "折返被挡墙阻断",
              (s, p) -> CourseScenarios.drive(s, p, Exercise.COURSE_BLOCKED),
              List.of(CourseChecks::blocked),
              Exercise.COURSE_BLOCKED),
          fullRoute("arc", "弧线停车"),
          new SimScenario("disable", "行驶中禁用", AutoScenarios::disable, List.of(AutoChecks::disable)),
          new SimScenario(
              "restart",
              "中途取消后开回起点，重新启动弧线",
              AutoScenarios::restart,
              List.of(
                  run -> AutoChecks.cancel(run, "arc"),
                  ArenaChecks::returnedToStart,
                  run -> AutoChecks.finish(run, "arc"))),
          new SimScenario(
              "teleop",
              "驾驶、侧向接管和断连",
              DriveScenario::overrideAndDisconnect,
              List.of(DriveChecks::overrideAndDisconnect)),
          new SimScenario(
              "elevator",
              "冷启动复位和上下行",
              (session, pose) -> ElevatorScenario.moveUpAndDown(session),
              List.of(ElevatorChecks::moveUpAndDown)));

  private static SimScenario fullRoute(String route, String description) {
    return new SimScenario(
        route,
        description,
        (session, pose) -> AutoScenarios.complete(session, pose, route),
        List.of(run -> AutoChecks.finish(run, route)));
  }

  List<Consumer<SimLog>> checks(WorldOptions options) {
    if (options.shortCourse() && name.equals("pathfind-teleop"))
      return List.of(PathfindChecks::teleop);
    if (exercise == Exercise.RAMP && options.condition().equals("disable"))
      return List.of(RampChecks::verify, RampChecks::restart);
    return checks;
  }

  static SimScenario named(String name) {
    for (var scenario : SCENARIOS) {
      if (scenario.name.equals(name)) return scenario;
    }
    throw new IllegalArgumentException("未知场景 " + name + "，使用 simScenarios 查看列表");
  }

  public static void main(String[] args) {
    for (var scenario : SCENARIOS) System.out.println(scenario.name + "  " + scenario.description);
  }
}
