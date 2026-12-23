// 这里登记命令行能选的场景。每行说明要做的动作，以及每次启动后要通过的检查。
// Gradle 列表、整车进程和读日志的 JUnit 进程共用这张表。
package frc.robot;

import frc.robot.auto.AutoChecks;
import frc.robot.auto.AutoScenarios;
import frc.robot.course.CourseChecks;
import frc.robot.course.CourseScenarios;
import frc.robot.drive.ArenaChecks;
import frc.robot.drive.ArenaScenario;
import frc.robot.drive.DriveChecks;
import frc.robot.drive.DriveScenario;
import frc.robot.drive.RampChecks;
import frc.robot.elevator.ElevatorChecks;
import frc.robot.elevator.ElevatorScenario;
import frc.robot.power.PowerChecks;
import frc.robot.power.PowerScenario;
import frc.robot.robotstate.PoseState;
import frc.robot.superstructure.SuperstructureChecks;
import frc.robot.superstructure.SuperstructureScenario;
import frc.robot.support.SimLog;
import frc.robot.support.SimSession;
import frc.robot.vision.OpticsChecks;
import frc.robot.vision.VisionChecks;
import frc.sim.combata.WorldOptions;
import frc.sim.combata.WorldOptions.Exercise;
import java.util.List;
import java.util.function.BiConsumer;
import java.util.function.Consumer;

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

  private static final List<SimScenario> SCENARIOS =
      List.of(
          new SimScenario(
              "subzero-load",
              "分级电梯、交接、L4 与高位制动",
              SuperstructureScenario::load,
              List.of(SuperstructureChecks::load),
              Exercise.SUBZERO_LOAD),
          new SimScenario(
              "subzero-handoff",
              "蓝红两侧交接、得分、取消与断连",
              SuperstructureScenario::handoff,
              List.of(SuperstructureChecks::blue, SuperstructureChecks::red),
              Exercise.SUBZERO_HANDOFF),
          new SimScenario(
              "subzero-vision",
              "四机混合观测、平移旋转和视野交接",
              ArenaScenario::reefscape,
              List.of(VisionChecks::reefscape),
              Exercise.SUBZERO_VISION),
          new SimScenario(
              "subzero-endurance",
              "四机和机构随车连续往返 60 秒",
              (session, pose) -> DriveScenario.endurance(session, pose, true),
              List.of(DriveChecks::endurance),
              Exercise.SUBZERO_ENDURANCE),
          new SimScenario(
              "subzero-impact",
              "侧撞后继续横移和机构动作 60 秒",
              DriveScenario::impact,
              List.of(DriveChecks::impact),
              Exercise.SUBZERO_IMPACT),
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
              (session, pose) -> DriveScenario.endurance(session, pose, false),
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
