// 这里登记命令行能选的场景。每行说明要做的动作，以及每次启动后要通过的检查。
// Gradle 列表、整车进程和读日志的 JUnit 进程共用这张表。
package frc.robot;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.course.PathfindChecks;
import frc.robot.course.PathfindScenarios;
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
import sim.SimDriver.Station;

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

  private static final List<SimScenario> SCENARIOS =
      List.of(
          response("steer-response", "静止定角响应与回中", "SteerResponse", 0),
          response("drive-response-forward", "行走正向两米并制动", "DriveResponseForward", 2),
          response("drive-response-reverse", "行走反向两米并制动", "DriveResponseReverse", -2),
          cancelSysId("sysid-drive-cancel", "取消行走电压辨识", "SysIdDriveQuasistaticForward", false),
          cancelSysId("sysid-steer-cancel", "取消转向电压辨识", "SysIdSteerQuasistaticForward", true),
          new SimScenario(
              "arena-optics",
              "三镜头曝光、实装偏差、失视与恢复",
              ArenaScenario::optics,
              List.of(OpticsChecks::stationary),
              Exercise.OPTICS),
          new SimScenario(
              "arena-vision",
              "保持各阶段手柄输入不变，比较运动中视觉融合",
              ArenaScenario::vision,
              List.of(VisionChecks::driving),
              Exercise.VISION),
          new SimScenario(
              "arena-grip",
              "全速起步与急停",
              ArenaScenario::grip,
              List.of(ArenaChecks::grip),
              Exercise.GRIP),
          new SimScenario(
              "arena-power-cycle",
              "手动前进中禁用再加速，确认同一电池持续放电",
              PowerScenario::cycle,
              List.of(PowerChecks::interrupted, PowerChecks::resumed),
              Exercise.POWER_CYCLE),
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
              "pathfind-three-post",
              "按实图检查三桩，核对逐点位姿和停车或禁行拒动",
              (s, p) -> PathfindScenarios.threePost(s, p, Station.BLUE),
              List.of(r -> PathfindChecks.threePost(r, 4)),
              Exercise.THREE_POST),
          new SimScenario(
              "pathfind-three-post-red",
              "红方从相同位置通过三桩",
              (s, p) -> PathfindScenarios.threePost(s, p, Station.RED),
              List.of(r -> PathfindChecks.threePost(r, 1)),
              Exercise.THREE_POST),
          new SimScenario(
              "pathfind-follow-cancel",
              "三桩刚开始跟随就禁用",
              PathfindScenarios::cancelFollowing,
              List.of(PathfindChecks::cancelledFollowing),
              Exercise.THREE_POST),
          new SimScenario(
              "pathfind-menu",
              "核对 Auto 和 Utility 菜单、预览切换与驾驶站重连",
              PathfindScenarios::menu,
              List.of(PathfindChecks::menu),
              Exercise.MANUAL),
          new SimScenario(
              "pathfind-auto",
              "从当前摆位绕障到场地目标",
              (s, p) -> PathfindScenarios.complete(s, p, true, Station.BLUE),
              List.of(r -> PathfindChecks.auto(r, 4)),
              Exercise.PATHFIND),
          new SimScenario(
              "pathfind-auto-red",
              "红方自动绕障到同一目标",
              (s, p) -> PathfindScenarios.complete(s, p, true, Station.RED),
              List.of(r -> PathfindChecks.auto(r, 1)),
              Exercise.PATHFIND),
          new SimScenario(
              "pathfind-cycle",
              "训练场停车后升降电梯，途中取消或年度地图不得触发机构",
              (s, p) -> PathfindScenarios.cycle(s, p, Station.BLUE),
              List.of(r -> PathfindChecks.cycle(r, 4)),
              Exercise.PATHFIND),
          new SimScenario(
              "pathfind-cycle-red",
              "红方在同一工位停稳后升降电梯",
              (s, p) -> PathfindScenarios.cycle(s, p, Station.RED),
              List.of(r -> PathfindChecks.cycle(r, 1)),
              Exercise.PATHFIND),
          new SimScenario(
              "pathfind-teleop",
              "按住 Back 绕障到同一目标，停车后交还驾驶权",
              (s, p) -> PathfindScenarios.complete(s, p, false, Station.BLUE),
              List.of(r -> PathfindChecks.teleop(r, 4)),
              Exercise.PATHFIND),
          new SimScenario(
              "pathfind-teleop-red",
              "红方按住 Back 绕障到同一目标",
              (s, p) -> PathfindScenarios.complete(s, p, false, Station.RED),
              List.of(r -> PathfindChecks.teleop(r, 1)),
              Exercise.PATHFIND),
          new SimScenario(
              "pathfind-reject",
              "未知联盟拒绝寻路",
              PathfindScenarios::reject,
              List.of(r -> PathfindChecks.denied(r, 0, true))),
          new SimScenario(
              "pathfind-blind",
              "柱前无定位时拒绝，取景归位后按住 Back",
              PathfindScenarios::blind,
              List.of(
                  r -> PathfindChecks.denied(r, 4, false),
                  PathfindChecks::acquire,
                  PathfindChecks::returned,
                  r -> PathfindChecks.teleop(r, 4))),
          new SimScenario(
              "pathfind-blocked-start",
              "已定位但起点落入禁行格",
              PathfindScenarios::blocked,
              List.of(
                  PathfindChecks::acquire,
                  PathfindChecks::returned,
                  r -> PathfindChecks.denied(r, 4, true))),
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
              "restart",
              "三桩通过第八个点后中断，手动归位并从首点重启",
              PathfindScenarios::restart,
              List.of(
                  PathfindChecks::interruptedThreePost,
                  ArenaChecks::returnedToStart,
                  PathfindChecks::restarted),
              Exercise.THREE_POST),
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

  WorldOptions options() {
    var options = WorldOptions.read(exercise);
    if (exercise == Exercise.PATHFIND && !options.condition().equals("nominal")) {
      if (options.condition().equals("avoid") && !name.equals("pathfind-auto")) {
        throw new IllegalArgumentException("视觉绕行仅用于 pathfind-auto");
      }
      boolean cycle =
          options.condition().equals("cancel")
              || options.condition().equals("settling")
              || options.condition().equals("pickup")
              || options.condition().equals("pickup-lost");
      if (cycle != name.equals("pathfind-cycle")) {
        throw new IllegalArgumentException("场景与工况不匹配 " + name + " / " + options.condition());
      }
    }
    return options;
  }

  List<Consumer<SimLog>> checks(WorldOptions options) {
    if (exercise == Exercise.RAMP && options.condition().equals("disable")) {
      return List.of(RampChecks::verify, RampChecks::restart);
    }

    return checks;
  }

  static SimScenario named(String name) {
    for (var scenario : SCENARIOS) {
      if (scenario.name.equals(name)) {
        return scenario;
      }
    }

    throw new IllegalArgumentException("未知场景 " + name + "，使用 simScenarios 查看列表");
  }

  public static void main(String[] args) {
    for (var scenario : SCENARIOS) {
      System.out.println(scenario.name + "  " + scenario.description);
    }
  }
}
