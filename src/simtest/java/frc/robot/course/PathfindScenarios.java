// 动态路线用真实驾驶站入口触发，不给定位器设置起点。整车行为由源日志独立判读。
// 模式切换和手柄操作只依赖当前命令的反馈，限时退出，脚本不规划也不跟随。
package frc.robot.course;

import static sim.GamepadState.Button.BACK;
import static sim.GamepadState.Button.FACE_DOWN;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import java.util.Arrays;
import java.util.Comparator;
import java.util.Set;
import java.util.stream.Collectors;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.simulation.DriverStationSim;
import sim.GamepadState;
import sim.SimDriver.Mode;
import sim.SimDriver.Station;

public final class PathfindScenarios {
  static final String OPTION = "practice-pathfind";
  static final String CYCLE = "practice-cycle";
  static final String THREE_POST = "practice-three-post";
  private static final GamepadState CENTER = GamepadState.xbox();
  private static final GamepadState HELD = CENTER.press(BACK);

  private PathfindScenarios() {}

  // 直接核对 HAL 对外发布的选项，选择与断开仍由模拟驾驶站完成。
  public static void menu(SimSession s, PoseState pose) {
    checkMenu();
    restore(s, "invalid-selection");

    s.restoreDisabledOption(RobotMode.AUTONOMOUS, 0);
    s.select(Mode.AUTO, OPTION);
    s.waitFor("显示单目标", () -> OPTION.equals(s.output("Pathfinding/Name")));

    s.select(Mode.AUTO, THREE_POST);
    s.waitFor("显示三桩", () -> THREE_POST.equals(s.output("Pathfinding/Name")));

    s.select(Mode.AUTO, CYCLE);
    s.waitFor("显示机构联动工位", () -> CYCLE.equals(s.output("Pathfinding/Name")));
    s.detach();
    restore(s, "missing-auto");
    s.select(Mode.AUTO, OPTION);
    // 场景先排好所有步骤。第二次读菜单要等驾驶站实际重连。
    s.waitFor(
        "重连后恢复单目标",
        () -> {
          if (!OPTION.equals(s.output("Pathfinding/Name"))) {
            return false;
          }

          checkMenu();
          return true;
        });

    s.select(Mode.TELEOP, "Teleop");
    s.waitFor("清除路径预览", () -> s.output("Pathfinding/Name").isEmpty() && pose.healthy());
    s.enable();
    s.hold("手柄回中", CENTER, .3);
  }

  private static void restore(SimSession s, String name) {
    s.restoreDisabledOption(
        RobotMode.AUTONOMOUS, OpModeOption.makeId(RobotMode.AUTONOMOUS, name.hashCode()));
  }

  private static void checkMenu() {
    var options = Arrays.asList(DriverStationSim.getOpModeOptions());
    var autos =
        options.stream()
            .filter(o -> o.getMode() == RobotMode.AUTONOMOUS)
            .map(o -> o.name)
            .collect(Collectors.toSet());
    var utilities =
        options.stream()
            .filter(o -> o.getMode() == RobotMode.UTILITY)
            .map(o -> o.name)
            .collect(Collectors.toSet());
    var expectedAutos = Set.of(OPTION, THREE_POST, CYCLE);

    var expectedTools =
        Set.of(
            "WheelRadius",
            "SteerResponse",
            "DriveResponseForward",
            "DriveResponseReverse",
            "SysIdDriveQuasistaticForward",
            "SysIdDriveQuasistaticReverse",
            "SysIdDriveDynamicForward",
            "SysIdDriveDynamicReverse",
            "SysIdSteerQuasistaticForward",
            "SysIdSteerQuasistaticReverse",
            "SysIdSteerDynamicForward",
            "SysIdSteerDynamicReverse");

    options.sort(Comparator.comparing(OpModeOption::getMode).thenComparing(o -> o.name));

    for (var option : options) {
      System.out.printf("DS %-12s  %-34s  %016x%n", option.getMode(), option.name, option.id);

      if (option.id != OpModeOption.makeId(option.getMode(), option.name.hashCode())) {
        throw new IllegalStateException("选项 ID 不符 " + option.name);
      }
    }

    boolean teleop =
        options.stream()
            .anyMatch(o -> o.getMode() == RobotMode.TELEOPERATED && "Teleop".equals(o.name));
    long ids = options.stream().map(o -> o.id).distinct().count();

    if (!autos.equals(expectedAutos)
        || !teleop
        || !utilities.equals(expectedTools)
        || ids != options.size()
        || ids != autos.size() + utilities.size() + 1) {
      throw new IllegalStateException("实际发布的驾驶站菜单与预期不同 " + options);
    }
  }

  private static void startThreePost(SimSession s, PoseState pose, Station station) {
    s.select(station, Mode.AUTO, THREE_POST);
    s.reportOnTimeout(
        "Pathfinding/MapError",
        "Pathfinding/Result",
        "Pathfinding/Stage",
        "RobotState/Pose/Quality",
        "Pathfinding/Reason");
    s.hold("相机和设备预热", CENTER, .75);
    // 确认定位后照常尝试启动。目标不可通行时，也要验证停止。
    s.waitFor("已取得场地定位", pose::precise, () -> 5);
    s.enable();
  }

  public static void cancelFollowing(SimSession s, PoseState pose) {
    startThreePost(s, pose, Station.BLUE);
    s.waitFor("正在跟随点列", () -> s.output("Pathfinding/Stage").equals("FOLLOWING"));
    s.hold("跟随启动后禁用", CENTER, .04);
  }

  public static void threePost(SimSession s, PoseState pose, Station station) {
    startThreePost(s, pose, station);
    // 这里只限制无响应的测试进程，机器人不按整趟时长拒绝任务。
    s.waitFor("三桩终态", () -> s.output("Pathfinding/Stage").equals("EXIT"), () -> 45);
    s.hold("停车观察", CENTER, .72);
  }

  public static void restart(SimSession s, PoseState pose) {
    var start = WorldOptions.read(Exercise.THREE_POST).initialPose();
    startThreePost(s, pose, Station.BLUE);
    s.waitFor(
        "跟随时正在转向",
        () ->
            pose.getPose().getTranslation().getDistance(start.getTranslation()) > .25
                && s.output("Pathfinding/Stage").equals("FOLLOWING")
                && Math.abs(pose.getPose().getRotation().minus(start.getRotation()).getDegrees())
                    >= 10,
        () -> 45);
    s.disable();
    // 取消只在退出当拍记录，下一拍已经进入预览。这里等车停稳，取消时序由日志逐拍核对。
    s.waitFor(
        "等待底盘停稳",
        () ->
            pose.healthy()
                && Math.hypot(pose.getVelocity().vx, pose.getVelocity().vy) < .10
                && Math.abs(pose.getVelocity().omega) < .12);
    s.select(Mode.TELEOP, "Teleop");
    s.enable();
    returnTo(s, pose, start);
    s.disable();
    threePost(s, pose, Station.BLUE);
  }

  /** 各项起步试验复用手柄回车，只允许在已确认的场地坐标内操作。 */
  private static void returnTo(SimSession session, PoseState pose, Pose2d start) {
    session.driveUntil(
        "按融合位置开回测试起点",
        () -> toward(pose.getPose(), start),
        () -> {
          var delta = start.relativeTo(pose.getPose());
          return pose.healthy()
              && delta.getTranslation().getNorm() < .009
              && Math.abs(delta.getRotation().getDegrees()) < .5;
        });
    session.hold("确认停车", GamepadState.xbox(), .55);
  }

  // 只读车上的估计位置，按驾驶输入的死区和平方曲线拨杆，不从场地取真值。
  private static GamepadState toward(Pose2d current, Pose2d goal) {
    var error = goal.getTranslation().minus(current.getTranslation());
    double distance = error.getNorm();
    var pad = GamepadState.xbox();

    if (distance > .004) {
      double magnitude = .08 + Math.min(.34, .68 * Math.sqrt(distance));
      pad = pad.leftStick(error.getY() / distance * magnitude, error.getX() / distance * magnitude);
    }

    double turn = goal.getRotation().minus(current.getRotation()).getRadians();

    if (Math.abs(turn) > .004) {
      double magnitude = .08 + Math.min(.30, .49 * Math.sqrt(Math.abs(turn)));
      pad = pad.rightStick(-Math.copySign(magnitude, turn), 0);
    }

    return pad;
  }

  private static void ready(SimSession s, PoseState pose, boolean fromMenu, Station station) {
    s.reportOnTimeout(
        "Pathfinding/MapError",
        "Pathfinding/Stage",
        "Pathfinding/Reason",
        "Pathfinding/Result",
        "RobotState/Pose/Quality");

    if (fromMenu) {
      s.select(station, Mode.AUTO, OPTION);
    } else {
      s.select(station, Mode.TELEOP, "Teleop");
    }

    s.hold("等待设备与相机预热", CENTER, .75);
    s.waitFor("确认定位后尝试启动", pose::precise, () -> 4.25);
    s.enable();

    if (!fromMenu) {
      s.hold("按住 Back", HELD, .08);
    }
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

    if (posts) {
      stick = -.50;
    }

    s.hold("驾驶员平移到可见区域", CENTER.leftStick(0, stick), .93);
    s.hold("停车等曝光", CENTER, .35);
    s.disable();
    s.waitFor("禁用期间获得真实视觉基准", pose::precise, () -> 5);
    s.select(Mode.TELEOP, "Teleop");
    s.enable();
    returnTo(s, pose, start);
    s.disable();
  }

  public static void complete(SimSession s, PoseState pose, boolean fromMenu, Station station) {
    ready(s, pose, fromMenu, station);
    s.waitFor("等待寻路终态", () -> s.output("Pathfinding/Stage").equals("EXIT"), () -> 15);

    if (fromMenu) {
      s.hold("观察终点停车", CENTER, .72);
    } else {
      s.hold("保持 Back 验证单次执行", HELD, .72);
      s.hold("松开 Back", CENTER, .12);
      s.hold("恢复驾驶", CENTER.leftStick(0, .35), .20);
    }
  }

  public static void cycle(SimSession s, PoseState pose, Station station) {
    var options = WorldOptions.read(Exercise.PATHFIND);
    s.reportOnTimeout(
        "PracticeCycle/Stage",
        "PracticeCycle/Result",
        "Pathfinding/Reason",
        "Superstructure/RequestStatus",
        "Elevator/FaultReason");
    s.select(station, Mode.AUTO, CYCLE);
    s.hold("等待设备与相机预热", CENTER, .75);
    s.waitFor("取得场地基准", pose::precise, () -> 5);
    s.enable();
    switch (options.condition()) {
      case "cancel" -> s.waitFor("行驶中取消", () -> s.output("Pathfinding/Stage").equals("FOLLOWING"));
      case "settling" ->
          s.waitFor("停车确认时取消", () -> s.output("Pathfinding/Stage").equals("SETTLING"), () -> 15);
      default -> {
        s.waitFor(
            "结束联动",
            () ->
                !s.output("PracticeCycle/Result").isEmpty()
                    && !s.output("PracticeCycle/Result").equals("RUNNING"),
            () -> 25);
        s.hold("观察退出", CENTER, .75);
      }
    }
  }

  public static void blind(SimSession s, PoseState pose) {
    s.select(Mode.AUTO, OPTION);
    s.hold("等待相机预热", CENTER, 2);
    s.waitFor("里程计健康但未取得场地基准", () -> pose.healthy() && !pose.precise(), () -> 2);
    s.enable();
    s.hold("观察拒绝后停车", CENTER, .35);
    s.disable();
    acquire(s, pose, true);
    complete(s, pose, false, Station.BLUE);
  }

  public static void reject(SimSession s, PoseState pose) {
    denied(s, pose, Station.UNKNOWN);
  }

  public static void blocked(SimSession s, PoseState pose) {
    acquire(s, pose, false);
    denied(s, pose, Station.BLUE);
  }

  private static void denied(SimSession s, PoseState pose, Station station) {
    s.reportOnTimeout(
        "Pathfinding/MapError",
        "Pathfinding/Stage",
        "RobotState/Pose/Quality",
        "Pathfinding/Result");
    s.select(station, Mode.AUTO, OPTION);
    s.hold("等待设备与相机预热", CENTER, .75);
    s.waitFor("确认定位 " + station, () -> pose.precise(), () -> 4.25);
    s.enable();
    s.waitFor("拒绝本次请求", () -> s.output("Pathfinding/Stage").equals("EXIT"));
    s.hold("观察静止", CENTER, .3);
  }

  private static void following(SimSession s) {
    s.waitFor("等车开始跟随", () -> s.output("Pathfinding/Stage").equals("FOLLOWING"), () -> 1.5);
    s.hold("继续跟随", HELD, .14);
  }

  public static void cancel(SimSession s, PoseState pose) {
    ready(s, pose, false, Station.BLUE);
    following(s);
    s.hold("松开 Back", CENTER, .25);
    s.disable();

    ready(s, pose, false, Station.BLUE);
    following(s);
    s.hold("平移接管", HELD.leftStick(0, .50), .35);
    s.hold("回中，保持 Back", HELD, .40);
    s.hold("全部释放", CENTER, .25);
    s.hold("从新位置再按", HELD, .08);
    following(s);
    s.hold("结束重试", CENTER, .25);
    s.disable();

    ready(s, pose, false, Station.BLUE);
    following(s);
    s.hold("锁轮接管", HELD.press(FACE_DOWN), .25);
    s.disable();

    ready(s, pose, false, Station.BLUE);
    following(s);
    s.hold("断开手柄", GamepadState.UNPLUGGED, .28);
    s.hold("重新插入", CENTER, .15);
    s.hold("驾驶员接回后退到另一格", CENTER.leftStick(0, .5), .35);
    s.hold("重新停稳", CENTER, .45);
    s.disable();

    ready(s, pose, false, Station.BLUE);
    following(s);
    s.disable();

    ready(s, pose, true, Station.BLUE);
    s.waitFor("Auto 开始跟随", () -> s.output("Pathfinding/Stage").equals("FOLLOWING"), () -> 1.5);
    s.hold("行进中禁用", CENTER, .2);
    s.disable();
    s.select(Mode.TELEOP, "Teleop");
    s.enable();
    s.hold("切至手动后回中", CENTER, .3);
    s.hold("驾驶员向后开", CENTER.leftStick(0, .38), .2);
  }
}
