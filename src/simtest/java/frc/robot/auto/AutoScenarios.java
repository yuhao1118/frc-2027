// 从驾驶站选正式路线。取消与重跑都通过禁用边沿发生。
// 不从脚本重置位姿，保留生产首段和实际命令生命周期。
package frc.robot.auto;

import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import sim.GamepadState;
import sim.SimDriver.Mode;

public final class AutoScenarios {
  public static void example(SimSession session, PoseState pose, boolean cancel) {
    session.reportOnTimeout("Auto/Example", "Auto/Reason", "Superstructure/BlockedBy");
    session.select(Mode.AUTO, "example");
    session.waitFor("去程预览", () -> pose.healthy() && session.output("Auto/Name").equals("straight"));
    session.enable();
    session.checkWhileEnabled(
        () -> {
          if ("INCOMPLETE".equals(session.output("Auto/Example"))) {
            throw new IllegalStateException(
                "往返失败 "
                    + session.output("Auto/Reason")
                    + " "
                    + session.output("Superstructure/BlockedBy"));
          }
        });
    session.waitFor(
        "等电梯",
        () ->
            "WAITING".equals(session.output("Auto/Example"))
                && "MOVE_UPPER".equals(session.output("Superstructure/State")));
    if (cancel) return;
    session.waitFor("完成返程", () -> "SUCCESS".equals(session.output("Auto/Example")));
    session.hold("观察停车", GamepadState.xbox(), .35);
  }

  public static void complete(SimSession session, PoseState pose, String route) {
    selectAndStart(session, pose, route);
    waitForStop(session);
  }

  public static void vision(SimSession session, PoseState pose) {
    preview(session, pose, "straight");
    // 首次电流若迟到，生产保护需连续健康 2 s 才能退出。不能让这个差异替镜头权重决定排名。
    session.hold("禁用等待电气信号和原车保护恢复", GamepadState.xbox(), 2.5);
    session.waitFor(
        "正常供电和定位就绪",
        () -> pose.healthy() && session.output("RobotState/Power/Profile").equals("NORMAL"));
    start(session);
    waitForStop(session);
  }

  public static void disable(SimSession session, PoseState pose) {
    selectAndStart(session, pose, "straight");
    session.hold("运行中取消前行驶", GamepadState.xbox(), 0.55);
    // 场景结束时统一回中并禁用。
  }

  public static void restart(SimSession session, PoseState pose) {
    cancelArc(session, pose);
    session.select(Mode.TELEOP, "Teleop");
    session.enable();
    returnTo(session, pose, new Pose2d(2, 2, Rotation2d.ZERO));
    session.disable();
    complete(session, pose, "arc");
  }

  /** 各项起步试验复用手柄回车，只允许在已确认的场地坐标内操作。 */
  public static void returnTo(SimSession session, PoseState pose, Pose2d start) {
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
      pad =
          pad.leftStick(-error.getY() / distance * magnitude, -error.getX() / distance * magnitude);
    }
    double turn = goal.getRotation().minus(current.getRotation()).getRadians();
    if (Math.abs(turn) > .004) {
      double magnitude = .08 + Math.min(.30, .49 * Math.sqrt(Math.abs(turn)));
      pad = pad.rightStick(-Math.copySign(magnitude, turn), 0);
    }
    return pad;
  }

  private static void cancelArc(SimSession session, PoseState pose) {
    selectAndStart(session, pose, "arc");
    session.hold("运行中取消前行驶", GamepadState.xbox(), 0.55);
    session.disable();
    session.waitFor(
        "等待取消", () -> session.output("Auto/Result").equals("CANCELLED") && pose.healthy());
  }

  private static void selectAndStart(SimSession session, PoseState pose, String route) {
    preview(session, pose, route);
    start(session);
  }

  private static void preview(SimSession session, PoseState pose, String route) {
    session.reportOnTimeout("Auto/Result", "Auto/Reason", "RobotState/Power/Profile");
    var mode = Mode.AUTO;
    if (route.equals("practice-obstacle")) mode = Mode.UTILITY;
    session.select(mode, route);
    session.waitFor("路线预览与定位", () -> pose.healthy() && session.output("Auto/Name").equals(route));
  }

  private static void start(SimSession session) {
    session.enable();
    session.waitFor(
        "确认启动",
        () -> {
          String result = session.output("Auto/Result");
          if (result.equals("FAULT") || result.equals("TIMEOUT"))
            throw new IllegalStateException("启动失败 " + session.output("Auto/Reason"));
          return result.equals("RUNNING");
        });
  }

  private static void waitForStop(SimSession session) {
    session.waitFor("路线终态", () -> !session.output("Auto/Result").equals("RUNNING"));
    session.hold("观察停车", GamepadState.xbox(), 0.35);
  }
}
