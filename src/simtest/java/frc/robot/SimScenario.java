// 这里登记命令行能选的场景。每行说明要做的动作，以及每次启动后要通过的检查。
// Gradle 列表、整车进程和读日志的 JUnit 进程共用这张表。
package frc.robot;

import frc.robot.auto.AutoChecks;
import frc.robot.auto.AutoScenarios;
import frc.robot.auto.RecoveryChecks;
import frc.robot.auto.RecoveryScenarios;
import frc.robot.drive.DriveChecks;
import frc.robot.drive.DriveFaultChecks;
import frc.robot.drive.DriveFaultScenarios;
import frc.robot.drive.DriveScenario;
import frc.robot.elevator.ElevatorChecks;
import frc.robot.elevator.ElevatorScenario;
import frc.robot.robotstate.PoseState;
import frc.robot.support.SimLog;
import frc.robot.support.SimSession;
import java.util.List;
import java.util.function.BiConsumer;
import java.util.function.Consumer;

record SimScenario(
    String name,
    String description,
    BiConsumer<SimSession, PoseState> actions,
    List<Consumer<SimLog>> checks) {
  private static final List<SimScenario> SCENARIOS =
      List.of(
          fullRoute("straight", "直线停车"),
          fullRoute("arc", "弧线停车"),
          new SimScenario(
              "disable",
              "行驶中禁用",
              AutoScenarios::disable,
              List.of(run -> AutoChecks.cancel(run, "straight"))),
          new SimScenario(
              "restart",
              "中途取消后重新启动弧线",
              AutoScenarios::restart,
              List.of(run -> AutoChecks.cancel(run, "arc"), run -> AutoChecks.finish(run, "arc"))),
          new SimScenario(
              "recovery-brief",
              "短时减速不重试",
              RecoveryScenarios::brief,
              List.of(RecoveryChecks::brief)),
          new SimScenario(
              "recovery-release",
              "受阻解除后低速恢复并停稳",
              RecoveryScenarios::release,
              List.of(RecoveryChecks::release)),
          new SimScenario(
              "recovery-blocked",
              "持续受阻后退出",
              RecoveryScenarios::blocked,
              List.of(RecoveryChecks::blocked)),
          new SimScenario(
              "recovery-cancel",
              "低速重试中禁用",
              RecoveryScenarios::cancel,
              List.of(RecoveryChecks::cancel)),
          new SimScenario(
              "odom-brief",
              "短时缺样后继续跟随",
              DriveFaultScenarios::briefGap,
              List.of(DriveFaultChecks::briefGap)),
          new SimScenario(
              "odom-loss",
              "采样超时停车，恢复后不重启",
              DriveFaultScenarios::odometryLoss,
              List.of(DriveFaultChecks::odometryLoss)),
          new SimScenario(
              "drive-pause",
              "轮组短暂不执行模块目标",
              DriveFaultScenarios::drivePause,
              List.of(DriveFaultChecks::drivePause)),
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
