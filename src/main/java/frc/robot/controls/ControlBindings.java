// 安装默认驾驶命令、手柄绑定与按钮优先级。
// 锁轮优先于对位和朝向辅助。按键只提交请求，机构的状态转移与完成条件留在根图。
// 联盟取自容器统一入口，对位目标在命令开始时按已知联盟冻结，未知不伪造蓝方。
package frc.robot.controls;

import static frc.robot.pathplanning.execution.ExecutionLog.Source.TELEOP;

import frc.robot.RobotContainer;
import frc.robot.commands.drive.DriveWithHeading;
import frc.robot.commands.drive.TeleopDrive;
import frc.robot.commands.lights.WithLights;
import frc.robot.controls.DriverControls.Assist;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldConstants;
import frc.robot.field.FieldTransforms;
import frc.robot.opmode.auto.PracticeNavigateToGoalOpMode;
import frc.robot.subsystems.lights.Lights.Task;
import frc.robot.superstructure.GameContext.AlgaePickupHeight;
import frc.robot.superstructure.GameContext.AlgaeScoreTarget;
import frc.robot.superstructure.GameContext.CoralLevel;
import frc.robot.superstructure.GameContext.Intent;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;

/** 绑定入口。两种车型共用默认驾驶与锁轮，按装配选择其余操作。 */
public final class ControlBindings {
  private ControlBindings() {}

  /**
   * 在容器构造时安装默认驾驶命令与全部手柄绑定；绑定由默认调度器轮询。
   *
   * <p>必须在机器人初始化阶段调用：此时 DS 模式未知，绑定得到全局作用域。启动后创建的绑定只属于当时的模式，离开该模式时被移除。
   */
  public static void install(RobotContainer robot) {
    var drive = robot.drive();
    var poseState = robot.poseState();
    var controls = robot.controls();
    var lights = robot.lights();
    var superstructure = robot.superstructure();

    // 默认驾驶与按钮共用已记录输入，锁轮优先于对位和朝向辅助。
    drive.setDefaultCommand(new TeleopDrive(drive, poseState, controls::driveRequest));
    var teleopConnected = new Trigger(() -> RobotState.isTeleopEnabled() && controls.connected());

    teleopConnected.and(controls::xLock).whileTrue(drive.lockWheels());

    // 选择只认按下边沿。持按动作由 DriverControls.requested 按本拍输入解释。
    if (superstructure.hasGame()) {
      bindSelection(
          teleopConnected,
          () -> controls.requested(Intent.TOGGLE_MODE),
          superstructure::requestModeToggle);
      bindSelection(
          teleopConnected,
          controls::dpadUp,
          () -> superstructure.requestSelection(CoralLevel.L4, AlgaePickupHeight.HIGH));
      bindSelection(
          teleopConnected,
          controls::dpadLeft,
          () -> superstructure.requestSelection(CoralLevel.L3, AlgaeScoreTarget.PROCESSOR));
      bindSelection(
          teleopConnected,
          controls::dpadDown,
          () -> superstructure.requestSelection(CoralLevel.L2, AlgaePickupHeight.LOW));
      bindSelection(
          teleopConnected,
          controls::dpadRight,
          () -> superstructure.requestSelection(CoralLevel.L1, AlgaeScoreTarget.BARGE));
      return;
    }

    // 方向键跟真实按键，跨停用持续按住不产生新上升沿。
    // 遥控模式运行中且手柄已连接才提交请求；请求只入队，不占用电梯。
    new Trigger(controls::dpadUp)
        .onTrue(request(superstructure::requestUpper, teleopConnected, "RequestElevator"));
    new Trigger(controls::dpadDown)
        .onTrue(request(superstructure::requestLower, teleopConnected, "RequestElevator"));

    // 本拍辅助仲裁已在调度前检查遥控模式、连接和互斥。原始方向键和锁轮仍单独判断。
    var holdHeading =
        Command.requiring(drive)
            .executing(
                coroutine -> {
                  var heading = new DriveWithHeading(drive, poseState, controls::driveRequest);
                  var task = lights.headingAssistTask("assist-heading");
                  coroutine.await(WithLights.decorate(heading, lights, task));
                  controls.suppressAssist();
                })
            .named("HoldHeading");
    new Trigger(() -> controls.assist() == Assist.HEADING).whileTrue(holdHeading);

    // 两个面键只在练习场参与仲裁。已知净空的直接对位不依赖寻路图。
    if (FieldAssembly.PRACTICE.equals(robot.field().getName())) {
      controls.enableAlignment();

      for (var mode : new Assist[] {Assist.POSE, Assist.LATERAL}) {
        var command = alignmentCommand(mode, robot);
        new Trigger(() -> controls.assist() == mode).whileTrue(command);
      }
    }

    if (robot.navigationGrid().ready()) {
      controls.enablePathfind();
      BooleanSupplier blueAlliance = () -> robot.alliance().orElse(null) == Alliance.BLUE;
      var path =
          robot
              .navigator()
              .pathfindToPose(FieldConstants.GOAL)
              .logAs(PracticeNavigateToGoalOpMode.NAME, TELEOP)
              .onlyWhile(blueAlliance)
              .withManualOverride(controls::manualOverride);
      new Trigger(() -> controls.assist() == Assist.PATHFIND).whileTrue(path);
    }
  }

  // 用实际按下的边沿触发。跨模式一直按住时，重新启动机器人不会再提交选择。
  private static void bindSelection(
      Trigger permitted, BooleanSupplier pressed, Runnable selection) {
    new Trigger(pressed).onTrue(request(selection, permitted, "RequestGameSelection"));
  }

  // 请求不占用机构。仅在遥控模式运行且手柄连接时入队。
  private static Command request(Runnable request, Trigger permitted, String name) {
    return Command.noRequirements(
            coroutine -> {
              if (permitted.getAsBoolean()) {
                request.run();
              }
            })
        .named(name);
  }

  // 每次按下只查一次联盟。未知时维持停车，直到松开，避免中途突然启动。
  private static Command alignmentCommand(Assist mode, RobotContainer robot) {
    var controls = robot.controls();
    var lights = robot.lights();
    var drive = robot.drive();
    var nav = robot.navigator();
    return Command.requiring(drive)
        .executing(
            coroutine -> {
              var known = robot.alliance();

              if (known.isEmpty()) {
                Logger.recordOutput("Assist/Stage", "INACTIVE");
                Logger.recordOutput("Assist/Result", "UNKNOWN_ALLIANCE");
                drive.stop();
                coroutine.park();
              }

              boolean red = known.get() == Alliance.RED;
              var target = FieldTransforms.forAlliance(FieldConstants.ALIGNMENT_POSE, red);
              Command command;
              Task task;

              if (mode == Assist.LATERAL) {
                command = nav.directDriveAlongLine(target).withDriverInput(controls::driveRequest);
                task = lights.headingAssistTask("assist-lateral");
              } else {
                var pose =
                    nav.directDriveToPose(target)
                        .withApproachMeters(FieldConstants.APPROACH_METERS)
                        .withManualOverride(controls::manualOverride);
                command = pose;
                task = lights.alignAssistTask("assist-pose", pose::atGoal);
              }

              coroutine.await(WithLights.decorate(command, lights, task));
              controls.suppressAssist();
            })
        .named("Align/" + mode.name());
  }
}
