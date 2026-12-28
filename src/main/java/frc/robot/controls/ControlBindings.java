// 安装默认驾驶命令、手柄绑定与按钮优先级。
// 输入只用已记录快照；锁轮优先于对位和朝向辅助；电梯按键只提交请求，由上层根图处理。
// 联盟取自容器统一入口，对位目标在命令开始时按已知联盟冻结，未知不伪造蓝方。
package frc.robot.controls;

import frc.robot.RobotContainer;
import frc.robot.commands.drive.AssistDriveAlongLine;
import frc.robot.commands.drive.DirectDriveToPose;
import frc.robot.commands.drive.DriveWithHeading;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.commands.drive.TeleopDrive;
import frc.robot.commands.lights.WithLights;
import frc.robot.controls.DriverControls.Assist;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldConstants;
import frc.robot.field.FieldTransforms;
import frc.robot.opmode.auto.PracticeNavigateToGoalOpMode;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;

/** 绑定入口：默认驾驶、电梯请求、锁轮、朝向辅助与对位；调用一次安装全部绑定。 */
public final class ControlBindings {
  private ControlBindings() {}

  /**
   * 在容器构造时安装默认驾驶命令与全部手柄绑定；绑定由默认调度器轮询。
   *
   * <p>必须在机器人初始化阶段调用：此时 DS 模式未知，绑定得到全局作用域。使能后创建的绑定只属于当时的模式，离开该模式时被移除。
   */
  public static void install(RobotContainer robot, FieldAssembly layout) {
    var drive = robot.drive();
    var poseState = robot.poseState();
    var controls = robot.controls();
    var lights = robot.lights();
    var superstructure = robot.superstructure();

    // 默认驾驶与按钮共用已记录输入，锁轮优先于对位和朝向辅助。
    drive.setDefaultCommand(new TeleopDrive(drive, poseState, controls::driveRequest));
    var teleopConnected = new Trigger(() -> RobotState.isTeleopEnabled() && controls.connected());

    // raw dpad Trigger 跟真实按键：跨 disable 持续按住不产生新上升沿，无伪触发。
    // 遥控模式运行中且手柄已连接才提交请求；请求只入队，不占用电梯。
    new Trigger(controls::dpadUp).onTrue(request(superstructure::requestUpper, teleopConnected));
    new Trigger(controls::dpadDown).onTrue(request(superstructure::requestLower, teleopConnected));

    teleopConnected.and(controls::xLock).whileTrue(drive.lockWheels());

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

    // 未配置对位点的场地不安装位置辅助，两个面键也不参与 Back 和保向的仲裁。
    var alignment = layout.alignmentPose();

    if (alignment.isPresent()) {
      controls.enableAlignment();

      for (var mode : new Assist[] {Assist.POSE, Assist.LATERAL}) {
        var command = alignmentCommand(mode, robot, layout, alignment.get());
        new Trigger(() -> controls.assist() == mode).whileTrue(command);
      }
    }

    if (robot.planner().map().ready()) {
      controls.enablePathfind();
      BooleanSupplier blueAlliance = () -> robot.alliance().orElse(null) == Alliance.BLUE;
      var path =
          new PathfindToPose(
              drive,
              poseState,
              robot.now(),
              robot.planner(),
              PracticeNavigateToGoalOpMode.NAME,
              "TELEOP",
              FieldConstants.GOAL,
              blueAlliance,
              controls::manualOverride);
      new Trigger(() -> controls.assist() == Assist.PATHFIND).whileTrue(path);
    }
  }

  // 电梯请求命令：不占用机构；遥控使能中且手柄已连接时把请求放进根图的队列。
  private static Command request(Runnable request, Trigger permitted) {
    return Command.noRequirements(
            coroutine -> {
              if (permitted.getAsBoolean()) {
                request.run();
              }
            })
        .named("RequestElevator");
  }

  // 每次按下只查一次联盟。未知时维持停车，直到松开，避免中途突然启动。
  private static Command alignmentCommand(
      Assist mode, RobotContainer robot, FieldAssembly layout, Pose2d blueTarget) {
    var controls = robot.controls();
    var lights = robot.lights();
    var drive = robot.drive();
    var poseState = robot.poseState();
    var clock = robot.now();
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

              var target = FieldTransforms.forAlliance(blueTarget, known.get() == Alliance.RED);

              if (mode == Assist.LATERAL) {
                var lateral =
                    new AssistDriveAlongLine(
                        drive, poseState, controls::driveRequest, target, clock);
                var task = lights.headingAssistTask("assist-lateral");
                coroutine.await(WithLights.decorate(lateral, lights, task));
              } else {
                var pose =
                    new DirectDriveToPose(
                        drive,
                        poseState,
                        target,
                        clock,
                        controls::manualOverride,
                        layout.field(),
                        layout.approachMeters());
                var task = lights.alignAssistTask("assist-pose", pose::atGoal);
                coroutine.await(WithLights.decorate(pose, lights, task));
              }

              controls.suppressAssist();
            })
        .named("Align/" + mode.name());
  }
}
