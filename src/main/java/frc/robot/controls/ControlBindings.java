// 安装默认驾驶命令、手柄绑定与按钮优先级。
// 输入只用已记录快照；锁轮优先于对位和朝向辅助；电梯按键只提交请求，由上层根图处理。
// 联盟取自容器统一入口，对位目标在命令开始时按已知联盟冻结，未知不伪造蓝方。
package frc.robot.controls;

import frc.robot.commands.drive.DriveLateralAlign;
import frc.robot.commands.drive.DriveToPose;
import frc.robot.commands.drive.DriveWithHeading;
import frc.robot.commands.drive.TeleopDrive;
import frc.robot.commands.lights.WithLights;
import frc.robot.controls.DriverControls.Assist;
import frc.robot.field.FieldConstants;
import frc.robot.field.FieldTransforms;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.lights.Lights;
import frc.robot.superstructure.GameContext.Dpad;
import frc.robot.superstructure.Superstructure;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;

/** 绑定入口：默认驾驶、电梯请求、锁轮、朝向辅助、对位与方向重置；调用一次安装全部绑定。 */
public final class ControlBindings {
  private ControlBindings() {}

  /**
   * 在容器构造时安装默认驾驶命令与全部手柄绑定；绑定由默认调度器轮询。
   *
   * <p>必须在机器人初始化阶段调用：此时 DS 模式未知，绑定得到全局作用域。使能后创建的绑定只属于当时的模式，离开该模式时被移除。
   */
  public static void install(
      DriverControls controls,
      Supplier<Optional<Alliance>> alliance,
      Field field,
      Drive drive,
      PoseState poseState,
      Lights lights,
      Superstructure superstructure,
      DoubleSupplier clock) {
    // 默认驾驶与按钮共用已记录输入，锁轮优先于对位和朝向辅助。
    drive.setDefaultCommand(new TeleopDrive(drive, poseState, controls::driveRequest));
    var teleopConnected = new Trigger(() -> RobotState.isTeleopEnabled() && controls.connected());

    // raw dpad Trigger 跟真实按键：跨 disable 持续按住不产生新上升沿，无伪触发。
    // 锁轮与赛题操作使用不同按键，避免同一输入占用两种资源。
    teleopConnected.and(controls::xLock).whileTrue(drive.lockWheels());
    if (superstructure.hasGame()) {
      new Trigger(controls::x)
          .onTrue(
              request(superstructure::requestModeToggle, teleopConnected, "RequestGameSelection"));
      new Trigger(controls::dpadUp)
          .onTrue(
              request(
                  () -> superstructure.requestDpad(Dpad.UP),
                  teleopConnected,
                  "RequestGameSelection"));
      new Trigger(controls::dpadDown)
          .onTrue(
              request(
                  () -> superstructure.requestDpad(Dpad.DOWN),
                  teleopConnected,
                  "RequestGameSelection"));
      new Trigger(controls::dpadLeft)
          .onTrue(
              request(
                  () -> superstructure.requestDpad(Dpad.LEFT),
                  teleopConnected,
                  "RequestGameSelection"));
      new Trigger(controls::dpadRight)
          .onTrue(
              request(
                  () -> superstructure.requestDpad(Dpad.RIGHT),
                  teleopConnected,
                  "RequestGameSelection"));
    } else {
      new Trigger(controls::dpadUp)
          .onTrue(request(superstructure::requestUpper, teleopConnected, "RequestElevator"));
      new Trigger(controls::dpadDown)
          .onTrue(request(superstructure::requestLower, teleopConnected, "RequestElevator"));

      teleopConnected
          .and(() -> controls.assist() == Assist.HEADING)
          .whileTrue(
              Command.requiring(drive)
                  .executing(
                      coroutine -> {
                        var heading =
                            new DriveWithHeading(
                                drive,
                                poseState,
                                controls::driveRequest,
                                poseState::getRotation,
                                true);
                        coroutine.await(
                            WithLights.decorate(
                                heading, lights, lights.headingAssistTask("assist-heading")));
                        controls.suppressAssist();
                      })
                  .named("HoldHeading"));
      for (var mode : new Assist[] {Assist.POSE, Assist.LATERAL}) {
        teleopConnected
            .and(() -> controls.assist() == mode)
            .whileTrue(
                alignmentCommand(mode, drive, poseState, alliance, field, controls, lights, clock));
      }
    }
    // 只接受 Start 本身的上升沿，松开辅助键不会补执行方向重置。
    new Trigger(controls::resetForward)
        .onTrue(
            Command.noRequirements(
                    coroutine -> {
                      if (teleopConnected.getAsBoolean()
                          && !controls.xLock()
                          && !controls.assistHeld()) {
                        coroutine.await(resetForward(drive, poseState, controls));
                      }
                    })
                .named("RequestResetForward"));
  }

  // 请求不占用机构。遥控期间且手柄已连接时才向根图入队。
  private static Command request(Runnable request, Trigger permitted, String name) {
    return Command.noRequirements(
            coroutine -> {
              if (permitted.getAsBoolean()) {
                request.run();
              }
            })
        .named(name);
  }

  // 短暂占用底盘，把驾驶员前方参考对齐当前朝向；不改场地位姿或 IMU。
  private static Command resetForward(Drive drive, PoseState poseState, DriverControls controls) {
    return drive
        .run(
            coroutine -> {
              drive.stop();
              controls.resetForward(poseState.getRotation());
            })
        .named("ResetForward");
  }

  // 每次按下只查一次联盟。未知时维持停车，直到松开，避免中途突然启动。
  private static Command alignmentCommand(
      Assist mode,
      Drive drive,
      PoseState poseState,
      Supplier<Optional<Alliance>> alliance,
      Field field,
      DriverControls controls,
      Lights lights,
      DoubleSupplier clock) {
    return Command.requiring(drive)
        .executing(
            coroutine -> {
              var known = alliance.get();
              if (known.isEmpty()) {
                Logger.recordOutput("Assist/Stage", "INACTIVE");
                Logger.recordOutput("Assist/Result", "UNKNOWN_ALLIANCE");
                drive.stop();
                coroutine.park();
              }
              var target = FieldTransforms.alignmentPose(known.get() == Alliance.RED);
              if (mode == Assist.LATERAL) {
                var lateral =
                    new DriveLateralAlign(drive, poseState, controls::driveRequest, target, clock);
                coroutine.await(
                    WithLights.decorate(
                        lateral, lights, lights.headingAssistTask("assist-lateral")));
              } else {
                var pose =
                    new DriveToPose(
                        drive,
                        poseState,
                        () -> target,
                        DriveToPose.Options.held(),
                        clock,
                        controls::manualOverride,
                        field,
                        FieldConstants.PRACTICE_APPROACH_METERS);
                coroutine.await(
                    WithLights.decorate(
                        pose, lights, lights.alignAssistTask("assist-pose", pose::atGoal)));
              }
              controls.suppressAssist();
            })
        .named("Align/" + mode.name());
  }
}
