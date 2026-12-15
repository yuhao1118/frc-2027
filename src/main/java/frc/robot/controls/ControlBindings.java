// 安装默认驾驶命令、手柄绑定与按钮优先级。
// 输入只用已记录快照；锁轮优先于对位和朝向辅助；电梯按键只提交请求，由上层根图处理。
// 联盟取自容器统一入口，对位目标在命令开始时按已知联盟冻结，未知不伪造蓝方。
package frc.robot.controls;

import frc.robot.commands.drive.DriveToPose;
import frc.robot.commands.drive.DriveWithHeading;
import frc.robot.commands.drive.TeleopDrive;
import frc.robot.commands.lights.WithLights;
import frc.robot.field.FieldTransforms;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.lights.Lights;
import frc.robot.superstructure.Superstructure;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;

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
      Drive drive,
      PoseState poseState,
      Lights lights,
      Superstructure superstructure,
      DoubleSupplier clock) {
    // 默认驾驶与按钮共用已记录输入，锁轮优先于对位和朝向辅助。
    drive.setDefaultCommand(new TeleopDrive(drive, poseState, controls::driveRequest));
    var teleopConnected = new Trigger(() -> RobotState.isTeleopEnabled() && controls.connected());

    // raw dpad Trigger 跟真实按键：跨 disable 持续按住不产生新上升沿，无伪触发。
    // 遥控使能中且手柄已连接才提交请求；请求只入队，不占用电梯。
    new Trigger(controls::dpadUp).onTrue(request(superstructure::requestUpper, teleopConnected));
    new Trigger(controls::dpadDown).onTrue(request(superstructure::requestLower, teleopConnected));

    teleopConnected.and(controls::xLock).whileTrue(drive.lockWheels());

    teleopConnected
        .and(() -> controls.holdHeading() && !controls.xLock() && !controls.alignPose())
        .whileTrue(
            WithLights.decorate(
                new DriveWithHeading(
                    drive, poseState, controls::driveRequest, poseState::getRotation, true),
                lights,
                lights.headingAssistTask("assist-heading")));
    teleopConnected
        .and(() -> controls.alignPose() && !controls.xLock())
        .whileTrue(alignmentCommand(drive, poseState, alliance, controls, lights, clock));

    // whileTrue 只在上升沿重调度，重置方向不能中断仍按住的辅助。
    teleopConnected
        .and(
            () ->
                controls.resetForward()
                    && !controls.xLock()
                    && !controls.alignPose()
                    && !controls.holdHeading())
        .onTrue(resetForward(drive, poseState, controls));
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

  // 对位命令：开始时读已知联盟冻结目标，到位由 DriveToPose 判断，灯效由 Lights 表达。
  // 未知联盟不生成对位目标，按住时只停车；Drive 保持唯一 requirement。
  private static Command alignmentCommand(
      Drive drive,
      PoseState poseState,
      Supplier<Optional<Alliance>> alliance,
      DriverControls controls,
      Lights lights,
      DoubleSupplier clock) {
    // 目标只在联盟已知后才会被读取。
    var pose =
        new DriveToPose(
            drive,
            poseState,
            () -> FieldTransforms.alignmentPose(alliance.get().orElseThrow() == Alliance.RED),
            DriveToPose.Options.held(),
            clock,
            controls::manualOverride);
    Command align =
        Command.requiring(drive)
            .executing(
                coroutine -> {
                  if (alliance.get().isEmpty()) {
                    // 未知联盟不生成对位目标，按住时只停车。
                    drive.stop();
                    coroutine.park();
                  } else {
                    coroutine.await(pose);
                  }
                })
            .named("AlignPose");
    return WithLights.decorate(align, lights, lights.alignAssistTask("assist-pose", pose::atGoal));
  }
}
