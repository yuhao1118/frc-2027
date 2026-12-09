// 安装手柄绑定、按钮优先级与驾驶辅助组合。
// 输入只用已记录快照；锁轮优先于对位和朝向辅助；对位到位由命令判断，效果经 WithLights 表达。
// 联盟取自容器统一入口，对位目标在命令开始时按已知联盟冻结，未知不伪造蓝方。
package frc.robot.controls;

import frc.robot.commands.drive.DriveCommands;
import frc.robot.commands.drive.DriveToPose;
import frc.robot.commands.drive.DriveWithHeading;
import frc.robot.commands.drive.TeleopDrive;
import frc.robot.commands.lights.WithLights;
import frc.robot.field.FieldTransforms;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.elevator.ElevatorDefault;
import frc.robot.subsystems.elevator.RequestElevatorGoal;
import frc.robot.subsystems.lights.Lights;
import java.util.Optional;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.event.EventLoop;
import org.wpilib.fields.Field;

/** 绑定入口：默认驾驶、电梯请求、锁轮、朝向辅助、对位与方向重置；调用一次安装全部绑定。 */
public final class ControlBindings {
  private ControlBindings() {}

  /** 在给定按钮循环上安装全部手柄绑定；按钮循环由调用方持有并在关闭时清理。 */
  public static void install(
      EventLoop buttons,
      DriverControls controls,
      Supplier<Optional<Alliance>> alliance,
      Drive drive,
      Lights lights,
      Field field,
      Elevator elevator,
      ElevatorConfig elevatorConfig,
      DoubleSupplier clock) {
    var scheduler = CommandScheduler.getInstance();
    scheduler.setActiveButtonLoop(buttons);
    // 默认驾驶与按钮共用已记录输入，锁轮优先于对位和朝向辅助。
    drive.setDefaultCommand(new TeleopDrive(drive, controls::driveRequest));
    // 电梯默认命令：每周期算电压并输出，initialize 为 no-op 不重置 goal。
    elevator.setDefaultCommand(new ElevatorDefault(elevator));
    var teleopConnected =
        new Trigger(buttons, () -> RobotState.isTeleopEnabled() && controls.connected());
    // teleopPermitted 由绑定注入，引用只在绑定边界；RequestElevatorGoal 持 requirement。
    BooleanSupplier teleopPermitted = teleopConnected::getAsBoolean;
    // raw dpad Trigger 跟真实按键：跨 disable 持续按住不产生新上升沿，无伪触发。
    new Trigger(buttons, controls::dpadUp)
        .onTrue(
            new RequestElevatorGoal(
                elevator, elevatorConfig.upperSetpointMeters(), teleopPermitted));
    new Trigger(buttons, controls::dpadDown)
        .onTrue(
            new RequestElevatorGoal(
                elevator, elevatorConfig.lowerSetpointMeters(), teleopPermitted));
    teleopConnected.and(controls::xLock).whileTrue(DriveCommands.lockWheels(drive));

    teleopConnected
        .and(() -> controls.holdHeading() && !controls.xLock() && !controls.alignPose())
        .whileTrue(
            new WithLights(
                new DriveWithHeading(drive, controls::driveRequest, drive::getRotation, true),
                lights,
                lights.headingAssistTask("assist-heading")));
    teleopConnected
        .and(() -> controls.alignPose() && !controls.xLock())
        .whileTrue(alignmentCommand(drive, alliance, controls, lights, field, clock));

    // whileTrue 只在上升沿重调度，重置方向不能中断仍按住的辅助。
    teleopConnected
        .and(
            () ->
                controls.resetForward()
                    && !controls.xLock()
                    && !controls.alignPose()
                    && !controls.holdHeading())
        .onTrue(DriveCommands.resetForward(drive, controls));
  }

  // 对位命令：在命令开始时读已知联盟冻结目标，到位由 DriveToPose 判断，灯效由 Lights 表达。
  // 未知联盟不伪造蓝方目标，按住时只停车；Drive 保持唯一 requirement。
  private static Command alignmentCommand(
      Drive drive,
      Supplier<Optional<Alliance>> alliance,
      DriverControls controls,
      Lights lights,
      Field field,
      DoubleSupplier clock) {
    return Commands.defer(
        () -> {
          var known = alliance.get();
          if (known.isEmpty()) {
            // 未知联盟不生成对位目标，按住时只停车。
            return drive.run(drive::stop).withName("AlignUnknownAlliance");
          }
          var command =
              new DriveToPose(
                  drive,
                  () -> FieldTransforms.alignmentPose(field, known.get() == Alliance.RED),
                  DriveToPose.Options.held(),
                  clock,
                  controls::manualOverride);
          return new WithLights(
              command, lights, lights.alignAssistTask("assist-pose", command::atGoal));
        },
        Set.<Subsystem>of(drive));
  }
}
