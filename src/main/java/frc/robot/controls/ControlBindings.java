// 安装默认驾驶命令、手柄绑定与按钮优先级。
// 输入只用已记录快照；机构按键只提交请求，由上层根图处理。
// 联盟取自容器统一入口，绑定在容器构造时安装，得到全局作用域。
package frc.robot.controls;

import frc.robot.commands.drive.TeleopDrive;
import frc.robot.subsystems.drive.Drive;
import frc.robot.superstructure.GameContext;
import frc.robot.superstructure.Superstructure;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;

/** 绑定入口：默认驾驶、机构请求、锁轮、方向重置；调用一次安装全部绑定。 */
public final class ControlBindings {
  private ControlBindings() {}

  /**
   * 在容器构造时安装默认驾驶命令与全部手柄绑定；绑定由默认调度器轮询。
   *
   * <p>必须在机器人初始化阶段调用：此时 DS 模式未知，绑定得到全局作用域。使能后创建的绑定只属于当时的模式，离开该模式时被移除。
   */
  public static void install(DriverControls controls, Drive drive, Superstructure superstructure) {
    // 默认驾驶与按钮共用已记录输入，锁轮优先于驾驶。
    drive.setDefaultCommand(new TeleopDrive(drive, controls::driveRequest));
    var teleopConnected = new Trigger(() -> RobotState.isTeleopEnabled() && controls.connected());

    installSuperstructureRequests(controls, superstructure, teleopConnected);

    teleopConnected.and(controls::xLock).whileTrue(drive.lockWheels());

    // whileTrue 只在上升沿重调度，重置方向不能中断仍按住的锁轮。
    teleopConnected
        .and(() -> controls.resetForward() && !controls.xLock())
        .onTrue(resetForward(drive, controls));
  }

  /** 机构请求的绑定：遥控使能中且手柄已连接才提交请求；请求只排队，不占用机构。 */
  public static void installSuperstructureRequests(
      DriverControls controls, Superstructure superstructure, Trigger permitted) {
    // 按键 Trigger 直接跟真实按键：跨 disable 持续按住不产生新的上升沿。
    new Trigger(controls::x).onTrue(request(superstructure::requestModeToggle, permitted));
    new Trigger(controls::dpadUp)
        .onTrue(request(() -> superstructure.requestDpad(GameContext.Dpad.UP), permitted));
    new Trigger(controls::dpadDown)
        .onTrue(request(() -> superstructure.requestDpad(GameContext.Dpad.DOWN), permitted));
    new Trigger(controls::dpadLeft)
        .onTrue(request(() -> superstructure.requestDpad(GameContext.Dpad.LEFT), permitted));
    new Trigger(controls::dpadRight)
        .onTrue(request(() -> superstructure.requestDpad(GameContext.Dpad.RIGHT), permitted));
  }

  // 请求命令：不占用机构；遥控使能中且手柄已连接时把请求交给上层流程排队。
  private static Command request(Runnable request, Trigger permitted) {
    return Command.noRequirements(
            coroutine -> {
              if (permitted.getAsBoolean()) {
                request.run();
              }
            })
        .named("SuperstructureRequest");
  }

  // 短暂占用底盘，把驾驶员前方参考对齐当前朝向；不改场地位姿或 IMU。
  private static Command resetForward(Drive drive, DriverControls controls) {
    return drive
        .run(
            coroutine -> {
              drive.stop();
              controls.resetForward(drive.getRotation());
            })
        .named("ResetForward");
  }
}
