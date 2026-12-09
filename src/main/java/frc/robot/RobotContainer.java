// 纯组合根：调用装配入口、连接观测数据流、安装绑定与自动工厂。
// 灯效语义效果归 Lights，绑定归 ControlBindings，自动归 AutoFactory；容器只连依赖与周期顺序。
// 联盟与时间由容器统一暴露入口。
package frc.robot;

import frc.robot.Constants.Mode;
import frc.robot.controls.ControlBindings;
import frc.robot.controls.ControlsAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.field.FieldAssembly;
import frc.robot.opmode.auto.AutoFactory;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorAssembly;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.lights.Lights;
import frc.robot.subsystems.lights.LightsAssembly;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.lights.LightsIOSim;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionAssembly;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.visualization.GamePieceVisualizer;
import frc.robot.visualization.RobotVisualizer;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.event.EventLoop;
import org.wpilib.fields.Field;
import org.wpilib.system.Timer;

/** 纯组合根：装配模块、连接依赖、安装绑定与自动；周期入口与关闭协调在此。 */
public final class RobotContainer implements AutoCloseable {
  private final Drive drive;
  private final Field field;
  private final Vision vision;
  private final DriverControls controls;
  private final Elevator elevator;
  private final EventLoop buttons = new EventLoop();
  private final Lights lights;
  private final RobotVisualizer robotVisualizer;
  private final AutoFactory autoFactory;
  private final GamePieceVisualizer gamePieceVisualizer;

  // 实车装配：按模式调用各模块装配入口，连接依赖与周期顺序；时间取系统时钟。
  public RobotContainer(
      Mode mode,
      DriveConfig driveConfig,
      VisionConfig visionConfig,
      LightsConfig lightsConfig,
      ElevatorConfig elevatorConfig) {
    var driveBuilt = DriveAssembly.create(mode, driveConfig, now());
    this.drive = driveBuilt.drive();
    this.field = FieldAssembly.create();
    this.vision = VisionAssembly.create(mode, visionConfig, field, driveBuilt.io(), drive, now());
    this.lights = LightsAssembly.create(mode, lightsConfig, now()).lights();
    this.controls = ControlsAssembly.create(mode, this::alliance);
    // 为电梯提供使能状态。
    BooleanSupplier enabled = RobotState::isEnabled;
    this.elevator = ElevatorAssembly.create(mode, elevatorConfig, now(), enabled).elevator();
    this.robotVisualizer = new RobotVisualizer(elevator);
    // 机构道具来源在此装配。
    this.gamePieceVisualizer = new GamePieceVisualizer(List.of(), drive::getPose);
    // 为自动、灯效和绑定提供联盟状态。
    this.autoFactory = new AutoFactory(drive, this::alliance, now());
    lights.installPersistent(
        this::alliance, drive.localization()::healthy, drive.localization()::precise);
    ControlBindings.install(
        buttons, controls, this::alliance, drive, lights, field, elevator, elevatorConfig, now());
  }

  /** 显式依赖让仿真与调度器测试能驱动真实生产绑定。 */
  public RobotContainer(
      Drive drive, DriverControls controls, VisionIO visionIO, Field field, Elevator elevator) {
    this.drive = drive;
    this.field = field;
    this.controls = controls;
    this.elevator = elevator;
    var elevatorConfig = ElevatorConfig.combatA();
    this.vision = new Vision(visionIO, field, drive::queueVisionObservation, now());
    var lightsConfig = LightsConfig.combatA();
    this.lights = new Lights(new LightsIOSim(lightsConfig), lightsConfig, now());
    this.robotVisualizer = new RobotVisualizer(elevator);
    // 机构道具来源在此装配。
    this.gamePieceVisualizer = new GamePieceVisualizer(List.of(), drive::getPose);
    this.autoFactory = new AutoFactory(drive, this::alliance, now());
    lights.installPersistent(
        this::alliance, drive.localization()::healthy, drive.localization()::precise);
    ControlBindings.install(
        buttons, controls, this::alliance, drive, lights, field, elevator, elevatorConfig, now());
  }

  public Field field() {
    return field;
  }

  public Drive drive() {
    return drive;
  }

  public Vision vision() {
    return vision;
  }

  public Lights lights() {
    return lights;
  }

  public DriverControls controls() {
    return controls;
  }

  public Elevator elevator() {
    return elevator;
  }

  /** 自动工厂：OpMode 与测试经此取命令与预览。 */
  public AutoFactory autoFactory() {
    return autoFactory;
  }

  /** 提供系统时钟。 */
  public DoubleSupplier now() {
    return Timer::getTimestamp;
  }

  /** 读取当前联盟。 */
  public Optional<Alliance> alliance() {
    return MatchState.getAlliance();
  }

  /** 固定顺序独立于 v2 Subsystem 遍历，保证输入先于调度。 */
  public void beforeScheduler() {
    controls.update();
    elevator.readInputs();
    drive.readInputs();
    vision.updateInputs();
    lights.readInputs();
    drive.updateLocalization();
  }

  public void afterScheduler() {
    // 持久灯效续租在 Lights.render 内部完成；可视化纯输出层在末端组装。
    lights.render();
    robotVisualizer.update();
    // 道具可视化在 RobotVisualizer 之后发布 field-relative Pose3d[]。
    gamePieceVisualizer.update();
  }

  public void modeChanged() {
    lights.modeChanged();
    elevator.handleDisabled();
  }

  @Override
  public void close() {
    var scheduler = CommandScheduler.getInstance();
    var active = scheduler.requiring(drive);
    if (active != null) {
      scheduler.cancel(active);
    }
    var elevatorActive = scheduler.requiring(elevator);
    if (elevatorActive != null) {
      scheduler.cancel(elevatorActive);
    }
    scheduler.removeDefaultCommand(drive);
    scheduler.removeDefaultCommand(elevator);
    if (scheduler.getActiveButtonLoop() == buttons) {
      scheduler.setActiveButtonLoop(scheduler.getDefaultButtonLoop());
    }
    buttons.clear();
    vision.close();
    lights.close();
    elevator.close();
    drive.close();
  }
}
