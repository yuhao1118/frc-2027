// 纯组合根：调用装配入口并接入各机构、安装绑定与自动工厂。
// 灯效语义效果归 Lights，绑定归 ControlBindings，自动归 AutoFactory，上层流程归 Superstructure。
// 联盟与时间由容器统一暴露入口。
package frc.robot;

import frc.robot.Constants.Mode;
import frc.robot.controls.ControlBindings;
import frc.robot.controls.ControlsAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldGeometry;
import frc.robot.opmode.auto.AutoFactory;
import frc.robot.simulation.MaterialSimulation;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmAssembly;
import frc.robot.subsystems.arm.ArmConfig;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorAssembly;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeAssembly;
import frc.robot.subsystems.intake.IntakeConfig;
import frc.robot.subsystems.lights.Lights;
import frc.robot.subsystems.lights.LightsAssembly;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.lights.LightsIOSim;
import frc.robot.subsystems.superstructure.Superstructure;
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
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.system.Timer;

/** 纯组合根：装配模块、连接依赖、安装绑定与自动；周期入口与关闭协调在此。 */
public final class RobotContainer implements AutoCloseable {
  private final Drive drive;
  private final Field field;
  private final Vision vision;
  private final DriverControls controls;
  private final Elevator elevator;
  private final Arm arm;
  private final Intake intake;
  private final Lights lights;
  private final Superstructure superstructure;
  private final MaterialSimulation materialSimulation;
  private final RobotVisualizer robotVisualizer;
  private final AutoFactory autoFactory;
  private final GamePieceVisualizer gamePieceVisualizer;

  // 实车装配：按模式调用各模块装配入口，连接依赖与周期顺序；时间取系统时钟。
  public RobotContainer(
      Mode mode,
      DriveConfig driveConfig,
      VisionConfig visionConfig,
      LightsConfig lightsConfig,
      ElevatorConfig elevatorConfig,
      ArmConfig armConfig,
      IntakeConfig intakeConfig) {
    var driveBuilt = DriveAssembly.create(mode, driveConfig, now());
    this.drive = driveBuilt.drive();
    this.field = FieldAssembly.create();
    this.vision = VisionAssembly.create(mode, visionConfig, field, driveBuilt.io(), drive, now());
    this.lights = LightsAssembly.create(mode, lightsConfig, now()).lights();
    this.controls = ControlsAssembly.create(mode, this::alliance);
    // 为三机构提供使能状态。
    BooleanSupplier enabled = RobotState::isEnabled;
    this.elevator = ElevatorAssembly.create(mode, elevatorConfig, now(), enabled).elevator();
    this.arm = ArmAssembly.create(mode, armConfig, now(), enabled).arm();
    this.intake = IntakeAssembly.create(mode, intakeConfig, now(), enabled).intake();
    this.superstructure =
        new Superstructure(
            elevator,
            arm,
            intake,
            now(),
            () -> drive.localization().current().pose(),
            () -> alliance().isPresent(),
            () -> drive.localization().precise(),
            () -> FieldGeometry.reefCenter(field, alliance().filter(a -> a == Alliance.RED).isPresent()));
    this.robotVisualizer = new RobotVisualizer(elevator, arm, intake);
    // SIM 环境物料模型：仅 SIM 装配，REAL/REPLAY 不创建。
    if (mode == Mode.SIM) {
      this.materialSimulation = new MaterialSimulation(now());
    } else {
      this.materialSimulation = null;
    }
    // 机构道具来源在此装配。
    this.gamePieceVisualizer = new GamePieceVisualizer(List.of(), drive::getPose);
    // 为自动和灯效提供联盟状态。
    this.autoFactory = new AutoFactory(drive, this::alliance, now());
    lights.installPersistent(this::alliance, drive::poseHealthy, drive::posePrecise);
    ControlBindings.install(controls, this::alliance, drive, lights, superstructure, now());
  }

  /** 显式依赖让仿真与调度器测试能驱动真实生产绑定。 */
  public RobotContainer(
      Drive drive,
      DriverControls controls,
      VisionIO visionIO,
      Field field,
      Elevator elevator,
      Arm arm,
      Intake intake) {
    this.drive = drive;
    this.field = field;
    this.controls = controls;
    this.elevator = elevator;
    this.arm = arm;
    this.intake = intake;
    var elevatorConfig = ElevatorConfig.combatA();
    this.superstructure =
        new Superstructure(
            elevator,
            arm,
            intake,
            now(),
            () -> drive.localization().current().pose(),
            () -> alliance().isPresent(),
            () -> drive.localization().precise(),
            () -> FieldGeometry.reefCenter(field, alliance().filter(a -> a == Alliance.RED).isPresent()));
    this.materialSimulation = null;
    this.vision = new Vision(visionIO, field, drive, now());
    var lightsConfig = LightsConfig.combatA();
    this.lights = new Lights(new LightsIOSim(lightsConfig), lightsConfig, now());
    this.superstructure = new Superstructure(elevator, arm, intake, now());
    this.materialSimulation = null;
    this.robotVisualizer = new RobotVisualizer(elevator, arm, intake);
    // 机构道具来源在此装配。
    this.gamePieceVisualizer = new GamePieceVisualizer(List.of(), drive::getPose);
    this.autoFactory = new AutoFactory(drive, this::alliance, now());
    lights.installPersistent(this::alliance, drive::poseHealthy, drive::posePrecise);
    ControlBindings.install(controls, this::alliance, drive, lights, superstructure, now());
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

  public Arm arm() {
    return arm;
  }

  public Intake intake() {
    return intake;
  }

  public Superstructure superstructure() {
    return superstructure;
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

  /** 固定顺序独立于调度器，保证输入先于调度。 */
  public void beforeScheduler() {
    controls.update();
    if (materialSimulation != null) {
      materialSimulation.update(superstructure.state(), arm.lastRoller(), intake.requestedRoller());
    }
    elevator.readInputs();
    arm.readInputs();
    intake.readInputs();
    // 先更新里程计、再融合视觉：视觉按曝光时刻取历史位姿，需要本周期的轮组批次已在历史里。
    drive.readInputs();
    vision.updateInputs();
    lights.readInputs();
    drive.stopIfUnhealthy();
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
    arm.handleDisabled();
    intake.handleDisabled();
    superstructure.handleDisabled();
  }

  @Override
  public void close() {
    // 取消仍占用底盘和电梯的命令；默认驾驶命令在机构空闲时会自动重新调度。
    var scheduler = Scheduler.getDefault();
    scheduler.getRunningCommandsFor(drive).forEach(scheduler::cancel);
    scheduler.getRunningCommandsFor(elevator).forEach(scheduler::cancel);
    scheduler.getRunningCommandsFor(arm).forEach(scheduler::cancel);
    scheduler.getRunningCommandsFor(intake).forEach(scheduler::cancel);
    if (materialSimulation != null) {
      materialSimulation.close();
    }
    vision.close();
    lights.close();
    intake.close();
    arm.close();
    elevator.close();
    drive.close();
  }
}
