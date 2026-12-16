// 通过真实调度器验证 RobotContainer 的驾驶绑定及资源优先级。
// 使用注入输入与模拟底盘，避免直接调用命令执行来替代绑定验收。
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.commands.drive.TeleopDrive;
import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverIO;
import frc.robot.field.FieldAssembly;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.lights.Lights;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.lights.LightsIOSim;
import frc.robot.subsystems.power.PowerAssembly;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.support.FakeDriveIO;
import frc.robot.support.FakeElevatorIO;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * Exercises production bindings through the default Scheduler, rather than calling run directly.
 */
class RobotContainerTest {
  private static final class Driver implements DriverIO {
    boolean connected = true;
    boolean lock;
    boolean reset;
    boolean slow;
    boolean robotRelative;
    boolean align;
    boolean lateral;
    boolean heading;
    double left;
    double forward = 1;

    @Override
    public void updateInputs(DriverIOInputs inputs) {
      inputs.connected = connected;
      inputs.forward = forward;
      inputs.xLock = lock;
      inputs.resetForward = reset;
      inputs.slow = slow;
      inputs.robotRelative = robotRelative;
      inputs.alignPose = align;
      inputs.lateralAlign = lateral;
      inputs.holdHeading = heading;
      inputs.left = left;
    }
  }

  private final Scheduler scheduler = Scheduler.getDefault();
  private Driver driver;
  private DriverControls controls;
  private FakeDriveIO io;
  private FakeElevatorIO elevatorIO;
  private PoseState poseState;
  private Drive drive;
  private RobotContainer container;
  private int cameraReads;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
    // Alpha 8 masks the robot mode until TimedRobot signals the end of initialization.
    // This scheduler-only test has no TimedRobot.startCompetition(), so signal it explicitly.
    DriverStationBackend.observeUserProgramStarting();
  }

  @BeforeEach
  void setUp() {
    scheduler.cancelAll();
    SimHooks.pauseTiming();
    // v3 绑定的作用域取创建时的机器人模式。与实车的初始化阶段一样，DS 模式未知时构造容器，
    // 默认命令和按钮绑定才是全局作用域；使能中创建的绑定会在离开该模式时被移除。
    setMode(RobotMode.UNKNOWN, false);
    // 联盟由框架 DriverStation 提供；每个用例从未知开始，避免静态 DS 状态跨用例污染。
    setAlliance(AllianceStationID.UNKNOWN);
    driver = new Driver();
    controls = new DriverControls(driver, MatchState::getAlliance);
    io = new FakeDriveIO();
    poseState = new PoseState(Timer::getTimestamp);
    var powerState = new PowerState();
    var power =
        PowerAssembly.create(
            Constants.Mode.SIM,
            poseState,
            DriveConfig.combatA().drive().maxVelocity(),
            powerState,
            Timer::getTimestamp);
    drive =
        new Drive(
            io,
            DriveConfig.combatA(),
            RobotState::isDisabled,
            Timer::getTimestamp,
            poseState,
            powerState);
    elevatorIO = new FakeElevatorIO();
    var elevatorConfig = ElevatorConfig.combatA();
    var elevator = new Elevator(elevatorIO, elevatorConfig, RobotState::isEnabled);
    // 与生产走同一个构造器：这里只用替身 IO 建好各模块，连接逻辑不再另写一份。
    var field = FieldAssembly.create();
    var vision =
        new Vision(
            new VisionIO() {
              @Override
              public void updateInputs(VisionIOInputs inputs) {
                cameraReads++;
              }
            },
            field,
            drive,
            Timer::getTimestamp);
    var lightsConfig = LightsConfig.combatA();
    var lights = new Lights(new LightsIOSim(lightsConfig), lightsConfig, Timer::getTimestamp);
    container =
        new RobotContainer(
            poseState,
            new RobotContainer.Modules(drive, controls, vision, field, elevator, lights, power));
    setMode(RobotMode.TELEOPERATED, true);
  }

  @AfterEach
  void cleanUp() {
    scheduler.cancelAll();
    if (container != null) {
      container.close();
    }
    setAlliance(AllianceStationID.UNKNOWN);
    setMode(RobotMode.TELEOPERATED, false);
    SimHooks.resumeTiming();
  }

  private void tick() {
    SimHooks.stepTiming(Constants.LOOP_PERIOD_SECONDS);
    container.beforeScheduler();
    scheduler.run();
  }

  private void startDriving() {
    for (int i = 0; i < 300; i++) {
      tick();
    }
    assertInstanceOf(TeleopDrive.class, owner());
  }

  /** 当前占用底盘的命令。 */
  private List<Command> owners() {
    return scheduler.getRunningCommandsFor(drive);
  }

  /** 底盘只被一个命令占用时返回它。 */
  private Command owner() {
    var owners = owners();
    assertEquals(1, owners.size());
    return owners.get(0);
  }

  private static void setMode(RobotMode mode, boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(mode);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  // 设置 DS 联盟并刷新后端，使 MatchState.getAlliance 立即可见。
  private static void setAlliance(AllianceStationID id) {
    DriverStationSim.setAllianceStationId(id);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  @Test
  void healthUsesSnapshotsAndOnlyRequiresDriverInTeleop() {
    driver.connected = false;
    elevatorIO.initialized = false;
    tick();
    int reads = io.reads;
    container.afterScheduler();
    assertEquals(reads, io.reads);
    assertEquals(List.of("DRIVER_DISCONNECTED"), container.healthState().getIssues());
    setMode(RobotMode.AUTONOMOUS, true);
    tick();
    container.afterScheduler();
    assertTrue(container.healthState().getIssues().isEmpty());
    elevatorIO.connected = false;
    tick();
    container.afterScheduler();
    assertEquals(List.of("ELEVATOR_DISCONNECTED"), container.healthState().getIssues());
  }

  @Test
  void defaultCommandUsesFreshInputsAndStopsWhenDisconnected() {
    startDriving();
    assertEquals(drive.driveModel().maxVelocity(), io.requestedVelocity.vx, .03);
    driver.slow = true;
    for (int i = 0; i < 120; i++) {
      tick();
    }
    assertEquals(drive.driveModel().maxVelocity() * 0.25, io.requestedVelocity.vx, .03);
    driver.connected = false;
    tick();
    assertTrue(io.stopped);
    driver.connected = true;
    tick();
    assertFalse(io.stopped);
  }

  @Test
  void lockPreemptsDefaultAndReleaseRestoresDriving() {
    startDriving();
    driver.lock = true;
    tick();
    assertEquals("LockWheels", owner().name());
    assertTrue(io.locked);
    assertEquals(0, io.requestedVelocity.vx, 1e-9);
    // v3 在触发器轮询之后的同一周期调度默认命令，释放锁轮当周期就恢复驾驶。
    driver.lock = false;
    tick();
    assertInstanceOf(TeleopDrive.class, owner());
    assertTrue(io.requestedVelocity.vx > 0);
  }

  @Test
  void lockHasPriorityOverHeadingResetAndDisconnectCancelsLock() {
    startDriving();
    driver.lock = true;
    driver.reset = true;
    tick();
    var owner = owner();
    assertEquals("LockWheels", owner.name());
    tick();
    assertSame(owner, owner());
    driver.connected = false;
    tick();
    tick();
    assertFalse(scheduler.isRunning(owner));
    assertTrue(io.stopped);
  }

  @Test
  void alignUnknownAllianceHoldsAndStopsReleaseRestoresDriving() {
    // 未知联盟按住对位只停车不伪造蓝方目标；释放后默认驾驶恢复。
    startDriving();
    assertTrue(io.requestedVelocity.vx > 0);
    driver.align = true;
    for (int i = 0; i < 5; i++) {
      tick();
      // Drive 资源由非 TeleopDrive 命令持有且持续运行，请求速度停/零。
      var owners = owners();
      assertFalse(owners.isEmpty());
      assertTrue(owners.stream().noneMatch(command -> command instanceof TeleopDrive));
      assertEquals(0, io.requestedVelocity.vx, 1e-9);
      assertTrue(io.stopped);
    }
    driver.align = false;
    tick();
    assertInstanceOf(TeleopDrive.class, owner());
    assertTrue(io.requestedVelocity.vx > 0);
  }

  @Test
  void headingResetChangesOnlyOperatorReferenceAndResumesDefault() {
    var pose = new Pose2d(2, 3, Rotation2d.CCW_90DEG);
    drive.resetPose(pose);
    startDriving();
    assertEquals(-drive.driveModel().maxVelocity(), io.requestedVelocity.vy, .03);
    driver.reset = true;
    for (int i = 0; i < 300; i++) {
      tick();
    }
    assertEquals(pose, poseState.getPose());
    assertEquals(pose.getRotation(), controls.driveRequest().forwardDirection());
    assertEquals(0, io.requestedVelocity.vy, 1e-6);
    assertEquals(drive.driveModel().maxVelocity(), io.requestedVelocity.vx, .03);
  }

  @Test
  void redPerspectiveAndRobotRelativeOverrideAreCommandBehavior() {
    // 红方驾驶员前方朝 -X，forward=1 在场地坐标产生负 vx；联盟由框架 DS 提供。
    setAlliance(AllianceStationID.RED_1);
    startDriving();
    assertEquals(-drive.driveModel().maxVelocity(), io.requestedVelocity.vx, .03);
    driver.robotRelative = true;
    for (int i = 0; i < 300; i++) {
      tick();
    }
    assertEquals(drive.driveModel().maxVelocity(), io.requestedVelocity.vx, .03);
  }

  @Test
  void nativeAllianceReflectsDriverStationUnknownRedBlueUnknown() {
    // 容器 alliance() 直接返回框架原生 Optional，未知保持 empty 不被兜底为蓝。
    setAlliance(AllianceStationID.UNKNOWN);
    assertTrue(container.alliance().isEmpty());
    setAlliance(AllianceStationID.RED_1);
    assertEquals(Alliance.RED, container.alliance().orElseThrow());
    setAlliance(AllianceStationID.BLUE_2);
    assertEquals(Alliance.BLUE, container.alliance().orElseThrow());
    setAlliance(AllianceStationID.UNKNOWN);
    assertTrue(container.alliance().isEmpty());
  }

  @Test
  void autonomousReservesDriveAndUtilityNeverRunsTeleopOutputs() {
    startDriving();
    scheduler.cancelAll();
    setMode(RobotMode.AUTONOMOUS, true);
    var auto = container.autoFactory().command("Hold");
    scheduler.schedule(auto);
    driver.lock = true;
    driver.reset = true;
    tick();
    assertSame(auto, owner());
    assertEquals(0, io.requestedVelocity.vx, 1e-9);
    scheduler.cancelAll();
    setMode(RobotMode.UTILITY, true);
    tick();
    tick();
    assertTrue(io.stopped);
    setMode(RobotMode.TELEOPERATED, true);
    driver.lock = false;
    driver.reset = false;
    tick();
    tick();
    assertTrue(io.requestedVelocity.vx > 0);
  }

  @Test
  void disabledCancelsMotorCommandButKeepsBothSensorSubsystemsRunning() {
    startDriving();
    var command = owner();
    int cameraBefore = cameraReads;
    int moduleBefore = io.reads;
    setMode(RobotMode.TELEOPERATED, false);
    tick();
    tick();
    assertFalse(scheduler.isRunning(command));
    assertTrue(io.stopped);
    assertEquals(cameraBefore + 2, cameraReads);
    assertEquals(moduleBefore + 2, io.reads);
  }

  private boolean owns(String name) {
    return owners().stream().anyMatch(c -> c.name().equals(name));
  }

  private void startAligned() {
    driver.forward = 0;
    setAlliance(AllianceStationID.BLUE_2);
    drive.resetPose(new Pose2d(3, 3, Rotation2d.ZERO));
    startDriving();
  }

  @Test
  void assistPriorityAndSuppressionSurviveConflictingButtons() {
    startAligned();
    driver.heading = true;
    driver.lateral = true;
    driver.align = true;
    tick();
    assertTrue(owns("DriveToPose"));
    driver.align = false;
    tick();
    assertInstanceOf(TeleopDrive.class, owner());
    driver.lateral = false;
    driver.heading = false;
    tick();
    driver.heading = true;
    driver.lateral = true;
    tick();
    assertTrue(owns("DriveLateralAlign"));
    driver.lock = true;
    tick();
    assertEquals("LockWheels", owner().name());
    driver.lock = false;
    tick();
    assertInstanceOf(TeleopDrive.class, owner());
  }

  @Test
  void reconnectDisableAndOverrideNeedFreshPress() {
    startAligned();
    driver.lateral = true;
    tick();
    assertTrue(owns("DriveLateralAlign"));
    driver.connected = false;
    tick();
    driver.connected = true;
    tick();
    assertInstanceOf(TeleopDrive.class, owner());
    driver.lateral = false;
    tick();
    driver.lateral = true;
    tick();
    assertTrue(owns("DriveLateralAlign"));
    setMode(RobotMode.TELEOPERATED, false);
    tick();
    setMode(RobotMode.TELEOPERATED, true);
    tick();
    assertInstanceOf(TeleopDrive.class, owner());
    driver.lateral = false;
    tick();
    driver.lateral = true;
    tick();
    driver.left = .5;
    tick();
    driver.left = 0;
    tick();
    tick();
    assertInstanceOf(TeleopDrive.class, owner());
    driver.align = true;
    tick();
    assertInstanceOf(TeleopDrive.class, owner());
  }

  @Test
  void stalePoseReleasesLeaseAndDoesNotRestartWhileHeld() {
    startAligned();
    driver.lateral = true;
    tick();
    assertTrue(owns("DriveLateralAlign"));
    assertEquals("assist-lateral", container.lights().winner("left"));
    io.timestampOffset = -.4;
    for (int i = 0; i < 17; i++) {
      tick();
    }
    assertFalse(owns("DriveLateralAlign"));
    assertNotEquals("assist-lateral", container.lights().winner("left"));
    io.timestampOffset = 0;
    tick();
    assertInstanceOf(TeleopDrive.class, owner());
  }

  @Test
  void higherPriorityCanTakeOverButReleaseDoesNotFallBack() {
    startAligned();
    driver.heading = true;
    tick();
    assertTrue(owns("DriveWithHeading"));
    driver.lateral = true;
    tick();
    assertTrue(owns("DriveLateralAlign"));
    driver.align = true;
    tick();
    assertTrue(owns("DriveToPose"));
    driver.align = false;
    tick();
    assertInstanceOf(TeleopDrive.class, owner());
    assertNotEquals("assist-pose", container.lights().winner("left"));
  }
}
