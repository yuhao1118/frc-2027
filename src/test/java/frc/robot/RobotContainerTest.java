// 通过真实调度器验证 RobotContainer 的驾驶绑定及资源优先级。
// 使用注入输入与模拟底盘，避免直接调用命令执行来替代绑定验收。
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.commands.drive.TeleopDrive;
import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverIO;
import frc.robot.field.FieldAssembly;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.support.FakeDriveIO;
import frc.robot.support.FakeElevatorIO;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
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

/** Exercises production bindings through CommandScheduler, rather than calling execute directly. */
class RobotContainerTest {
  private static final class Driver implements DriverIO {
    boolean connected = true;
    boolean lock;
    boolean reset;
    boolean slow;
    boolean robotRelative;
    boolean align;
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
    }
  }

  private final CommandScheduler scheduler = CommandScheduler.getInstance();
  private Driver driver;
  private DriverControls controls;
  private FakeDriveIO io;
  private FakeElevatorIO elevatorIO;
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
    scheduler.enable();
    SimHooks.pauseTiming();
    setMode(RobotMode.TELEOPERATED, true);
    // 联盟由框架 DriverStation 提供；每个用例从未知开始，避免静态 DS 状态跨用例污染。
    setAlliance(AllianceStationID.UNKNOWN);
    driver = new Driver();
    controls = new DriverControls(driver, MatchState::getAlliance);
    io = new FakeDriveIO();
    drive = new Drive(io);
    elevatorIO = new FakeElevatorIO();
    var elevator =
        new Elevator(
            elevatorIO, ElevatorConfig.combatA(), Timer::getTimestamp, RobotState::isEnabled);
    container =
        new RobotContainer(
            drive,
            controls,
            new VisionIO() {
              @Override
              public void updateInputs(VisionIOInputs inputs) {
                cameraReads++;
              }
            },
            FieldAssembly.create(),
            elevator);
  }

  @AfterEach
  void cleanUp() {
    scheduler.cancelAll();
    if (container != null) {
      container.close();
    }
    scheduler.clearComposedCommands();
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
    assertInstanceOf(TeleopDrive.class, scheduler.requiring(drive));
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
    assertEquals("LockWheels", scheduler.requiring(drive).getName());
    assertTrue(io.locked);
    assertEquals(0, io.requestedVelocity.vx, 1e-9);
    driver.lock = false;
    tick();
    assertTrue(io.stopped); // end(interrupted) before the default command's next execute.
    tick();
    assertInstanceOf(TeleopDrive.class, scheduler.requiring(drive));
    assertTrue(io.requestedVelocity.vx > 0);
  }

  @Test
  void lockHasPriorityOverHeadingResetAndDisconnectCancelsLock() {
    startDriving();
    driver.lock = true;
    driver.reset = true;
    tick();
    var owner = scheduler.requiring(drive);
    assertEquals("LockWheels", owner.getName());
    tick();
    assertSame(owner, scheduler.requiring(drive));
    driver.connected = false;
    tick();
    tick();
    assertFalse(owner.isScheduled());
    assertTrue(io.stopped);
  }

  @Test
  void alignUnknownAllianceHoldsAndStopsReleaseRestoresDriving() {
    // 未知联盟按住对位只停车不伪造蓝方目标；释放后默认驾驶按原锁轮节奏恢复。
    startDriving();
    assertTrue(io.requestedVelocity.vx > 0);
    driver.align = true;
    for (int i = 0; i < 5; i++) {
      tick();
      // Drive 资源由非 TeleopDrive 命令持有且持续 scheduled，请求速度停/零。
      var owner = scheduler.requiring(drive);
      assertNotNull(owner);
      assertFalse(owner instanceof TeleopDrive);
      assertTrue(owner.isScheduled());
      assertEquals(0, io.requestedVelocity.vx, 1e-9);
      assertTrue(io.stopped);
    }
    driver.align = false;
    tick();
    assertTrue(io.stopped); // 释放 end(interrupted) 先停车。
    tick();
    assertInstanceOf(TeleopDrive.class, scheduler.requiring(drive));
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
    assertEquals(pose, drive.getPose());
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
    assertSame(auto, scheduler.requiring(drive));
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
    var command = scheduler.requiring(drive);
    int cameraBefore = cameraReads;
    int moduleBefore = io.reads;
    setMode(RobotMode.TELEOPERATED, false);
    tick();
    tick();
    assertFalse(command.isScheduled());
    assertTrue(io.stopped);
    assertEquals(cameraBefore + 2, cameraReads);
    assertEquals(moduleBefore + 2, io.reads);
  }
}
