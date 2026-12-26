// 驾驶站以 Utility 启动真实调度器，测试按需让单路反馈失效。
// 只替代底盘传感器输入和指令接收端，不建立 Phoenix 设备。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.support.FakeDriveIO;
import java.util.Arrays;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

abstract class DriveUtilityFixture {
  static final class Sensors implements DriveIO {
    final FakeDriveIO odometry = new FakeDriveIO();
    Consumer<DriveIOInputs> change = in -> {};
    int voltWrites;
    boolean steer;
    double volts;

    @Override
    public void updateInputs(DriveIOInputs in) {
      odometry.updateInputs(in);
      in.setupVerified = true;
      in.moduleVelocities = new SwerveModuleVelocity[4];
      Arrays.setAll(in.moduleVelocities, i -> new SwerveModuleVelocity(0, Rotation2d.ZERO));
      Arrays.fill(in.feedbackStatus, "OK");
      Arrays.fill(in.feedbackFrequencyHz, 100);
      Arrays.fill(in.feedbackTimestampSeconds, in.timestampSeconds);
      Arrays.fill(in.controlMode, 0, 4, "VelocityVoltageFOC");
      Arrays.fill(in.controlMode, 4, 8, "PositionVoltageFOC");
      change.accept(in);
    }

    @Override
    public void setModuleTargets(SwerveModuleVelocity[] targets, double[] x, double[] y) {
      odometry.setModuleTargets(targets, x, y);
    }

    @Override
    public void characterize(double volts, boolean steer) {
      this.volts = volts;
      this.steer = steer;
      voltWrites++;
      odometry.stopped = false;
    }

    @Override
    public void stop() {
      volts = 0;
      odometry.stop();
    }
  }

  final Sensors sensors = new Sensors();
  final Scheduler scheduler = Scheduler.getDefault();
  final PoseState pose = new PoseState(Timer::getTimestamp);
  Drive drive;

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
    DriverStationBackend.observeUserProgramStarting();
  }

  @BeforeEach
  void setUp() {
    SimHooks.pauseTiming();
    scheduler.cancelAll();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.UTILITY);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    drive = new Drive(sensors, DriveConfig.combatA(), () -> false, Timer::getTimestamp, pose);

    tick();
    drive.resetPose(new Pose2d(4, 2, Rotation2d.ZERO));
  }

  @AfterEach
  void close() {
    scheduler.cancelAll();
    drive.close();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  void tick() {
    SimHooks.stepTiming(Constants.LOOP_PERIOD_SECONDS);
    drive.readInputs();
    drive.publishState();
    drive.stopIfUnhealthy();
    scheduler.run();
  }
}
