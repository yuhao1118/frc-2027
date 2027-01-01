// 驾驶站以 Utility 启动真实调度器，测试按需让单路反馈失效。
// 只替代底盘传感器输入和指令接收端，不建立 Phoenix 设备。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants;
import frc.robot.field.FieldDefinition;
import frc.robot.field.FieldNavigationGrid;
import frc.robot.pathplanning.PathPlannerBridge;
import frc.robot.robotstate.ObstacleState;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.support.FakeDriveIO;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

abstract class DriveUtilityFixture {
  static class Sensors implements DriveIO {
    final FakeDriveIO odometry = new FakeDriveIO();
    Consumer<DriveIOInputs> change = in -> {};

    @Override
    public void updateInputs(DriveIOInputs in) {
      odometry.updateInputs(in);
      sample(in);
      change.accept(in);
    }

    // 由各试验提供正常输入，最后再叠加本拍故障。
    void sample(DriveIOInputs in) {}

    @Override
    public void setVelocity(ChassisVelocities velocity) {
      odometry.setVelocity(velocity);
    }

    @Override
    public void setModuleTargets(SwerveModuleVelocity[] targets, double[] x, double[] y) {
      odometry.setModuleTargets(targets, x, y);
    }

    @Override
    public void stop() {
      odometry.stop();
    }
  }

  final Scheduler scheduler = Scheduler.getDefault();
  final ObstacleState obstacles = new ObstacleState();
  final PoseState pose = new PoseState(Timer::getTimestamp);
  Drive drive;
  PathPlannerBridge bridge;
  double time;

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
    TunableRegistry.registerBackend("/Pathfinding", new MockTunableBackend());

    RobotState.observeUserProgramStarting();
  }

  void startUtility(Sensors sensors) {
    SimHooks.pauseTiming();
    scheduler.cancelAll();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.UTILITY);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    drive = new Drive(sensors, DriveConfig.combatA(), () -> false, Timer::getTimestamp, pose);
    tick();
  }

  void useGrid(FieldNavigationGrid grid) {
    bridge =
        new PathPlannerBridge(
            drive, pose, obstacles, FieldDefinition.PRACTICE.loadField(), grid, () -> time);
  }

  @AfterEach
  void close() {
    scheduler.cancelAll();
    if (bridge != null) {
      bridge.close();
    }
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
