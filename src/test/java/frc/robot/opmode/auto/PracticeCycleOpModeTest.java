// 机构许可只看本次的实测工位。由同一份原生规划结果验证不同业务半径。
// 即使抵达同一安全落点，失准、漂移和速度过快都要阻止机构动作。
package frc.robot.opmode.auto;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.PathConstraints;
import frc.robot.field.FieldDefinition;
import frc.robot.field.NavigationFixture;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PoseState.Quality;
import frc.robot.robotstate.PoseState.Snapshot;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorConfig;
import frc.robot.superstructure.Superstructure;
import frc.robot.superstructure.Superstructure.Goal;
import frc.robot.superstructure.Superstructure.Status;
import frc.robot.support.FakeElevatorIO;
import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.util.Pair;

class PracticeCycleOpModeTest {
  private final PoseState state = new PoseState(() -> 0);
  private final Pose2d station = new Pose2d(-4, -2, Rotation2d.PI);

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
    RobotState.observeUserProgramStarting();
  }

  @Test
  void eitherKnownAllianceCanPracticeAwayFromFms() {
    var field = FieldDefinition.PRACTICE;
    var blue = Optional.of(Alliance.BLUE);
    assertFalse(PracticeCycleOpMode.canPractice(field, Optional.empty()));
    assertTrue(PracticeCycleOpMode.canPractice(field, Optional.of(Alliance.RED)));
    assertFalse(PracticeCycleOpMode.canPractice(FieldDefinition.REBUILT, blue));
    assertTrue(PracticeCycleOpMode.canPractice(field, blue));
    try {
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setFmsAttached(true);
      DriverStationSim.notifyNewData();
      assertFalse(PracticeCycleOpMode.canPractice(field, blue));
    } finally {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setDsAttached(false);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  void aPendingTimeoutIsDifferentFromMotionAndOnlyTheCurrentRequestMayContinue() {
    var io = new FakeElevatorIO();
    var scheduler = Scheduler.getDefault();
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    try (var elevator = new Elevator(io, ElevatorConfig.combatA(), RobotState::isEnabled)) {
      elevator.readInputs();
      var mechanism = new Superstructure(elevator);
      var noRoot = mechanism.request(Goal.UPPER);
      assertFalse(PracticeCycleOpMode.waiting(noRoot, 0));
      assertFalse(noRoot.ready());
      var root = mechanism.buildRootGraph();
      scheduler.schedule(root);
      var pending = mechanism.request(Goal.UPPER);
      assertTrue(PracticeCycleOpMode.waiting(pending, .249));
      assertFalse(PracticeCycleOpMode.waiting(pending, .25));
      assertFalse(pending.ready());
      pending.withdraw();
      assertEquals(Status.CANCELLED, pending.status());

      var first = mechanism.request(Goal.LOWER);
      var current = mechanism.request(Goal.UPPER);
      assertFalse(PracticeCycleOpMode.waiting(first, 0));
      assertEquals("REPLACED", first.blockedBy());
      assertFalse(first.ready());
      for (int i = 0; i < 30; i++) {
        SimHooks.stepTiming(.01);
        elevator.readInputs();
        scheduler.run();
      }
      assertTrue(PracticeCycleOpMode.waiting(current, .30));
      io.connected = false;
      for (int i = 0; i < 4; i++) {
        SimHooks.stepTiming(.01);
        elevator.readInputs();
        scheduler.run();
      }
      assertFalse(PracticeCycleOpMode.waiting(current, .34));
      assertFalse(current.ready());
      assertEquals(Status.FAULT, current.status());
      scheduler.cancel(root);
    } finally {
      scheduler.cancelAll();
      DriverStationSim.setEnabled(false);
      DriverStationSim.setDsAttached(false);
      DriverStationSim.notifyNewData();
      SimHooks.resumeTiming();
    }
  }

  @Test
  void actualNeighborCanServeAnAreaButNotAPreciseStation(@TempDir Path directory)
      throws IOException {
    var finder = NavigationFixture.open(directory).pathfinder();
    var start = new Translation2d(-5, -2);
    finder.setDynamicObstacles(
        List.of(new Pair<>(new Translation2d(-4.05, -2.05), new Translation2d(-3.95, -1.95))),
        start);
    finder.setStartPosition(start);
    finder.setGoalPosition(station.getTranslation());
    var path = finder.getCurrentPath(new PathConstraints(2, 5, 10), station.getRotation());
    var neighbor = path.nodes().getLast().waypoint();
    sample(new Pose2d(neighbor.position(), neighbor.rotation()), new ChassisVelocities(), true);
    assertTrue(PracticeCycleOpMode.parked(state, station, .25));
    assertFalse(PracticeCycleOpMode.parked(state, station, .10));
    assertFalse(PracticeCycleOpMode.parked(state, station, .03));
    sample(station, new ChassisVelocities(), true);
    assertTrue(PracticeCycleOpMode.parked(state, station, .03));
  }

  @Test
  void permissionDependsOnThisMeasurement() {
    sample(station, new ChassisVelocities(), true);
    assertTrue(PracticeCycleOpMode.parked(state, station, .03));
    sample(station, new ChassisVelocities(), false);
    assertFalse(PracticeCycleOpMode.parked(state, station, .03));
    sample(station, new ChassisVelocities(.08, .08, 0), true);
    assertFalse(PracticeCycleOpMode.parked(state, station, .03));
    sample(station, new ChassisVelocities(0, 0, .13), true);
    assertFalse(PracticeCycleOpMode.parked(state, station, .03));
    sample(new Pose2d(-4, -2, Rotation2d.fromDegrees(178)), new ChassisVelocities(), true);
    assertFalse(PracticeCycleOpMode.parked(state, station, .03));
  }

  private void sample(Pose2d pose, ChassisVelocities speed, boolean precise) {
    state.accept(new Snapshot(pose, speed, 0, true, precise, pose, Quality.VISION));
  }
}
