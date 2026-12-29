// 用可计算的场地曲线验证进度、过门、制动和停车。实测速度按车体坐标输入。
// 每个跟随器独占进度和速度历史，复用同一参考不会继承上次的状态。
package frc.robot.pathplanning.follower;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Step;
import frc.robot.pathplanning.planner.PathfindingRig;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
import java.util.List;
import java.util.function.DoubleFunction;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class GatedTrajectoryFollowerTest {
  private static final double DT = .02;
  private static final ChassisVelocities ZERO = new ChassisVelocities();

  private static PathConstraints limits() {
    return PathfindingRig.model().limits();
  }

  private static Pose2d pose(double x, double y) {
    return new Pose2d(x, y, Rotation2d.ZERO);
  }

  private static Gate stop(int number, double time, Pose2d target) {
    return new Gate(number, time, target, Kind.SETTLE, limits(), Rotation2d.ZERO);
  }

  private static PathPlannerTrajectoryState sample(Pose2d pose, double vx) {
    var state = new PathPlannerTrajectoryState();
    state.pose = pose;
    state.fieldSpeeds = new ChassisVelocities(vx, 0, 0);
    return state;
  }

  // 角速度数值等于取样时刻，直接从输出就能看出有没有预取。
  private static PathPlannerTrajectoryState rotationRamp(double time) {
    var state = sample(pose(time, 0), 1);
    state.fieldSpeeds.omega = time;
    return state;
  }

  private static GatedTrajectoryFollower follower(
      DoubleFunction<PathPlannerTrajectoryState> curve, Gate... gates) {
    var segment = PathfindingRig.segment(List.of(gates), curve);
    var controller = new PoseController(DT);
    assertTrue(controller.start(gates.length));
    return new GatedTrajectoryFollower(segment, controller);
  }

  private static Step step(
      GatedTrajectoryFollower follower, double now, Pose2d pose, ChassisVelocities measured) {
    return follower.step(now, pose, measured, pose);
  }

  private static GatedTrajectoryFollower stopAt(double time, Pose2d goal) {
    return follower(t -> sample(goal, 0), stop(1, time, goal));
  }

  @Test
  void feedbackChangesCorrectionWithoutAdvancingTheReference() {
    var goal = new Pose2d(0, .04, Rotation2d.fromRadians(.02));
    var reference = sample(goal, 0);
    var segment = PathfindingRig.segment(List.of(stop(1, 0, goal)), t -> reference);

    var backend = new MockTunableBackend();
    TunableRegistry.registerBackend("/Pathfinding", backend);

    try {
      PoseController.publishTunables();
      var controller = new PoseController(DT);

      for (double xy : new double[] {5, 5.5}) {
        for (double heading : new double[] {5, 4.5}) {
          backend.setDouble("/Pathfinding/KpXy", xy);
          backend.setDouble("/Pathfinding/KpHeading", heading);
          TunableRegistry.update();
          assertTrue(controller.start(1));
          // 首次发速前改值也不能影响已启动的这一趟。
          backend.setDouble("/Pathfinding/KpXy", 8);
          TunableRegistry.update();
          var follower = new GatedTrajectoryFollower(segment, controller);
          step(follower, 0, Pose2d.ZERO, ZERO);
          var step = step(follower, .1, Pose2d.ZERO, ZERO);

          assertEquals(reference, step.reference());
          assertEquals(.04 * xy, step.fieldRelativeVelocity().vy, 1e-9);
          assertEquals(.02 * heading, step.fieldRelativeVelocity().omega, 1e-9);
        }
      }

      backend.setDouble("/Pathfinding/KpHeading", Double.NaN);
      TunableRegistry.update();
      assertFalse(controller.start(1));
    } finally {
      PoseController.removeTunables();
      TunableRegistry.reset();
    }
  }

  @Test
  void angularVelocityLeadIsFixedAtStartAndCanBeDisabled() {
    var pass = new Gate(1, 1, pose(1, 0), Kind.PASS, limits(), Rotation2d.ZERO);
    var gates = List.of(pass, stop(2, 2, pose(2, 0)));
    var segment = PathfindingRig.segment(gates, GatedTrajectoryFollowerTest::rotationRamp);
    var moving = new ChassisVelocities(1, 0, 0);
    var controller = new PoseController(DT);
    var backend = new MockTunableBackend();
    String key = "/Pathfinding/AngularVelocityLeadSeconds";
    TunableRegistry.registerBackend("/Pathfinding", backend);

    try {
      PoseController.publishTunables();
      assertTrue(controller.start(gates.size()));
      // 在第一趟开始后关闭，仍应按启动时的默认值控制。
      backend.setDouble(key, 0);
      TunableRegistry.update();
      var active = new GatedTrajectoryFollower(segment, controller);
      step(active, 0, Pose2d.ZERO, moving);
      var result = step(active, .5, pose(.5, 0), moving);
      assertEquals(.5, result.reference().fieldSpeeds.omega, 1e-9);
      assertEquals(.525, result.fieldRelativeVelocity().omega, 1e-9);

      assertTrue(controller.start(gates.size()));
      var disabled = new GatedTrajectoryFollower(segment, controller);
      step(disabled, 0, Pose2d.ZERO, moving);
      var current = step(disabled, .5, pose(.5, 0), moving);
      assertEquals(.5, current.fieldRelativeVelocity().omega, 1e-9);

      backend.setDouble(key, .04);
      TunableRegistry.update();
      assertTrue(controller.start(gates.size()));
      assertEquals(.04, controller.angularVelocityLeadSeconds());
      assertTrue(controller.start(1));
      assertEquals(0, controller.angularVelocityLeadSeconds());

      for (double invalid : new double[] {-.01, Double.NaN, Double.POSITIVE_INFINITY}) {
        backend.setDouble(key, invalid);
        TunableRegistry.update();
        assertFalse(controller.start(gates.size()));
        assertTrue(controller.start(1));
      }
    } finally {
      PoseController.removeTunables();
      TunableRegistry.reset();
    }
  }

  @Test
  void explicitApproachConstrainsFeedback() {
    var goal = pose(3, 2);
    var gate =
        new Gate(1, 5, goal, Kind.SETTLE, new PathConstraints(.4, .5, 3, 6), Rotation2d.ZERO);
    var follower = follower(t -> sample(goal, 4), gate);

    for (int i = 0; i <= 70; i++) {
      var command =
          step(follower, i * DT, pose(0, 2), new ChassisVelocities()).fieldRelativeVelocity();
      assertEquals(Math.min(.4, i * DT * .5), command.vx, 1e-9);
    }
  }

  @Test
  void navigationWaitsForWheelMotionAndReservesRoomForPoseConvergence() {
    var stopped = new ChassisVelocities();
    var goal = pose(3, 2);
    var rolling = new ChassisVelocities(3, 0, 0);
    var moving = follower(t -> sample(pose(3 * t, 2), 3), stop(1, 1, goal));

    step(moving, 0, pose(0, 2), stopped);
    var lagging = step(moving, DT, pose(0, 2), stopped);

    assertTrue(lagging.phaseSeconds() > 0 && lagging.phaseSeconds() < DT);

    var following = step(moving, 2 * DT, lagging.reference().pose, rolling);
    assertEquals(DT, following.phaseSeconds() - lagging.phaseSeconds(), 1e-9);

    var end = stopAt(0, goal);
    step(end, 0, pose(2.98, 2), stopped);
    var correcting = step(end, .15, pose(2.98, 2), stopped);

    assertEquals(Status.RUNNING, correcting.status());
    assertTrue(correcting.fieldRelativeVelocity().vx > 0);
    assertEquals(Status.RUNNING, step(end, .2, goal, stopped).status());
    assertEquals(Status.SUCCESS, step(end, .31, goal, stopped).status());
  }

  @Test
  void tighterNextIntervalBrakesBeforeThePassAndLimitsTheFirstOutgoingCommand() {
    var gate = new Gate(1, .2, pose(1, 0), Kind.PASS, limits(), Rotation2d.ZERO);
    var next =
        new Gate(2, 1, pose(2, 0), Kind.SETTLE, new PathConstraints(.5, 1, 3, 6), Rotation2d.ZERO);
    var speed = new ChassisVelocities(2, 0, 0);
    var follower = follower(t -> sample(gate.pose(), 2), gate, next);

    step(follower, 0, pose(0, 0), speed);
    assertTrue(step(follower, .1, pose(.5, 0), speed).fieldRelativeVelocity().vx > .5);

    var crossing = step(follower, .2, gate.pose(), new ChassisVelocities(.5, 0, 0));

    assertSame(gate, crossing.passedGate());
    assertEquals(.5, crossing.fieldRelativeVelocity().vx, 1e-9);
    assertEquals(.5, step(follower, .21, gate.pose(), speed).fieldRelativeVelocity().vx, 1e-9);
  }

  @Test
  void dynamicPassRequiresSpecifiedHeadingAndTakesShortestAngle() {
    var goal = new Pose2d(2, 1, Rotation2d.fromDegrees(179.5));
    var pass = new Gate(1, .1, goal, Kind.PASS_WITH_HEADING, limits(), Rotation2d.ZERO);
    var speed = new ChassisVelocities(1, 0, 0);
    var follower = follower(t -> sample(goal, 1), pass, stop(2, 1, goal));
    var wrong = new Pose2d(2, 1, Rotation2d.ZERO);

    assertNull(step(follower, 0, wrong, speed).passedGate());
    assertNull(step(follower, .1, wrong, speed).passedGate());

    var correct = new Pose2d(2, 1, Rotation2d.fromDegrees(-179.5));

    assertSame(pass, step(follower, .11, correct, speed).passedGate());
    assertNull(step(follower, .12, correct, speed).passedGate());
  }

  @Test
  void aLateTurnCannotUseThePreviousPositionToPass() {
    var target = new Pose2d(2, 1, Rotation2d.PI);
    var pass = new Gate(1, .1, target, Kind.PASS_WITH_HEADING, limits(), Rotation2d.ZERO);
    var early = new Pose2d(2, 1, Rotation2d.fromDegrees(160));
    var late = new Pose2d(2.15, 1, Rotation2d.PI);
    assertFalse(pass.atPass(.1, early, null));
    assertFalse(pass.atPass(.1, late, early.getTranslation()));
    assertTrue(pass.atPass(.1, target, late.getTranslation()));
  }

  @Test
  void dynamicCorrectionsLimitTranslationAndRotationEvenAtTheStopGate() {
    var model = limits();
    var atGoal = pose(5, 2);
    var follower = stopAt(0, atGoal);
    var pose = new Pose2d(2, 2, Rotation2d.PI);
    var last = new ChassisVelocities();

    for (int step = 0; step < 80; step++) {
      var output = step(follower, step * DT, pose, new ChassisVelocities());
      var speed = output.fieldRelativeVelocity();

      assertTrue(Math.hypot(speed.vx, speed.vy) <= model.maxVelocityMPS() + 1e-9);
      assertTrue(Math.abs(speed.omega) <= model.maxAngularVelocityRadPerSec() + 1e-9);
      assertTrue(
          Math.hypot(speed.vx - last.vx, speed.vy - last.vy)
              <= model.maxAccelerationMPSSq() * DT + 1e-9);
      assertTrue(
          Math.abs(speed.omega - last.omega)
              <= model.maxAngularAccelerationRadPerSecSq() * DT + 1e-9);

      last = speed;
    }

    assertEquals(model.maxAngularVelocityRadPerSec(), Math.abs(last.omega), 1e-9);
  }

  @Test
  void earlyPassDoesNotSkipTheRemainingReference() {
    var pass = new Gate(1, 2, pose(1, 0), Kind.PASS, limits(), Rotation2d.ZERO);
    var follower =
        follower(t -> sample(pose(.25 * t * t, 0), .5 * t), pass, stop(2, 3, pose(2.25, 0)));
    var moving = new ChassisVelocities(1, 0, 0);

    assertNull(step(follower, 0, pass.pose(), moving).passedGate());
    assertNull(step(follower, 1.6, pose(.64, 0), moving).passedGate());
    assertNull(step(follower, 1.79, pose(.91, 0), moving).passedGate());

    var step = step(follower, 1.8, pass.pose(), moving);

    assertSame(pass, step.passedGate());
    assertEquals(1.8, step.phaseSeconds(), 1e-9);
    assertEquals(.81, step.reference().pose.getX(), 1e-9);
    assertEquals(.90, step.reference().fieldSpeeds.vx, 1e-9);
    assertEquals(.19, step.errorMeters(), 1e-9);
    var next = step(follower, 1.81, pass.pose(), moving);
    assertEquals(1.81, next.phaseSeconds(), 1e-9);
    assertNull(next.passedGate());
  }

  @Test
  void sweepRequiresShortMeasurementsAndDeliversOneGateAtATime() {
    var first = new Gate(4, 0, Pose2d.ZERO, Kind.PASS, limits(), Rotation2d.ZERO);
    var second = new Gate(5, 0, Pose2d.ZERO, Kind.PASS, limits(), Rotation2d.ZERO);
    var follow = follower(t -> sample(Pose2d.ZERO, 1), first, second, stop(6, 1, pose(1, 0)));

    assertNull(step(follow, 0, pose(-.4, 0), ZERO).passedGate());
    assertNull(step(follow, .01, pose(.2, 0), ZERO).passedGate());
    assertSame(first, step(follow, .02, pose(-.2, 0), ZERO).passedGate());
    assertSame(second, step(follow, .03, Pose2d.ZERO, ZERO).passedGate());
  }

  @Test
  void finalStopWaitsForEndAndResetsAfterDrift() {
    var f = stopAt(1, Pose2d.ZERO);
    step(f, 0, Pose2d.ZERO, ZERO);
    step(f, .98, Pose2d.ZERO, ZERO);

    // 停车速度上限乘稳定时间得到 10 mm。偏差 9 mm 应保持停车，11 mm 要恢复纠偏并重新计时。
    assertEquals(Status.RUNNING, step(f, 1, Pose2d.ZERO, ZERO).status());
    assertEquals(0, step(f, 1.05, pose(.009, 0), ZERO).fieldRelativeVelocity().vx);

    var drift = step(f, 1.051, pose(.011, 0), ZERO);

    assertTrue(drift.fieldRelativeVelocity().vx < 0);
    assertEquals(-limits().maxAccelerationMPSSq() * .001, drift.fieldRelativeVelocity().vx, 1e-8);
    assertEquals(Status.RUNNING, step(f, 1.11, Pose2d.ZERO, ZERO).status());
    assertEquals(Status.RUNNING, step(f, 1.20, Pose2d.ZERO, ZERO).status());
    assertNotNull(step(f, 1.22, Pose2d.ZERO, ZERO).passedGate());
  }

  @Test
  void outwardRotationResetsFinalStopEvenInsideTolerance() {
    var f = stopAt(0, Pose2d.ZERO);
    var close = new Pose2d(.009, 0, Rotation2d.fromDegrees(1.4));

    step(f, 0, close, ZERO);

    assertEquals(Status.RUNNING, step(f, .11, close, new ChassisVelocities(0, 0, .11)).status());
    assertEquals(Status.RUNNING, step(f, .21, close, new ChassisVelocities(.11, 0, 0)).status());
    assertEquals(Status.RUNNING, step(f, .31, close, ZERO).status());
    assertEquals(Status.SUCCESS, step(f, .42, close, ZERO).status());
  }

  @Test
  void repeatedPositionDriftCannotExtendCorrectionTimeout() {
    var f = stopAt(0, Pose2d.ZERO);

    for (int i = 0; i <= 50; i++) {
      var current = Pose2d.ZERO;

      if (i % 2 == 0) {
        current = pose(.02, 0);
      }

      assertEquals(Status.RUNNING, step(f, i * .04, current, ZERO).status());
    }

    assertEquals(Status.TIMEOUT, step(f, 2.01, Pose2d.ZERO, ZERO).status());
  }

  @Test
  void finalStopCannotFinishAfterCorrectionDeadline() {
    var f = stopAt(0, Pose2d.ZERO);
    step(f, 1, pose(.1, 0), ZERO);
    step(f, 2.91, Pose2d.ZERO, ZERO);

    assertEquals(Status.RUNNING, step(f, 3, Pose2d.ZERO, ZERO).status());

    var late = step(f, 3.02, Pose2d.ZERO, ZERO);

    assertEquals(Status.TIMEOUT, late.status());
    assertNull(late.passedGate());
    assertEquals(0, late.fieldRelativeVelocity().vx);
  }

  @Test
  void rotationFeedforwardStopsAtTheCurrentMarkWithoutMovingTheReference() {
    var gate = new Gate(1, 1, pose(1, 0), Kind.PASS_WITH_HEADING, limits(), Rotation2d.ZERO);
    var follower =
        follower(GatedTrajectoryFollowerTest::rotationRamp, gate, stop(2, 2, pose(2, 0)));
    var moving = new ChassisVelocities(1, 0, 0);
    step(follower, 0, Pose2d.ZERO, moving);
    // 反馈位姿已经越过目标，实测还没到。反馈可以减速，不能代替放行。
    var near = follower.step(.99, pose(.99, 0), moving, pose(1.01, 0));
    assertTrue(near.fieldRelativeVelocity().vx < 1);
    assertEquals(.99, near.reference().fieldSpeeds.omega, 1e-9);
    assertEquals(1, near.fieldRelativeVelocity().omega, 1e-9);
    assertNull(near.passedGate());

    var onTime = step(follower, 1, gate.pose(), moving);
    assertSame(gate, onTime.passedGate());
    assertEquals(1, onTime.fieldRelativeVelocity().vx, 1e-9);
  }

  @Test
  void lateHeadingHoldsThePointAndResumesOnlyAfterPassing() {
    var gate = new Gate(1, 1, pose(1, 0), Kind.PASS_WITH_HEADING, limits(), Rotation2d.ZERO);
    var f = follower(t -> sample(pose(t, 0), 1), gate, stop(2, 3, pose(3, 0)));
    var moving = new ChassisVelocities(1, 0, 0);
    var off = new Pose2d(.96, 0, Rotation2d.fromDegrees(7));
    step(f, 0, Pose2d.ZERO, moving);

    for (int i = 0; i < 13; i++) {
      var step = step(f, 1 + i * .01, off, ZERO);
      assertNull(step.passedGate());
      assertTrue(step.clamped());
      assertEquals(1, step.phaseSeconds());
      assertEquals(gate.pose(), step.reference().pose);
      assertEquals(0, step.reference().fieldSpeeds.vx);
      assertTrue(step.fieldRelativeVelocity().omega < 0);
    }

    var passed = step(f, 1.13, pose(.99, 0), moving);
    assertSame(gate, passed.passedGate());
    assertEquals(1, passed.phaseSeconds());
    var next = step(f, 1.14, pose(1.01, 0), moving);
    assertNull(next.passedGate());
    assertEquals(1.01, next.phaseSeconds(), 1e-9);
  }

  @Test
  void missedHeadingTimesOutWithoutChasingTheNextPoint() {
    var gate = new Gate(1, 1, pose(1, 0), Kind.PASS_WITH_HEADING, limits(), Rotation2d.ZERO);
    var f = follower(t -> sample(pose(t, 0), 1), gate, stop(2, 3, pose(3, 0)));
    var off = new Pose2d(1, 0, Rotation2d.fromDegrees(7));
    step(f, 0, Pose2d.ZERO, new ChassisVelocities(1, 0, 0));

    for (int i = 0; i <= 200; i++) {
      var step = step(f, 1 + i * .01, off, ZERO);
      assertEquals(Status.RUNNING, step.status());
      assertNull(step.passedGate());
      assertEquals(1, step.phaseSeconds());
      assertEquals(0, step.fieldRelativeVelocity().vx, 1e-9);
    }

    var late = step(f, 3.01, off, ZERO);
    assertEquals(Status.TIMEOUT, late.status());
    assertNull(late.passedGate());
    assertEquals(0, late.fieldRelativeVelocity().omega);
  }

  @Test
  void clampedGateDropsFeedforwardButRespectsDecelerationAndExitSpeed() {
    var gate =
        new Gate(1, .5, pose(1, 0), Kind.PASS, new PathConstraints(3, 2, 3, 6), Rotation2d.ZERO);
    var next =
        new Gate(2, 1, pose(2, 0), Kind.SETTLE, new PathConstraints(.5, 2, 3, 6), Rotation2d.ZERO);
    var f = follower(t -> sample(pose(2 * t, 0), 1), gate, next);
    var rolling = new ChassisVelocities(2, 0, 0);

    step(f, 0, Pose2d.ZERO, rolling);
    var first = step(f, .50, pose(.4, 0), rolling);

    assertEquals(0, first.reference().fieldSpeeds.vx);
    assertEquals(1, first.fieldRelativeVelocity().vx, 1e-9);

    var nextStep = step(f, .51, gate.pose(), new ChassisVelocities(.40, 0, 0));

    assertEquals(.98, nextStep.fieldRelativeVelocity().vx, 1e-9);
    assertNull(nextStep.passedGate());
    assertTrue(nextStep.clamped());
    assertEquals(1, nextStep.reference().fieldSpeeds.vx);
    assertNotNull(step(f, .8, gate.pose(), rolling).passedGate());
  }
}
