// 用可计算的场地曲线验证进度、过门、制动和停车。实测速度按车体坐标输入。
// 每个跟随器独占进度和速度历史，复用同一参考不会继承上次的状态。
package frc.robot.pathplanning.follower;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.PathConstraints;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import frc.robot.pathplanning.planner.PathfindingRig;
import frc.robot.pathplanning.planner.TrajectorySegment.Gate;
import frc.robot.pathplanning.planner.TrajectorySegment.Kind;
import frc.robot.pathplanning.planner.TrajectorySegment.Sample;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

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
    return new Gate(number, time, target, Kind.SETTLE, limits(), Optional.empty());
  }

  private static GatedTrajectoryFollower follower(DoubleFunction<Sample> curve, Gate... gates) {
    var model = PathfindingRig.model();
    return new GatedTrajectoryFollower(
        PathfindingRig.segment(List.of(gates), curve), model, model.gains());
  }

  private static GatedTrajectoryFollower stopAt(double time, Pose2d goal) {
    return follower(t -> new Sample(goal, 0, 0, 0), stop(1, time, goal));
  }

  @Test
  void feedbackChangesCorrectionWithoutAdvancingTheReference() {
    var model = PathfindingRig.model();
    var goal = new Pose2d(0, .04, Rotation2d.fromRadians(.02));
    var reference = new Sample(goal, 0, 0, 0);
    var segment = PathfindingRig.segment(List.of(stop(1, 0, goal)), t -> reference);

    for (double xy : new double[] {5, 5.5}) {
      for (double heading : new double[] {5, 4.5}) {
        var feedback = new Gains(xy, heading);
        var follower = new GatedTrajectoryFollower(segment, model, feedback);

        follower.step(0, Pose2d.ZERO, ZERO);
        var step = follower.step(.1, Pose2d.ZERO, ZERO);

        assertEquals(feedback, follower.feedback());
        assertEquals(reference, step.reference());
        assertEquals(.04 * xy, step.fieldRelativeVelocity().vy, 1e-9);
        assertEquals(.02 * heading, step.fieldRelativeVelocity().omega, 1e-9);
      }
    }
  }

  @Test
  void explicitApproachConstrainsFeedbackAndPhysicalDefaultsExceedTheOldProfile() {
    var model = limits();

    assertEquals(5.21, model.maxVelocityMPS(), 1e-9);
    assertTrue(
        model.maxAccelerationMPSSq() > 2 && model.maxAccelerationMPSSq() <= 1.2 * 9.8 + 1e-9);
    assertTrue(
        model.maxAngularVelocityRadPerSec() > 3 && model.maxAngularVelocityRadPerSec() <= 12.22);
    assertTrue(model.maxAngularAccelerationRadPerSecSq() > 6);

    var goal = pose(3, 2);
    var gate =
        new Gate(1, 5, goal, Kind.SETTLE, new PathConstraints(.4, .5, 3, 6), Optional.empty());
    var follower = follower(t -> new Sample(goal, 4, 0, 0), gate);

    for (int i = 0; i <= 70; i++) {
      var command =
          follower.step(i * DT, pose(0, 2), new ChassisVelocities()).fieldRelativeVelocity();
      assertEquals(Math.min(.4, i * DT * .5), command.vx, 1e-9);
    }
  }

  @Test
  void navigationWaitsForWheelMotionAndReservesRoomForPoseConvergence() {
    var stopped = new ChassisVelocities();
    var goal = pose(3, 2);
    var rolling = new ChassisVelocities(3, 0, 0);
    var moving = follower(t -> new Sample(pose(3 * t, 2), 3, 0, 0), stop(1, 1, goal));

    moving.step(0, pose(0, 2), stopped);
    var lagging = moving.step(DT, pose(0, 2), stopped);

    assertTrue(lagging.phaseSeconds() > 0 && lagging.phaseSeconds() < DT);

    var following = moving.step(2 * DT, lagging.reference().pose(), rolling);
    assertEquals(DT, following.phaseSeconds() - lagging.phaseSeconds(), 1e-9);

    var end = stopAt(0, goal);
    end.step(0, pose(2.98, 2), stopped);
    var correcting = end.step(.15, pose(2.98, 2), stopped);

    assertEquals(Status.RUNNING, correcting.status());
    assertTrue(correcting.fieldRelativeVelocity().vx > 0);
    assertEquals(Status.RUNNING, end.step(.2, goal, stopped).status());
    assertEquals(Status.SUCCESS, end.step(.31, goal, stopped).status());
  }

  @Test
  void tighterNextIntervalBrakesBeforeThePassAndLimitsTheFirstOutgoingCommand() {
    var gate = new Gate(1, .2, pose(1, 0), Kind.PASS, limits(), Optional.empty());
    var next =
        new Gate(2, 1, pose(2, 0), Kind.SETTLE, new PathConstraints(.5, 1, 3, 6), Optional.empty());
    var speed = new ChassisVelocities(2, 0, 0);
    var follower = follower(t -> new Sample(gate.pose(), 2, 0, 0), gate, next);

    follower.step(0, pose(0, 0), speed);
    assertTrue(follower.step(.1, pose(.5, 0), speed).fieldRelativeVelocity().vx > .5);

    var crossing = follower.step(.2, gate.pose(), new ChassisVelocities(.5, 0, 0));

    assertEquals(1, crossing.gateNumber());
    assertEquals(.5, crossing.fieldRelativeVelocity().vx, 1e-9);
    assertEquals(.5, follower.step(.21, gate.pose(), speed).fieldRelativeVelocity().vx, 1e-9);
  }

  @Test
  void dynamicPassRequiresSpecifiedHeadingAndTakesShortestAngle() {
    var goal = new Pose2d(2, 1, Rotation2d.fromDegrees(179.5));
    var pass = new Gate(1, .1, goal, Kind.PASS_WITH_HEADING, limits(), Optional.empty());
    var speed = new ChassisVelocities(1, 0, 0);
    var follower = follower(t -> new Sample(goal, 1, 0, 0), pass, stop(2, 1, goal));
    var wrong = new Pose2d(2, 1, Rotation2d.ZERO);

    assertEquals(0, follower.step(0, wrong, speed).gateNumber());
    assertEquals(0, follower.step(.1, wrong, speed).gateNumber());

    var correct = new Pose2d(2, 1, Rotation2d.fromDegrees(-179.5));

    assertEquals(1, follower.step(.11, correct, speed).gateNumber());
    assertEquals(1, follower.step(.12, correct, speed).gateNumber());
  }

  @Test
  void dynamicCorrectionsLimitTranslationAndRotationEvenAtTheStopGate() {
    var model = limits();
    var atGoal = pose(5, 2);
    var follower = stopAt(0, atGoal);
    var pose = new Pose2d(2, 2, Rotation2d.PI);
    var last = new ChassisVelocities();

    for (int step = 0; step < 80; step++) {
      var output = follower.step(step * DT, pose, new ChassisVelocities());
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
  void passReleasesOnlyInsideAdvanceWindow() {
    var pass = new Gate(1, 2, pose(1, 0), Kind.PASS, limits(), Optional.empty());
    var follower =
        follower(
            t -> new Sample(pose(.25 * t * t, 0), .5 * t, 0, 0), pass, stop(2, 3, pose(2.25, 0)));
    var moving = new ChassisVelocities(1, 0, 0);

    assertFalse(follower.step(0, pass.pose(), moving).gatePassed());
    assertFalse(follower.step(1.6, pose(.64, 0), moving).gatePassed());

    var step = follower.step(1.8, pass.pose(), moving);

    assertTrue(step.gatePassed());
    assertEquals(1, step.gateNumber());
    assertEquals(1.8, step.phaseSeconds(), 1e-9);
    assertEquals(.81, step.reference().pose().getX(), 1e-9);
    assertEquals(.90, step.reference().vx(), 1e-9);
    assertEquals(.19, step.errorMeters(), 1e-9);
    assertEquals(2.01, follower.step(1.81, pass.pose(), moving).phaseSeconds(), 1e-9);
  }

  @Test
  void sweepRequiresShortMeasurementsAndDeliversOneGateAtATime() {
    var first = new Gate(4, 0, Pose2d.ZERO, Kind.PASS, limits(), Optional.empty());
    var second = new Gate(5, 0, Pose2d.ZERO, Kind.PASS, limits(), Optional.empty());
    var follow =
        follower(t -> new Sample(Pose2d.ZERO, 1, 0, 0), first, second, stop(6, 1, pose(1, 0)));

    assertEquals(3, follow.step(0, pose(-.4, 0), ZERO).gateNumber());
    assertEquals(3, follow.step(.01, pose(.2, 0), ZERO).gateNumber());
    assertEquals(4, follow.step(.02, pose(-.2, 0), ZERO).gateNumber());
    assertEquals(5, follow.step(.03, Pose2d.ZERO, ZERO).gateNumber());
  }

  @Test
  void finalStopWaitsForEndAndResetsAfterDrift() {
    var f = stopAt(1, Pose2d.ZERO);
    f.step(0, Pose2d.ZERO, ZERO);
    f.step(.98, Pose2d.ZERO, ZERO);

    // 停车速度上限乘稳定时间得到 10 mm。偏差 9 mm 应保持停车，11 mm 要恢复纠偏并重新计时。
    assertEquals(Status.RUNNING, f.step(1, Pose2d.ZERO, ZERO).status());
    assertEquals(0, f.step(1.05, pose(.009, 0), ZERO).fieldRelativeVelocity().vx);

    var drift = f.step(1.051, pose(.011, 0), ZERO);

    assertTrue(drift.fieldRelativeVelocity().vx < 0);
    assertEquals(-limits().maxAccelerationMPSSq() * .001, drift.fieldRelativeVelocity().vx, 1e-8);
    assertEquals(Status.RUNNING, f.step(1.11, Pose2d.ZERO, ZERO).status());
    assertEquals(Status.RUNNING, f.step(1.20, Pose2d.ZERO, ZERO).status());
    assertTrue(f.step(1.22, Pose2d.ZERO, ZERO).gatePassed());

    var again = f.step(1.23, pose(.5, 0), ZERO);

    assertEquals(Status.SUCCESS, again.status());
    assertFalse(again.gatePassed());
    assertEquals(1, again.gateNumber());
    assertEquals(0, again.fieldRelativeVelocity().vx);
  }

  @Test
  void outwardRotationResetsFinalStopEvenInsideTolerance() {
    var f = stopAt(0, Pose2d.ZERO);
    var close = new Pose2d(.009, 0, Rotation2d.fromDegrees(1.4));

    f.step(0, close, ZERO);

    assertEquals(Status.RUNNING, f.step(.11, close, new ChassisVelocities(0, 0, .11)).status());
    assertEquals(Status.RUNNING, f.step(.21, close, new ChassisVelocities(.11, 0, 0)).status());
    assertEquals(Status.RUNNING, f.step(.31, close, ZERO).status());
    assertEquals(Status.SUCCESS, f.step(.42, close, ZERO).status());
  }

  @Test
  void repeatedPositionDriftCannotExtendCorrectionTimeout() {
    var f = stopAt(0, Pose2d.ZERO);

    for (int i = 0; i <= 50; i++) {
      var current = Pose2d.ZERO;

      if (i % 2 == 0) {
        current = pose(.02, 0);
      }

      assertEquals(Status.RUNNING, f.step(i * .04, current, ZERO).status());
    }

    assertEquals(Status.TIMEOUT, f.step(2.01, Pose2d.ZERO, ZERO).status());
  }

  @Test
  void finalStopCannotFinishAfterCorrectionDeadline() {
    var f = stopAt(0, Pose2d.ZERO);
    f.step(1, pose(.1, 0), ZERO);
    f.step(2.91, Pose2d.ZERO, ZERO);

    assertEquals(Status.RUNNING, f.step(3, Pose2d.ZERO, ZERO).status());

    var late = f.step(3.02, Pose2d.ZERO, ZERO);

    assertEquals(Status.TIMEOUT, late.status());
    assertFalse(late.gatePassed());
    assertEquals(0, late.fieldRelativeVelocity().vx);
  }

  @Test
  void passGateKeepsFeedforwardWhileClamped() {
    var gate =
        new Gate(1, .5, pose(1, 0), Kind.PASS, new PathConstraints(3, 2, 3, 6), Optional.empty());
    var next =
        new Gate(2, 1, pose(2, 0), Kind.SETTLE, new PathConstraints(.5, 2, 3, 6), Optional.empty());
    var f = follower(t -> new Sample(pose(2 * t, 0), 1, 0, 0), gate, next);
    var rolling = new ChassisVelocities(2, 0, 0);

    f.step(0, Pose2d.ZERO, rolling);
    var first = f.step(.50, pose(.4, 0), rolling);

    assertEquals(1, first.fieldRelativeVelocity().vx, 1e-9);

    first.fieldRelativeVelocity().vx = 99;
    var nextStep = f.step(.51, gate.pose(), new ChassisVelocities(.40, 0, 0));

    assertEquals(.98, nextStep.fieldRelativeVelocity().vx, 1e-9);
    assertFalse(nextStep.gatePassed());
    assertTrue(nextStep.clamped());
    assertEquals(1, nextStep.reference().vx());
    assertTrue(f.step(.8, gate.pose(), rolling).gatePassed());
  }

  @Test
  void freshFollowerUsesItsOwnFeedbackAndKeepsNonFiniteRequestsVisible() {
    var target = pose(2, 0);
    var segment =
        PathfindingRig.segment(List.of(stop(1, 0, target)), t -> new Sample(target, 0, 0, 0));
    var model = PathfindingRig.model();
    var f = new GatedTrajectoryFollower(segment, model, new Gains(Double.MAX_VALUE, 9));
    var overflow = f.step(1, Pose2d.ZERO, ZERO);

    assertFalse(TrajectoryVelocity.isFinite(overflow.fieldRelativeVelocity()));
    assertFalse(overflow.gatePassed());

    var fresh = new GatedTrajectoryFollower(segment, model, new Gains(4, 7));

    assertEquals(0, fresh.step(5, Pose2d.ZERO, ZERO).fieldRelativeVelocity().vx);
    assertEquals(0, fresh.step(4, Pose2d.ZERO, ZERO).fieldRelativeVelocity().vx);
    assertEquals(.4, fresh.step(4.2, pose(1.9, 0), ZERO).fieldRelativeVelocity().vx, 1e-9);
  }
}
