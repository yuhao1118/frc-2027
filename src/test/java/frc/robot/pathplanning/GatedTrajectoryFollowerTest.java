// 验证过点门控跟随的进度卡住、提前窗口放行、settle 持稳与纠偏超时。
// 纯算法测试：程序化构造轨迹与事件，注入位姿/速度流，断言状态机。
package frc.robot.pathplanning;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.pathplanner.lib.path.PathConstraints;
import frc.robot.pathplanning.GatedTrajectoryFollower.Gate;
import frc.robot.pathplanning.GatedTrajectoryFollower.GateConfig;
import frc.robot.pathplanning.GatedTrajectoryFollower.Kind;
import frc.robot.pathplanning.GatedTrajectoryFollower.Reference;
import frc.robot.pathplanning.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tolerance;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class GatedTrajectoryFollowerTest {
  private static PathConstraints limits() {
    var drive = DriveConfig.combatA().drive();
    return TrajectoryConstants.navigationLimits(drive, Drive.robotConfig(drive));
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
    var stop =
        new Gate(
            5,
            Kind.SETTLE,
            goal,
            TrajectoryConstants.gateConfig().defaultSettle(),
            new PathConstraints(.4, .5, 3, 6));
    var follower =
        new GatedTrajectoryFollower(
            5, List.of(stop), model, t -> new Reference(goal, new ChassisVelocities(4, 0, 0)));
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
    var moving =
        new GatedTrajectoryFollower(1, goal, limits(), t -> new Reference(pose(3 * t, 2), rolling));
    moving.step(0, pose(0, 2), stopped);
    var lagging = moving.step(DT, pose(0, 2), stopped);
    assertTrue(lagging.phaseSeconds() > 0 && lagging.phaseSeconds() < DT);
    var following = moving.step(2 * DT, lagging.target(), rolling);
    assertEquals(DT, following.phaseSeconds() - lagging.phaseSeconds(), 1e-9);

    var end = new GatedTrajectoryFollower(0, goal, limits(), t -> new Reference(goal, stopped));
    end.step(0, pose(2.98, 2), stopped);
    var correcting = end.step(.15, pose(2.98, 2), stopped);
    assertEquals(Status.RUNNING, correcting.status());
    assertTrue(correcting.fieldRelativeVelocity().vx > 0);
    assertEquals(Status.RUNNING, end.step(.2, goal, stopped).status());
    assertEquals(Status.SUCCESS, end.step(.31, goal, stopped).status());
  }

  @Test
  void tighterNextIntervalBrakesBeforeThePassAndLimitsTheFirstOutgoingCommand() {
    var gate = new Gate(.2, Kind.PASS, pose(1, 0), Tolerance.pass(.10), limits());
    var next =
        new Gate(
            1,
            Kind.SETTLE,
            pose(2, 0),
            TrajectoryConstants.gateConfig().defaultSettle(),
            new PathConstraints(.5, 1, 3, 6));
    var speed = new ChassisVelocities(2, 0, 0);
    var follower =
        new GatedTrajectoryFollower(
            1, List.of(gate, next), limits(), t -> new Reference(pose(1, 0), speed));
    follower.step(0, pose(0, 0), speed);
    assertTrue(follower.step(.1, pose(.5, 0), speed).fieldRelativeVelocity().vx > .5);
    var crossing = follower.step(.2, gate.pose(), new ChassisVelocities(.5, 0, 0));
    assertEquals(1, crossing.gateIndex());
    assertEquals(.5, crossing.fieldRelativeVelocity().vx, 1e-9);
    assertEquals(.5, follower.step(.21, gate.pose(), speed).fieldRelativeVelocity().vx, 1e-9);
  }

  @Test
  void dynamicPassRequiresSpecifiedHeadingAndTakesShortestAngle() {
    var goal = new Pose2d(2, 1, Rotation2d.fromDegrees(179.5));
    var pass = new Gate(.1, Kind.PASS, goal, new Tolerance(.1, Math.toRadians(1.5), 0, 0, 0));
    var end = new Gate(1, Kind.SETTLE, goal, TrajectoryConstants.gateConfig().defaultSettle());
    var speed = new ChassisVelocities(1, 0, 0);
    var follower =
        new GatedTrajectoryFollower(
            1, List.of(pass, end), limits(), t -> new Reference(goal, speed));
    var wrong = new Pose2d(2, 1, Rotation2d.ZERO);
    assertEquals(0, follower.step(0, wrong, speed).gateIndex());
    assertEquals(0, follower.step(.1, wrong, speed).gateIndex());
    var correct = new Pose2d(2, 1, Rotation2d.fromDegrees(-179.5));
    assertEquals(1, follower.step(.11, correct, speed).gateIndex());
    assertEquals(1, follower.step(.12, correct, speed).gateIndex());
  }

  private static final double DT = 0.02;

  // 测试调参与容差：增益取 spec 示例，提前窗口与超时与 TrajectoryConstants 一致。
  private static final Tuning TUNING = new Tuning(3.5, 3.5, 3, 3, 10, 0.30, 2.0, 0.5);
  private static final GateConfig CONFIG =
      new GateConfig(
          List.of(Tolerance.pass(0.10)),
          List.of(),
          Tolerance.pass(0.10),
          Tolerance.settle(0.03, Math.toRadians(1.5), 0.10, 0.12, 0.10));

  // 直线轨迹 (2,2)→(5,2)，五次时间律起止零速；事件由调用方提供。
  private static Trajectory<SwerveSample> straightLine(double duration, List<EventMarker> events) {
    var samples = new ArrayList<SwerveSample>();
    int intervals = (int) Math.round(duration / 0.01);
    for (int i = 0; i <= intervals; i++) {
      double t = i * 0.01;
      double z = t / duration;
      double u = 10 * z * z * z - 15 * z * z * z * z + 6 * z * z * z * z * z;
      double dudt = (30 * z * z - 60 * z * z * z + 30 * z * z * z * z) / duration;
      samples.add(
          new SwerveSample(
              t, 2 + 3 * u, 2, 0, 3 * dudt, 0, 0, 0, 0, 0, new double[4], new double[4]));
    }
    return new Trajectory<>("test", samples, List.of(0), events);
  }

  @Test
  void dynamicCorrectionsLimitTranslationAndRotationEvenAtTheStopGate() {
    var model = limits();
    var atGoal = pose(5, 2);
    var reference = new Reference(atGoal, new ChassisVelocities());
    var follower = new GatedTrajectoryFollower(0, atGoal, limits(), t -> reference);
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
  void identicalSamplesHaveIdenticalLimitsAndStopGates() {
    var line = straightLine(4, List.of());
    var fixed =
        new GatedTrajectoryFollower(
            line, TrajectoryConstants.gateConfig(), TrajectoryConstants.pathfindTuning(limits()));
    var dynamic =
        new GatedTrajectoryFollower(
            4,
            pose(5, 2),
            limits(),
            time -> {
              var s = line.sampleAt(time, false).orElseThrow();
              return new Reference(s.getPose(), new ChassisVelocities(s.vx, s.vy, s.omega));
            });
    for (int i = 0; i <= 420; i++) {
      double t = i * .01;
      var sample = line.sampleAt(t, false).orElseThrow();
      var velocity = new ChassisVelocities(sample.vx, sample.vy, sample.omega);
      var a = fixed.step(t, sample.getPose(), velocity);
      var b = dynamic.step(t, sample.getPose(), velocity);
      assertEquals(a.phaseSeconds(), b.phaseSeconds());
      assertEquals(a.clamped(), b.clamped());
      assertEquals(a.target(), b.target());
      assertEquals(a.status(), b.status());
      assertEquals(a.fieldRelativeVelocity().vx, b.fieldRelativeVelocity().vx);
      assertEquals(a.fieldRelativeVelocity().vy, b.fieldRelativeVelocity().vy);
      assertEquals(a.fieldRelativeVelocity().omega, b.fieldRelativeVelocity().omega);
      if (i == 420) assertEquals(Status.SUCCESS, b.status());
    }
  }

  private static Pose2d pose(double x, double y) {
    return new Pose2d(x, y, new Rotation2d());
  }

  private static GatedTrajectoryFollower follower(Trajectory<SwerveSample> trajectory) {
    return new GatedTrajectoryFollower(trajectory, CONFIG, TUNING);
  }

  @Test
  void phaseClampsAtUnpassedGate() {
    // 中点 pass 在 t=2.0 处 (3.5,2)；车停在 (2,2) 不进容差，phase 应卡在 2.0。
    var trajectory = straightLine(4, List.of(new EventMarker(2.0, "pass")));
    var f = follower(trajectory);
    var stuck = pose(2, 2);
    var still = new ChassisVelocities();
    GatedTrajectoryFollower.Result res = null;
    for (int i = 0; i < 150; i++) {
      res = f.step((i + 1) * DT, stuck, still);
    }
    assertEquals(Status.RUNNING, res.status());
    assertEquals(0, res.gateIndex());
    assertTrue(res.clamped());
    assertEquals(2.0, res.phaseSeconds(), 1e-3);
  }

  @Test
  void passReleasesOnlyInsideAdvanceWindow() {
    // 车一直在门位姿 (3.5,2)，但未进提前窗口（phase<1.7）不放行；进入窗口才放行。
    var trajectory = straightLine(4, List.of(new EventMarker(2.0, "pass")));
    var f = follower(trajectory);
    var atGate = pose(3.5, 2);
    var still = new ChassisVelocities();
    GatedTrajectoryFollower.Result res = null;
    for (int i = 0; i < 80; i++) {
      res = f.step((i + 1) * DT, atGate, still);
    }
    // now=1.60，phase=1.60 < 1.70 窗口未开，不放行。
    assertEquals(0, res.gateIndex(), "should not pass before advance window");
    // 继续推进，进入窗口即放行；核对本拍采样与下一拍起点。
    int passStep = -1;
    for (int i = 80; i < 200; i++) {
      res = f.step((i + 1) * DT, atGate, still);
      if (res.gateIndex() == 1) {
        passStep = i;
        break;
      }
    }
    assertTrue(passStep >= 0, "should pass inside advance window");
    double sampled = passStep * DT;
    assertTrue(sampled >= 1.70 - 1e-9 && sampled < 2.0);
    assertEquals(sampled, res.phaseSeconds(), 1e-9);
    var point = trajectory.sampleAt(sampled, false).orElseThrow();
    assertEquals(point.getPose(), res.target());
    assertEquals(Math.hypot(point.vx, point.vy), res.referenceSpeedMps(), 1e-9);
    // 过门不回退到车身后方。下一拍从门的时刻继续推进。
    var next = f.step((passStep + 2) * DT, atGate, still);
    assertEquals(2.0 + DT, next.phaseSeconds(), 1e-9);
  }

  @Test
  void settleRejectsHighSpeedThenSucceedsWhenStable() {
    // 无标记轨迹，末端自动补 settle 在 t=4.0 (5,2)。高速掠过不放行，减速持稳后成功。
    var trajectory = straightLine(4, List.of());
    var f = follower(trajectory);
    var atEnd = pose(5, 2);
    var fast = new ChassisVelocities(2, 0, 0);
    GatedTrajectoryFollower.Result res = null;
    for (int i = 0; i < 200; i++) {
      res = f.step((i + 1) * DT, atEnd, fast);
    }
    // now=4.0，卡在末端 settle；速度超限不放行。
    assertEquals(Status.RUNNING, res.status());
    assertEquals(0, res.gateIndex());
    var slow = new ChassisVelocities(0.05, 0, 0);
    for (int i = 200; i < 210; i++) {
      res = f.step((i + 1) * DT, atEnd, slow);
    }
    // 持稳满 0.10 s 后放行，末端 settle 通过即成功并输出零速度。
    assertEquals(Status.SUCCESS, res.status());
    assertEquals(0, res.fieldRelativeVelocity().vx, 1e-9);
    assertEquals(0, res.fieldRelativeVelocity().vy, 1e-9);
    assertEquals(0, res.fieldRelativeVelocity().omega, 1e-9);
  }

  @Test
  void finalStopWaitsForEndOfTrajectoryAndCommandsZeroWhileSettling() {
    var f = follower(straightLine(1, List.of()));
    var still = new ChassisVelocities();
    var nearEnd = new Pose2d(4.99, 2, Rotation2d.fromDegrees(0.5));
    f.step(0, pose(2, 2), still);
    f.step(0.8, nearEnd, still);
    assertEquals(Status.RUNNING, f.step(0.94, nearEnd, still).status());

    for (int i = 0; i < 5; i++) {
      var result = f.step(1 + i * DT, nearEnd, still);
      assertEquals(Status.RUNNING, result.status());
      assertEquals(0, result.gateIndex());
      assertEquals(0, result.fieldRelativeVelocity().vx, 1e-9);
      assertEquals(0, result.fieldRelativeVelocity().omega, 1e-9);
    }
    assertEquals(Status.SUCCESS, f.step(1.11, nearEnd, still).status());
  }

  @Test
  void outwardRotationResetsFinalStopEvenInsideTolerance() {
    var f = follower(straightLine(1, List.of()));
    var nearLimit = new Pose2d(5, 2, Rotation2d.fromDegrees(1.4));
    var still = new ChassisVelocities();
    f.step(0, pose(2, 2), still);
    f.step(1, nearLimit, still);

    // 1.4° 在容差内，但按当前转速再走 100 ms 会越界。转回目标后要重新计时。
    var outward = new ChassisVelocities(0, 0, 0.0675);
    var correcting = f.step(1.08, nearLimit, outward);
    assertTrue(correcting.fieldRelativeVelocity().omega < 0);
    var inward = new ChassisVelocities(0, 0, -0.0675);
    var braking = f.step(1.12, nearLimit, inward);
    assertEquals(Status.RUNNING, braking.status());
    assertEquals(0, braking.fieldRelativeVelocity().omega, 1e-9);
    assertEquals(Status.RUNNING, f.step(1.20, nearLimit, still).status());
    assertEquals(Status.SUCCESS, f.step(1.23, nearLimit, still).status());
  }

  @Test
  void repeatedPositionDriftCannotExtendCorrectionTimeout() {
    var f = follower(straightLine(1, List.of()));
    var nearLimit = pose(5.028, 2);
    var still = new ChassisVelocities();
    var outward = new ChassisVelocities(0.08, 0, 0);
    f.step(0, pose(2, 2), still);
    for (int i = 0; i < 50; i++) {
      f.step(1 + i * 2 * DT, nearLimit, still);
      var correcting = f.step(1 + (i * 2 + 1) * DT, nearLimit, outward);
      assertEquals(Status.RUNNING, correcting.status());
      assertTrue(correcting.fieldRelativeVelocity().vx < 0);
    }
    assertEquals(Status.TIMEOUT, f.step(3.02, nearLimit, outward).status());
  }

  @Test
  void finalStopCannotFinishAfterCorrectionDeadline() {
    var f = follower(straightLine(1, List.of()));
    var still = new ChassisVelocities();
    f.step(0, pose(2, 2), still);
    f.step(1, pose(4.9, 2), still);
    assertEquals(Status.RUNNING, f.step(2.91, pose(5, 2), still).status());
    // 满 100 ms 时已超过 2 s 纠偏上限，不能用成功覆盖超时。
    assertEquals(Status.TIMEOUT, f.step(3.02, pose(5, 2), still).status());
  }

  @Test
  void passGateKeepsFeedforwardWhileClamped() {
    // pass 门卡住时不清零前馈：命令 vx 含轨迹过点速度（约 1.4），而非只剩 PID（约 0.53）。
    var trajectory = straightLine(4, List.of(new EventMarker(2.0, "pass")));
    var f = follower(trajectory);
    var justOutside = pose(3.35, 2); // 距门 (3.5,2) 0.15 m，在 0.10 容差外，保持卡住
    var still = new ChassisVelocities();
    GatedTrajectoryFollower.Result res = null;
    for (int i = 0; i < 125; i++) { // 到 t=2.5，卡住已 25 周期，命令已稳态
      res = f.step((i + 1) * DT, justOutside, still);
    }
    assertTrue(res.clamped(), "should be clamped at the pass gate");
    assertEquals(Status.RUNNING, res.status());
    assertTrue(
        res.fieldRelativeVelocity().vx > 1.2,
        "feedforward should remain while clamped at a pass gate");
  }

  @Test
  void unreachableGateTimesOut() {
    // pass 在 t=2.0 (3.5,2)，车停在 (2,2) 永不进容差；纠偏超时返回失败。
    var trajectory = straightLine(4, List.of(new EventMarker(2.0, "pass")));
    var f = follower(trajectory);
    var stuck = pose(2, 2);
    var still = new ChassisVelocities();
    GatedTrajectoryFollower.Result res = null;
    for (int i = 0; i < 202; i++) {
      res = f.step((i + 1) * DT, stuck, still);
    }
    // 卡住从 t=2.0 起计，2.0 s 后超时（now≈4.04）。
    assertEquals(Status.TIMEOUT, res.status());
    assertEquals(0, res.gateIndex());
  }
}
