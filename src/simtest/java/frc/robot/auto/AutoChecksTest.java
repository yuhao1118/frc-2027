// 构造使能区间，核对自动路线的判据和报错。
// 分别改变选中的路线、报告的目标、实际位姿与控制结果。
package frc.robot.auto;

import static frc.robot.support.SimLogSamples.*;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class AutoChecksTest {
  private static final int FINISH_TICK = 30;
  private static final Pose2d ARC = new Pose2d(4, 3, new Rotation2d(1));
  private static final Pose2d STRAIGHT = new Pose2d(4, 2, new Rotation2d());

  @Test
  void arcCannotPassAtStraightEndpointEvenWhenRobotReportsSuccess() {
    var run = completion("arc", STRAIGHT, STRAIGHT);
    var error = assertThrows(AssertionError.class, () -> AutoChecks.finish(run, "arc"));
    assertTrue(error.getMessage().contains("arc 目标终点不符"), error::getMessage);
  }

  @Test
  void vehicleToleranceCannotExcuseTheWrongRouteTarget() {
    // 车停在预期终点附近可以通过，控制器报告的路线终点本身偏了 1 cm 则不能。
    var near = new Pose2d(4.01, 3, new Rotation2d(1));
    AutoChecks.finish(completion("arc", ARC, near), "arc");
    var run = completion("arc", near, near);
    var error = assertThrows(AssertionError.class, () -> AutoChecks.finish(run, "arc"));
    assertTrue(error.getMessage().contains("arc 目标终点不符"), error::getMessage);
  }

  @Test
  void rejectsWrongTargetHeadingEvenAtCorrectPosition() {
    var wrongHeading = new Pose2d(4, 3, new Rotation2d());
    var run = completion("arc", wrongHeading, ARC);
    var error = assertThrows(AssertionError.class, () -> AutoChecks.finish(run, "arc"));
    assertTrue(error.getMessage().contains("arc 目标终点不符"), error::getMessage);
  }

  @Test
  void reportingTheExpectedTargetCannotReplaceActuallyReachingIt() {
    var run = completion("arc", ARC, STRAIGHT);
    var error = assertThrows(AssertionError.class, () -> AutoChecks.finish(run, "arc"));
    assertTrue(error.getMessage().contains("arc 未在预期终点停稳"), error::getMessage);
  }

  @Test
  void needsContinuousStabilityBeforeSuccess() {
    var run = completion("arc", ARC, ARC);
    var previous = run.active().get(FINISH_TICK - 1).data();
    previous.put(
        "Drive/State/Velocity", ChassisVelocities.struct, new ChassisVelocities(0.5, 0, 0));
    var error = assertThrows(AssertionError.class, () -> AutoChecks.finish(run, "arc"));
    assertTrue(error.getMessage().contains("连续稳定"), error::getMessage);
  }

  @Test
  void acceptsBothPracticeRoutesAndEquivalentHeadings() {
    var wrapped = new Pose2d(4, 3, new Rotation2d(1 + 2 * Math.PI));
    AutoChecks.finish(completion("arc", wrapped, wrapped), "arc");
    AutoChecks.finish(completion("straight", STRAIGHT, STRAIGHT), "straight");
  }

  @Test
  void reportsControlFailureBeforeComparingTargets() {
    var run = completion("arc", STRAIGHT, STRAIGHT);
    var done = run.active().get(FINISH_TICK).data();
    done.put("RealOutputs/Auto/Result", "TIMEOUT");
    done.put("RealOutputs/Auto/Reason", "GATE_TIMEOUT");
    var error = assertThrows(AssertionError.class, () -> AutoChecks.finish(run, "arc"));
    assertTrue(error.getMessage().contains("GATE_TIMEOUT"), error::getMessage);
  }

  // 模拟一次完整使能。0 ms 初始化，前 150 ms 运动，300 ms 成功，之后继续观察停车。
  // 报告的目标和实际估计位置可独立指定，让每个反例只改变要检查的证据。
  private static SimLog completion(String route, Pose2d reported, Pose2d actual) {
    var frames = new ArrayList<Frame>();
    for (int tick = 0; tick <= 60; tick++) {
      var frame = enabled(tick * 10_000_000L, "AUTONOMOUS", route);
      var data = frame.data();
      data.put("RealOutputs/Auto/Name", route);
      data.put("RealOutputs/Auto/Phase", Math.min(tick, 15) * 0.01);
      data.put("RealOutputs/Auto/TargetPose", Pose2d.struct, reported);
      data.put("RealOutputs/RobotState/Pose/FusedPose", Pose2d.struct, actual);
      data.put("RealOutputs/Simulation/GroundTruth", Pose2d.struct, actual);
      var velocity = new ChassisVelocities();
      if (tick < 15) velocity = new ChassisVelocities(1, 0, 0);
      data.put("Drive/State/Velocity", ChassisVelocities.struct, velocity);
      data.put("RealOutputs/Simulation/TrueVelocity", ChassisVelocities.struct, velocity);
      var events = new String[0];
      if (tick == 0)
        events = new String[] {"{\"command\":\"FollowTrajectory\",\"event\":\"INITIALIZE\"}"};
      if (tick == FINISH_TICK)
        events = new String[] {"{\"command\":\"FollowTrajectory\",\"event\":\"FINISH\"}"};
      data.put("RealOutputs/Scheduler/Events", events);
      if (tick < FINISH_TICK) {
        data.put("RealOutputs/Auto/Result", "RUNNING");
        data.put("RealOutputs/Drive/Request", "Velocity");
      } else {
        data.put("RealOutputs/Auto/Result", "SUCCESS");
        data.put("RealOutputs/Drive/Request", "Idle");
      }
      frames.add(frame);
    }
    var after = disabled();
    after.data().setTimestamp(610_000_000L);
    after.data().put("RealOutputs/Drive/Request", "Idle");
    return new SimLog(frames, List.of(after));
  }

  private static Frame preview() {
    var frame = enabled(0, "AUTONOMOUS", "arc");
    frame.data().put("RealOutputs/Auto/Name", "arc");
    frame.data().put("RealOutputs/Auto/Result", "SUCCESS");
    frame.data().put("RealOutputs/Scheduler/Events", new String[0]);
    return frame;
  }

  @Test
  void previewSuccessCannotPass() {
    var run = new SimLog(List.of(preview()), List.of(disabled()));
    var error = assertThrows(AssertionError.class, () -> AutoChecks.finish(run, "arc"));
    assertTrue(error.getMessage().contains("初始化 FollowTrajectory"), error::getMessage);
  }

  @Test
  void sameFrameRejectionReportsActualFailure() {
    var start = preview();
    start
        .data()
        .put(
            "RealOutputs/Scheduler/Events",
            new String[] {
              "{\"command\":\"Other\",\"event\":\"INITIALIZE\"}",
              "{\"event\":\"INITIALIZE\",\"command\":\"FollowTrajectory\"}"
            });
    start.data().put("RealOutputs/Auto/Result", "FAULT");
    start.data().put("RealOutputs/Auto/Reason", "POSE_UNHEALTHY");
    var run = new SimLog(List.of(start), List.of(disabled()));
    var error = assertThrows(AssertionError.class, () -> AutoChecks.finish(run, "arc"));
    assertTrue(error.getMessage().contains("POSE_UNHEALTHY"), error::getMessage);
  }
}
