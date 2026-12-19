// 先查本次日志里的扰动窗口和真实输入，再判断生产代码是否按时响应。
// 采样超时与轮组暂停预期不同，运动证据始终取自官方模型。
package frc.robot.drive;

import static frc.robot.pathplanning.TrajectoryConstants.SETTLE_SPEED_METERS_PER_SECOND;
import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.auto.AutoChecks;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.List;

public final class DriveFaultChecks {
  private static final String HEALTHY = "RealOutputs/RobotState/Pose/Healthy";
  private static final String DROP = "RealOutputs/Simulation/DropOdometry";
  private static final String INHIBIT = "RealOutputs/Simulation/InhibitModules";

  public static void briefGap(SimLog run) {
    var gap = window(run, DROP);
    checkDroppedSamples(gap);
    assertTrue(gap.duration() < .1, "扰动已越过采样超时");
    for (var frame : run.active()) assertTrue(frame.flag(HEALTHY), frame.summary());
    AutoChecks.finish(run, "straight");
  }

  public static void odometryLoss(SimLog run) {
    run.checkMode("AUTONOMOUS", "straight");
    var gap = window(run, DROP);
    checkDroppedSamples(gap);
    assertTrue(gap.duration() >= .23, "缺样时长不足");
    var frames = run.active();
    int failed = find(frames, gap.start, "定位不可用", f -> !f.flag(HEALTHY));
    assertTrue(failed < gap.end, "采样恢复后才停车");
    double last = lastValidTimestamp(frames.subList(0, gap.start));
    assertTrue(frames.get(failed - 1).time() - last < .1, "超过 100 ms 仍未报告失效");
    Frame fault = frames.get(failed);
    assertTrue(fault.time() - last >= .1, "尚未达到 100 ms 就失效");
    assertTrue(fault.event("FollowTrajectory", "FINISH"), fault.summary());
    for (Frame f : frames.subList(failed, frames.size())) {
      assertEquals("POSE_UNHEALTHY", f.output("Auto/Reason"), f.summary());
      assertEquals("FAULT", f.output("Auto/Result"));
      assertEquals("Idle", f.output("Drive/Request"));
      assertFalse(f.event("FollowTrajectory", "INITIALIZE"));
    }
    int recovered = find(frames, gap.end, "恢复健康", f -> f.flag(HEALTHY) && hasSample(f));
    assertTrue(frames.getLast().time() - frames.get(recovered).time() >= .3, "恢复后观察时间不足");
    for (var f : frames.subList(recovered, frames.size())) {
      assertTrue(f.flag(HEALTHY));
      if (frames.getLast().time() - f.time() <= .1) {
        assertTrue(f.modelSpeed() <= SETTLE_SPEED_METERS_PER_SECOND, "恢复后未停车");
      }
    }
    System.out.printf("首次失效 %.3f s，恢复 %.3f s%n", fault.time(), frames.get(recovered).time());
  }

  public static void drivePause(SimLog run) {
    var pause = window(run, INHIBIT);
    assertTrue(pause.duration() >= .18 && pause.duration() <= .25, "暂停时长偏离 200 ms");
    var frames = run.active();
    for (var f : frames.subList(pause.start, pause.end)) {
      assertTrue(f.flag(HEALTHY));
      assertEquals("Velocity", f.output("Drive/Request"));
      assertTrue(f.velocity("RealOutputs/Drive/RequestedVelocity").vx > .1);
    }
    double before = frames.get(pause.start).modelSpeed();
    double after = frames.get(pause.end).modelSpeed();
    System.out.printf("模型速度 %.3f → %.3f m/s%n", before, after);
    assertTrue(after < before * .5, "暂停期间模型没有明显减速");
    find(frames, pause.end, "恢复运动", f -> f.modelSpeed() > .6);
    AutoChecks.finish(run, "straight");
  }

  private record Window(List<Frame> frames, int start, int end) {
    double duration() {
      return frames.get(end).time() - frames.get(start).time();
    }
  }

  private static Window window(SimLog run, String input) {
    var frames = run.active();
    int start = find(frames, 0, "开始扰动", f -> f.flag(input));
    int end = find(frames, start, "解除扰动", f -> !f.flag(input));
    var first = frames.get(start);
    assertTrue(start > 0 && first.modelSpeed() > .5, "扰动前底盘未运动");
    assertTrue(first.flag(HEALTHY));
    assertEquals("RUNNING", first.output("Auto/Result"));
    assertEquals(1, frames.stream().filter(f -> f.event("FollowTrajectory", "INITIALIZE")).count());
    for (var f : frames.subList(end, frames.size())) assertFalse(f.flag(input));
    for (var f : run.after()) assertFalse(f.flag(input));
    System.out.printf("%s %.3f–%.3f s%n", input, first.time(), frames.get(end).time());
    return new Window(frames, start, end);
  }

  private static void checkDroppedSamples(Window gap) {
    var frames = gap.frames;
    assertTrue(frames.subList(0, gap.start).stream().anyMatch(DriveFaultChecks::hasSample));
    int count = 0;
    for (Frame f : frames.subList(gap.start, gap.end)) {
      assertTrue(f.flag("Drive/State/Connected"));
      assertTrue(f.flag("Drive/State/OdometryValid"));
      var samples = f.data().get("Drive/State/SampleValid", new boolean[0]);
      for (boolean valid : samples) assertFalse(valid);
      count += samples.length;
    }
    assertTrue(count > 0, "没有实际拦下任何样本");
    find(frames, gap.end, "恢复有效采样", DriveFaultChecks::hasSample);
  }

  // 用设备时间衡量缺样年龄。开关注入的第一帧通常已落后末次有效样本约一拍。
  private static double lastValidTimestamp(List<Frame> frames) {
    for (var frame : frames.reversed()) {
      boolean[] valid = frame.data().get("Drive/State/SampleValid", new boolean[0]);
      double[] times = frame.data().get("Drive/State/SampleTimestamps", new double[0]);
      assertEquals(valid.length, times.length);
      for (int i = valid.length - 1; i >= 0; i--) {
        if (valid[i]) return times[i];
      }
    }
    return fail("扰动前未见有效采样时间");
  }

  private static boolean hasSample(Frame frame) {
    for (boolean valid : frame.data().get("Drive/State/SampleValid", new boolean[0])) {
      if (valid) return true;
    }
    return false;
  }
}
