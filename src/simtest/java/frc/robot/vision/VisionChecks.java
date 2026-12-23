// 在同一条生产直线上按时钟逐帧比较融合与真值，再交给原自动判据判停。
// 没到位也先打印候选的误差和退出结果，筛参时不能只统计宣布成功的试次。
package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.auto.AutoChecks;
import frc.robot.drive.ArenaChecks;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionIOInputsAutoLogged;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import frc.sim.combata.WorldOptions;
import frc.sim.combata.WorldOptions.Exercise;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

public final class VisionChecks {
  private VisionChecks() {}

  public static void straight(SimLog run) {
    var options = WorldOptions.read(Exercise.VISION);
    var active = run.active();
    assertEquals("NORMAL", active.getFirst().output("RobotState/Power/Profile"), "起步保护档不一致");
    var last = active.getLast();
    var endpoint = new Pose2d(4, 2, Rotation2d.ZERO);
    var translation = new ArrayList<Double>();
    var angles = new ArrayList<Double>();
    double wrong = 0, unhealthy = 0, limited = 0, precise = 0;
    double worstParked = 0, worstAngle = 0;
    double end = Double.NaN;
    for (int i = 0; i < active.size(); i++) {
      var frame = active.get(i);
      var truth = ArenaChecks.truth(frame);
      var pose = frame.pose("RobotState/Pose/FusedPose");
      double dt = 0;
      if (i + 1 < active.size()) dt = active.get(i + 1).time() - frame.time();
      assertTrue(dt >= 0 && dt < .2);
      double error = distance(truth, pose);
      if (frame.flag("RealOutputs/RobotState/Pose/Precise")) {
        precise += dt;
        if (error > .10) wrong += dt;
      }
      if (!frame.flag("RealOutputs/RobotState/Pose/Healthy")) unhealthy += dt;
      if (!frame.output("RobotState/Power/Profile").equals("NORMAL")) limited += dt;
      if (frame.event("FollowTrajectory", "FINISH")) end = frame.time();
      if (Double.isNaN(end)) {
        translation.add(error);
        angles.add(angle(truth, pose));
      } else {
        worstParked = Math.max(worstParked, distance(truth, endpoint));
        worstAngle = Math.max(worstAngle, angle(truth, endpoint));
      }
    }
    var finalPose = ArenaChecks.truth(last);
    System.out.printf(
        "候选 %s %s %d，结果 %s %s，活动 %.5f s，沿途 P95 %.6f m / %.5f deg，终点 %.6f m / %.5f deg，停车最大 %.6f m / %.5f deg，精定位 %.5f s，错误许可 %.5f s，失效 %.5f s，限流 %.5f s%n",
        VisionConfig.combatA().cameras().getFirst().noise().xyBaseMeters(),
        options.condition(),
        options.seed(),
        last.output("Auto/Result"),
        last.output("Auto/Reason"),
        last.time() - active.getFirst().time(),
        p95(translation),
        p95(angles),
        distance(finalPose, endpoint),
        angle(finalPose, endpoint),
        worstParked,
        worstAngle,
        precise,
        wrong,
        unhealthy,
        limited);
    OpticsChecks.check(run, options);
    AutoChecks.finish(run, "straight");
  }

  private static double distance(Pose2d a, Pose2d b) {
    return a.getTranslation().getDistance(b.getTranslation());
  }

  private static double angle(Pose2d a, Pose2d b) {
    return Math.abs(a.getRotation().minus(b.getRotation()).getDegrees());
  }

  private static double p95(List<Double> data) {
    assertFalse(data.isEmpty());
    Collections.sort(data);
    return data.get((int) Math.ceil(.95 * data.size()) - 1);
  }

  public static void reefscape(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    String[] names = {"front-left", "front-right", "back-left", "back-right"};
    var cameras = List.of(new Camera(), new Camera(), new Camera(), new Camera());
    var translation = new ArrayList<Double>();
    var angles = new ArrayList<Double>();
    var first = run.active().getFirst();
    var origin = ArenaChecks.truth(first);
    double travel = 0, turn = 0, confirmation = -1;
    long previous = -1;
    int both = 0;
    for (var f : run.active()) {
      var truth = ArenaChecks.truth(f);
      var estimate = f.pose("RobotState/Pose/FusedPose");
      travel = Math.max(travel, distance(truth, origin));
      turn = Math.max(turn, angle(truth, origin));
      if (confirmation < 0 && f.flag("RealOutputs/RobotState/Pose/Precise"))
        confirmation = f.time() - first.time();
      if (confirmation >= 0) {
        translation.add(distance(truth, estimate));
        angles.add(angle(truth, estimate));
      }
      var raw = new VisionIOInputsAutoLogged();
      raw.fromLog(f.data().getSubtable("Vision/Frames"));
      assertArrayEquals(names, raw.cameras);
      var decisions = Arrays.asList(f.strings("RealOutputs/Vision/Decisions"));
      assertEquals(raw.measurements.length, decisions.size());
      int[] published = new int[4];
      for (int i = 0; i < raw.measurements.length; i++) {
        var frame = raw.measurements[i];
        int index = frame.cameraIndex();
        String name = names[index];
        if (!decisions.contains(name + ":" + frame.sequence() + ":Published")) continue;
        assertEquals(name.endsWith("right"), raw.methods[i].equals("MEGATAG1"));
        assertTrue(raw.connected[index]);
        var camera = cameras.get(index);
        assertTrue(camera.last < frame.captureTime(), name + " 重复或乱序");
        camera.last = frame.captureTime();
        camera.latency.add((f.time() - frame.captureTime()) * 1000);
        published[index]++;
      }
      // 同拍同机只留下最后一次决定。仅对计数增量完全相符且该机只有一帧的样本判归属。
      long current = f.integer("RealOutputs/Drive/AcceptedVision");
      if (previous >= 0 && current - previous == Arrays.stream(published).sum()) {
        int mask = 0;
        for (int i = 0; i < 4; i++) {
          if (published[i] != 1
              || !f.output("Drive/Vision/" + names[i] + "/Decision").equals("Accepted")) continue;
          cameras.get(i).fused++;
          mask |= 1 << (i % 2);
        }
        if (mask == 3) both++;
      }
      previous = current;
    }
    assertTrue(confirmation >= 0 && travel > 1 && turn > 75);
    System.out.printf(
        "四机 首次确认 %.3f s，行程 %.3f m，转角 %.1f 度，同拍双侧 %d，平移中位 / P95 %.4f / %.4f m，航向 %.3f / %.3f 度%n",
        confirmation,
        travel,
        turn,
        both,
        median(translation),
        p95(translation),
        median(angles),
        p95(angles));
    for (int i = 0; i < 4; i++) {
      var camera = cameras.get(i);
      assertTrue(camera.fused > 0, names[i] + " 缺少明确融合证据");
      System.out.printf(
          "%s 有效 %d，明确融合 %d，交付年龄中位 / P95 %.1f / %.1f ms%n",
          names[i],
          camera.latency.size(),
          camera.fused,
          median(camera.latency),
          p95(camera.latency));
    }
    assertTrue(both > 0, "缺少两侧同时可见的融合样本");
    assertTrue(run.active().getLast().flag("RealOutputs/RobotState/Pose/Precise"));
  }

  private static final class Camera {
    private final List<Double> latency = new ArrayList<>();
    private double last = -1;
    private int fused;
  }

  private static double median(List<Double> data) {
    Collections.sort(data);
    return .5 * (data.get((data.size() - 1) / 2) + data.get(data.size() / 2));
  }

  /** 曝光属于过去的姿态，用最接近曝光时刻的机身样本对照。Limelight 无相同回调。 */
  public static void braking(List<Frame> frames, int high, int stop) {
    for (String name : List.of("front-left", "back-left")) {
      String key = "RealOutputs/Simulation/Optics/" + name + "/";
      int index = 0, count = 0;
      long sequence = -1;
      double worst = 0, angle = 0;
      for (int i = high; i <= stop; i++) {
        var f = frames.get(i);
        if (sequence == f.integer(key + "Sequence")) continue;
        sequence = f.integer(key + "Sequence");
        double time = f.number(key + "ProjectedAt");
        if (time < frames.get(high).time()) continue;
        while (index < i
            && Math.abs(frames.get(index + 1).time() - time)
                < Math.abs(frames.get(index).time() - time)) index++;
        var body =
            frames
                .get(index)
                .data()
                .get("RealOutputs/Simulation/GroundTruth3d", Pose3d.struct, Pose3d.ZERO);
        var mount = f.data().get(key + "Actual", Transform3d.struct, new Transform3d());
        var camera = f.data().get(key + "CameraPose3d", Pose3d.struct, Pose3d.ZERO);
        var delta = camera.relativeTo(body.plus(mount));
        worst = Math.max(worst, delta.getTranslation().getNorm());
        angle = Math.max(angle, delta.getRotation().getAngle());
        count++;
      }
      assertTrue(count > 0);
      System.out.printf(
          "高位 %s 曝光 %d，距相邻姿态投影最大 %.4f m / %.3f 度%n", name, count, worst, Math.toDegrees(angle));
    }
  }
}
