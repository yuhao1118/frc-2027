// 用桌面投影记录反查原始 Photon 输入。按相机、序号配对，分别判断在线、看见、发出与被底盘接受。
// 静止试验验证单镜头偏差和按曝光遮挡。移动试验共用同一组证据检查。
package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.*;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.drive.ArenaChecks;
import frc.robot.lib.vision.AprilTagDetectionFrame;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionIOInputsAutoLogged;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.Arrays;
import java.util.DoubleSummaryStatistics;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;
import org.wpilib.math.geometry.Transform3d;

public final class OpticsChecks {
  private static final String KEY = "RealOutputs/Simulation/Optics/";
  private static final String[] NAMES = {"front-left", "front-right", "rear"};

  private OpticsChecks() {}

  public static void stationary(SimLog run) {
    var options = WorldOptions.read(Exercise.OPTICS);
    run.checkMode("TELEOPERATED", "Teleop");

    for (var f : run.active()) {
      assertEquals(0, f.modelSpeed(), .015);
      assertEquals(
          0,
          ArenaChecks.truth(f).getTranslation().getDistance(options.initialPose().getTranslation()),
          .01);
    }

    check(run, options);
  }

  static void check(SimLog run, WorldOptions options) {
    var last = run.active().getLast();
    double start = last.number(KEY + "Start");

    assertEquals(run.active().getFirst().time(), start, .15);
    var cameras = new Trace[NAMES.length];

    for (int i = 0; i < cameras.length; i++) {
      cameras[i] = new Trace(options, i, last, start);
    }

    long total = -1;

    for (var f : run.active()) {
      var raw = new VisionIOInputsAutoLogged();
      raw.fromLog(f.data().getSubtable("Vision/Frames"));
      assertArrayEquals(NAMES, raw.cameras);
      assertEquals(0, raw.droppedFrames);

      for (int i = 0; i < cameras.length; i++) {
        assertTrue(raw.connected[i], NAMES[i] + " 离线");
        cameras[i].project(f);
      }

      var decisions = f.strings("RealOutputs/Vision/Decisions");
      assertEquals(raw.measurements.length, decisions.length);
      int fused = 0;

      for (var frame : raw.measurements) {
        var trace = cameras[frame.cameraIndex()];

        if (trace.read(f, frame, raw, decisions)) {
          fused++;
        }
      }

      long current = f.integer("RealOutputs/Drive/AcceptedVision");

      if (total >= 0) {
        assertEquals(current - total, fused, "实际融合计数 @" + f.time());
      }

      total = current;
    }

    for (var camera : cameras) {
      camera.report(options);
    }
  }

  private record Shot(double time, double reported, boolean hidden) {}

  private static final class Trace {
    final int index;
    final String name;
    final String key;
    final double start;
    final double base;
    final boolean blackout;
    final Map<Long, Shot> shots = new HashMap<>();
    final Set<Long> delivered = new HashSet<>();
    final Set<Integer> tags = new HashSet<>();
    final DoubleSummaryStatistics latency = new DoubleSummaryStatistics();
    final DoubleSummaryStatistics shifts = new DoubleSummaryStatistics();
    final DoubleSummaryStatistics sigma = new DoubleSummaryStatistics();
    final Map<String, Integer> rejected = new HashMap<>();
    double first = Double.NaN;
    double last;
    int before, during, after, empty, hidden, distinguishable;

    Trace(WorldOptions options, int index, Frame log, double start) {
      this.index = index;
      this.start = start;
      name = NAMES[index];
      key = KEY + name + "/";
      blackout = index == 0 && options.condition().equals("blind");
      var nominal = VisionConfig.combatA().cameras().get(index).robotToCamera();
      double shift = 0;

      if (index == 0 && options.condition().equals("offset")) {
        shift = .020;
      }

      if (index == 0 && options.condition().equals("reverse")) {
        shift = -.020;
      }

      var actual =
          new Transform3d(
              nominal.getX(), nominal.getY() + shift, nominal.getZ(), nominal.getRotation());
      assertEquals(nominal, log.data().get(key + "Nominal", Transform3d.struct, new Transform3d()));
      assertEquals(actual, log.data().get(key + "Actual", Transform3d.struct, new Transform3d()));
      base = VisionConfig.combatA().cameras().get(index).noise().xyBaseMeters();
      assertEquals(base, log.number(key + "XYBaseMeters"));
      assertEquals(.03, log.number(key + "XYFloorMeters"));
      double jitter = 0;

      if (options.condition().equals("jitter")) {
        jitter = 8;
      }

      assertEquals(jitter, log.number(key + "LatencyStdDevMs"));
    }

    void project(Frame f) {
      long seq = f.integer(key + "Sequence");

      if (shots.containsKey(seq)) {
        return;
      }

      double time = f.number(key + "ProjectedAt");
      boolean blocked = f.flag(key + "Hidden");

      assertEquals(blackout && time >= start + .50 && time < start + 1.20, blocked);

      if (blocked) {
        assertEquals(0, f.integer(key + "TargetCount"));
        hidden++;
      }

      shots.put(seq, new Shot(time, f.number(key + "ReportedAt"), blocked));

      if (Double.isNaN(first)) {
        first = time;
      }

      last = time;
      latency.accept(f.number(key + "LatencyMs"));
    }

    boolean read(
        Frame log, AprilTagDetectionFrame frame, VisionIOInputsAutoLogged raw, String[] decisions) {
      long seq = frame.sequence();
      assertTrue(delivered.add(seq), name + " 重复交付 " + seq);
      var shot = shots.get(seq);
      assertNotNull(shot, name + " 没有对应投影 " + seq);
      assertEquals(shot.reported(), frame.captureTime(), 1e-6);
      assertTrue(frame.captureTime() <= frame.publishTime());
      assertEquals(base, frame.noise().xyBaseMeters());
      assertEquals(.03, frame.noise().xyFloorMeters());
      assertEquals(.03, frame.noise().yawBaseRadians());
      assertEquals(.05, frame.noise().yawFloorRadians());
      String prefix = name + ":" + seq + ":";
      var decision =
          Arrays.stream(decisions)
              .filter(x -> x.startsWith(prefix))
              .findFirst()
              .orElseThrow()
              .substring(prefix.length());

      if (shot.hidden()) {
        // Photon 的空目标帧没有求解结果，仍会经 NT 发出并交由 Vision 拒绝。
        assertEquals(0, frame.solution().tagCount());
        assertEquals(Status.NO_SOLUTION, frame.solution().status());
        assertEquals("NoSolution", decision);
        empty++;
      }

      if (!decision.equals("Published")) {
        rejected.merge(decision, 1, Integer::sum);
        return false;
      }

      String fusion = log.output("Drive/Vision/" + name + "/Decision");

      if (fusion.equals("BeforeReset") || fusion.equals("NoOdometryHistory")) {
        rejected.merge(fusion, 1, Integer::sum);
        return false;
      }

      assertFalse(fusion.isEmpty());

      if (shot.time() < start + .50) {
        before++;
      } else if (shot.time() < start + 1.20) {
        during++;
      } else {
        after++;
      }

      var solve = frame.solution();
      shifts.accept(solve.y() - ArenaChecks.truth(log).getY());
      double xyStdDev = frame.noise().xyStdDev(solve);
      sigma.accept(xyStdDev);

      // 只统计基础系数减半后仍高于下限的观测。
      if (solve.distance() <= 6 && xyStdDev / 2 > frame.noise().xyFloorMeters()) {
        distinguishable++;

        for (int i = 0; i < raw.tagIds.length; i++) {
          if (raw.tagCameraIndices[i] == index) {
            tags.add(raw.tagIds[i]);
          }
        }
      }

      return true;
    }

    void report(WorldOptions options) {
      System.out.printf(
          "镜头 %s  投影 %d，交付 %d，接纳 %d (%d/%d/%d)，空帧 %d，%.3f Hz，延迟 %.3f..%.3f ms，系数 %.3f，下限 0.030，实际 %.5f..%.5f m，可区分 %d，标签 %s，未接纳 %s%n",
          name,
          shots.size(),
          delivered.size(),
          sigma.getCount(),
          before,
          during,
          after,
          empty,
          (shots.size() - 1) / (last - first),
          latency.getMin(),
          latency.getMax(),
          base,
          sigma.getMin(),
          sigma.getMax(),
          distinguishable,
          tags,
          rejected);
      assertTrue(shots.size() > 10);

      if (options.condition().equals("jitter")) {
        assertTrue(latency.getMax() - latency.getMin() > 5);
      } else {
        assertEquals(60, latency.getMin(), .001);
        assertEquals(60, latency.getMax(), .001);
      }

      if (options.exercise() == Exercise.OPTICS) {
        System.out.printf("光学 %s 静止解算 Y 偏差 %+.6f m%n", name, shifts.getAverage());
        assertTrue(before > 0 && after > 0, name + " 没有连续解算");

        if (blackout) {
          assertTrue(hidden > 0);
          assertEquals(hidden, empty);
          assertEquals(0, during);
        } else {
          assertEquals(0, empty);
          assertTrue(during > 0);
        }

        if (index == 0 && options.condition().equals("offset")) {
          assertEquals(-.020, shifts.getAverage(), .010);
        }
      } else if (index == 0) {
        assertTrue(distinguishable > 0 && tags.containsAll(Set.of(3, 4)), "缺少左前可区分的 3、4 号标签观测");
      }
    }
  }
}
